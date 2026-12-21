"""The real boat as a console Backend: ROS 2 subscriptions, parameter services, the mission
action, and the camera driver's services. Thin: every message goes through ros/convert.py
into the telemetry store; every decision stays in the core.

Images are subscribed only while a browser asks for them (lease, checked by a 2 Hz timer in
the executor thread): a 1920x1200 colour stream is ~200 MB/s of copies in Python, so nothing
is subscribed while no tab shows the camera. The colour topic is picked from a ranked list
(core/image_source.py): /oak/rgb/image_decoded in the H.265 boat mode, /oak/rgb/image_raw when
the camera runs raw, whichever actually delivers frames.

Parameter services are called with call_async and a wait on an Event, never
spin_until_future_complete: the node spins in a MultiThreadedExecutor on the main thread,
and the console calls from HTTP worker threads.
"""
import json
import re
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rcl_interfaces.msg import Log, Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import DescribeParameters, GetParameters, ListParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, MagneticField, NavSatFix
from geometry_msgs.msg import TwistWithCovarianceStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ..core.backend import Backend, Frame
from ..core.image_source import SourcePicker
from ..core.stream_decode import StreamDecoder
from ..core.params import TYPE_NAMES, ParamRow
from . import convert

try:
    from asv_interfaces.msg import CameraStatus, GnssHeading, GnssStatus, InertialStatus
except ImportError:  # pragma: no cover
    CameraStatus = GnssHeading = GnssStatus = InertialStatus = None
try:
    from asv_interfaces.msg import MissionStatus
    from asv_interfaces.action import RunMission
except ImportError:  # pragma: no cover
    MissionStatus = RunMission = None
try:
    from diagnostic_msgs.msg import DiagnosticArray
except ImportError:  # pragma: no cover
    DiagnosticArray = None
try:
    from mavros_msgs.msg import State as MavState
    from sensor_msgs.msg import BatteryState
except ImportError:  # pragma: no cover
    MavState = BatteryState = None
try:
    from vision_msgs.msg import Detection2DArray
except ImportError:  # pragma: no cover
    Detection2DArray = None
try:
    from asv_viewer.core import overlay
except ImportError:  # pragma: no cover
    overlay = None

KEY_RE = re.compile(r'^[a-z][a-z0-9_.]{0,40}$')
LEASE_S = 4.0


def _pv(value: Any, type_name: str) -> ParameterValue:
    t = {'bool': 1, 'integer': 2, 'double': 3, 'string': 4, 'bool_array': 6, 'integer_array': 7,
         'double_array': 8, 'string_array': 9}[type_name]
    pv = ParameterValue(type=t)
    field = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value', 6: 'bool_array_value',
             7: 'integer_array_value', 8: 'double_array_value', 9: 'string_array_value'}[t]
    setattr(pv, field, value)
    return pv


def _py(pv: ParameterValue) -> Any:
    t = pv.type
    return {1: lambda: bool(pv.bool_value), 2: lambda: int(pv.integer_value), 3: lambda: float(pv.double_value),
            4: lambda: pv.string_value, 5: lambda: list(pv.byte_array_value), 6: lambda: list(pv.bool_array_value),
            7: lambda: [int(x) for x in pv.integer_array_value], 8: lambda: [float(x) for x in pv.double_array_value],
            9: lambda: list(pv.string_array_value)}.get(t, lambda: None)()


class RosBackend(Backend):
    name = 'ROS 2'
    simulated = False

    def __init__(self, node: Node, topics: Dict[str, str], camera_services: Tuple[str, str] = ('stop_driver', 'start_driver'),
                 colour_fallbacks: Optional[List[str]] = None, decode: Optional[Dict] = None):
        self.node = node
        self.topics = topics
        self.cam_srv = camera_services
        # colour: someone else's decoded H.265, then raw images (rgb:=raw), then the camera's own
        # H.265 decoded here (core/stream_decode.py): a picture in every camera mode, no extra node
        self.decode = dict(decode or {})
        self.encoded = topics.get('colour_encoded', '') if self.decode.get('ffmpeg') else ''
        self._decoder: Optional[StreamDecoder] = None
        # one subscription to the camera's packets, shared by the picture decoder and the video
        # recorder: a recording joins a stream that is already flowing (no ROS matching delay)
        self._pkt_sub = None
        self._pkt_listeners: Dict[str, Any] = {}
        cands = [topics['colour']] + list(colour_fallbacks or []) + ([self.encoded] if self.encoded else [])
        self._pick = {'colour': SourcePicker(cands), 'depth': SourcePicker([topics['depth']])}
        self._sub_topic: Dict[str, Optional[str]] = {'colour': None, 'depth': None}
        self.app = None
        self.cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._roll = self._pitch = None
        self._diag: Dict[str, Dict[str, Any]] = {}
        self._caminfo: Optional[Dict[str, float]] = None
        self._img = {'colour': None, 'depth': None}          # newest message
        self._img_seq = {'colour': 0, 'depth': 0}
        self._conv: Dict[str, Optional[Frame]] = {'colour': None, 'depth': None}
        self._lease = {'colour': 0.0, 'depth': 0.0}
        self._img_sub = {'colour': None, 'depth': None}
        self._clients: Dict[Tuple[str, str], Any] = {}
        self._goal = None
        self._action = None
        self._warned = set()

    # ------------------------------------------------------------------ setup
    def start(self, app) -> None:
        self.app = app
        n, t = self.node, self.topics
        sd = qos_profile_sensor_data
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        sub = lambda typ, topic, fn, qos=sd: typ and topic and n.create_subscription(typ, topic, fn, qos, callback_group=self.cb)  # noqa: E731
        sub(Imu, t['imu'], self._on_imu)
        sub(MagneticField, t['mag'], self._on_mag)
        sub(NavSatFix, t['fix'], lambda m: app.put('gnss.fix', convert.navsat(m), convert.stamp_ns(m)))
        sub(TwistWithCovarianceStamped, t['velocity'], lambda m: app.put('gnss.vel', convert.velocity(m), convert.stamp_ns(m)))
        sub(GnssHeading, t['heading'], lambda m: app.put('gnss.heading', convert.gnss_heading(m), convert.stamp_ns(m)))
        sub(GnssStatus, t['gnss_status'], lambda m: app.put('gnss.status', convert.gnss_status(m)), rel)
        sub(InertialStatus, t['imu_status'], lambda m: app.put('imu.status', convert.inertial_status(m)), rel)
        sub(CameraStatus, t['camera_status'], lambda m: app.put('cam.status', convert.camera_status(m)), rel)
        sub(CameraInfo, t['camera_info'], self._on_info)
        sub(DiagnosticArray, '/diagnostics', self._on_diag, rel)
        sub(MavState, t['mavros_state'], lambda m: app.put('mav.state', convert.mavros_state(m)), rel)
        sub(BatteryState, t['battery'], lambda m: app.put('mav.battery', convert.battery(m)), sd)
        sub(Detection2DArray, t['detections'], self._on_dets)
        sub(MissionStatus, t['mission_status'], lambda m: app.put('mission', convert.mission_status(m)), rel)
        sub(String, t['telemetry_json'], self._on_json, rel)
        sub(Log, '/rosout', self._on_log, QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                                     durability=DurabilityPolicy.VOLATILE))
        if RunMission is not None:
            self._action = ActionClient(n, RunMission, t['mission_action'], callback_group=self.cb)
        n.create_timer(0.5, self._reconcile_images, callback_group=self.cb)
        missing = [k for k, v in (('asv_interfaces', InertialStatus), ('mission interfaces', RunMission),
                                  ('diagnostic_msgs', DiagnosticArray), ('mavros_msgs', MavState),
                                  ('vision_msgs', Detection2DArray), ('asv_viewer', overlay)) if v is None]
        if missing:
            app.log(30, 'console', 'not available, those inputs are off: ' + ', '.join(missing))

    def now_ns(self) -> int:
        return self.node.get_clock().now().nanoseconds

    # ------------------------------------------------------------------ callbacks
    def _on_imu(self, m):
        d = convert.imu(m)
        self._roll, self._pitch = d['roll_deg'], d['pitch_deg']
        self.app.put('imu', d, convert.stamp_ns(m))

    def _on_mag(self, m):
        self.app.put('imu.mag', convert.magnetic(m, self._roll, self._pitch), convert.stamp_ns(m))

    def _on_info(self, m):
        self._caminfo = convert.camera_info(m)

    def _on_diag(self, m):
        with self._lock:
            convert.diagnostics(m, self._diag, time.time())
            if len(self._diag) > 300:
                for k in sorted(self._diag, key=lambda k: self._diag[k]['t'])[:50]:
                    del self._diag[k]
            self.app.put('diag', dict(self._diag))

    def _on_dets(self, m):
        self.app.put('detections', convert.detections2d(m, self._caminfo), convert.stamp_ns(m))

    def _on_json(self, m):
        """Escape hatch for nodes that exist before their messages do: {"key": ..., "value": ...}
        on /console/telemetry puts any telemetry key (tracks, plan.path, control.gate,
        loc.health, safety.estop: README "Telemetry keys")."""
        try:
            d = json.loads(m.data)
            key, value = d['key'], d['value']
        except (ValueError, KeyError, TypeError):
            self._warn_once('json', 'console/telemetry: not {"key": ..., "value": ...}')
            return
        if isinstance(key, str) and KEY_RE.match(key):
            self.app.put(key, value)

    def _on_log(self, m):
        if m.name == self.node.get_name():
            return
        self.app.log(int(m.level), m.name, m.msg, m.stamp.sec + m.stamp.nanosec * 1e-9)

    def _warn_once(self, key, text):
        if key not in self._warned:
            self._warned.add(key)
            self.app.log(30, 'console', text)

    # ------------------------------------------------------------------ images
    def image_lease(self, kind: str) -> None:
        if kind in self._lease:
            self._lease[kind] = time.monotonic()

    def _publishers(self, topic: str, msg_type: str):
        try:
            return [i for i in self.node.get_publishers_info_by_topic(topic) if i.topic_type == msg_type]
        except Exception:   # noqa: BLE001  a graph query failing must not stop the timer
            return []

    def _camera_h265(self, topic: str) -> Tuple[list, str, str]:
        """(publishers of the camera's own encoded packets, why not if none, the topic they are on).

        `topic` is the expected name (/oak/rgb/image_raw/ffmpeg, renamed from the driver's
        ".../compressed" by oak.launch.py). If nothing publishes there, any FFMPEGPacket topic
        under the same camera stream (/oak/rgb/...) is used: a driver version or launch that
        names it differently must not leave the console black.

        In raw mode (rgb:=raw) the driver publishes through image_transport, which also
        advertises <base>/ffmpeg: an encoder that runs inside the camera driver, on the CPU, only
        once someone subscribes. That is not the camera's H.265: never subscribe to it (E-024)."""
        T = 'ffmpeg_image_transport_msgs/msg/FFMPEGPacket'
        pubs = self._publishers(topic, T)
        if not pubs:
            stream = topic.rsplit('/', 2)[0] + '/'                  # /oak/rgb/
            try:
                found = sorted(n for n, types in self.node.get_topic_names_and_types()
                               if n.startswith(stream) and T in types)
            except Exception:   # noqa: BLE001
                found = []
            for n in found:
                pubs = self._publishers(n, T)
                if pubs:
                    topic = n
                    break
        if not pubs:
            return [], f'no H.265 publisher on {topic} (camera in raw mode?)', topic
        base = topic.rsplit('/', 1)[0]
        if self._publishers(base, 'sensor_msgs/msg/Image'):
            return [], f'the camera is in raw mode ({base} carries raw images), so it sends no H.265', topic
        return pubs, '', topic

    def _packet_sub(self, topic: str, pubs, callback):
        """Subscribe to the camera's FFMPEGPacket stream; callback(data, keyframe, stamp_ns, encoding, w, h)."""
        from ffmpeg_image_transport_msgs.msg import FFMPEGPacket   # noqa: PLC0415
        # match the camera's reliability: a best-effort subscriber may drop packets, and one lost
        # P-frame smears the picture until the next keyframe
        rel = pubs[0].qos_profile.reliability
        qos = QoSProfile(depth=60, reliability=rel if rel in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT)
                         else ReliabilityPolicy.BEST_EFFORT)

        def on_packet(m):
            callback(bytes(m.data), bool(m.flags & 1), m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec,
                     m.encoding, m.width, m.height)
        # its own mutually exclusive group: the shared group is reentrant, and two packets handled
        # at once by the multi-threaded executor can reach the file or decoder out of order (a
        # P-frame before its reference: broken frames until the next keyframe)
        return self.node.create_subscription(FFMPEGPacket, topic, on_packet, qos,
                                             callback_group=MutuallyExclusiveCallbackGroup())

    def _listen(self, name: str, topic: Optional[str], pubs=None, callback=None) -> None:
        """Add (callback) or remove (None) a listener of the camera's packets."""
        with self._lock:
            if callback is None:
                self._pkt_listeners.pop(name, None)
                sub = self._pkt_sub if not self._pkt_listeners else None
                if sub is not None:
                    self._pkt_sub = None
            else:
                self._pkt_listeners[name] = callback
                sub = None
        if sub is not None:
            self.node.destroy_subscription(sub)
        if callback is not None and self._pkt_sub is None:
            def fan_out(*a):
                for cb in list(self._pkt_listeners.values()):
                    cb(*a)
            self._pkt_sub = self._packet_sub(topic, pubs, fan_out)

    def _image_publishers(self, topics: List[str]) -> Dict[str, int]:
        out = {}
        for t in topics:
            if t and t == self.encoded:
                out[t] = len(self._camera_h265(t)[0])
            else:
                out[t] = len(self._publishers(t, 'sensor_msgs/msg/Image'))
        return out

    def _reconcile_images(self):
        if overlay is None:
            self._warn_once('overlay', 'no camera picture: asv_viewer.core.overlay did not import '
                                       '(is asv_viewer built and sourced?)')
        now = time.monotonic()
        for kind in ('colour', 'depth'):
            pick = self._pick[kind]
            want = now - self._lease[kind] < LEASE_S and overlay is not None
            if want:
                with self._lock:
                    target = pick.update(now, self._image_publishers(pick.candidates))
                if target != self._sub_topic[kind]:
                    self._unsubscribe(kind)
                    if target and kind == 'colour' and target == self.encoded:
                        pubs, why, actual = self._camera_h265(target)
                        if pubs:
                            d = self.decode
                            self._decoder = StreamDecoder(d['ffmpeg'], int(d.get('width', 1280)), float(d.get('fps', 15)),
                                                          on_frame=self._on_decoded)
                            dec = self._decoder
                            self._listen('decoder', actual, pubs, lambda data, key, st, enc, w, h: dec.feed(data, key, enc, w, h, st))
                            self._sub_topic[kind] = target
                    elif target:
                        self._img_sub[kind] = self.node.create_subscription(      # in order: own group
                            Image, target, lambda m, k=kind: self._on_image(k, m), qos_profile_sensor_data,
                            callback_group=MutuallyExclusiveCallbackGroup())
                        self._sub_topic[kind] = target
                    if kind == 'colour' and self._sub_topic[kind]:
                        self.app.log(20, 'console', f'camera view: {self._source_name(target)}')
            elif self._sub_topic[kind] is not None:          # nobody watches: stop (decoder included)
                self._unsubscribe(kind)
                with self._lock:
                    pick.current = None            # next time: pick again (silent ones stay given up)

    def stop(self) -> None:
        if self._decoder is not None:
            self._decoder.close()
            self._decoder = None

    def _source_name(self, topic: Optional[str]) -> str:
        if topic and topic == self.encoded:
            return f"the camera's H.265 ({topic}), decoded by the console"
        return topic or ''

    def _on_decoded(self, f: Frame) -> None:
        with self._lock:
            self._img_seq['colour'] += 1
            self._img['colour'] = Frame(self._img_seq['colour'], f.stamp_ns or self.now_ns(), f.bgr)
            self._pick['colour'].received(time.monotonic())

    def _unsubscribe(self, kind):
        if kind == 'colour' and self._decoder is not None:
            self._listen('decoder', None)
            self._decoder.close()
            self._decoder = None
        if self._img_sub[kind] is not None:
            self.node.destroy_subscription(self._img_sub[kind])
        self._img_sub[kind] = None
        self._sub_topic[kind] = None
        with self._lock:
            self._img[kind] = None

    def image_status(self, kind: str) -> str:
        with self._lock:
            if kind not in self._pick:
                return ''
            pick = self._pick[kind]
            st = pick.status(time.monotonic())
        if kind == 'colour' and pick.current == self.encoded and self.encoded:
            dec = self._decoder.status() if self._decoder else {}
            if st.startswith('showing'):
                return f"showing the camera's H.265, decoded by the console ({(dec.get('size') or ['?'])[0]} px)"
            if dec.get('error'):
                return f"the camera's H.265: {dec['error']}"
        return st

    def _on_image(self, kind, m):
        with self._lock:
            self._img[kind] = m
            self._img_seq[kind] += 1
            self._pick[kind].received(time.monotonic())

    def _frame(self, kind) -> Optional[Frame]:
        self.image_lease(kind)
        with self._lock:
            m, seq = self._img[kind], self._img_seq[kind]
            cached = self._conv[kind]
        if m is None:
            return None
        if isinstance(m, Frame):          # decoded here from the camera's H.265: already BGR
            return m
        if cached is not None and cached.seq == seq:
            return cached
        try:
            if kind == 'colour':
                arr = overlay.to_bgr(bytes(m.data), m.width, m.height, m.encoding, m.step)
            else:
                arr = overlay.to_depth_mm(bytes(m.data), m.width, m.height, m.encoding, m.step, bool(m.is_bigendian))
        except ValueError as e:
            self._warn_once(kind, f'{kind} image: {e}')
            return None
        f = Frame(seq, convert.stamp_ns(m) or self.now_ns(), arr)
        with self._lock:
            self._conv[kind] = f
        return f

    def colour(self):
        return self._frame('colour')

    def depth_mm(self):
        return self._frame('depth')

    # ------------------------------------------------------------------ services
    def _client(self, srv_type, name):
        key = (srv_type.__name__, name)
        c = self._clients.get(key)
        if c is None:
            c = self._clients[key] = self.node.create_client(srv_type, name, callback_group=self.cb)
        return c

    def _call(self, srv_type, name, request, timeout):
        c = self._client(srv_type, name)
        if not c.wait_for_service(timeout_sec=min(timeout, 1.5)):
            return None, f'{name} not available'
        fut = c.call_async(request)
        done = threading.Event()
        fut.add_done_callback(lambda f: done.set())
        if not done.wait(timeout):
            return None, f'{name}: no answer in {timeout:.0f} s'
        if fut.exception() is not None:
            return None, f'{name}: {fut.exception()}'
        return fut.result(), ''

    def graph_nodes(self) -> List[str]:
        out = []
        for name, ns in self.node.get_node_names_and_namespaces():
            out.append((ns.rstrip('/') + '/' + name) if ns != '/' else '/' + name)
        return out

    def param_list(self, node, timeout=3.0):
        res, err = self._call(ListParameters, node + '/list_parameters', ListParameters.Request(depth=0), timeout)
        if res is None:
            return False, err, []
        names = sorted(res.result.names)
        if not names:
            return True, '', []
        d, err = self._call(DescribeParameters, node + '/describe_parameters', DescribeParameters.Request(names=names), timeout)
        g, err2 = self._call(GetParameters, node + '/get_parameters', GetParameters.Request(names=names), timeout)
        if d is None or g is None:
            return False, err or err2, []
        rows = []
        for name, desc, val in zip(names, d.descriptors, g.values):
            lo = hi = step = None
            if desc.floating_point_range:
                r = desc.floating_point_range[0]
                lo, hi, step = r.from_value, r.to_value, (r.step or None)
            elif desc.integer_range:
                r = desc.integer_range[0]
                lo, hi, step = r.from_value, r.to_value, (r.step or None)
            tname = TYPE_NAMES.get(val.type, 'not_set')
            rows.append(ParamRow(name=name, type=tname, value=_py(val), read_only=bool(desc.read_only),
                                 lo=lo, hi=hi, step=step, description=desc.description,
                                 constraints=desc.additional_constraints))
        return True, '', rows

    def param_set(self, node, values, timeout=3.0):
        ok, msg, rows = self.param_list(node, timeout)
        types = {r.name: r.type for r in rows}
        params = [Parameter(name=k, value=_pv(v, types[k])) for k, v in values.items() if k in types]
        out = [{'name': k, 'ok': False, 'reason': 'not declared'} for k in values if k not in types]
        if not params:
            return out
        res, err = self._call(SetParameters, node + '/set_parameters', SetParameters.Request(parameters=params), timeout)
        if res is None:
            return out + [{'name': p.name, 'ok': False, 'reason': err} for p in params]
        return out + [{'name': p.name, 'ok': bool(r.successful), 'reason': r.reason} for p, r in zip(params, res.results)]

    def video_packets(self, callback):
        """The camera's encoded packets for the video recorder (core/video.py)."""
        topic = self.topics.get('colour_encoded', '')
        if callback is None:
            self._listen('video', None)
            return True, 'stopped'
        try:
            import ffmpeg_image_transport_msgs.msg  # noqa: F401,PLC0415
        except ImportError:
            return False, 'ffmpeg_image_transport_msgs is not installed'
        pubs, why, topic = self._camera_h265(topic)
        if not pubs:
            return False, why
        self._listen('video', topic, pubs, lambda data, key, st, enc, w, h: callback(data, key, st, enc))
        return True, topic

    def camera_restart(self, node, timeout=30.0):
        stop, start = (node.rstrip('/') + '/' + s for s in self.cam_srv)
        r, err = self._call(Trigger, stop, Trigger.Request(), 10.0)
        if r is None:
            return False, err
        r2, err = self._call(Trigger, start, Trigger.Request(), timeout)
        if r2 is None:
            return False, f'stopped, but start failed: {err}. Start it again from a terminal: ros2 service call {start} std_srvs/srv/Trigger'
        return bool(r2.success), f'camera restarted: {r2.message}' if r2.success else f'start refused: {r2.message}'

    # ------------------------------------------------------------------ mission executive
    def mission_ready(self) -> bool:
        return self._action is not None and self._action.server_is_ready()

    def mission_start(self, goal):
        if not self.mission_ready():
            return False, f'no mission executive on {self.topics["mission_action"]} (T-701)'
        g = RunMission.Goal()
        g.run_id, g.mission, g.tree_file = goal['run_id'], goal['mission'], goal['tree_file'] or ''
        g.course_file, g.budget_s = goal['course_file'] or '', float(goal['budget_s'] or 0)
        g.param_names = list(goal['params'])
        g.param_values = [str(v).lower() if isinstance(v, bool) else str(v) for v in goal['params'].values()]
        g.task_ids = [t['id'] for t in goal['tasks']]
        g.task_tiers = [t['tier'] for t in goal['tasks']]
        g.wait_for_run_start = bool(goal['wait_for_run_start'])
        fut = self._action.send_goal_async(g, feedback_callback=self._on_feedback)
        done = threading.Event()
        fut.add_done_callback(lambda f: done.set())
        if not done.wait(5.0):
            return False, 'the executive did not answer in 5 s'
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False, 'the executive refused the goal'
        self._goal = gh
        gh.get_result_async().add_done_callback(self._on_result)
        return True, 'goal accepted'

    def _on_feedback(self, fb):
        self.app.put('mission', convert.mission_status(fb.feedback.status))

    def _on_result(self, fut):
        try:
            r = fut.result().result
            self.app.log(20 if r.success else 30, 'mission', f'run ended: {r.outcome} {r.message}')
        except Exception as e:  # noqa: BLE001
            self.app.log(40, 'mission', f'result: {e!r}')
        self._goal = None

    def mission_abort(self):
        if self._goal is not None:
            fut = self._goal.cancel_goal_async()
            done = threading.Event()
            fut.add_done_callback(lambda f: done.set())
            if not done.wait(3.0):
                return False, 'cancel sent, no answer in 3 s: use the RC takeover switch'
            return True, 'cancel accepted: the executive holds position'
        r, err = self._call(Trigger, self.topics['mission_abort'], Trigger.Request(), 3.0)
        if r is None:
            return False, err + ': use the RC takeover switch'
        return bool(r.success), r.message

    def mission_release(self):
        r, err = self._call(Trigger, self.topics['mission_release'], Trigger.Request(), 3.0)
        if r is None:
            return False, err
        return bool(r.success), r.message or 'released'

    def info(self):
        return {'name': self.name, 'simulated': False, 'node': self.node.get_fully_qualified_name()}
