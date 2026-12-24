"""pixhawk_monitor: health of the MAVROS link to the Pixhawk, and owner of its message rates.

Never on the control path: the actuator gate (T-203) reads /mavros/state and /mavros/rc/in
itself. This node only watches and keeps the telemetry the Jetson needs flowing.

Subscribes (MAVROS):  /mavros/state, the topic of every planned message (core/streams.py),
                      /mavros/timesync_status, /mavros/battery, /diagnostics (router counters)
Calls:                /mavros/set_message_interval for any planned message below
                      low_fraction of its rate (after connect, FCU reboot, or anything else
                      that changed it), with backoff
Publishes:            /pixhawk/status  asv_interfaces/AutopilotStatus   1 Hz
                      /diagnostics     "pixhawk_monitor: link" and "pixhawk_monitor: streams"
Reads:                the vehicle mapping (asv_common.vehicle, T-414): which RC channel is the
                      takeover switch; re-read when the console's Vehicle view applies a new one
"""

import math
import os
import time

import rclpy
from asv_interfaces.msg import AutopilotStatus, StreamStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data

from ..core.monitor import MonitorCore
from ..core.streams import PLAN

NAN = float('nan')


def _f(x):
    return NAN if x is None else float(x)


def _kv(k, v):
    return KeyValue(key=k, value=v if isinstance(v, str) else ('%.3f' % v if isinstance(v, float) else str(v)))


class PixhawkMonitor(Node):

    def __init__(self):
        super().__init__('pixhawk_monitor')
        p = self.declare_parameter
        self.ns = p('mavros_ns', '/mavros').value.rstrip('/')
        status_topic = p('status_topic', '/pixhawk/status').value
        manage = bool(p('manage_rates', True).value)
        low = float(p('low_fraction', 0.6).value)
        stale = float(p('stale_after_s', 3.0).value)
        # The takeover channel is part of the vehicle mapping, set only in the console's Vehicle
        # view (T-414): no parameter of its own here, so it cannot disagree with the Pixhawk's.
        self._vehicle_mtime = None
        sw = self._takeover_channel()
        rtt_warn = float(p('rtt_warn_ms', 35.0).value)
        loss_warn = float(p('loss_warn_percent', 1.0).value)
        self.router_diag = p('router_diag_prefix', 'mavros_router: endpoint 1000').value
        self.core = MonitorCore(PLAN, low, stale, sw, manage_rates=manage, rtt_warn_ms=rtt_warn,
                                loss_warn_percent=loss_warn)

        from mavros_msgs.msg import EstimatorStatus, RCIn, RCOut, State, SysStatus, TimesyncStatus
        from mavros_msgs.srv import MessageInterval
        from sensor_msgs.msg import BatteryState, Imu, NavSatFix
        types = {'/mavros/sys_status': SysStatus, '/mavros/global_position/raw/fix': NavSatFix,
                 '/mavros/imu/data': Imu, '/mavros/global_position/global': NavSatFix,
                 '/mavros/rc/out': RCOut, '/mavros/rc/in': RCIn, '/mavros/estimator_status': EstimatorStatus}
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.subs = []
        for s in self.core.plan:
            topic = self.ns + s.topic[len('/mavros'):]
            typ = types.get(s.topic)
            if typ is None:
                continue
            cb = self._on_rc_in if s.topic == '/mavros/rc/in' else None
            self.subs.append(self.create_subscription(
                typ, topic, (lambda m, k=s.topic, cb=cb: self._on_stream(k, m, cb)), qos_profile_sensor_data))
        self.subs.append(self.create_subscription(State, self.ns + '/state', self._on_state, reliable))
        # MAVROS publishes timesync_status best effort: a reliable subscription would get nothing.
        self.subs.append(self.create_subscription(TimesyncStatus, self.ns + '/timesync_status', self._on_ts, qos_profile_sensor_data))
        self.subs.append(self.create_subscription(BatteryState, self.ns + '/battery', self._on_batt, qos_profile_sensor_data))
        self.subs.append(self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, 50))
        self.cli = self.create_client(MessageInterval, self.ns + '/set_message_interval')
        self.MessageInterval = MessageInterval
        self.pub = self.create_publisher(AutopilotStatus, status_topic, reliable)
        self.diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(1.0, self._tick)
        self.create_timer(5.0, self._reload_vehicle)
        self._pending = {}
        self._queue = []
        self._last_level = None
        self._last_state = None
        self.get_logger().info('watching %s, rates %s, status on %s' % (self.ns, 'managed' if manage else 'not managed', status_topic))

    @staticmethod
    def now():
        return time.monotonic()

    def _takeover_channel(self) -> int:
        try:
            from asv_common import vehicle as V
        except ImportError:
            self.get_logger().warning('asv_common not found: takeover switch position not reported')
            return 0
        cfg, src, problems = V.load_active()
        try:
            self._vehicle_mtime = os.path.getmtime(V.active_path())
        except OSError:
            self._vehicle_mtime = None
        for pr in problems:
            self.get_logger().warning('vehicle mapping: %s' % pr)
        ch = int(cfg.rc['takeover'].channel)
        self.get_logger().info('takeover switch on RC%d (vehicle mapping %s)' % (ch, src))
        return ch

    def _reload_vehicle(self):
        try:
            from asv_common import vehicle as V
            m = os.path.getmtime(V.active_path())
        except (ImportError, OSError):
            return
        if m != self._vehicle_mtime:
            self.core.switch_ch = self._takeover_channel()

    # ------------------------------------------------------------------ inputs
    def _on_stream(self, key, msg, cb):
        self.core.on_stream(key, self.now())
        if cb:
            cb(msg)

    def _on_rc_in(self, msg):
        self.core.on_rc_in(self.now(), list(msg.channels))

    def _on_state(self, m):
        self.core.on_state(self.now(), bool(m.connected), bool(m.armed), m.mode, int(m.system_status))

    def _on_ts(self, m):
        self.core.on_timesync(float(m.round_trip_time_ms))

    def _on_batt(self, m):
        if not math.isnan(m.voltage):
            self.core.on_battery(float(m.voltage))

    def _on_diag(self, m):
        for s in m.status:
            if s.name.startswith(self.router_diag):
                v = {kv.key: kv.value for kv in s.values}
                try:
                    self.core.on_router(self.now(), int(v.get('Received packets', 0)), int(v.get('Dropped packets', 0)))
                except ValueError:
                    pass

    # ------------------------------------------------------------------ periodic
    def _request(self, stream, now):
        # One request at a time: MAVROS's command plugin matches a COMMAND_ACK by command id
        # only, so concurrent SET_MESSAGE_INTERVAL calls get each other's acks.
        if not self.cli.service_is_ready() or self._pending:
            return
        req = self.MessageInterval.Request()
        req.message_id = stream.msg_id
        req.message_rate = float(stream.rate_hz)
        fut = self.cli.call_async(req)
        self._pending[stream.msg_id] = now

        def done(f, s=stream):
            ok = False
            try:
                ok = bool(f.result().success)
            except Exception:
                pass
            self._pending.pop(s.msg_id, None)
            self.core.requested(s, self.now(), ok)
            self._send_next()
            if not ok:
                self.get_logger().warning('set_message_interval %s (%d) at %.1f Hz refused' % (s.name, s.msg_id, s.rate_hz))
        fut.add_done_callback(done)

    def _send_next(self):
        q = self._queue
        while q and not self._pending:
            s = q.pop(0)
            self._request(s, self.now())
            if not self.cli.service_is_ready():
                break

    def _tick(self):
        now = self.now()
        snap, requests = self.core.tick(now)
        self._queue = list(requests)     # what is due now, in plan order
        self._send_next()
        # a request that never completed (MAVROS restarted) is retried
        for mid, t in list(self._pending.items()):
            if now - t > 5.0:
                self._pending.pop(mid, None)
        msg = AutopilotStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.link, msg.level, msg.message = snap.link, snap.level, snap.message
        msg.connected, msg.armed, msg.mode, msg.system_status = snap.connected, snap.armed, snap.mode, snap.system_status
        msg.heartbeat_age_s = _f(snap.heartbeat_age_s)
        msg.round_trip_ms = _f(snap.rtt_ms)
        msg.packets_received, msg.packets_dropped = snap.packets_received, snap.packets_dropped
        msg.loss_percent = _f(snap.loss_percent)
        msg.reconnects, msg.interval_requests = snap.reconnects, snap.interval_requests
        msg.rc_receiver_present, msg.override_switch = snap.rc_receiver_present, snap.override_switch
        msg.battery_voltage = _f(snap.battery_voltage)
        for h in snap.streams:
            st = StreamStatus()
            st.name, st.topic, st.expected_hz, st.rate_hz = h.name, self.ns + h.topic[len('/mavros'):], h.expected_hz, h.rate_hz
            st.max_gap_s = _f(h.max_gap_s)   # within the monitor window
            st.seconds_since_last = _f(h.seconds_since_last)
            st.age_p50_ms = st.age_p95_ms = NAN
            st.frames = int(h.frames)
            msg.streams.append(st)
        self.pub.publish(msg)
        if snap.level != self._last_level or snap.link != self._last_state:   # STREAMING+WARN after CONFIGURING+WARN too
            # One call site per severity: rclpy refuses a severity change at the same site.
            text = 'Pixhawk link: %s' % snap.message
            if snap.level == 0:
                self.get_logger().info(text)
            elif snap.level == 1:
                self.get_logger().warning(text)
            else:
                self.get_logger().error(text)
            self._last_level = snap.level
            self._last_state = snap.link
        self._publish_diag(snap, msg.header.stamp)

    def _publish_diag(self, snap, stamp):
        arr = DiagnosticArray()
        arr.header.stamp = stamp
        link = DiagnosticStatus(name='pixhawk_monitor: link', hardware_id='pixhawk', message=snap.message,
                                level=bytes([snap.level]))
        link.values = [_kv('state', snap.link_name), _kv('mode', snap.mode), _kv('armed', str(snap.armed)),
                       _kv('heartbeat age (s)', _f(snap.heartbeat_age_s)), _kv('round trip (ms)', _f(snap.rtt_ms)),
                       _kv('loss (%)', _f(snap.loss_percent)), _kv('reconnects', snap.reconnects),
                       _kv('interval requests', snap.interval_requests),
                       _kv('rc receiver', str(snap.rc_receiver_present)), _kv('override switch', snap.override_switch)]
        worst = 0
        sv = []
        for h in snap.streams:
            sv.append(_kv(h.name, '%.1f / %.0f Hz' % (h.rate_hz, h.expected_hz)))
            if h.level == 'FAIL' and h.required:
                worst = 2
            elif h.level != 'PASS':
                worst = max(worst, 1)
        streams = DiagnosticStatus(name='pixhawk_monitor: streams', hardware_id='pixhawk',
                                   message='as planned' if worst == 0 else 'below plan', level=bytes([worst if snap.connected else 2]))
        streams.values = sv
        arr.status = [link, streams]
        self.diag.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = PixhawkMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
