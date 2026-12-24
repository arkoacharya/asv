"""/guidance/auto_hold (T-412): hold station whenever nothing else moves the boat.

A boot feature: it runs all the time and decides, with `core.auto_hold.AutoHoldPolicy`, when to
take the station_keep features (as holder `auto_hold`) and send a hold goal at the boat's
position, and when to step aside because a task has taken a motion feature.

Inputs:  /system/features (who holds hold_fast / guidance, the profile), /odometry/local,
         /guidance/status (a goal running that is not ours: never fight it),
         and, with engage_source 'topic', a std_msgs/Bool on `engage_topic` (the actuator
         gate's "autonomy engaged", T-203; stale or absent = not engaged).
Outputs: /guidance/auto_hold/status (AutoHoldStatus, 2 Hz and on change), events
         auto_hold.{holding,yielded,disabled,not_engaged,blocked,waiting}.
Manual:  service ~/enable (std_srvs/SetBool); `ros2 run asv_guidance task auto-hold on|off|status`.

Parameters: enabled, engage_source (always | topic), engage_topic, engage_timeout_s, idle_s,
retry_s, margin, heading_lock, rate_hz.
"""
import queue
import threading
import time

import rclpy
from asv_common.stream_cache import StreamCache
from asv_interfaces.action import HoldPosition
from asv_interfaces.msg import AutoHoldStatus, FeatureStateArray, GuidanceStatus
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from asv_system.core.registry import load
from asv_system.ros.events import INFO, WARN
from asv_system.ros.feature_client import FeatureClient, FeatureUnavailable
from asv_system.ros.feature_manager_node import default_registry
from asv_system.ros.feature_node import DEGRADED, OK, FeatureNode
from asv_system.ros.qos import FEATURES_QOS, TOPIC_FEATURES

from ..core.auto_hold import (ACQUIRE, BLOCKED, HOLDER, HOLDING, NONE, RELEASE, SEND_GOAL, AutoHoldConfig,
                              AutoHoldPolicy, Inputs, others_moving)

SENSOR_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
SEVERITY = {'blocked': WARN, 'not_engaged': WARN}


class AutoHoldNode(FeatureNode):

    def setup(self):
        p = lambda n, d: self.declare_parameter(n, d).value      # noqa: E731
        self.cfg = AutoHoldConfig(enabled=bool(p('enabled', True)), idle_s=float(p('idle_s', 1.0)),
                                  retry_s=float(p('retry_s', 5.0)), margin=float(p('margin', 0.0)),
                                  heading_lock=bool(p('heading_lock', True)))
        self.engage_source = str(p('engage_source', 'always'))
        if self.engage_source not in ('always', 'topic'):
            raise ValueError(f"engage_source must be 'always' or 'topic', not {self.engage_source!r}")
        self.engage_topic = str(p('engage_topic', '/control/autonomy_engaged'))
        self.engage = StreamCache(int(float(p('engage_timeout_s', 0.5)) * 1e9))
        self.odom = StreamCache(int(float(p('odom_timeout_s', 0.5)) * 1e9))
        self.gstat = StreamCache(int(0.5e9))
        self.rate = float(p('rate_hz', 5.0))
        self.registry = load(default_registry())
        self.motion = [n for n, f in self.registry.features.items() if f.motion]
        self.enabled = self.cfg.enabled
        self.status_pub = self.create_publisher(AutoHoldStatus, '/guidance/auto_hold/status', 10)
        self.cb = ReentrantCallbackGroup()
        self.srv = self.create_service(SetBool, '~/enable', self._enable, callback_group=MutuallyExclusiveCallbackGroup())
        self.client = FeatureClient(self, registry=self.registry)
        self.hold_ac = ActionClient(self, HoldPosition, '/guidance/hold', callback_group=self.cb)
        self.features = None
        self.lock = threading.Lock()
        self.lease = None
        self.goal = None              # ClientGoalHandle of our hold
        self.goal_done = True
        self.jobs: 'queue.Queue' = queue.Queue()
        self.busy = False
        self.policy = AutoHoldPolicy(self.cfg)
        self.last = None
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()

    def start(self):
        self.policy = AutoHoldPolicy(self.cfg)
        now = lambda: self.get_clock().now().nanoseconds      # noqa: E731
        self.active_subscription(FeatureStateArray, TOPIC_FEATURES, self._features, FEATURES_QOS)
        self.active_subscription(Odometry, '/odometry/local', lambda m: self.odom.put(m, now()), SENSOR_QOS)
        self.active_subscription(GuidanceStatus, '/guidance/status', lambda m: self.gstat.put(m, now()), 10)
        if self.engage_source == 'topic':
            self.active_subscription(Bool, self.engage_topic, lambda m: self.engage.put(m, now()), 10)
        self.active_timer(1.0 / self.rate, self._tick)

    def stop(self):
        self.jobs.put(RELEASE)

    def teardown(self):
        self.jobs.put(None)

    # ------------------------------------------------------------------ inputs
    def _features(self, m):
        self.features = m

    def _engaged(self, now_ns) -> bool:
        if self.engage_source == 'always':
            return True
        m = self.engage.fresh(now_ns)
        return bool(m is not None and m.data)

    def _enable(self, req, res):
        self.enabled = bool(req.data)
        res.success, res.message = True, f'auto-hold {"enabled" if self.enabled else "disabled"}'
        self.events('auto_hold.' + ('enabled' if self.enabled else 'disabled'), res.message)
        return res

    # ------------------------------------------------------------------ decide (timer) / act (worker)
    def _tick(self):
        now_ns = self.get_clock().now().nanoseconds
        holders = {f.name: list(f.holders) for f in self.features.features} if self.features else {}
        with self.lock:
            have, active = self.lease is not None, self.goal is not None and not self.goal_done
        others = others_moving(holders, self.motion)
        g = self.gstat.fresh(now_ns)
        foreign = bool(g is not None and g.mode in ('HOLD', 'FOLLOW') and not active)
        i = Inputs(t=time.monotonic(), enabled=self.enabled, engaged=self._engaged(now_ns), others=others,
                   odom_ok=self.odom.fresh(now_ns) is not None, have_lease=have, goal_active=active,
                   foreign_goal=foreign)
        d = self.policy.step(i)
        if d.action != NONE and not self.busy:
            self.busy = True
            self.jobs.put(d.action)
        if d.changed:
            self.events('auto_hold.' + d.state, d.reason, severity=SEVERITY.get(d.state, INFO))
        self.report(DEGRADED if d.state == BLOCKED else OK, f'{d.state}: {d.reason}')
        if d.changed or self.last is None or time.monotonic() - self.last > 0.5:
            self.last = time.monotonic()
            s = AutoHoldStatus()
            s.header.stamp = self.get_clock().now().to_msg()
            s.enabled, s.engaged, s.state, s.reason = self.enabled, i.engaged, d.state, d.reason
            s.holding, s.yielded_to = d.state == HOLDING, list(others)
            self.status_pub.publish(s)

    def _work(self):
        while True:
            job = self.jobs.get()
            if job is None:
                self._release()
                return
            try:
                if job == ACQUIRE:
                    self._acquire()
                elif job == SEND_GOAL:
                    self._send_goal()
                elif job == RELEASE:
                    self._release()
            except Exception as e:                              # never let the worker die
                self.get_logger().error(f'auto-hold {job}: {e}')
                self.policy.refused(time.monotonic(), str(e))
            finally:
                self.busy = False

    def _acquire(self):
        profile = self.features.profile if self.features else 'boat'
        req, _opt, why = self.registry.skill_features('station_keep', profile)
        if why:
            self.policy.refused(time.monotonic(), why)
            return
        try:
            lease = self.client.acquire(req, holder=HOLDER, timeout_s=15.0)
        except FeatureUnavailable as e:
            self.policy.refused(time.monotonic(), f'station_keep refused: {e}')
            return
        with self.lock:
            self.lease = lease
        self._send_goal()

    def _send_goal(self):
        if not self.hold_ac.wait_for_server(timeout_sec=3.0):
            self.policy.refused(time.monotonic(), 'hold action server not available')
            return
        g = HoldPosition.Goal(use_current=True, hold_position=True, hold_heading=True,
                              heading_lock=self.cfg.heading_lock, margin_m=self.cfg.margin, duration_s=0.0)
        done = threading.Event()
        fut = self.hold_ac.send_goal_async(g)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(5.0) or not fut.result().accepted:
            self.policy.refused(time.monotonic(), 'hold goal not accepted')
            return
        gh = fut.result()
        with self.lock:
            self.goal, self.goal_done = gh, False

        def finished(_f):
            with self.lock:
                if self.goal is gh:
                    self.goal_done = True
        gh.get_result_async().add_done_callback(finished)

    def _release(self):
        with self.lock:
            gh, lease = self.goal, self.lease
            self.goal, self.lease, self.goal_done = None, None, True
        if gh is not None:
            gh.cancel_goal_async()
        if lease is not None:
            lease.release()


def main(args=None):
    rclpy.init(args=args)
    node = AutoHoldNode('auto_hold', namespace='guidance')
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
