"""dp_controller: the Hold-Fast DP controller as a feature node (F-01, D-022).

Runs only while a task holds the `hold_fast` feature (or a feature that needs it). While
active, at 50 Hz: odometry + accelerometer + the latest Reference -> ControlCommand.

    in   /odometry/local (nav_msgs/Odometry, odom frame; the boat simulator in profile sim)
         /vn200/imu (sensor_msgs/Imu: specific force, roll/pitch for levelling)
         /control/reference (asv_interfaces/Reference, from the reference generator)
    out  /control/command (asv_interfaces/ControlCommand: normalized OmniX inputs, to the actuator gate)
         /control/status (asv_interfaces/ControlStatus, 10 Hz)

Shadow mode (`shadow: true`, the default on the boat): commands are computed and published
with `shadow` set, and the gate must not send them (CLAUDE.md: new control code runs in shadow
before it drives the boat). Stale odometry -> FAILED and neutral; stale accelerometer ->
DEGRADED (the observer holds its last estimate); stale reference -> holds the last reference
pose with zero velocity, unlocked.
"""
import dataclasses
import math
import time

import numpy as np
import rclpy
from asv_common.stream_cache import StreamCache
from asv_interfaces.msg import ControlCommand, ControlStatus, Reference
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from asv_system.ros.feature_node import DEGRADED, FAILED, OK, FeatureNode

from ..core.dp import FILTER_STIFF, HEADING_LOCKED, Config, DPController, Ref, State

SENSOR_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def level_accel(m: Imu) -> np.ndarray:
    """Horizontal specific force in the heading frame (x along the heading, level): rotate the
    body measurement into the world with the full attitude, then back by yaw only. Gravity is
    vertical, so it drops out of the horizontal components."""
    q = m.orientation
    w, x, y, z = q.w, q.x, q.y, q.z
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    f = R @ np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
    psi = yaw_of(q)
    c, s = math.cos(psi), math.sin(psi)
    return np.array([c * f[0] + s * f[1], -s * f[0] + c * f[1]])


def stamp_ns(msg) -> int:
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class DPControllerNode(FeatureNode):

    def setup(self):
        self.reports_readiness = True                  # OK only once its inputs arrive
        p = lambda n, d: self.declare_parameter(n, d).value      # noqa: E731
        self.rate = float(p('rate_hz', 50.0))
        self.shadow = bool(p('shadow', True))
        self.topics = {k: p(f'topics.{k}', v) for k, v in (
            ('odometry', '/odometry/local'), ('imu', '/vn200/imu'), ('reference', '/control/reference'),
            ('command', '/control/command'), ('status', '/control/status'))}
        self.odom = StreamCache(int(float(p('odom_timeout_s', 0.3)) * 1e9))
        self.imu = StreamCache(int(float(p('imu_timeout_s', 0.2)) * 1e9))
        self.ref = StreamCache(int(float(p('reference_timeout_s', 0.5)) * 1e9))
        kw = {}
        for f in dataclasses.fields(Config):          # every gain and model number is a parameter
            d = f.default
            v = p(f.name, list(d) if isinstance(d, tuple) else d)
            kw[f.name] = tuple(float(x) for x in v) if isinstance(d, tuple) else type(d)(v)
        self.cfg = Config(**kw)
        self.cmd_pub = self.create_publisher(ControlCommand, self.topics['command'], 10)
        self.status_pub = self.create_publisher(ControlStatus, self.topics['status'], 10)
        self.ctl = DPController(self.cfg)

    def start(self):
        self.ctl.reset()
        self.last_ref = None
        self.last_t = None
        self.n = 0
        self.mode = 'IDLE'
        self.out = None
        self.active_subscription(Odometry, self.topics['odometry'],
                                 lambda m: self.odom.put(m, self._now_if_zero(stamp_ns(m))), SENSOR_QOS)
        self.active_subscription(Imu, self.topics['imu'],
                                 lambda m: self.imu.put(m, self._now_if_zero(stamp_ns(m))), SENSOR_QOS)
        self.active_subscription(Reference, self.topics['reference'],
                                 lambda m: self.ref.put(m, self._now()), 10)
        self.active_timer(1.0 / self.rate, self._tick)
        self.events('control.started', f'DP controller active{" (shadow)" if self.shadow else ""}')

    def stop(self):
        self._publish(None, neutral=True)              # leave the gate a neutral command, not silence

    def _now(self) -> int:
        return self.get_clock().now().nanoseconds

    def _now_if_zero(self, ns: int) -> int:
        return ns if ns > 0 else self._now()

    def _tick(self):
        now = self._now()
        t = time.monotonic()
        dt = 1.0 / self.rate if self.last_t is None else min(0.1, max(1e-3, t - self.last_t))
        self.last_t = t
        od = self.odom.fresh(now)
        if od is None:
            age = self.odom.age_ns(now)
            self.report(FAILED, 'no odometry' + (f' for {age * 1e-9:.1f} s' if age else ' yet'))
            self.mode = 'IDLE'
            self._publish(self.ctl.neutral(dt), neutral=True)
            return
        q = od.pose.pose.orientation
        tw = od.twist.twist
        s = State(od.pose.pose.position.x, od.pose.pose.position.y, yaw_of(q), tw.linear.x, tw.linear.y, tw.angular.z)
        im = self.imu.fresh(now)
        acc = level_accel(im) if im is not None else None
        rm = self.ref.fresh(now)
        stale = False
        if rm is not None:
            self.last_ref = rm
            ref = Ref(rm.pose.x, rm.pose.y, rm.pose.theta, rm.velocity.linear.x, rm.velocity.linear.y,
                      rm.velocity.angular.z, rm.heading_mode, rm.wave_filter, rm.max_speed, rm.position_mode)
        elif self.last_ref is not None:          # hold the last reference pose, still, unlocked
            rm = self.last_ref
            stale = True
            ref = Ref(rm.pose.x, rm.pose.y, rm.pose.theta, wave_filter=rm.wave_filter)
        else:
            self.mode = 'IDLE'
            self.report(OK, 'waiting for a reference')
            self._publish(self.ctl.neutral(dt), neutral=True)
            return
        self.out = self.ctl.step(s, acc, ref, dt)
        self.mode = 'SHADOW' if self.shadow else ('HOLD' if abs(ref.vx) + abs(ref.vy) < 1e-6 else 'TRACK')
        if im is None:
            self.report(DEGRADED, 'no accelerometer: disturbance observer holding its last estimate')
        elif stale:
            self.report(DEGRADED, 'reference stale: holding the last reference pose')
        else:
            self.report(OK, self.mode.lower(), err_m=round(self.out.position_error, 2),
                        err_deg=round(math.degrees(self.out.heading_error), 1),
                        thrust=round(self.out.thrust_used, 2))
        self.ref_src, self.ref_stale = rm.source, stale
        self.filter = 'STIFF' if ref.wave_filter == FILTER_STIFF else 'SMOOTH'
        self.locked = ref.heading_mode == HEADING_LOCKED
        self._publish(self.out)

    def _publish(self, out, neutral=False):
        m = ControlCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        if out is not None:
            m.surge, m.sway, m.yaw = float(out.surge), float(out.sway), float(out.yaw)
            m.wrench.x, m.wrench.y, m.wrench.z = out.wrench
            m.saturated = out.saturated
        m.shadow = self.shadow
        m.source = self.get_fully_qualified_name()
        self.cmd_pub.publish(m)
        self.n += 1
        if neutral or out is None or self.n % max(1, int(self.rate / 10)) == 0:
            st = ControlStatus()
            st.header.stamp = m.header.stamp
            st.mode = 'IDLE' if neutral else self.mode
            st.shadow = self.shadow
            if out is not None and not neutral:
                st.reference_source = self.ref_src
                st.position_error_m = float(out.position_error)
                st.heading_error_rad = float(out.heading_error)
                st.disturbance.x, st.disturbance.y, st.disturbance.z = out.disturbance
                st.thrust_used = float(out.thrust_used)
                st.saturated = out.saturated
                st.reference_stale = self.ref_stale
                st.heading_locked = out.heading_locked
                st.heading_integral = float(out.lock_integral)
                st.wave_filter = self.filter
            self.status_pub.publish(st)


def main(args=None):
    rclpy.init(args=args)
    node = DPControllerNode('dp_controller', namespace='control')
    ex = MultiThreadedExecutor(num_threads=2)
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
