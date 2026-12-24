"""reference_generator: hold and path goals -> /control/reference, with automatic heading lock.

Feature `guidance` (T-407, F-41; D-022): active only while a task holds it. While active:

    actions  /guidance/hold         (asv_interfaces/HoldPosition)   position hold, F-01
             /guidance/follow_path  (asv_interfaces/FollowPath)     waypoints, heading lock F-41
    in       /odometry/local
    out      /control/reference (50 Hz), /guidance/status (10 Hz), events on /system/events

One goal at a time: a new goal replaces the running one (which is aborted with a reason).
The action servers exist only while ACTIVE, so an idle feature cannot be sent a goal.
"""
import dataclasses
import math
import threading
import time
import uuid

import rclpy
from asv_common.stream_cache import StreamCache
from asv_interfaces.action import FollowPath, HoldPosition
from asv_interfaces.msg import GuidanceStatus, Reference
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy

from asv_system.ros.events import ERROR, INFO, WARN
from asv_system.ros.feature_node import DEGRADED, FAILED, OK, FeatureNode

from ..core.reference import LOCKED, GuidanceConfig, Nav, ReferenceGenerator

# hold margin events (T-412): leaving the margin is worth a look, being overpowered needs a decision
EVENT_SEVERITY = {'hold.left_margin': WARN, 'hold.overpowered': ERROR, 'hold.regaining': WARN,
                  'hold.reanchored': ERROR}

SENSOR_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ReferenceGeneratorNode(FeatureNode):

    def setup(self):
        self.reports_readiness = True                  # OK only once its inputs arrive
        p = lambda n, d: self.declare_parameter(n, d).value      # noqa: E731
        self.rate = float(p('rate_hz', 50.0))
        self.odom_topic = p('topics.odometry', '/odometry/local')
        self.odom = StreamCache(int(float(p('odom_timeout_s', 0.3)) * 1e9))
        kw = {}
        for f in dataclasses.fields(GuidanceConfig):
            kw[f.name] = type(f.default)(p(f.name, f.default))
        self.cfg = GuidanceConfig(**kw)
        self.ref_pub = self.create_publisher(Reference, '/control/reference', 10)
        self.status_pub = self.create_publisher(GuidanceStatus, '/guidance/status', 10)
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.gen = ReferenceGenerator(self.cfg)
        self.servers = []

    def start(self):
        self.gen = ReferenceGenerator(self.cfg)
        self.goal_id, self.goal_gen = '', 0
        self.st = None
        self.n = 0
        self.t0 = time.monotonic()
        self.active_subscription(Odometry, self.odom_topic,
                                 lambda m: self.odom.put(m, self.get_clock().now().nanoseconds), SENSOR_QOS)
        self.active_timer(1.0 / self.rate, self._tick)
        self.servers = [
            ActionServer(self, HoldPosition, '/guidance/hold', self._exec_hold, goal_callback=self._accept_hold,
                         cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=self.cb),
            ActionServer(self, FollowPath, '/guidance/follow_path', self._exec_follow, goal_callback=self._accept,
                         cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=self.cb)]

    def stop(self):
        with self.lock:
            self.gen.stop()
            self.goal_gen += 1                     # running goals see this and abort
        for s in self.servers:
            s.destroy()
        self.servers = []

    # ------------------------------------------------------------------ helpers
    def _nav(self):
        m = self.odom.fresh(self.get_clock().now().nanoseconds)
        if m is None:
            return None
        return Nav(m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation),
                   m.twist.twist.angular.z)

    def _accept(self, _goal):
        if self._nav() is None:
            self.events('guidance.refused', 'goal refused: no odometry', severity=WARN)
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _accept_hold(self, goal):
        if not (goal.hold_position or goal.hold_heading):
            self.events('guidance.refused', 'hold refused: neither hold_position nor hold_heading set',
                        severity=WARN)
            return GoalResponse.REJECT
        return self._accept(goal)

    def _tick(self):
        nav = self._nav()
        if nav is None:
            self.report(FAILED, 'no odometry')
            return
        t = time.monotonic() - self.t0
        with self.lock:
            ref, st = self.gen.step(nav, t, 1.0 / self.rate)
            self.st, self.nav = st, nav
        for kind, msg in st.events:
            self.events(kind, msg, task=self.goal_id, severity=EVENT_SEVERITY.get(kind, INFO))
        if st.overpowered:
            self.report(DEGRADED, f'hold overpowered: {st.position_error:.1f} m out of a {st.margin:.1f} m margin')
        else:
            self.report(OK, st.mode.lower() + (' locked' if st.lock == LOCKED else '')
                        + ('' if st.inside_margin else ' recovering'))
        if ref is not None:
            m = Reference()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'odom'
            m.pose.x, m.pose.y, m.pose.theta = ref.x, ref.y, ref.psi
            m.velocity.linear.x, m.velocity.linear.y, m.velocity.angular.z = ref.vx, ref.vy, ref.r
            m.heading_mode, m.wave_filter, m.max_speed = ref.heading_mode, ref.wave_filter, ref.max_speed
            m.position_mode = ref.position_mode
            m.source = self.get_fully_qualified_name() + ':' + self.goal_id
            self.ref_pub.publish(m)
        self.n += 1
        if self.n % max(1, int(self.rate / 10)) == 0:
            g = GuidanceStatus()
            g.header.stamp = self.get_clock().now().to_msg()
            g.mode, g.goal_id = st.mode, self.goal_id
            g.heading_lock, g.lock_heading, g.lock_reason = st.lock, st.lock_heading, st.lock_reason
            g.segment, g.progress, g.remaining = st.segment, st.progress, st.remaining
            g.cross_track, g.speed_ref, g.position_error = st.cross_track, st.speed_ref, st.position_error
            g.margin, g.inside_margin, g.overpowered = st.margin, st.inside_margin, st.overpowered
            g.max_excursion, g.excursions, g.time_outside = st.max_excursion, st.excursions, st.time_outside
            if st.target is not None:
                g.target.x, g.target.y, g.target.theta = st.target
            g.hold_position, g.hold_heading, g.heading_error = st.hold_position, st.hold_heading, st.heading_error
            self.status_pub.publish(g)

    def _begin(self, kind: str) -> int:
        """Replace whatever ran before; returns this goal's generation number."""
        self.goal_gen += 1
        self.goal_id = f'{kind}-{uuid.uuid4().hex[:6]}'
        return self.goal_gen

    def _goal_loop(self, gh, gen_no, feedback, max_s=0.0):
        """Common goal loop: stats, feedback, cancel, preemption. Returns (outcome, stats)."""
        stats = dict(n=0, e2=0.0, h2=0.0, locked=0.0, locks=0, t0=time.monotonic())
        last_lock = None
        while rclpy.ok():
            time.sleep(0.1)
            if gen_no != self.goal_gen:
                return 'replaced', stats
            if gh.is_cancel_requested:
                with self.lock:
                    self.gen.stop()
                return 'canceled', stats
            st, nav = self.st, getattr(self, 'nav', None)
            if st is None or nav is None:
                continue
            stats['n'] += 1
            stats['e2'] += (st.cross_track if st.mode == 'FOLLOW' else st.position_error) ** 2
            stats['h2'] += st.heading_error ** 2
            if st.lock == LOCKED:
                stats['locked'] += 0.1
                if last_lock != LOCKED:
                    stats['locks'] += 1
            last_lock = st.lock
            gh.publish_feedback(feedback(st))
            if st.done:
                return 'done', stats
            if max_s > 0 and time.monotonic() - stats['t0'] >= max_s:
                with self.lock:
                    self.gen.stop()
                return 'done', stats
        return 'shutdown', stats

    # ------------------------------------------------------------------ actions
    def _exec_hold(self, gh):
        g = gh.request
        nav = self._nav()
        with self.lock:
            gen_no = self._begin('hold')
            if g.use_current:
                x, y, psi = nav.x, nav.y, nav.psi
            else:
                x, y, psi = g.pose.x, g.pose.y, g.pose.theta
            self.gen.hold(x, y, psi, wave_filter=g.wave_filter, heading_lock=g.heading_lock, margin=g.margin_m,
                          hold_position=g.hold_position,
                          hold_heading=g.hold_heading)
        what = ' and '.join(w for w, on in ((f'position ({x:.2f}, {y:.2f})', g.hold_position),
                                            (f'heading {(90 - math.degrees(psi)) % 360:.0f} deg compass (yaw {math.degrees(psi):.1f} ENU)', g.hold_heading)) if on)
        self.events('guidance.hold', 'hold ' + what, task=self.goal_id)

        t0 = time.monotonic()

        def fb(st):
            f = HoldPosition.Feedback()
            f.position_error, f.heading_error = st.position_error, st.heading_error
            f.heading_locked = st.lock == LOCKED
            f.elapsed_s = time.monotonic() - t0
            f.inside_margin, f.overpowered = st.inside_margin, st.overpowered
            last['st'] = st
            return f
        last = {}
        outcome, s = self._goal_loop(gh, gen_no, fb, g.duration_s)
        res = HoldPosition.Result()
        n = max(1, s['n'])
        res.position_rms, res.heading_rms = math.sqrt(s['e2'] / n), math.sqrt(s['h2'] / n)
        res.time_locked_s = s['locked']
        st = last.get('st')
        if st is not None:
            res.max_excursion, res.time_outside_s, res.excursions = st.max_excursion, st.time_outside, st.excursions
        res.message = outcome
        return self._finish(gh, outcome, res)

    def _exec_follow(self, gh):
        g = gh.request
        nav = self._nav()
        with self.lock:
            gen_no = self._begin('path')
            fin = None if math.isnan(g.final_heading) else g.final_heading
            why = self.gen.follow([(w.x, w.y) for w in g.waypoints], start=(nav.x, nav.y), speed=g.speed,
                                  heading_lock=g.heading_lock, final_heading=fin, hold_at_end=g.hold_at_end,
                                  wave_filter=g.wave_filter)
        if why:
            res = FollowPath.Result(message=why)
            gh.abort()
            return res
        self.events('guidance.follow', f'path of {len(g.waypoints)} waypoints, {self.gen.total:.1f} m at '
                    f'{self.gen.speed:.2f} m/s, heading lock {"on" if g.heading_lock else "off"}', task=self.goal_id)

        def fb(st):
            f = FollowPath.Feedback()
            f.segment, f.remaining, f.cross_track = st.segment, st.remaining, st.cross_track
            f.heading_lock, f.heading_error = st.lock, st.heading_error
            return f
        outcome, s = self._goal_loop(gh, gen_no, fb)
        res = FollowPath.Result()
        n = max(1, s['n'])
        res.cross_track_rms, res.heading_rms = math.sqrt(s['e2'] / n), math.sqrt(s['h2'] / n)
        res.time_s, res.time_locked_s, res.locks = time.monotonic() - s['t0'], s['locked'], s['locks']
        res.message = outcome
        return self._finish(gh, outcome, res)

    def _finish(self, gh, outcome, res):
        if outcome == 'done':
            gh.succeed()
        elif outcome == 'canceled':
            gh.canceled()
        else:
            gh.abort()
        self.events('guidance.goal_' + outcome, f'{self.goal_id}: {outcome}', task=self.goal_id)
        return res


def main(args=None):
    rclpy.init(args=args)
    node = ReferenceGeneratorNode('reference_generator', namespace='guidance')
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
