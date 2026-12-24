"""navigation: which sensors give position and heading, and the one solution made from them (T-301).

    in   /vn200/imu, /vn200/status, /vn200/gnss/fix, /vn200/gnss/velocity
         /um982/fix, /um982/velocity, /um982/heading
    out  /odometry/local          nav_msgs/Odometry, 50 Hz: position, heading, velocity of base_link in
                                  metres from the datum. Holds and path following read only this.
         /localization/navigation asv_interfaces/NavigationStatus, 5 Hz and on change: the same in
                                  latitude/longitude, which source is in use and why. The map reads this.
         /localization/datum      sensor_msgs/NavSatFix, latched: where the metres start
         /system/events, /diagnostics

    ros2 param set /localization/navigation position_source um982      # vn200 | um982, any time
    ros2 param set /localization/navigation heading_source um982

A plain node, not a feature the manager switches: position must exist before any task, and a bad
GNSS minute must not count as a crash. /odometry/local is silent while position or heading is
lost, which stops the controller (it goes neutral after 0.3 s without odometry).
"""
import math
import time
from typing import Dict, Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from asv_common.angles import angle_diff, enu_yaw_to_compass_deg, wrap_pi
from asv_common.geo import Geodetic, LocalTangentPlane
from asv_common.stream_cache import StreamCache
from asv_interfaces.msg import GnssHeading, InertialStatus, NavigationSource, NavigationStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Header

from asv_system.ros.events import INFO, WARN, EventLog

from ..core import rules
from ..core.estimator import Estimator, EstimatorConfig, GyroCheck
from ..core.mounting import HullMotion, Mounting, hull_motion, lever
from ..core.selector import GOOD, NONE, WEAK, Change, Reading, SourceSelector

SOURCES = ('vn200', 'um982')
LABEL = {'vn200': 'VN-200', 'um982': 'UM982', '': 'nothing'}
SENSOR_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
NAN = float('nan')
FOREVER_NS = 10 ** 18


def stamp_s(m) -> float:
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class NavigationNode(Node):

    def __init__(self, **kw):
        super().__init__('navigation', namespace='localization', **kw)

        def p(name, default, desc, lo=None, hi=None, fixed=False):
            d = ParameterDescriptor(description=desc, read_only=fixed)
            if lo is not None:
                d.floating_point_range = [FloatingPointRange(from_value=float(lo), to_value=float(hi), step=0.0)]
            return self.declare_parameter(name, default, d).value

        which = 'vn200 | um982'
        pos = p('position_source', 'vn200', f'Sensor used for position: {which}. Change it any time')
        hdg = p('heading_source', 'vn200', f'Sensor used for heading: {which}. Change it any time')
        auto = p('auto_fallback', True, 'Use the other sensor while the selected one is unusable')
        ret = p('return_after_s', 5.0, 'The selected source must be healthy this long before it is used again', 0, 300)
        self.lim = rules.Limits(
            timeout_s=p('timeout_s', 1.0, 'A source that sends nothing for this long is lost', 0.2, 10),
            max_position_stddev_m=p('max_position_stddev_m', 5.0, 'A fix reported worse than this is not used', 0.1, 100),
            max_heading_stddev_deg=p('max_heading_stddev_deg', 3.0, 'VN-200 yaw sigma above this: heading is WEAK', 0.1, 90),
            allow_compass_heading=p('allow_compass_heading', True, 'Use the VN-200 heading while it is only a compass '
                                    '(INS not tracking), when no better heading exists'),
            max_gyro_disagreement_deg=p('max_gyro_disagreement_deg', 10.0, 'A heading that turns this much against the '
                                        'gyro within 2 s is not trusted', 1, 180))
        self.offset = {'vn200': p('vn200_heading_offset_deg', 0.0, 'Added to the VN-200 compass heading, clockwise '
                                  '(declination, mounting). Leave 0 if the unit corrects it itself', -180, 180)}
        cfg = EstimatorConfig(
            source_timeout_s=self.lim.timeout_s,
            position_slew_mps=p('position_slew_mps', 0.2, 'How fast the solution walks to a new position source', 0.01, 5),
            heading_slew_dps=p('heading_slew_dps', 1.0, 'How fast the solution turns to a new heading source', 0.05, 90))
        self.tick_hz = p('rate_hz', 50.0, 'Rate of /odometry/local', 10, 200, fixed=True)
        ext = p('extrinsics_file', '', 'Sensor mounting; empty: config/boat/extrinsics.yaml', fixed=True)

        ext = ext or get_package_share_directory('asv_bringup') + '/config/boat/extrinsics.yaml'
        with open(ext) as f:
            self.mount = Mounting.from_dict(yaml.safe_load(f))
        self.est = Estimator(cfg)
        self.sel = {'position': SourceSelector(SOURCES, pos, ret, auto),
                    'heading': SourceSelector(SOURCES, hdg, ret, auto)}
        self.readings: Dict[str, Dict[str, Reading]] = {
            k: {s: Reading(NONE, 'starting') for s in SOURCES} for k in self.sel}
        self.gyro = {s: GyroCheck() for s in SOURCES}
        self.gyro_off = {s: 0.0 for s in SOURCES}
        # Liveness is judged on arrival (steady clock): the reader applies the live timeout itself.
        self.fix = {s: StreamCache(FOREVER_NS) for s in SOURCES}
        self.hdg = {s: StreamCache(FOREVER_NS) for s in SOURCES}          # vn200: HullMotion + stamp
        self.vn_status = StreamCache(3_000_000_000)
        self.motion: Optional[HullMotion] = None
        self.plane: Optional[LocalTangentPlane] = None
        self.raw_xy: Dict[str, tuple] = {}
        self._imu_n = 0
        self._said: Dict[str, tuple] = {}
        self._chosen = set()                    # just selected by the operator, not yet acted on

        self.odom_pub = self.create_publisher(Odometry, '/odometry/local', SENSOR_QOS)
        self.nav_pub = self.create_publisher(NavigationStatus, '/localization/navigation', 10)
        self.datum_pub = self.create_publisher(NavSatFix, '/localization/datum', LATCHED)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.events = EventLog(self)

        def sub(typ, topic, fn, qos=SENSOR_QOS):
            self.create_subscription(typ, topic, fn, qos)
        sub(Imu, '/vn200/imu', self._on_imu)
        sub(InertialStatus, '/vn200/status', lambda m: self.vn_status.put(m, time.monotonic_ns()), 10)
        sub(GnssHeading, '/um982/heading', self._on_um982_heading)
        for s, fix, vel in (('vn200', '/vn200/gnss/fix', '/vn200/gnss/velocity'), ('um982', '/um982/fix', '/um982/velocity')):
            sub(NavSatFix, fix, lambda m, s=s: self._on_fix(s, m))
            sub(TwistWithCovarianceStamped, vel, lambda m, s=s: self._on_velocity(s, m))
        self.add_on_set_parameters_callback(self._on_params)
        self.create_timer(1.0 / self.tick_hz, self._tick)
        self.create_timer(0.2, self._publish_status)
        self.create_timer(1.0, self._publish_diagnostics)
        no_arm = [LABEL[s] for s in SOURCES if not self.mount.antenna_measured[s]]
        self.get_logger().info(f'position from {LABEL[pos]}, heading from {LABEL[hdg]}, fallback '
                               f'{"on" if auto else "off"}' + (f'; antenna position not measured yet: {", ".join(no_arm)}'
                                                                if no_arm else ''))

    # ------------------------------------------------------------------ parameters
    def _on_params(self, params) -> SetParametersResult:
        for q in params:
            if q.name in ('position_source', 'heading_source') and q.value not in SOURCES:
                return SetParametersResult(successful=False, reason=f'{q.name}: {q.value!r} is not one of {", ".join(SOURCES)}')
        for q in params:
            if q.name in ('position_source', 'heading_source'):
                kind = q.name.split('_')[0]
                if q.value != self.sel[kind].selected:
                    self.sel[kind].select(q.value)
                    self._chosen.add(kind)
                    self.events(f'nav.{kind}_selected', f'{kind}: {LABEL[q.value]} selected')
            elif q.name in ('return_after_s', 'auto_fallback'):
                for s in self.sel.values():
                    setattr(s, q.name, q.value)
            elif hasattr(self.lim, q.name):
                setattr(self.lim, q.name, q.value)
                self.est.cfg.source_timeout_s = self.lim.timeout_s
            elif q.name in ('position_slew_mps', 'heading_slew_dps'):
                setattr(self.est.cfg, q.name, q.value)
            elif q.name == 'vn200_heading_offset_deg':
                self.offset['vn200'] = q.value
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ inputs
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_imu(self, m: Imu) -> None:
        t, w, f, q = stamp_s(m), m.angular_velocity, m.linear_acceleration, m.orientation
        has = m.orientation_covariance[0] != -1.0
        now = self._now()
        if abs(now - t) > self.lim.timeout_s:             # never let a wrong clock into the estimate
            self.hdg['vn200'].put((t, now - t, has, None), time.monotonic_ns())
            return
        if has:
            h = self.motion = hull_motion((q.x, q.y, q.z, q.w), (w.x, w.y, w.z), (f.x, f.y, f.z), self.mount)
            self.est.imu(t, h.yaw_rate, *h.accel)
        else:
            h = None
            self.est.imu(t, w.z, 0.0, 0.0)
        self._imu_n += 1
        if self._imu_n % 4 and self.hdg['vn200'].latest() is not None:       # 50 Hz is plenty for the heading itself
            return
        self.hdg['vn200'].put((t, now - t, has, h), time.monotonic_ns())
        if h is not None:
            yaw = self._vn200_yaw(h)
            self.gyro_off['vn200'] = self.gyro['vn200'].add(t, yaw, self.est.turned)
            if self.sel['heading'].active == 'vn200':
                self._use_heading(t, yaw, 'vn200')

    def _vn200_yaw(self, h: HullMotion) -> float:
        """Once the INS tracks, its heading is true north by itself: the offset is for the compass."""
        st = self.vn_status.latest()
        tracking = st is not None and st.value.ins_mode == InertialStatus.INS_TRACKING
        return wrap_pi(h.yaw - (0.0 if tracking else math.radians(self.offset['vn200'])))

    def _on_um982_heading(self, m: GnssHeading) -> None:
        t = stamp_s(m)
        yaw = wrap_pi(m.yaw_enu - self.mount.baseline_yaw)
        self.hdg['um982'].put((t, self._now() - t, m, yaw), time.monotonic_ns())
        if m.valid:
            self.gyro_off['um982'] = self.gyro['um982'].add(t, yaw, self.est.at(t)[6])
        self._select()
        if self.sel['heading'].active == 'um982':
            self._use_heading(t, yaw, 'um982')

    def _use_heading(self, t: float, yaw: float, src: str) -> None:
        if self.est.heading(t, yaw, src):
            self._say('jump_h', f'{LABEL[src]} heading jumped; the solution follows at '
                      f'{self.est.cfg.heading_slew_dps:g} deg/s', 'nav.heading_jump')

    def _on_fix(self, src: str, m: NavSatFix) -> None:
        t, now = stamp_s(m), self._now()
        known = m.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN
        sd = math.sqrt(max(m.position_covariance[0], m.position_covariance[4], 0.0)) if known else NAN
        self.fix[src].put((t, now - t, m, sd), time.monotonic_ns())
        self._select()
        if self.readings['position'][src].quality == NONE:
            self.raw_xy.pop(src, None)
            return
        if self.plane is None:
            if self.sel['position'].active != src:
                return
            self.plane = LocalTangentPlane(Geodetic(m.latitude, m.longitude, 0.0))
            d = NavSatFix(header=Header(stamp=m.header.stamp, frame_id='map'), latitude=m.latitude, longitude=m.longitude)
            d.status.status = m.status.status
            self.datum_pub.publish(d)
            self.events('nav.datum', f'datum {m.latitude:.7f}, {m.longitude:.7f} (first {LABEL[src]} fix)')
        e, n, _ = self.plane.to_enu(Geodetic(m.latitude, m.longitude, 0.0))
        (dx, dy), _ = lever(self.motion, self.est.at(t)[5], self.mount.antenna[src]) if self.est.has_heading else ((0, 0), 0)
        self.raw_xy[src] = (e - dx, n - dy)
        if self.sel['position'].active == src and self.est.position(t, e - dx, n - dy, max(sd, 0.3), src):
            self._say('jump_p', f'{LABEL[src]} position jumped more than {self.est.cfg.position_jump_m:g} m; the solution '
                      f'follows at {self.est.cfg.position_slew_mps:g} m/s', 'nav.position_jump')

    def _on_velocity(self, src: str, m: TwistWithCovarianceStamped) -> None:
        v, t = m.twist.twist.linear, stamp_s(m)
        if self.sel['position'].active != src or not (math.isfinite(v.x) and math.isfinite(v.y)) \
                or abs(self._now() - t) > self.lim.timeout_s:
            return
        _, (dvx, dvy) = lever(self.motion, self.est.at(t)[5], self.mount.antenna[src]) if self.est.has_heading \
            else (0, (0.0, 0.0))
        self.est.velocity(t, v.x - dvx, v.y - dvy, math.sqrt(max(m.twist.covariance[0], m.twist.covariance[7], 0.0)))

    # ------------------------------------------------------------------ selection
    def _judge(self) -> None:
        now = time.monotonic_ns()
        for s in SOURCES:
            c = self.fix[s].latest()
            if c is None:
                self.readings['position'][s] = rules.position(None, 0.0, False, 0, 0, NAN, self.lim)
            else:
                _, lag, m, sd = c.value
                self.readings['position'][s] = rules.position((now - c.stamp_ns) * 1e-9, lag, m.status.status >= 0,
                                                              m.latitude, m.longitude, sd, self.lim)
        c, st = self.hdg['vn200'].latest(), self.vn_status.fresh(now)
        health = None if st is None else rules.Vn200Health(st.link, st.ins_mode, st.yaw_stddev_deg, st.imu_error,
                                                           st.mag_pres_error)
        self.readings['heading']['vn200'] = rules.vn200_heading(
            None if c is None else (now - c.stamp_ns) * 1e-9, c.value[1] if c else 0.0, bool(c and c.value[2]), health,
            self.gyro_off['vn200'], self.lim)
        c = self.hdg['um982'].latest()
        self.readings['heading']['um982'] = rules.um982_heading(
            None if c is None else (now - c.stamp_ns) * 1e-9, c.value[1] if c else 0.0, bool(c and c.value[2].valid),
            c.value[2].invalid_reason if c else '', self.gyro_off['um982'], self.lim)

    def _select(self) -> None:
        self._judge()
        for kind, sel in self.sel.items():
            ch = sel.step(time.monotonic(), self.readings[kind])
            if ch is not None:
                self._changed(kind, ch)
            elif kind in self._chosen and sel.active != sel.selected:
                self._say(kind, f'{kind}: staying on {LABEL[sel.active]}; {LABEL[sel.selected]} was selected but cannot be '
                          f'used: {self.readings[kind][sel.selected].reason}', f'nav.{kind}_source')
            self._chosen.discard(kind)

    def _changed(self, kind: str, ch: Change) -> None:
        if ch.new and not ch.fallback:
            text = f'{kind}: using {LABEL[ch.new]}, {ch.reason}'
        elif ch.new:
            text = f'{kind}: switched to {LABEL[ch.new]}; {LABEL[self.sel[kind].selected]} is selected but not used: {ch.reason}'
        else:
            text = f'{kind}: no usable source; {LABEL[self.sel[kind].selected]}: {ch.reason}'
        self._say(kind, text, f'nav.{kind}_source', WARN if ch.fallback else INFO)
        self._publish_status()

    def _say(self, key: str, text: str, kind: str, severity: int = WARN) -> None:
        """One event and log line per change; a repeat of the same line only every 5 s."""
        last = self._said.get(key)
        if last and last[0] == text and time.monotonic() - last[1] < 5.0:
            return
        self._said[key] = (text, time.monotonic())
        self.events(kind, text, severity=severity)

    # ------------------------------------------------------------------ outputs
    def _tick(self) -> None:
        self._select()
        now = self._now()
        self.est.tick(now)
        s = self.est.solution()
        if s is None or self.plane is None or now - self.est.t > 0.25:
            return
        m = Odometry()
        ns = int(self.est.t * 1e9)
        m.header.stamp.sec, m.header.stamp.nanosec = ns // 10 ** 9, ns % 10 ** 9
        m.header.frame_id, m.child_frame_id = 'odom', 'base_link'
        m.pose.pose.position.x, m.pose.pose.position.y = s.x, s.y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(s.yaw / 2), math.cos(s.yaw / 2)
        c, sn = math.cos(s.yaw), math.sin(s.yaw)
        m.twist.twist.linear.x, m.twist.twist.linear.y = c * s.vx + sn * s.vy, -sn * s.vx + c * s.vy
        m.twist.twist.angular.z = s.yaw_rate
        sd = self._heading_stddev_deg()
        yaw_var = math.radians(sd if math.isfinite(sd) else 15.0) ** 2
        for i, v in enumerate((s.position_stddev ** 2, s.position_stddev ** 2, 1e6, 1e6, 1e6, yaw_var)):
            m.pose.covariance[i * 7] = v
        for i, v in enumerate((s.velocity_stddev ** 2, s.velocity_stddev ** 2, 1e6, 1e6, 1e6, 1e-4)):
            m.twist.covariance[i * 7] = v
        self.odom_pub.publish(m)

    def _heading_stddev_deg(self) -> float:
        a = self.sel['heading'].active
        if a == 'um982':
            return math.degrees(self.hdg['um982'].latest().value[2].heading_stddev)
        st = self.vn_status.latest()
        if a == 'vn200' and st is not None and self.readings['heading']['vn200'].quality == GOOD:
            return float(st.value.yaw_stddev_deg)
        return NAN

    def _differences(self):
        d_p = d_h = NAN
        if all(self.readings['position'][s].quality for s in SOURCES) and len(self.raw_xy) == 2:
            a, b = (self.raw_xy[s] for s in SOURCES)
            d_p = math.hypot(a[0] - b[0], a[1] - b[1])
        if all(self.readings['heading'][s].quality for s in SOURCES):
            v, u = self.hdg['vn200'].latest().value, self.hdg['um982'].latest().value
            if v[3] is not None:
                d_h = abs(math.degrees(angle_diff(self._vn200_yaw(v[3]), u[3])))
        return d_p, d_h

    def _assess(self, d_p: float, d_h: float):
        """(level, message) for people: what is wrong first, else what is in use."""
        lost, notes = [], []
        for kind, ok in (('position', self.est.has_position and self.plane is not None), ('heading', self.est.has_heading)):
            sel, r = self.sel[kind], self.readings[kind]
            if not sel.active:
                why = '; '.join(f'{LABEL[s]}: {r[s].reason}' for s in SOURCES)
                (notes if ok else lost).append(f'no {kind} source' + (', coasting' if ok else '') + f' ({why})')
            elif not ok:
                lost.append(f'{kind}: waiting for the {LABEL[sel.active]}')
            else:
                if sel.active != sel.selected:
                    notes.append(f'{kind} on the {LABEL[sel.active]}, not the selected {LABEL[sel.selected]} '
                                 f'({r[sel.selected].reason})')
                if r[sel.active].quality == WEAK:
                    notes.append(f'{LABEL[sel.active]} {r[sel.active].reason}')
        if self.est.t_imu is None or (self.est.t or 0) - self.est.t_imu > 0.5:
            notes.append('no IMU: position and heading only as smooth as the receiver')
        if d_p > 5.0:
            notes.append(f'the two positions are {d_p:.0f} m apart')
        if d_h > 15.0:
            notes.append(f'the two headings are {d_h:.0f} deg apart')
        if lost:
            return NavigationStatus.LOST, '; '.join(lost + notes)
        if notes:
            return NavigationStatus.DEGRADED, '; '.join(notes)
        return NavigationStatus.OK, (f'position {LABEL[self.sel["position"].active]}, '
                                     f'heading {LABEL[self.sel["heading"].active]}')

    def _publish_status(self) -> None:
        m, now = NavigationStatus(), time.monotonic()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'odom'
        m.position_difference_m, m.heading_difference_deg = self._differences()
        m.level, m.message = self._assess(m.position_difference_m, m.heading_difference_deg)
        for kind, cache in (('position', self.fix), ('heading', self.hdg)):
            sel = self.sel[kind]
            setattr(m, f'{kind}_source', sel.active)
            setattr(m, f'{kind}_selected', sel.selected)
            setattr(m, f'{kind}_fallback', sel.active != sel.selected)
            for s in SOURCES:
                c, r = cache[s].latest(), self.readings[kind][s]
                getattr(m, f'{kind}_sources').append(NavigationSource(
                    name=s, quality=r.quality, reason=r.reason, healthy_s=sel.held_s(now, s, GOOD),
                    age_s=NAN if c is None else (time.monotonic_ns() - c.stamp_ns) * 1e-9))
        e = self.est
        m.position_ok, m.heading_ok = e.has_position and self.plane is not None, e.has_heading
        m.latitude_deg = m.longitude_deg = NAN
        m.position_stddev_m = m.heading_deg = m.heading_stddev_deg = m.speed_mps = m.course_deg = NAN
        if m.position_ok:
            g = self.plane.to_geodetic(e.x, e.y)
            m.latitude_deg, m.longitude_deg = g.lat_deg, g.lon_deg
            c = self.fix[e.pos_src].latest()
            m.position_stddev_m = float(c.value[3]) if c else NAN
            m.speed_mps = math.hypot(e.vx, e.vy)
            if m.speed_mps > 0.15:
                m.course_deg = enu_yaw_to_compass_deg(math.atan2(e.vy, e.vx))
        if m.heading_ok:
            m.heading_deg = enu_yaw_to_compass_deg(e.yaw)
            m.heading_stddev_deg = self._heading_stddev_deg()
        self.nav_pub.publish(m)
        self.last_status = m

    def _publish_diagnostics(self) -> None:
        m = self.last_status if hasattr(self, 'last_status') else None
        if m is None:
            return
        level = {0: DiagnosticStatus.OK, 1: DiagnosticStatus.WARN}.get(m.level, DiagnosticStatus.ERROR)
        st = DiagnosticStatus(level=level, name='localization: navigation', message=m.message, hardware_id='')
        for kind in self.sel:
            st.values.append(KeyValue(key=f'{kind} source', value=getattr(m, f'{kind}_source') or 'none'))
            for s in getattr(m, f'{kind}_sources'):
                st.values.append(KeyValue(key=f'{kind} {s.name}', value=s.reason))
        st.values.append(KeyValue(key='jumps absorbed', value=str(self.est.jumps)))
        self.diag_pub.publish(DiagnosticArray(header=Header(stamp=self.get_clock().now().to_msg()), status=[st]))


def _executor():
    """rclpy's events executor where this ROS has it: the default one rebuilds its wait set for each of
    the 250 messages a second, which costs more than all the maths here (measured, README)."""
    try:
        from rclpy.experimental import EventsExecutor
        return EventsExecutor()
    except (ImportError, AttributeError):
        return SingleThreadedExecutor()


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    ex = _executor()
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
