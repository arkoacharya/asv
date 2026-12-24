"""The real node on real topics, fed with mock VN-200 and UM982 messages: selection by parameter,
timeout, invalid data, fallback with a WARN, coming back once, and one smooth output topic.

Waits are shorter than on the boat (timeout 0.4 s, return 1.5 s) to keep the test quick; the boat's
own values are tested without ROS in test_selector.py.
"""
import math
import time

import pytest
import rclpy
from asv_interfaces.msg import Event, GnssHeading, InertialStatus, NavigationSource, NavigationStatus
from asv_localization.ros.navigation_node import NavigationNode
from asv_system.ros.qos import EVENTS_QOS, TOPIC_EVENTS
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, NavSatFix

EXT = """
measured: false
vn200_link: {xyz: [0, 0, 0.15], rpy: [0, 0, 0]}
vn200_gnss: {xyz: [0, 0, 0.6], rpy: [0, 0, 0]}
gnss_main: {xyz: [-0.5, 0, 0.7], rpy: [0, 0, 0], measured: true}
gnss_aux: {xyz: [0.5, 0, 0.7], rpy: [0, 0, 0], measured: true}
"""
BEST = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
LAT, LON = 23.7808, 90.4205
M_LAT = 1 / 110_800.0                  # degrees per metre north, near enough


class Rig:
    """A still boat, bow at compass 60 deg. Every sensor can be silenced or broken."""

    def __init__(self, node):
        self.n = n = rclpy.create_node('mock_sensors')
        self.node = node
        self.pub = {k: n.create_publisher(t, topic, BEST if t is not InertialStatus else 10) for k, t, topic in (
            ('imu', Imu, '/vn200/imu'), ('vst', InertialStatus, '/vn200/status'),
            ('vfix', NavSatFix, '/vn200/gnss/fix'), ('vvel', TwistWithCovarianceStamped, '/vn200/gnss/velocity'),
            ('ufix', NavSatFix, '/um982/fix'), ('uvel', TwistWithCovarianceStamped, '/um982/velocity'),
            ('uhdg', GnssHeading, '/um982/heading'))}
        self.on = set(self.pub)                  # which streams are alive
        self.vn_fix = self.um_fix = self.um_valid = True
        self.ins_mode, self.um_north, self.um_turn = InertialStatus.INS_TRACKING, 2.0, 5.0   # the UM982 disagrees a little
        self.nav, self.odom, self.warn, self.k = [], [], [], 0
        n.create_subscription(NavigationStatus, '/localization/navigation', self.nav.append, 10)
        n.create_subscription(Odometry, '/odometry/local', self.odom.append, BEST)
        n.create_subscription(Event, TOPIC_EVENTS, lambda m: m.severity == Event.WARN and self.warn.append(m.message),
                              EVENTS_QOS)
        n.create_timer(0.01, self._send)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(n)
        self.ex.add_node(node)

    def put(self, key, m):
        if key in self.on:
            m.header.stamp = self.n.get_clock().now().to_msg()
            self.pub[key].publish(m)

    def fix(self, ok, north):
        m = NavSatFix(latitude=LAT + north * M_LAT if ok else 0.0, longitude=LON if ok else 0.0)
        m.status.status = 0 if ok else -1
        m.position_covariance = [1.0, 0, 0, 0, 1.0, 0, 0, 0, 4.0]
        m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        return m

    def _send(self):
        self.k += 1
        yaw = math.radians(30)                   # compass 60
        i = Imu()
        i.orientation.z, i.orientation.w, i.linear_acceleration.z = math.sin(yaw / 2), math.cos(yaw / 2), 9.81
        self.put('imu', i)
        if self.k % 20 == 0:
            self.put('vst', InertialStatus(link=2, ins_mode=self.ins_mode, yaw_stddev_deg=1.0))
            self.put('vfix', self.fix(self.vn_fix, 0.0))
            self.put('vvel', TwistWithCovarianceStamped())
        if self.k % 10 == 0:
            self.put('ufix', self.fix(self.um_fix, self.um_north))
            self.put('uvel', TwistWithCovarianceStamped())
            self.put('uhdg', GnssHeading(yaw_enu=yaw - math.radians(self.um_turn), valid=self.um_valid,
                                         invalid_reason='' if self.um_valid else 'solution NARROW_FLOAT, not NARROW_INT'))

    def spin(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            self.ex.spin_once(timeout_sec=0.02)

    def until(self, cond, timeout, what):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.ex.spin_once(timeout_sec=0.02)
            if self.nav and cond(self.nav[-1]):
                dt = time.monotonic() - t0
                self.spin(0.05)                  # the event about it is on another topic
                return dt
        raise AssertionError(f'{what} did not happen in {timeout} s; last: {self.nav[-1] if self.nav else None}')

    def set(self, **kw):
        return self.node.set_parameters([Parameter(k, value=v) for k, v in kw.items()])


@pytest.fixture
def rig(tmp_path):
    (tmp_path / 'ext.yaml').write_text(EXT)
    rclpy.init()
    node = NavigationNode(parameter_overrides=[Parameter('extrinsics_file', value=str(tmp_path / 'ext.yaml')),
                                               Parameter('timeout_s', value=0.4), Parameter('return_after_s', value=1.5)])
    r = Rig(node)
    r.spin(1.0)
    yield r
    node.destroy_node()
    r.n.destroy_node()
    rclpy.shutdown()


def largest_step(odom):
    p = [m.pose.pose for m in odom]
    return max(math.hypot(b.position.x - a.position.x, b.position.y - a.position.y) for a, b in zip(p, p[1:]))


def test_defaults_to_the_vn200_and_gives_one_solution(rig):
    m = rig.nav[-1]
    assert (m.position_source, m.heading_source) == ('vn200', 'vn200')
    assert (m.position_selected, m.heading_selected, m.position_fallback) == ('vn200', 'vn200', False)
    assert m.level == NavigationStatus.OK, m.message
    assert m.heading_deg == pytest.approx(60, abs=0.2) and m.latitude_deg == pytest.approx(LAT, abs=1e-6)
    # 2 m north, and its antenna sits 0.5 m behind base_link with the bow at 60 deg
    assert m.position_difference_m == pytest.approx(math.hypot(2 + 0.25, 0.433), abs=0.05) and m.heading_difference_deg == pytest.approx(5, abs=0.2)
    n0, t0 = len(rig.odom), time.monotonic()
    rig.spin(1.0)
    assert (len(rig.odom) - n0) / (time.monotonic() - t0) > 40           # 50 Hz
    q = rig.odom[-1].pose.pose.orientation
    assert math.degrees(2 * math.atan2(q.z, q.w)) == pytest.approx(30, abs=0.2)
    assert rig.odom[-1].header.frame_id == 'odom'


def test_sources_change_separately_while_running(rig):
    assert rig.set(position_source='um982')[0].successful
    dt = rig.until(lambda m: m.position_source == 'um982', 1.0, 'position on the UM982')
    assert dt < 0.3 and rig.nav[-1].heading_source == 'vn200' and not rig.nav[-1].position_fallback
    assert rig.set(heading_source='um982')[0].successful
    rig.until(lambda m: m.heading_source == 'um982', 1.0, 'heading on the UM982')
    r = rig.set(position_source='gps')[0]
    assert not r.successful and 'vn200, um982' in r.reason
    assert largest_step(rig.odom) < 0.02                                  # the receivers are 2 m apart
    assert not rig.warn


def test_silent_source_falls_back_warns_and_returns_once(rig):
    del rig.nav[:-1]
    rig.on -= {'vfix', 'vvel'}
    dt = rig.until(lambda m: m.position_source == 'um982', 2.0, 'position fallback')
    m = rig.nav[-1]
    assert dt < 0.7 and m.position_fallback and m.heading_source == 'vn200' and m.level == NavigationStatus.DEGRADED
    assert len(rig.warn) == 1 and 'switched to UM982' in rig.warn[0] and 'no position for' in rig.warn[0]
    rig.on |= {'vfix', 'vvel'}
    back = rig.until(lambda m: m.position_source == 'vn200', 4.0, 'position back on the VN-200')
    assert 1.4 < back < 2.2
    rig.spin(1.0)
    seq = [m.position_source for m in rig.nav]
    assert sum(a != b for a, b in zip(seq, seq[1:])) == 2 and len(rig.warn) == 1
    assert largest_step(rig.odom) < 0.02


def test_invalid_fix_and_a_flickering_source(rig):
    rig.vn_fix = False
    dt = rig.until(lambda m: m.position_source == 'um982', 2.0, 'fallback on an invalid fix')
    assert dt < 0.35 and 'no GNSS fix' in rig.warn[0]                     # at the next message, not after the timeout
    n = len(rig.nav)
    for _ in range(4):                                                    # healthy for 0.9 s at a time: not enough
        rig.vn_fix = True
        rig.spin(0.9)
        rig.vn_fix = False
        rig.spin(0.3)
    assert {m.position_source for m in rig.nav[n:]} == {'um982'} and len(rig.warn) == 1


def test_invalid_heading_falls_back_the_other_way(rig):
    rig.set(heading_source='um982')
    rig.until(lambda m: m.heading_source == 'um982', 1.0, 'heading on the UM982')
    rig.um_valid = False
    rig.until(lambda m: m.heading_source == 'vn200' and m.heading_fallback, 1.0, 'heading fallback')
    assert 'NARROW_FLOAT' in rig.warn[-1] and rig.nav[-1].position_source == 'vn200'


def test_vn200_compass_heading_works_alone_and_says_so(rig):
    """Today's boat: no UM982 antennas, a VN-200 that never moved fast enough to align."""
    rig.um_fix = rig.um_valid = False
    rig.ins_mode = InertialStatus.INS_NOT_TRACKING
    rig.until(lambda m: m.level == NavigationStatus.DEGRADED, 2.0, 'the WEAK report')
    rig.spin(2.0)
    m = rig.nav[-1]
    assert (m.position_source, m.heading_source) == ('vn200', 'vn200')
    assert 'compass heading only, INS NOT TRACKING' in m.message
    assert m.heading_sources[0].quality == NavigationSource.WEAK and math.isnan(m.heading_stddev_deg)
    n = len(rig.odom)
    rig.spin(0.5)
    assert len(rig.odom) - n > 20                                          # holds still get their input


def test_selecting_a_missing_sensor_warns_and_changes_nothing(rig):
    rig.on -= {'ufix', 'uvel', 'uhdg'}
    rig.spin(0.6)
    assert rig.set(position_source='um982')[0].successful
    rig.until(lambda m: m.position_selected == 'um982', 1.0, 'the selection')
    m = rig.nav[-1]
    assert m.position_source == 'vn200' and m.position_fallback
    assert len(rig.warn) == 1 and 'staying on VN-200' in rig.warn[0] and 'UM982 was selected but cannot be used' in rig.warn[0]


def test_everything_lost_stops_the_output(rig):
    rig.on -= {'vfix', 'vvel', 'ufix', 'uvel'}
    rig.until(lambda m: m.position_source == '' and m.position_ok, 1.5, 'coasting')
    rig.until(lambda m: m.level == NavigationStatus.LOST and not m.position_ok, 3.0, 'LOST')
    assert 'no usable source' in rig.warn[-1]
    rig.spin(0.2)
    n = len(rig.odom)
    rig.spin(0.5)
    assert len(rig.odom) == n
    rig.on |= {'vfix', 'vvel'}
    rig.until(lambda m: m.position_source == 'vn200' and m.position_ok, 1.0, 'recovery')
    rig.spin(0.3)
    assert len(rig.odom) > n


def test_vn200_dead_the_um982_carries_both(rig):
    rig.on -= {'imu', 'vst', 'vfix', 'vvel'}
    rig.until(lambda m: m.position_source == m.heading_source == 'um982', 2.0, 'both on the UM982')
    rig.spin(1.0)
    assert 'no IMU' in rig.nav[-1].message
    n = len(rig.odom)
    rig.spin(0.5)
    assert len(rig.odom) - n > 20
