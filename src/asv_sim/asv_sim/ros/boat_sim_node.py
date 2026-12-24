"""boat_sim: the 3-DOF OmniX boat in wind chop as a ROS node (profile sim).

Stands in for two boot features under profile sim (registry `sim_nodes`): `localization`
(it publishes the odometry the EKFs will publish) and `actuator_gate` (it takes
/control/command the way the gate + ArduPilot will: normalized throttle / lateral / steering,
OmniX mixing, neutral when the command is stale or marked shadow).

    in   /control/command (asv_interfaces/ControlCommand)
         /sim/push (geometry_msgs/Vector3: world force x, y [N], yaw moment z [N m], for push_s)
    out  /odometry/local (nav_msgs/Odometry, odom -> base_link, fused-estimate noise)
         /sim/boat/imu (sensor_msgs/Imu: specific force incl. gravity, yaw-only orientation)
         /localization/navigation (asv_interfaces/NavigationStatus, 5 Hz: the same in latitude/longitude)
         /sim/truth (nav_msgs/Odometry, no noise)

Physics: asv_sim.core.boat_model (GUESS numbers until T-401). Wall-clock stepping at 100 Hz.
"""
import math
import time

import rclpy
from asv_common.angles import enu_yaw_to_compass_deg
from asv_common.geo import Geodetic, LocalTangentPlane
from asv_interfaces.msg import ControlCommand, NavigationStatus
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from asv_system.ros.feature_node import DEGRADED, OK, FeatureNode

from ..core.boat_model import Boat, Hull, Sea

SENSOR_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


def quat_yaw(psi):
    return 0.0, 0.0, math.sin(psi / 2), math.cos(psi / 2)


class BoatSimNode(FeatureNode):

    def setup(self):
        self.reports_readiness = True                  # OK only once its inputs arrive
        p = lambda n, d: self.declare_parameter(n, d).value      # noqa: E731
        self.sea = Sea(hs=float(p('sea.hs', 0.3)), tp=float(p('sea.tp', 1.6)),
                       wave_from_deg=float(p('sea.wave_from_deg', 210.0)),
                       current=tuple(float(x) for x in p('sea.current', [0.12, 0.08])),
                       wind_force=float(p('sea.wind_force', 6.0)), wind_from_deg=float(p('sea.wind_from_deg', 240.0)),
                       yaw_moment=float(p('sea.yaw_moment', 0.5)), seed=int(p('sea.seed', 7)))
        self.start_pose = [float(x) for x in p('start_pose', [0.0, 0.0, 0.0])]
        self.odom_hz = float(p('odom_hz', 50.0))
        self.cmd_timeout = float(p('command_timeout_s', 0.5))     # ArduPilot RC_OVERRIDE_TIME
        self.push_s = float(p('push_s', 2.0))
        self.odom_pub = self.create_publisher(Odometry, '/odometry/local', SENSOR_QOS)
        self.imu_pub = self.create_publisher(Imu, '/sim/boat/imu', SENSOR_QOS)
        self.truth_pub = self.create_publisher(Odometry, '/sim/truth', SENSOR_QOS)
        self.nav_pub = self.create_publisher(NavigationStatus, '/localization/navigation', 10)
        self.plane = LocalTangentPlane(Geodetic(*(float(x) for x in p('datum', [27.3731, -82.4485]))))   # sim_lake.yaml
        self.boat = Boat(Hull(), self.sea, *self.start_pose)

    def start(self):
        self.last_cmd = None
        self.t_wall = time.monotonic()
        self.next_odom = 0.0
        self.active_subscription(ControlCommand, '/control/command', self._cmd, 10)
        self.active_subscription(Vector3, '/sim/push', self._push, 10)
        self.active_timer(0.01, self._step)
        self.active_timer(0.2, self._navigation)

    def _cmd(self, m: ControlCommand):
        self.last_cmd = (time.monotonic(), m)

    def _push(self, v: Vector3):
        b = self.boat
        same = b.t < b.push_until and abs(b.push_f[0] - v.x) < 1e-6 and abs(b.push_f[1] - v.y) < 1e-6 \
            and abs(b.push_n - v.z) < 1e-6
        b.push(v.x, v.y, v.z, self.push_s)
        if not same:                       # a long push is the same push repeated (console): one event
            self.events('sim.push', f'push {v.x:.0f}, {v.y:.0f} N, {v.z:.1f} N m for {self.push_s:.1f} s '
                        '(longer while it is repeated)')

    def _step(self):
        now = time.monotonic()
        elapsed = min(0.1, now - self.t_wall)
        self.t_wall = now
        live = self.last_cmd is not None and now - self.last_cmd[0] <= self.cmd_timeout and not self.last_cmd[1].shadow
        if live:
            c = self.last_cmd[1]
            self.boat.command(c.surge, c.sway, c.yaw)
        else:
            self.boat.command(0.0, 0.0, 0.0)
        n = max(1, int(round(elapsed / 0.01)))
        for _ in range(n):
            self.boat.step(elapsed / n)
        if self.boat.t >= self.next_odom:
            self.next_odom = self.boat.t + 1.0 / self.odom_hz
            self._publish()
            if self.last_cmd is not None and not live:
                self.report(DEGRADED, 'command stale or shadow: thrusters neutral')
            else:
                self.report(OK, 'simulating', hs=self.sea.hs, t=round(self.boat.t, 1))

    def _odom(self, x, y, psi, u, v, r, stamp):
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = 'odom'
        m.child_frame_id = 'base_link'
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        q = quat_yaw(psi)
        m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w = q
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = float(u), float(v), float(r)
        return m

    def _navigation(self):
        b, m = self.boat, NavigationStatus()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'odom'
        m.level, m.message = NavigationStatus.OK, 'boat simulator'
        m.position_source = m.heading_source = m.position_selected = m.heading_selected = 'sim'
        m.position_ok = m.heading_ok = True
        g = self.plane.to_geodetic(float(b.p[0]), float(b.p[1]))
        m.latitude_deg, m.longitude_deg, m.position_stddev_m = g.lat_deg, g.lon_deg, 0.02
        m.heading_deg, m.heading_stddev_deg = enu_yaw_to_compass_deg(float(b.psi)), 0.2
        c, s = math.cos(b.psi), math.sin(b.psi)
        ve, vn = c * b.nu[0] - s * b.nu[1], s * b.nu[0] + c * b.nu[1]
        m.speed_mps = math.hypot(ve, vn)
        m.course_deg = enu_yaw_to_compass_deg(math.atan2(vn, ve)) if m.speed_mps > 0.15 else math.nan
        m.position_difference_m = m.heading_difference_deg = math.nan
        self.nav_pub.publish(m)

    def _publish(self):
        stamp = self.get_clock().now().to_msg()
        b = self.boat
        self.odom_pub.publish(self._odom(*b.odometry(), stamp))
        self.truth_pub.publish(self._odom(b.p[0], b.p[1], b.psi, b.nu[0], b.nu[1], b.nu[2], stamp))
        ax, ay, r = b.imu()
        im = Imu()
        im.header.stamp = stamp
        im.header.frame_id = 'vn200'
        q = quat_yaw(b.psi)
        im.orientation.x, im.orientation.y, im.orientation.z, im.orientation.w = q
        im.angular_velocity.z = float(r)
        im.linear_acceleration.x, im.linear_acceleration.y, im.linear_acceleration.z = float(ax), float(ay), 9.81
        self.imu_pub.publish(im)


def main(args=None):
    rclpy.init(args=args)
    node = BoatSimNode('boat', namespace='sim')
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
