"""demo_feature: two tiny feature nodes that show (and test) the framework in simulation.

    role sensor:   publishes /demo/value at 10 Hz, only while ACTIVE
    role consumer: subscribes to /demo/value only while ACTIVE; DEGRADED if it goes quiet

Parameters: role (sensor | consumer), fail_setup (bool), rate_hz (10).
Launch: ros2 launch asv_bringup system.launch.py profile:=sim demo:=true
"""
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from std_msgs.msg import Float64

from .feature_node import DEGRADED, OK, FeatureNode


class DemoFeature(FeatureNode):

    def setup(self):
        self.role = self.declare_parameter('role', 'sensor').value
        if self.declare_parameter('fail_setup', False).value:
            raise RuntimeError('fail_setup is true (test)')
        self.rate = float(self.declare_parameter('rate_hz', 10.0).value)
        self.count, self.last = 0, None
        if self.role == 'sensor':
            self.pub = self.create_publisher(Float64, '/demo/value', 10)

    def start(self):
        if self.role == 'sensor':
            self.active_timer(1.0 / self.rate, self._send)
        else:
            self.last = self.get_clock().now()
            self.active_subscription(Float64, '/demo/value', self._got, 10)
            self.active_timer(0.25, self._check)

    def _send(self):
        self.count += 1
        self.pub.publish(Float64(data=float(self.count)))

    def _got(self, m):
        self.count += 1
        self.last = self.get_clock().now()

    def _check(self):
        age = (self.get_clock().now() - self.last).nanoseconds * 1e-9
        if age > 0.5:
            self.report(DEGRADED, f'no /demo/value for {age:.1f} s', age_s=round(age, 2))
        else:
            self.report(OK, 'receiving', received=self.count)


def main(args=None):
    rclpy.init(args=args)
    node = DemoFeature('demo_feature')
    ex = MultiThreadedExecutor()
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
