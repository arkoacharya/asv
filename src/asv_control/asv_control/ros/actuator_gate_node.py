"""/control/actuator_gate (T-203): the only node that writes /mavros/rc/override.

A boot feature (D-022): always there, sends nothing until it is engaged. All decisions are in
`core/gate.py`; this node moves messages.

    in   /control/command (ControlCommand)                   what a controller wants
         /mavros/state, /mavros/rc/in                        mode, armed, the takeover switch
         /mavros/debug_value/named_value_float  "SWITCH"     control_switch.lua on the Pixhawk
         /system/health/summary (SystemHealth, mode STOP)    supervisor (T-204), if it runs
         ~/engage (std_srvs/SetBool)                         operator, or `ros2 run asv_control gate`
         the vehicle mapping (asv_common.vehicle, T-414)     channels, reversal, calibration: the file the
                                                             console's Vehicle view applied, re-read while idle
    out  /mavros/rc/override (OverrideRCIn, 50 Hz while engaging or engaged, otherwise nothing)
         /control/gate/status (GateStatus, 10 Hz), /control/autonomy_engaged (Bool, 10 Hz)
         events gate.engaging | engaged | idle | refused
"""
import os
import time

import rclpy
from asv_common import vehicle as mapping
from asv_interfaces.msg import ControlCommand, GateStatus, SystemHealth
from mavros_msgs.msg import DebugValue, OverrideRCIn, RCIn, State
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from asv_system.ros.events import INFO, WARN
from asv_system.ros.feature_node import DEGRADED, OK, FeatureNode

from ..core.gate import ENGAGED, IDLE, ActuatorGate, GateConfig, Vehicle

SENSOR_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def load_vehicle(path: str = ''):
    """(mapping config, file, problems): the given file, or the mapping the console's Vehicle view
    applied (~/asv_data/vehicle/active.yaml), or the design default when nothing was applied yet."""
    if path:
        cfg, problems = mapping.load(path)
        if cfg is None:
            raise RuntimeError('; '.join(problems))
        return cfg, path, []
    return mapping.load_active()


class ActuatorGateNode(FeatureNode):

    def setup(self):
        p = lambda n, d: self.declare_parameter(n, d).value      # noqa: E731
        self.vehicle_file = str(p('vehicle_file', ''))
        cfg, self.vehicle_src, problems = load_vehicle(self.vehicle_file)
        self.vehicle = Vehicle.from_mapping(cfg)
        self._vehicle_seen = self._vehicle_stamp()
        d = GateConfig()
        self.cfg = GateConfig(**{k: type(getattr(d, k))(p(k, getattr(d, k))) for k in d.__dataclass_fields__})
        self.rate = float(p('rate_hz', 50.0))
        ns = str(p('mavros_ns', '/mavros')).rstrip('/')
        self.topics = dict(override=ns + '/rc/override', rc_in=ns + '/rc/in', state=ns + '/state',
                           named=ns + '/debug_value/named_value_float')
        # One deep: a late override is worthless. Reliable, because MAVROS's subscription asks for it
        # (a best effort publisher is silently not connected).
        self.pub = self.create_publisher(OverrideRCIn, self.topics['override'], 1)
        self.status_pub = self.create_publisher(GateStatus, '/control/gate/status', 10)
        self.engaged_pub = self.create_publisher(Bool, '/control/autonomy_engaged', 10)
        self.srv = self.create_service(SetBool, '~/engage', self._engage)
        self.gate = None
        self.get_logger().info(f'vehicle {self.vehicle_src} ({mapping.fingerprint(cfg)}): steering '
                               f'RC{self.vehicle.steering.channel}, throttle RC{self.vehicle.throttle.channel}, '
                               f'sideways RC{self.vehicle.lateral.channel}, takeover RC{self.vehicle.takeover_channel}')
        for text in problems:
            self.get_logger().warning(text)

    def start(self):
        self.gate = ActuatorGate(self.vehicle, self.cfg)          # a restart is never engaged
        self.last, self.n = None, 0
        g, t = self.gate, time.monotonic
        self.active_subscription(ControlCommand, '/control/command', self._command, 10)
        self.active_subscription(State, self.topics['state'],
                                 lambda m: g.on_state(t(), m.connected, m.armed, m.mode), 10)
        self.active_subscription(RCIn, self.topics['rc_in'], lambda m: g.on_rc(t(), m.channels), SENSOR_QOS)
        self.active_subscription(DebugValue, self.topics['named'], self._named, SENSOR_QOS)
        self.active_subscription(SystemHealth, '/system/health/summary',
                                 lambda m: g.on_supervisor(m.mode == 'STOP', m.reason), LATCHED)
        self.active_timer(1.0 / self.rate, self._tick)
        self.active_timer(1.0, self._check_vehicle)

    def _vehicle_stamp(self):
        """What to watch: the given file, or the applied mapping (it may appear after the first Apply)."""
        path = self.vehicle_file or mapping.active_path()
        try:
            return path, os.stat(path).st_mtime_ns
        except OSError:
            return path, None

    def _check_vehicle(self):
        """The console's Vehicle view applied a mapping: use it, but only while idle."""
        stamp = self._vehicle_stamp()
        if stamp == self._vehicle_seen or stamp[1] is None or self.gate is None:
            return
        try:
            cfg, src, _ = load_vehicle(self.vehicle_file)
            vehicle = Vehicle.from_mapping(cfg)
        except (RuntimeError, ValueError) as e:
            self._vehicle_seen = stamp
            self.events('gate.vehicle', f'new vehicle mapping {stamp[0]} not used: {e}', severity=WARN)
            return
        ok, msg = self.gate.set_vehicle(time.monotonic(), vehicle)
        if ok:
            self._vehicle_seen, self.vehicle, self.vehicle_src = stamp, vehicle, src
            self.events('gate.vehicle', f'{src} ({mapping.fingerprint(cfg)}): {msg}', severity=INFO)

    def stop(self):
        # Silence is safe: the Pixhawk's script stops the motors within 0.4 s. Say it once more.
        if self.gate is not None:
            self.gate.disengage(time.monotonic(), 'the gate was stopped')
            self._tick()
        self.gate = None

    def _command(self, m):
        now = self.get_clock().now().nanoseconds
        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        age = max(0.0, (now - stamp) * 1e-9) if stamp else 0.0    # a queued old command is an old command
        self.gate.on_command(time.monotonic(), m.surge, m.sway, m.yaw, m.source, m.shadow, age)

    def _named(self, m):
        if m.name.rstrip('\0') == 'SWITCH':
            self.gate.on_switch(time.monotonic(), m.value_float)

    def _engage(self, req, res):
        if self.gate is None:
            res.success, res.message = False, 'the gate is not active (feature manager running?)'
        elif req.data:
            res.success, res.message = self.gate.engage(time.monotonic(), 'operator')
        else:
            self.gate.disengage(time.monotonic(), 'operator')
            res.success, res.message = True, 'disengaged'
        return res

    def _tick(self):
        t = time.monotonic()
        o = self.gate.step(t)
        if o.pwm is not None:
            m = OverrideRCIn()
            m.channels = self.gate.channels(o.pwm)
            self.pub.publish(m)
        self.n += 1
        if self.n % max(1, int(self.rate / 2)) == 0:
            self.gate.rivals = max(0, self.count_publishers(self.topics['override']) - 1)
        changed = o.event is not None or self.last is None or o.state != self.last
        if o.event:
            self.events(o.event[0], o.event[1], severity=INFO if o.state != IDLE else WARN)
        if changed or self.n % max(1, int(self.rate / 10)) == 0:
            self._status(o, t)
        self.last = o.state

    def _status(self, o, t):
        s = GateStatus()
        s.header.stamp = self.get_clock().now().to_msg()
        s.state, s.reason = o.state, o.reason
        s.switch_state, s.practice = self.gate.switch_state(t), self.gate.practice
        s.armed, s.mode = self.gate._link[2], self.gate._link[3]
        s.surge, s.sway, s.yaw = (float(a) for a in o.axes)
        if o.pwm is not None:
            s.pwm_steering, s.pwm_throttle, s.pwm_lateral = o.pwm
        s.neutral, s.shadow, s.source = o.neutral, self.cfg.shadow, o.source
        self.status_pub.publish(s)
        self.engaged_pub.publish(Bool(data=o.state == ENGAGED))
        two = 'two programs' in o.reason or 'not finite' in o.reason
        self.report(DEGRADED if two else OK, o.reason)


def main(args=None):
    rclpy.init(args=args)
    node = ActuatorGateNode('actuator_gate', namespace='control')
    ex = SingleThreadedExecutor()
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
