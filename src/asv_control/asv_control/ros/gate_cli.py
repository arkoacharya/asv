"""gate: look at the actuator gate, engage it, and test each direction on the bench (T-203, T-208).

    ros2 run asv_control gate status
    ros2 run asv_control gate engage            # or: move channel 6 from low to high
    ros2 run asv_control gate engage --arm      # transmitter off (practice mode): also arms the boat
    ros2 run asv_control gate disengage
    ros2 run asv_control gate nudge --surge 0.15              # forward for 1 s
    ros2 run asv_control gate nudge --sway 0.15               # to the left
    ros2 run asv_control gate nudge --yaw 0.15 --seconds 2    # bow to the left

`nudge` goes through the gate like any controller, at most 0.3 of full thrust for 3 s, and shows
what each thruster output did. THRUSTERS MAY SPIN: keep clear, e-stop in hand.
"""
import argparse
import sys
import time

import rclpy
import yaml
from asv_interfaces.msg import ControlCommand, GateStatus
from mavros_msgs.msg import RCOut
from mavros_msgs.srv import CommandBool
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import SetBool

from ..core.gate import STATE_NAMES
from ..core.omnix import CORNERS, ardupilot_mix, to_ardupilot
from .actuator_gate_node import default_vehicle_file

SWITCH = {-1: 'script not heard', 0: 'locked, nobody drives', 1: 'pilot side, centre the throttle', 2: 'pilot side',
          3: 'Jetson side, silent', 4: 'Jetson side, driving', 5: 'refused: PILOT_STEER_TYPE must be 3'}
MAX_NUDGE, MAX_SECONDS = 0.3, 3.0


class Cli:
    def __init__(self):
        rclpy.init()
        self.n = rclpy.create_node('gate_cli')
        self.status = self.out = None
        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.n.create_subscription(GateStatus, '/control/gate/status', lambda m: setattr(self, 'status', m), 10)
        self.n.create_subscription(RCOut, '/mavros/rc/out', lambda m: setattr(self, 'out', list(m.channels)), be)
        self.cmd = self.n.create_publisher(ControlCommand, '/control/command', 10)

    def spin(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.n, timeout_sec=0.02)
            if until():
                return True
        return until()

    def call(self, typ, name, req):
        c = self.n.create_client(typ, name)
        if not c.wait_for_service(timeout_sec=3.0):
            return None
        f = c.call_async(req)
        self.spin(5.0, f.done)
        return f.result() if f.done() else None

    def show(self):
        s = self.status
        print(f'gate:    {STATE_NAMES[s.state]} - {s.reason}')
        print(f'switch:  {SWITCH.get(s.switch_state, s.switch_state)}{" (PRACTICE mode)" if s.practice else ""}')
        print(f'boat:    {"ARMED" if s.armed else "disarmed"}, mode {s.mode or "unknown"}')
        if s.state:
            print(f'sending: forward {s.surge:+.2f}, left {s.sway:+.2f}, turn left {s.yaw:+.2f}  '
                  f'(steering {s.pwm_steering}, throttle {s.pwm_throttle}, sideways {s.pwm_lateral} us)')


def engage(c, arm) -> int:
    r = c.call(SetBool, '/control/actuator_gate/engage', SetBool.Request(data=True))
    if r is None:
        print('no answer from the gate')
        return 1
    print(r.message)
    if not r.success:
        return 1
    if arm:
        c.spin(2.0)                                   # neutral must flow before the Pixhawk lets us arm
        a = c.call(CommandBool, '/mavros/cmd/arming', CommandBool.Request(value=True))
        if a is None or not a.success:
            print('the Pixhawk refused to arm: see its message in `ros2 topic echo /mavros/statustext/recv`')
            c.call(SetBool, '/control/actuator_gate/engage', SetBool.Request(data=False))
            return 1
    c.spin(8.0, lambda: c.status.state != GateStatus.ENGAGING)
    c.show()
    return 0 if c.status.state == GateStatus.ENGAGED else 1


def nudge(c, a) -> int:
    axes = (a.surge, a.sway, a.yaw)
    if not any(axes) or max(map(abs, axes)) > MAX_NUDGE or not 0 < a.seconds <= MAX_SECONDS:
        print(f'give --surge, --sway or --yaw, at most {MAX_NUDGE} each, and at most {MAX_SECONDS:.0f} s')
        return 2
    if c.status.state != GateStatus.ENGAGED:
        c.show()
        print('not engaged: move channel 6 from low to high, or `gate engage`')
        return 1
    if not c.status.neutral or c.status.source:
        print(f'{c.status.source or "another program"} is driving: stop it first '
              '(auto-hold: ros2 run asv_guidance task auto-hold off)')
        return 1
    with open(default_vehicle_file()) as f:
        outputs = {k: v['output'] for k, v in yaml.safe_load(f)['vehicle']['thrusters'].items()}
    want = ardupilot_mix(*to_ardupilot(*axes))
    end, nxt, peak, blocked, took = time.monotonic() + 5.0, 0.0, {}, '', False
    while time.monotonic() < end:
        if not took and c.status.source == 'gate_nudge':      # the time counts from when the gate follows
            took, end = True, time.monotonic() + a.seconds
        if time.monotonic() >= nxt:
            nxt = time.monotonic() + 0.02
            m = ControlCommand(surge=axes[0], sway=axes[1], yaw=axes[2], source='gate_nudge')
            m.header.stamp = c.n.get_clock().now().to_msg()
            c.cmd.publish(m)
        rclpy.spin_once(c.n, timeout_sec=0.005)
        for k, o in outputs.items():
            if c.out and len(c.out) >= o:
                peak[k] = max(peak.get(k, 1500), c.out[o - 1], key=lambda v: abs(v - 1500))
        if c.status.state != GateStatus.ENGAGED:
            blocked = c.status.reason
            break
    c.spin(0.5)
    if not took and not blocked:
        print(f'the gate did not take the command: {c.status.reason}')
        return 1
    print('corner        output  expected   did')
    ok = True
    for k in CORNERS:
        did = peak.get(k, 1500) - 1500
        good = (did > 0) == (want[k] > 0) and abs(did) > 10 if abs(want[k]) > 0.01 else abs(did) <= 10
        ok &= good
        what = 'forward' if want[k] > 0.01 else 'reverse' if want[k] < -0.01 else 'still'
        print(f'{k:13s} {outputs[k]:4d}    {what:8s}  {did:+5d} us {"" if good else "  <-- not as expected"}')
    if blocked:
        print(f'the gate let go: {blocked}')
        return 1
    print('The Pixhawk did what was asked.' if ok else 'The Pixhawk did NOT do what was asked.')
    print('Now compare with the water: ' + ', '.join(
        t for v, t in ((axes[0], 'the boat pushes ' + ('forward' if axes[0] > 0 else 'backward')),
                       (axes[1], 'it pushes to the ' + ('left' if axes[1] > 0 else 'right')),
                       (axes[2], 'the bow turns ' + ('left' if axes[2] > 0 else 'right'))) if v)
          + '. If not, a thruster is on the wrong output or turns the wrong way.')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='what', required=True)
    sub.add_parser('status')
    sub.add_parser('disengage')
    sub.add_parser('engage').add_argument('--arm', action='store_true')
    n = sub.add_parser('nudge')
    for k in ('surge', 'sway', 'yaw'):
        n.add_argument('--' + k, type=float, default=0.0)
    n.add_argument('--seconds', type=float, default=1.0)
    a = ap.parse_args()
    c = Cli()
    try:
        if not c.spin(5.0, lambda: c.status is not None):
            print('no /control/gate/status: is the gate active? (`ros2 run asv_system features status`)')
            return 1
        if a.what == 'status':
            c.show()
            return 0
        if a.what == 'engage':
            return engage(c, a.arm)
        if a.what == 'disengage':
            r = c.call(SetBool, '/control/actuator_gate/engage', SetBool.Request(data=False))
            print(r.message if r else 'no answer from the gate')
            return 0 if r else 1
        if not c.spin(5.0, lambda: c.out is not None):
            print('no thruster data from the Pixhawk (/mavros/rc/out): nothing was moved')
            return 1
        return nudge(c, a)
    finally:
        c.n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
