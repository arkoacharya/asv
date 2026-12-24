#!/usr/bin/env python3
"""Firmware in the loop: the actuator gate against the real ArduPilot Rover (T-203).

    python3 src/asv_bringup/test/sitl_gate.py --ardupilot ~/ardupilot        # built: ./waf rover (SITL)

Real: ArduPilot Rover, control_switch.lua, MAVROS, pixhawk_monitor, feature manager, actuator gate,
the `gate` tool. Simulated: the FlySky transmitter (i-BUS into SERIAL5) and the controller (this
script publishes /control/command). Thruster outputs are read back from the Pixhawk (/mavros/rc/out)
and compared with the OmniX table. Not in CI (needs an ArduPilot build); about 3 minutes.
"""
import argparse
import os
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from asv_control.core.omnix import ardupilot_mix, to_ardupilot
from asv_interfaces.msg import ControlCommand, GateStatus
from mavros_msgs.msg import OverrideRCIn, RCOut
from rclpy.qos import QoSProfile, ReliabilityPolicy

IDLE, ENGAGING, ENGAGED = GateStatus.IDLE, GateStatus.ENGAGING, GateStatus.ENGAGED
FAILS = []


def check(ok, what):
    print(f'[{time.strftime("%H:%M:%S")}] {"PASS" if ok else "FAIL"}  {what}', flush=True)
    if not ok:
        FAILS.append(what)
    return ok


class Rig:
    def __init__(self, ap, practice=False, extra=None):
        self.dir = tempfile.mkdtemp(prefix='sitl_gate_')
        with open(os.path.join(get_package_share_directory('asv_bringup'), 'config', 'boat', 'vehicle.yaml')) as f:
            v = yaml.safe_load(f)['vehicle']
        self.outputs = {k: t['output'] for k, t in v['thrusters'].items()}
        p = {'FRAME_CLASS': 2, 'FRAME_TYPE': 2, 'PILOT_STEER_TYPE': 3, 'MAV_GCS_SYSID': 245, 'RC_OVERRIDE_TIME': 0.5,
             'RC_OPTIONS': 36, 'FS_THR_ENABLE': 1, 'FS_ACTION': 2, 'FS_GCS_ENABLE': 0, 'INITIAL_MODE': 0, 'MODE_CH': 8,
             'RC5_OPTION': 153, 'RC6_OPTION': 46, 'SCR_ENABLE': 1, 'SCR_USER1': int(practice), 'SIM_RC_FAIL': 1,
             'SERIAL5_PROTOCOL': 23, 'SERIAL5_BAUD': 115, 'SERVO1_FUNCTION': 0}
        p.update({f'MODE{i}': 0 for i in range(1, 7)})
        for ax in ('steering', 'throttle', 'lateral'):
            a = v['rc'][ax]
            p.update({f'RC{a["channel"]}_{k.upper()}': a[k] for k in ('min', 'trim', 'max', 'dz')})
        for corner, fn in (('front_right', 33), ('rear_right', 34), ('rear_left', 35), ('front_left', 36)):
            o = self.outputs[corner]                      # SITL's defaults give output 3 another range
            p.update({f'SERVO{o}_FUNCTION': fn, f'SERVO{o}_MIN': 1100, f'SERVO{o}_MAX': 1900, f'SERVO{o}_TRIM': 1500})
        p.update(extra or {})
        with open(self.dir + '/boat.parm', 'w') as f:
            f.writelines(f'{k} {x}\n' for k, x in p.items())
        import pixhawk_tools
        os.makedirs(self.dir + '/scripts')
        shutil.copy(os.path.join(os.path.dirname(pixhawk_tools.__file__), 'control_switch.lua'), self.dir + '/scripts/')
        ap = os.path.abspath(os.path.expanduser(ap))
        self.procs = []
        self.log = self.dir + '/log'
        self.spawn([ap + '/build/sitl/bin/ardurover', '--model', 'motorboat', '--speedup', '1', '--serial5', 'tcp:5', '-w',
                    '--defaults', f'{ap}/Tools/autotest/default_params/rover.parm,{self.dir}/boat.parm',
                    '--home', '27.3731,-82.4485,0,0'], cwd=self.dir)
        self.stick = dict(steer=1500, thr=1500, lat=1500, ch5=1000, ch6=1000)
        self.on, self.quit = False, False
        threading.Thread(target=self._transmitter, daemon=True).start()
        time.sleep(3)
        self.spawn(['ros2', 'launch', 'asv_bringup', 'gate.launch.py', 'fcu_url:=tcp://127.0.0.1:5760'])
        self.direct = []                                  # (time, outputs) straight from the firmware
        threading.Thread(target=self._watch_direct, daemon=True).start()
        self.n = rclpy.create_node('sitl_gate')
        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.gate, self.out, self.trace, self.over = None, None, [], 0
        self.n.create_subscription(GateStatus, '/control/gate/status', self._gate, 10)
        self.n.create_subscription(RCOut, '/mavros/rc/out', self._out, be)
        self.n.create_subscription(OverrideRCIn, '/mavros/rc/override', lambda m: setattr(self, 'over', self.over + 1), be)
        self.pub = self.n.create_publisher(ControlCommand, '/control/command', 10)
        self.cmd, self.nxt = None, 0.0

    def spawn(self, cmd, **kw):
        with open(self.log, 'a') as f:
            self.procs.append(subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True, **kw))

    def _transmitter(self):
        c = None
        while not self.quit:
            try:
                c = c or socket.create_connection(('127.0.0.1', 5765), 1)
                if self.on:
                    s = self.stick
                    b = struct.pack('<BB14H', 0x20, 0x40, s['steer'], 1500, s['thr'], s['lat'], s['ch5'], s['ch6'], *[1500] * 8)
                    c.sendall(b + struct.pack('<H', (0xFFFF - sum(b)) & 0xFFFF))
            except OSError:
                c = None
            time.sleep(0.02)

    def _watch_direct(self):
        """A second MAVLink port of the firmware, independent of MAVROS and ROS."""
        from pymavlink import mavutil
        m = mavutil.mavlink_connection('tcp:127.0.0.1:5762', source_system=250, source_component=1, retries=30)
        nxt = 0.0
        while not self.quit:
            if time.monotonic() > nxt:
                nxt = time.monotonic() + 2.0
                m.mav.command_long_send(1, 1, 511, 0, 36, 50000, 0, 0, 0, 0, 0)     # SERVO_OUTPUT_RAW at 20 Hz
            x = m.recv_match(type='SERVO_OUTPUT_RAW', blocking=True, timeout=0.5)
            if x is not None:
                self.direct.append((time.monotonic(), [getattr(x, f'servo{o}_raw') for o in self.outputs.values()]))

    def _gate(self, m):
        self.gate = m

    def _out(self, m):
        if len(m.channels) >= 6:
            self.out = {k: m.channels[o - 1] for k, o in self.outputs.items()}
            self.trace.append((time.monotonic(), dict(self.out)))

    def spin(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.cmd and time.monotonic() >= self.nxt:
                self.nxt = time.monotonic() + 0.02
                m = ControlCommand(surge=self.cmd[0], sway=self.cmd[1], yaw=self.cmd[2], source='sitl_gate')
                m.header.stamp = self.n.get_clock().now().to_msg()
                self.pub.publish(m)
            rclpy.spin_once(self.n, timeout_sec=0.005)
            if until and until():
                return True
        return bool(until and until())

    def state(self, want, timeout=5.0):
        return self.spin(timeout, lambda: self.gate is not None and self.gate.state == want)

    def arm(self, timeout=60):
        """Channel 5 low -> high, again until the Pixhawk's own checks are happy."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.stick['ch5'] = 1000
            self.spin(1.0)
            self.stick['ch5'] = 2000
            if self.spin(3.0, lambda: self.gate.armed):
                return True
        return False

    def still(self, tol=6):
        return self.out is not None and all(abs(v - 1500) <= tol for v in self.out.values())

    def stops(self, limit):
        """All thrusters at 1500 within `limit` s, and still there a second later. -> seconds"""
        t0 = time.monotonic()
        ok = self.spin(limit, self.still)
        dt = time.monotonic() - t0
        self.trace.clear()
        self.spin(1.0)
        quiet = all(abs(v - 1500) <= 6 for _, o in self.trace for v in o.values())
        return dt if ok and quiet else None

    def follows(self, axes, what):
        self.cmd = axes
        self.spin(1.6)
        want = ardupilot_mix(*to_ardupilot(*axes))
        bad = {k: (round(want[k], 2), round((self.out[k] - 1500) / 400, 2)) for k in want
               if abs((self.out[k] - 1500) / 400 - want[k]) > 0.03}
        check(not bad, f'{what}: thrusters follow the OmniX table {dict(self.out)}' + (f' want/got {bad}' if bad else ''))

    def kill(self, pattern):
        subprocess.run(['pkill', '-9', '-f', pattern], check=False)

    def close(self):
        self.quit = True
        self.n.destroy_node()
        for p in reversed(self.procs):
            try:
                os.killpg(p.pid, signal.SIGINT if p is not self.procs[0] else signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(3)
        for p in self.procs:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        if FAILS:
            print('log: ' + self.log)


def tool(*args):
    r = subprocess.run(['ros2', 'run', 'asv_control', 'gate', *args], capture_output=True, text=True, timeout=60)
    print('    $ gate ' + ' '.join(args) + '\n' + '\n'.join('      ' + x for x in (r.stdout + r.stderr).strip().splitlines()), flush=True)
    return r.returncode


def with_transmitter(ap):
    r = Rig(ap)
    try:
        r.on = True
        if not check(r.spin(60, lambda: r.gate is not None and r.out is not None and r.gate.switch_state >= 0
                            and r.gate.mode == 'MANUAL'), 'stack up: MAVROS, gate active, switch script heard'):
            return
        if not check(r.arm(), 'pilot arms with channel 5'):
            return
        r.stick['thr'] = 1800
        r.spin(1.5)
        check(min(r.out.values()) > 1600 and r.gate.state == IDLE and r.over == 0, 'pilot drives; the gate is IDLE and has sent nothing')
        r.cmd = (0.5, 0.0, 0.0)
        r.stick['thr'] = 1500
        check(r.stops(2.0) is not None and r.over == 0, 'a controller commanding while the pilot has the boat does nothing')
        r.cmd = None
        r.spin(0.5)
        t0 = time.monotonic()
        r.stick['ch6'] = 2000
        check(r.state(ENGAGED), f'channel 6 low -> high engages ({time.monotonic() - t0:.1f} s), {r.gate.reason}')
        check(r.still(), 'engaged without a command: neutral')
        r.stick.update(thr=1958, steer=1951, lat=1974)
        r.spin(1.0)
        check(r.still(), 'sticks at full do nothing')
        for ax, what in (((0.4, 0, 0), 'forward'), ((-0.4, 0, 0), 'backward'), ((0, 0.4, 0), 'left'), ((0, 0, 0.4), 'turn left'),
                         ((-0.3, 0, 0.3), 'backward + turn left'), ((0.3, -0.2, -0.2), 'all three')):
            r.follows(tuple(map(float, ax)), what)
        r.cmd = None
        dt = r.stops(1.5)
        check(dt is not None and r.gate.state == ENGAGED, f'commands stop: thrusters still after {dt and round(dt, 2)} s, stays engaged')
        r.cmd = (0.6, 0.0, 0.0)
        r.spin(1.5)
        r.stick.update(thr=1064, steer=1500, lat=1500, ch6=1000)      # takeover with the throttle at its bottom
        dt = r.stops(1.5)
        check(dt is not None and r.gate.state == IDLE, f'TAKEOVER, stick at the bottom: still after {dt and round(dt, 2)} s, gate: {r.gate.reason}')
        r.stick['thr'] = 1500
        r.spin(1.0)
        r.stick['thr'] = 1300
        r.spin(1.2)
        check(max(r.out.values()) < 1450, 'the pilot reverses while the controller still commands forward')
        r.stick['thr'] = 1500
        r.spin(1.0)
        r.stick['ch6'] = 2000
        r.spin(3.0)
        check(r.gate.state == ENGAGING and r.still(), f'back to the Jetson, the old controller still commanding: not engaged ({r.gate.reason})')
        r.cmd = None
        check(r.state(ENGAGED), 'it stops: engaged again')
        r.cmd = (0.5, 0.0, 0.0)
        r.spin(1.5)
        r.kill('lib/asv_control/actuator_gate')
        dt = r.stops(2.0)
        check(dt is not None, f'gate process killed while driving: still after {dt and round(dt, 2)} s')
        r.gate = None
        check(r.spin(20, lambda: r.gate is not None) and r.gate.state == IDLE and r.still(), 'gate restarted: IDLE, not engaged')
        r.cmd = None
        r.stick['ch6'] = 1000
        r.spin(1.0)
        r.stick['ch6'] = 2000
        check(r.state(ENGAGED, 8.0), 'low -> high engages the restarted gate')
        r.cmd = (0.5, 0.0, 0.0)
        r.spin(1.5)
        r.stick['ch5'] = 1000
        dt = r.stops(1.5)
        r.spin(1.5)
        check(dt is not None and r.gate.state == IDLE, f'disarmed with channel 5 while driving: {r.gate.reason}')
        r.stick['ch5'] = 2000
        r.spin(4.0)
        check(r.gate.armed and r.gate.state == IDLE and r.still(), 'armed again: the Jetson does not start by itself')
        r.cmd = None
        r.stick['ch6'] = 1000
        r.spin(1.0)
        r.stick['ch6'] = 2000
        r.state(ENGAGED, 8.0)
        r.cmd = (0.5, 0.0, 0.0)
        r.spin(1.5)
        r.kill('lib/mavros/mavros_node')
        t0 = time.monotonic()
        moving = any(abs(v - 1500) > 100 for v in r.direct[-1][1])
        check(r.state(IDLE, 6.0), f'MAVROS killed while driving: gate lets go after {time.monotonic() - t0:.1f} s ({r.gate.reason})')
        r.out = None
        back = r.spin(20, lambda: r.out is not None)
        r.spin(3.0)
        check(back and r.gate.state == IDLE, 'MAVROS back: gate still IDLE')
        seen = [(t - t0, o) for t, o in r.direct if t >= t0]
        stop = max([t for t, o in seen if any(abs(v - 1500) > 6 for v in o)], default=0.0)
        gap = max(b[0] - a[0] for a, b in zip(seen, seen[1:]))
        check(moving and stop < 1.5 and gap < 0.5, f'the firmware itself: thrusters stopped {stop:.2f} s after MAVROS died and '
              f'never moved again ({len(seen)} readings over {seen[-1][0]:.0f} s)')
    finally:
        r.close()


def practice(ap):
    r = Rig(ap, practice=True)
    try:
        if not check(r.spin(60, lambda: r.gate is not None and r.out is not None and r.gate.practice), 'practice mode, transmitter off: stack up'):
            return
        r.spin(35)                                        # the accelerometer check needs a warm-up
        check(r.gate.state == IDLE, 'not engaged by itself')
        check(tool('engage', '--arm') == 0, 'gate engage --arm')
        for a in (['--surge', '0.2'], ['--surge', '-0.2'], ['--sway', '0.2'], ['--yaw', '0.2']):
            check(tool('nudge', *a) == 0, 'gate nudge ' + ' '.join(a))
        check(tool('nudge', '--surge', '0.9') == 2, 'a nudge of 0.9 is refused')
        r.spin(0.5)
        check(tool('disengage') == 0 and r.state(IDLE) and r.stops(1.0) is not None, 'gate disengage: thrusters still')
    finally:
        r.close()


def wrong_steer_type(ap):
    r = Rig(ap, extra={'PILOT_STEER_TYPE': 0})
    try:
        r.on = True
        check(r.spin(60, lambda: r.gate is not None and r.out is not None and r.gate.switch_state >= 0), 'PILOT_STEER_TYPE 0: stack up')
        r.arm()
        r.stick['ch6'] = 2000
        r.spin(3)
        r.cmd = (-0.4, 0.0, 0.0)
        r.spin(2)
        check(r.gate.state == IDLE and r.still() and r.gate.switch_state == GateStatus.SWITCH_REFUSED, f'the Jetson is refused ({r.gate.reason})')
    finally:
        r.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ardupilot', required=True, help='ArduPilot folder with build/sitl/bin/ardurover (tag Rover-4.7.3)')
    ap.add_argument('--only', choices=['transmitter', 'practice', 'steer'])
    ap.add_argument('--domain', type=int, default=63)
    a = ap.parse_args()
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init()
    for name, f in (('transmitter', with_transmitter), ('practice', practice), ('steer', wrong_steer_type)):
        if a.only in (None, name):
            print(f'== {name}', flush=True)
            f(a.ardupilot)
    rclpy.shutdown()
    print(f'\n{"FAILED: " + "; ".join(FAILS) if FAILS else "all passed"}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
