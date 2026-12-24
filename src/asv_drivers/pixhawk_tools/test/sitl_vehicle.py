#!/usr/bin/env python3
"""The Vehicle panel's Pixhawk side against real ArduPilot Rover SITL (T-414). Manual, not part
of colcon test: SITL takes ~7 minutes to build. How it was run (sandbox, 2026-12-25, Rover 4.7.3):

    git clone --depth 1 --branch Rover-4.7.3 --recurse-submodules --shallow-submodules \\
        https://github.com/ArduPilot/ardupilot.git && cd ardupilot
    ./waf configure --board sitl && ./waf rover
    python3 sitl_vehicle.py --ardupilot /path/to/ardupilot

It starts SITL with a factory-like OmniX boat (nothing on outputs 3-6), then through the
panel's own link (pixhawk_tools.autopilot) and mapping model (asv_common.vehicle):

  1. read the mapping, plan, write, reboot, read back: the Pixhawk matches the design default
  2. spin each corner: the right output moves (10 % -> 1540 us), reversed -> 1460 us; a stop
     with timeout 0 ends it; a disarm does not; a second test sent while one runs leaves the
     first motor running too (so the panel times tests on its own clock)
  3. drive the sticks by RC override in MANUAL: SERVO_OUTPUT_RAW equals predict_outputs()
     (with PILOT_STEER_TYPE 0 an astern command reverses the turn; 3 does not)

Prints PASS/FAIL per check; exit status 1 on any FAIL.
"""

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, '..', '..', 'asv_common'))
os.environ.setdefault('MAVLINK20', '1')

from asv_common import vehicle as V  # noqa: E402
from pixhawk_tools.autopilot import AutopilotLink  # noqa: E402

FACTORY = ['FRAME_CLASS 2', 'FRAME_TYPE 0', 'SERVO1_FUNCTION 26', 'SERVO3_FUNCTION 70', 'MAV_GCS_SYSID 245',
           'RC_OVERRIDE_TIME 0.5', 'ARMING_SKIPCHK -1', 'MODE_CH 8', 'MODE1 0', 'MODE4 0', 'MODE6 0', 'INITIAL_MODE 0',
           'FS_CRASH_CHECK 0', 'FS_THR_ENABLE 0', 'SIM_RC_FAIL 1', 'BRD_SAFETY_DEFLT 0', 'RC5_OPTION 153',
           'RC6_OPTION 46']
results = []


def check(name, ok, detail=''):
    results.append(ok)
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)


def wait(fn, t):
    end = time.time() + t
    while time.time() < end:
        if fn():
            return True
        time.sleep(0.05)
    return bool(fn())


def read_all(link, cfg):
    values, refused = link.read_params(V.params_to_read())
    more, refused2 = link.read_params(V.params_to_read(cfg, values))
    values.update(more)
    return values, refused + refused2


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ardupilot', required=True, help='ArduPilot checkout with build/sitl/bin/ardurover')
    a = ap.parse_args()
    work = tempfile.mkdtemp(prefix='sitl_vehicle_')
    with open(os.path.join(work, 'p.parm'), 'w') as f:
        f.write('\n'.join(FACTORY) + '\n')
    sitl = subprocess.Popen([os.path.join(a.ardupilot, 'build/sitl/bin/ardurover'), '--model', 'motorboat', '--speedup', '1',
                             '-I0', '-w', '--defaults', os.path.join(a.ardupilot, 'Tools/autotest/default_params/rover.parm')
                             + ',' + os.path.join(work, 'p.parm'), '--home', '27.3731,-82.4485,0,0'],
                            cwd=work, stdout=open(os.path.join(work, 'log'), 'w'), stderr=subprocess.STDOUT)
    time.sleep(3.0)
    link = AutopilotLink('tcp:127.0.0.1:5760', connect_s=10.0).start()
    try:
        check('link up', wait(lambda: link.status().get('connected'), 30), str(link.status().get('version')))
        cfg = V.builtin_default()
        values, refused = read_all(link, cfg)
        check('read the mapping', not refused, '%d parameters, refused %s' % (len(values), refused))
        plan = V.plan(cfg, values)
        check('plan on a factory boat', not plan.matches and 'SERVO3_FUNCTION' in plan.changed(),
              ', '.join('%s %g->%g' % (w.name, w.old, w.new) for w in plan.writes))
        res = link.write_params([(w.name, w.new) for w in plan.writes])
        check('write + read back each', all(g is not None and abs(g - w) < 1e-3 for _, w, g in res), str(res))
        ok, msg = link.reboot(wait_s=60)
        check('reboot and back', ok, msg)
        wait(lambda: link.status().get('connected'), 20)
        values, refused = read_all(link, cfg)
        p2 = V.plan(cfg, values)
        check('Pixhawk matches the design default after Apply', p2.matches,
              ', '.join(w.name for w in p2.writes) + ' missing ' + ', '.join(p2.missing))
        for corner in V.CORNERS:
            out = cfg.thrusters[corner].output
            t0 = time.time()
            ok, msg = link.motor_test(V.MOTOR_OF[corner], 10, 1.0)
            moved = wait(lambda: (link.status().get('servo') or {}).get('values', [0] * 16)[out - 1] == 1540, 2.0)
            others = [v for i, v in enumerate(link.status()['servo']['values'][2:6], 3) if i != out]
            check('spin %s -> output %d at 1540' % (V.CORNER_TEXT[corner], out), ok and moved and all(v == 1500 for v in others),
                  '%s %s' % (msg, link.status()['servo']['values'][2:6]))
            time.sleep(max(0.0, t0 + 1.0 + 0.8 - time.time()))     # the panel's rule: own clock, end + 0.8 s
        link.motor_test(1, 10, 2.0)
        wait(lambda: link.status()['servo']['values'][2] == 1540, 2.0)
        link.motor_test(2, 10, 1.0)
        both = wait(lambda: link.status()['servo']['values'][2:4] == [1540, 1540], 1.5)
        check('a second test while one runs leaves the first running too', both, str(link.status()['servo']['values'][2:6]))
        time.sleep(2.5)
        link.write_params([('SERVO5_REVERSED', 1)])
        time.sleep(1.5)
        link.motor_test(3, 10, 1.0)
        check('reversed output 5 spins the other way', wait(lambda: link.status()['servo']['values'][4] == 1460, 2.0),
              str(link.status()['servo']['values'][2:6]))
        wait(lambda: not link.status().get('armed'), 3.0)
        link.write_params([('SERVO5_REVERSED', 0)])
        time.sleep(1.5)
        link.motor_test(2, 10, 6.0)
        wait(lambda: link.status()['servo']['values'][3] == 1540, 2.0)
        ok, msg = link.motor_stop(2)
        check('stop with timeout 0', ok and wait(lambda: link.status()['servo']['values'][3] == 1500, 1.0), msg)
        time.sleep(1.0)
        link.motor_test(2, 10, 3.0)
        wait(lambda: link.status()['servo']['values'][3] == 1540, 2.0)
        link.call('disarm', lambda io: io.command(400, [0]), 5.0)
        time.sleep(0.6)
        check('a disarm does NOT stop a motor test', link.status()['servo']['values'][3] == 1540,
              'output 4 = %d after disarm' % link.status()['servo']['values'][3])
        wait(lambda: link.status()['servo']['values'][3] == 1500, 4.0)
        # sticks by override in MANUAL vs the model. With RC6_OPTION 46 and no receiver ever seen,
        # ArduPilot reads the takeover switch as LOW at boot and refuses every override (SITL has
        # no receiver), so the option is cleared and the board rebooted for this part.
        link.write_params([('RC6_OPTION', 0)])
        link.reboot(wait_s=60)
        wait(lambda: link.status().get('connected'), 20)
        values, _ = read_all(link, cfg)
        link.call('arm', lambda io: io.command(400, [1]), 5.0)
        link.call('manual', lambda io: io.m.mav.set_mode_send(1, 1, 0), 5.0)
        check('armed in MANUAL', wait(lambda: link.status().get('armed') and link.status().get('mode') == 'MANUAL', 3.0),
              '%s %s' % (link.status().get('armed'), link.status().get('mode')))
        for sticks in ((1500, 1800, 1500), (1700, 1500, 1500), (1500, 1500, 1300), (1650, 1900, 1750), (1700, 1250, 1500)):
            ov = [65535] * 8 + [0] * 10
            ov[0], ov[2], ov[3] = sticks

            def send(io, ov=ov):
                io.pump(2.0, every=lambda now: io.override(ov))
            link.call('override', send, 10.0)
            radio = link.status()['rc']['values']
            got = link.status()['servo']['values']
            want = V.predict_outputs(values, radio, True)
            arrived = (radio[0], radio[2], radio[3]) == sticks
            check('sticks %s -> outputs 3-6 %s' % (sticks, got[2:6]),
                  arrived and all(abs(x - y) <= 1 for x, y in zip(got[2:6], want[2:6])),
                  'model %s%s' % (want[2:6], '' if arrived else '; overrides did not arrive: RC %s' % radio[:4]))
    finally:
        link.close()
        sitl.terminate()
        try:
            sitl.wait(5)
        except subprocess.TimeoutExpired:
            sitl.kill()
        shutil.rmtree(work, ignore_errors=True)
    print('%d/%d checks passed' % (sum(results), len(results)))
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
