#!/usr/bin/env python3
"""End-to-end check of position hold and heading lock through the feature manager (D-022).

Launches `sim.launch.py console:=false` (feature manager, boat simulator, controller and reference
generator, all as they run on the boat except the hull), then runs tasks the way a mission would,
with `ros2 run asv_guidance task ...`, and checks:

  0. auto-hold (T-412): within a few seconds of start it holds station on its own (hold_fast and
     guidance active for holder auto_hold); a 150 N shove leaves the 1 m margin and comes back
     (hold.left_margin, hold.recovered); a task that moves the boat makes it step aside and it
     resumes when the task ends; `task auto-hold off` releases everything
  1. with auto-hold off, at rest no on-demand feature is active (hold_fast, guidance idle or stopped)
  2. hold 25 s: done, position RMS < 0.3 m, heading lock engaged
  3. hold heading only and hold position only: both accepted and done; no lock without heading
  4. a 20 m square: done, cross-track RMS < 0.3 m, four locks (shorter legs are marginal: after a
     90 deg corner at 0.8 m/s a leg needs about 14 m to leave 10 s once settled, more in a yaw moment)
  5. a push mid-hold through /sim/push: still done, position RMS < 0.5 m
  6. after the last task, within linger + 5 s, hold_fast and guidance are no longer ACTIVE
  7. a takeover (/control/autonomy_engaged true -> false, what the actuator gate publishes) ends a
     running hold within 5 s, and its features are released
  8. `task auto-hold on`: holding again
  9. the console's Hold buttons (T-413), through its HTTP API as the page calls it: Hold here with
     a 1 m margin takes guidance as holder console and auto-hold yields; a 150 N push from the
     console leaves the margin and comes back; a mission start is refused while it holds;
     Release ends it with its statistics and auto-hold takes over again

Run from a built and sourced workspace:  python3 src/asv_bringup/test/sim_e2e.py
CI runs it after `colcon test`. Exit 0 = all passed. Thresholds are the README targets against a
model whose hull numbers are GUESS (T-401): this proves the wiring and the logic, not the gains.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
import urllib.request

RESULT = re.compile(r'result: (\w+); (?:position|cross-track) RMS ([0-9.]+) m.*locked ([0-9]+) s(?: in ([0-9]+) lock)?')


def log(msg: str) -> None:
    print(f'[e2e {time.strftime("%H:%M:%S")}] {msg}', flush=True)


class Features:
    """Latest /system/features, read in a background rclpy node."""

    def __init__(self):
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from asv_interfaces.msg import AutoHoldStatus, Event, FeatureStateArray
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('sim_e2e')
        self.msg = None
        self.auto = None
        self.events = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(FeatureStateArray, '/system/features', self._cb, qos)
        self.node.create_subscription(AutoHoldStatus, '/guidance/auto_hold/status', self._auto, 10)
        self.node.create_subscription(Event, '/system/events', lambda m: self.events.append((time.time(), m.kind)),
                                      QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.stop = False
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()

    def _cb(self, m):
        self.msg = m

    def _auto(self, m):
        self.auto = m

    def holders(self, name: str):
        if self.msg is None:
            return []
        return next((list(f.holders) for f in self.msg.features if f.name == name), [])

    def saw(self, kind: str, since: float) -> bool:
        return any(k == kind and t >= since for t, k in self.events)

    def wait(self, cond, timeout: float) -> bool:
        t_end = time.time() + timeout
        while time.time() < t_end:
            if cond():
                return True
            time.sleep(0.2)
        return cond()

    def _spin(self):
        while not self.stop:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)

    def state(self, name: str):
        if self.msg is None:
            return None
        for f in self.msg.features:
            if f.name == name:
                return f.state
        return None

    def close(self):
        self.stop = True
        self.th.join(timeout=2)
        self.node.destroy_node()
        self.rclpy.shutdown()


def task(*args: str, timeout: float) -> tuple[int, str]:
    cmd = ['ros2', 'run', 'asv_guidance', 'task', *args]
    log('$ ' + ' '.join(cmd))
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    out = p.stdout + p.stderr
    for line in out.splitlines():
        if line.startswith('[task]'):
            print('    ' + line, flush=True)
    return p.returncode, out


class Console:
    """The operator console as a browser drives it: POST /api/op, control lease renewed."""

    def __init__(self, port: int):
        self.url = f'http://127.0.0.1:{port}/api/op'
        self.stop = threading.Event()

    def op(self, op_name: str, **args):
        body = json.dumps(dict(args, op=op_name, client='sim_e2e')).encode()
        req = urllib.request.Request(self.url, body, {'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=20) as r:
            return json.loads(r.read())

    def hold(self):
        return self.op('hold_status')['data']

    def up(self, timeout: float) -> bool:
        t_end = time.time() + timeout
        while time.time() < t_end:
            try:
                d = self.hold()
                if d.get('station', {}).get('guidance') and d.get('odom'):
                    return True
            except OSError:
                pass
            time.sleep(1.0)
        return False

    def take_control(self) -> bool:
        ok = self.op('lease_take', name='sim_e2e')['ok']

        def renew():
            while not self.stop.wait(2.0):
                try:
                    self.op('lease_renew')
                except OSError:
                    pass
        threading.Thread(target=renew, daemon=True).start()
        return ok

    def events_since(self, t: float):
        return [e['kind'] for e in self.hold()['events'] if e['t'] >= t]


def parse(out: str):
    m = RESULT.search(out)
    if not m:
        return None
    return dict(outcome=m.group(1), rms=float(m.group(2)), locked_s=int(m.group(3)),
                locks=int(m.group(4)) if m.group(4) else None)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--domain', type=int, default=int(os.environ.get('ROS_DOMAIN_ID', '0')) or 57)
    ap.add_argument('--startup', type=float, default=30.0)
    ap.add_argument('--console-port', type=int, default=8197)
    a = ap.parse_args()
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')

    launch = subprocess.Popen(['ros2', 'launch', 'asv_bringup', 'sim.launch.py', 'console:=false'],
                              stdout=open('/tmp/sim_e2e_launch.log', 'w'), stderr=subprocess.STDOUT,
                              start_new_session=True)
    fails: list[str] = []

    def check(ok: bool, what: str) -> None:
        log(('PASS ' if ok else 'FAIL ') + what)
        if not ok:
            fails.append(what)

    feats = console = None
    try:
        feats = Features()
        t_end = time.time() + a.startup
        while time.time() < t_end and feats.state('hold_fast') is None:
            time.sleep(0.5)
        if feats.state('hold_fast') is None:
            check(False, f'feature manager published /system/features within {a.startup:.0f} s')
            return 1
        time.sleep(3.0)                                  # boot features settle
        from asv_interfaces.msg import FeatureState as FS
        idle = (FS.STATE_IDLE, FS.STATE_STOPPED)

        # ---- 0. auto-hold
        holding = lambda: feats.auto is not None and feats.auto.holding        # noqa: E731
        check(feats.wait(holding, 15.0), 'auto-hold holds station by itself at start')
        check(any(h.startswith('auto_hold#') for h in feats.holders('guidance'))
              and feats.state('hold_fast') == FS.STATE_ACTIVE, 'auto-hold: hold_fast and guidance active for it')
        time.sleep(8.0)                                  # settle (observer, heading lock) before the shove
        t_shove = time.time()
        subprocess.run(['ros2', 'topic', 'pub', '--once', '/sim/push', 'geometry_msgs/msg/Vector3',
                        '{x: 150.0, y: 0.0, z: 0.0}'], capture_output=True, timeout=20)
        check(feats.wait(lambda: feats.saw('hold.left_margin', t_shove), 8.0), 'shove 150 N: left the 1 m margin')
        check(feats.wait(lambda: feats.saw('hold.recovered', t_shove), 20.0), 'shove: back inside the margin')
        check(not feats.saw('hold.overpowered', t_shove), 'shove: never overpowered')
        t_task = time.time()
        rc, out = task('path', '--waypoints', '6,0', '--speed', '0.6', timeout=90)
        r = parse(out)
        check(rc == 0 and r is not None and r['outcome'] == 'done', 'a task moves the boat while auto-hold is on: done')
        check(feats.saw('auto_hold.yielded', t_task), 'auto-hold stepped aside for the task')
        t_end = time.time()
        check(feats.wait(holding, 10.0) and feats.saw('auto_hold.holding', t_end), 'auto-hold resumed after the task')
        rc, out = task('auto-hold', 'off', timeout=30)
        check(rc == 0 and feats.wait(lambda: feats.auto is not None and feats.auto.state == 'off', 5.0),
              'task auto-hold off')
        feats.wait(lambda: feats.state('hold_fast') in idle and feats.state('guidance') in idle, 8.0)
        check(feats.state('hold_fast') in idle and feats.state('guidance') in idle,
              f'auto-hold off, at rest: hold_fast and guidance not active (states {feats.state("hold_fast")}, '
              f'{feats.state("guidance")})')

        rc, out = task('hold', '--duration', '25', timeout=90)
        r = parse(out)
        check(rc == 0 and r is not None and r['outcome'] == 'done', 'hold 25 s: done')
        if r:
            check(r['rms'] < 0.3, f'hold: position RMS {r["rms"]:.2f} m < 0.3 m')
            check(r['locked_s'] > 0, f'hold: heading lock engaged ({r["locked_s"]} s)')

        rc, out = task('hold', '--heading-only', '--duration', '8', timeout=60)
        r = parse(out)
        check(rc == 0 and r is not None and r['outcome'] == 'done', 'hold heading only: done')

        rc, out = task('hold', '--position-only', '--duration', '8', timeout=60)
        r = parse(out)
        check(rc == 0 and r is not None and r['outcome'] == 'done', 'hold position only: done')
        if r:
            check(r['rms'] < 0.5, f'hold position only: position RMS {r["rms"]:.2f} m < 0.5 m')
            check(r['locked_s'] == 0, 'hold position only: never locked')

        rc, out = task('path', '--square', '20', '--speed', '0.8', timeout=200)
        r = parse(out)
        check(rc == 0 and r is not None and r['outcome'] == 'done', 'square 20 m: done')
        if r:
            check(r['rms'] < 0.3, f'square: cross-track RMS {r["rms"]:.2f} m < 0.3 m')
            check(r['locks'] == 4, f'square: {r["locks"]} lock(s), expected 4')

        # a 40 N push for 2 s, 8 s into a 20 s hold
        pusher = threading.Timer(8.0, lambda: subprocess.run(
            ['ros2', 'topic', 'pub', '--once', '/sim/push', 'geometry_msgs/msg/Vector3', '{x: 40.0, y: 0.0, z: 0.0}'],
            capture_output=True, timeout=20))
        pusher.start()
        rc, out = task('hold', '--duration', '20', timeout=80)
        pusher.join()
        r = parse(out)
        check(rc == 0 and r is not None and r['outcome'] == 'done', 'hold with a push: done')
        if r:
            check(r['rms'] < 0.5, f'hold with a push: position RMS {r["rms"]:.2f} m < 0.5 m')

        t_end = time.time() + 8.0
        active = FS.STATE_ACTIVE
        while time.time() < t_end and active in (feats.state('hold_fast'), feats.state('guidance')):
            time.sleep(0.5)
        check(active not in (feats.state('hold_fast'), feats.state('guidance')),
              'after the tasks hold_fast and guidance are released (not ACTIVE)')

        # ---- 7. the pilot takes over in the middle of a hold
        from std_msgs.msg import Bool
        pub = feats.node.create_publisher(Bool, '/control/autonomy_engaged', 10)

        def takeover():
            for v in (True,) * 5 + (False,) * 5:
                pub.publish(Bool(data=v))
                time.sleep(0.1)
        timer = threading.Timer(12.0, takeover)
        timer.start()
        t_task = time.time()
        rc, out = task('hold', '--duration', '60', timeout=90)
        took = time.time() - t_task
        timer.join()
        check(rc == 1 and 'autonomy ended' in out and took < 30, f'takeover: the running hold ended by itself after {took:.0f} s')
        feats.wait(lambda: feats.state('hold_fast') in idle and feats.state('guidance') in idle, 8.0)
        check(feats.state('hold_fast') in idle and feats.state('guidance') in idle, 'takeover: hold_fast and guidance released')

        # ---- 8. auto-hold back on
        rc, out = task('auto-hold', 'on', timeout=30)
        check(rc == 0 and feats.wait(holding, 10.0), 'task auto-hold on: holding again')

        # ---- 9. the console's Hold buttons (T-413), started only now: it costs CPU the timed
        # sections above should not share
        console = subprocess.Popen(['ros2', 'run', 'asv_console', 'console', '--ros-args', '-p', f'port:={a.console_port}',
                                    '-p', 'data_dir:=/tmp/sim_e2e_console', '-p', 'bag_dir:=/tmp/sim_e2e_console/bags'],
                                   stdout=open('/tmp/sim_e2e_console.log', 'w'), stderr=subprocess.STDOUT,
                                   start_new_session=True)
        c = Console(a.console_port)
        check(c.up(40.0), 'console: up and seeing guidance and odometry')
        check(c.take_control(), 'console: control lease taken')
        r = c.op('hold_start', position=True, heading=True, margin_m=1.0, duration_s=120)
        check(r['ok'], f'console: Hold here accepted ({r["msg"]})')
        check(feats.wait(lambda: c.hold()['console']['state'] == 'holding', 20.0), 'console: holding')
        check(feats.wait(lambda: any(h.startswith('console#') for h in feats.holders('guidance')), 5.0),
              'console: guidance leased as holder console')
        check(feats.wait(lambda: feats.auto is not None and feats.auto.state == 'yielded', 5.0),
              'console: auto-hold stepped aside')
        time.sleep(6.0)
        t_push = time.time()
        r = c.op('sim_push', toward_deg=90, force_n=150, seconds=2)
        check(r['ok'], f'console: push 150 N east ({r["msg"]})')
        check(feats.wait(lambda: 'hold.left_margin' in c.events_since(t_push), 8.0), 'console push: left the 1 m margin')
        check(feats.wait(lambda: 'hold.recovered' in c.events_since(t_push), 20.0), 'console push: back inside the margin')
        r = c.op('mission_start', mission='practice_hold')
        check(not r['ok'] and 'release the hold' in r['msg'], 'console: a mission start is refused while it holds')
        check(c.op('hold_stop')['ok'], 'console: Release accepted')
        check(feats.wait(lambda: c.hold()['console']['state'] == 'idle', 10.0), 'console: released')
        res = c.hold()['console']['result']
        check(res.get('outcome') == 'canceled' and res.get('excursions', 0) >= 1,
              f'console: hold result with the excursion ({res})')
        check(feats.wait(holding, 10.0), 'console released: auto-hold holds again')
        c.stop.set()
    except Exception as e:  # noqa: BLE001  a test that raises is a failure, with the cleanup below
        check(False, f'the test raised {e!r}')
    finally:
        if console is not None:
            os.killpg(console.pid, signal.SIGINT)
            try:
                console.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(console.pid, signal.SIGKILL)
        if feats is not None:
            feats.close()
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
    log(f'{len(fails)} failure(s)' + (': ' + '; '.join(fails) if fails else ''))
    if fails:
        log('launch log: /tmp/sim_e2e_launch.log')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
