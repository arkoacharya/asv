#!/usr/bin/env python3
"""Position and heading sources end to end (T-301): the real VN-200 and UM982 drivers on their protocol
simulators, and the navigation node, started with the launch files the boat uses.

  1. both from the VN-200 by default; /odometry/local near 50 Hz
  2. `ros2 param set` moves position, then heading, to the UM982 and back, one without the other
  3. the VN-200 goes silent (simulator stopped): both on the UM982 within the 1 s timeout + 0.5 s, a WARN
     each, no step in /odometry/local; it comes back: used again only after 5 s healthy, once
  4. the UM982 is selected and goes silent: back on the VN-200, and the other way round
  5. everything silent: LOST and /odometry/local stops

The two simulators move differently, so the sources drift metres and tens of degrees apart: a harder
hand-over than any on the boat. Run from a built and sourced workspace:

    python3 src/asv_bringup/test/sim_sources.py          # exit 0 = all passed
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import threading
import time

fails = []


def check(ok, text):
    print(('  PASS  ' if ok else '  FAIL  ') + text, flush=True)
    if not ok:
        fails.append(text)


class Watch:

    def __init__(self):
        import rclpy
        from asv_interfaces.msg import Event, NavigationStatus
        from asv_system.ros.qos import EVENTS_QOS, TOPIC_EVENTS
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        rclpy.init()
        self.node = n = rclpy.create_node('sim_sources')
        self.nav, self.odom, self.warn = [], [], []
        n.create_subscription(NavigationStatus, '/localization/navigation', lambda m: self.nav.append((time.monotonic(), m)), 10)
        n.create_subscription(Odometry, '/odometry/local', self._odom, QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
        n.create_subscription(Event, TOPIC_EVENTS, lambda m: m.severity == Event.WARN and self.warn.append(m.message), EVENTS_QOS)
        threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    def _odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, 2 * math.atan2(q.z, q.w),
                          m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z))

    def until(self, cond, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.nav and cond(self.nav[-1][1]):
                return time.monotonic() - t0
            time.sleep(0.01)
        return None

    def steps(self, since):
        """Largest move between two odometry samples beyond what the speed explains [m, deg]."""
        o, dp, dh = self.odom[since:], 0.0, 0.0
        for a, b in zip(o, o[1:]):
            dt = b[0] - a[0]
            if not 0 < dt < 0.2:
                continue
            yaw = a[3] + 0.5 * a[6] * dt
            vx, vy = (a[4] + b[4]) / 2, (a[5] + b[5]) / 2
            ex = b[1] - a[1] - (math.cos(yaw) * vx - math.sin(yaw) * vy) * dt
            ey = b[2] - a[2] - (math.sin(yaw) * vx + math.cos(yaw) * vy) * dt
            dp = max(dp, math.hypot(ex, ey))
            dh = max(dh, abs((b[3] - a[3] - (a[6] + b[6]) / 2 * dt + math.pi) % (2 * math.pi) - math.pi))
        return dp, math.degrees(dh)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--domain', type=int, default=62)
    a = ap.parse_args()
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    procs = {}

    def launch(name, *args):
        procs[name] = subprocess.Popen(['ros2', 'launch', 'asv_bringup', name + '.launch.py', *args], start_new_session=True,
                                       stdout=open(f'/tmp/sim_sources_{name}.log', 'w'), stderr=subprocess.STDOUT)

    def sim_signal(script, sig):
        """Pause or resume one simulator of this run: the cable is still in, the sensor says nothing."""
        ses = {os.getsid(p.pid) for p in procs.values() if p.poll() is None}
        n = 0
        for pid in filter(str.isdigit, os.listdir('/proc')):
            try:
                cmd = open(f'/proc/{pid}/cmdline').read()
                if script in cmd and os.getsid(int(pid)) in ses:
                    os.kill(int(pid), sig)
                    n += 1
            except OSError:
                pass
        assert n, f'{script} is not running'

    def param(name, value):
        for _ in range(4):                    # the first ros2 call only starts its discovery daemon
            r = subprocess.run(['ros2', 'param', 'set', '/localization/navigation', name, value], capture_output=True, text=True, timeout=30)
            out = (r.stdout + r.stderr).strip()
            if 'not found' not in out:
                break
        return out

    try:
        launch('localization')
        launch('vn200', 'sim:=true')
        launch('um982', 'sim:=true', 'description:=false')
        w = Watch()
        param('max_gyro_disagreement_deg', '90.0')      # two simulators, two motions, one gyro
        print('1. defaults')
        dt = w.until(lambda m: m.position_source == m.heading_source == 'vn200' and m.position_ok and m.heading_ok, 60)
        check(dt is not None, f'position and heading from the VN-200 (after {dt or 60:.0f} s)')
        ok = w.until(lambda m: all(s.quality == 2 for s in list(m.position_sources) + list(m.heading_sources)), 60)
        check(ok is not None, 'both sensors GOOD for both quantities')
        time.sleep(6)
        n, t = len(w.odom), time.monotonic()
        time.sleep(4)
        hz = (len(w.odom) - n) / (time.monotonic() - t)
        check(45 < hz < 55, f'/odometry/local at {hz:.1f} Hz')
        dp, dh = w.steps(n)
        print(f'        for comparison, largest step while nothing changes: {dp * 100:.1f} cm, {dh:.2f} deg')

        print('2. changing the sources by parameter')
        n = len(w.odom)
        out = param('position_source', 'um982')
        dt = w.until(lambda m: m.position_source == 'um982', 3)
        check(dt is not None and w.nav[-1][1].heading_source == 'vn200', f'position on the UM982, heading still VN-200 ("{out}")')
        param('heading_source', 'um982')
        check(w.until(lambda m: m.heading_source == 'um982', 3) is not None, 'heading on the UM982')
        out = param('heading_source', 'compass')
        check('not one of' in out, f'a wrong name is refused ("{out}")')
        param('position_source', 'vn200')
        param('heading_source', 'vn200')
        check(w.until(lambda m: m.position_source == m.heading_source == 'vn200', 3) is not None, 'both back on the VN-200')
        time.sleep(1)
        d = next(m for _, m in reversed(w.nav) if math.isfinite(m.position_difference_m) and math.isfinite(m.heading_difference_deg))
        dp, dh = w.steps(n)
        check(dp < 0.12 and dh < 1.5, f'largest step {dp * 100:.1f} cm, {dh:.2f} deg while the sensors were '
              f'{d.position_difference_m:.1f} m and {d.heading_difference_deg:.0f} deg apart')

        print('3. the VN-200 goes silent and comes back')
        n, k, j = len(w.odom), len(w.warn), len(w.nav)
        sim_signal('vn200_sim.py', signal.SIGSTOP)
        dt = w.until(lambda m: m.position_source == m.heading_source == 'um982', 5)
        check(dt is not None and dt < 1.6, f'both on the UM982 after {dt or 9:.2f} s')
        time.sleep(3)
        for line in w.warn[k:]:
            print('        WARN ' + line)
        check(len(w.warn) - k >= 2, 'a WARN for each')
        dp, dh = w.steps(n)
        check(dp < 0.12 and dh < 1.5, f'largest step {dp * 100:.1f} cm, {dh:.2f} deg')
        n = len(w.odom)
        sim_signal('vn200_sim.py', signal.SIGCONT)
        good = w.until(lambda m: m.position_sources[0].quality == 2 and m.heading_sources[0].quality == 2, 30)
        dt = w.until(lambda m: m.position_source == m.heading_source == 'vn200', 40)
        check(good is not None and dt is not None and dt > 4.5, f'back on the VN-200 {dt or 0:.1f} s after it was healthy again')
        time.sleep(3)
        for q in ('position_source', 'heading_source'):
            seq = [getattr(m, q) for _, m in w.nav[j:]]
            ch = sum(x != y for x, y in zip(seq, seq[1:]))
            check(ch == 2, f'{q}: {ch} changes, no flipping')
        dp, dh = w.steps(n)
        check(dp < 0.12 and dh < 1.5, f'largest step {dp * 100:.1f} cm, {dh:.2f} deg')

        print('4. the UM982 selected, then silent')
        param('position_source', 'um982')
        param('heading_source', 'um982')
        w.until(lambda m: m.position_source == m.heading_source == 'um982', 5)
        sim_signal('um982_sim.py', signal.SIGSTOP)
        dt = w.until(lambda m: m.position_source == m.heading_source == 'vn200' and m.position_fallback, 5)
        check(dt is not None and dt < 1.6, f'both on the VN-200 after {dt or 9:.2f} s')

        print('5. nothing left')
        sim_signal('vn200_sim.py', signal.SIGSTOP)
        dt = w.until(lambda m: m.level == m.LOST and not m.position_ok, 8)
        time.sleep(0.3)
        n = len(w.odom)
        time.sleep(1)
        check(dt is not None and len(w.odom) == n, f'LOST after {dt or 9:.1f} s and /odometry/local silent')
    finally:
        for p in procs.values():
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGCONT)
                os.killpg(p.pid, signal.SIGINT)
        time.sleep(2)
        for p in procs.values():
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    print('RESULT: ' + ('PASS' if not fails else f'FAIL ({len(fails)})'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
