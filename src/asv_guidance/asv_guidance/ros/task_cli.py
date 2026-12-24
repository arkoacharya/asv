"""`ros2 run asv_guidance task ...`: run a hold or a path as a task would (D-022).

The tool is a task: it leases the features its skill needs (registry `skills:`), which makes
the feature manager activate them (controller, reference generator and what they need), sends
the goal, prints progress and every heading-lock change, and releases everything at the end or
on Ctrl+C, after which the features go idle again.

    task hold [--duration 60] [--margin 1.0] [--stiff] [--no-lock] [--position-only | --heading-only]
    task path --square 20 [--laps 1] [--speed 0.8] [--no-lock] [--hold-at-end]   skill transit
    task path --waypoints "10,0;10,10" [--absolute]                         (odom frame; default relative to the boat)
    task auto-hold status | on | off      hold station by itself whenever no task moves the boat (T-412)
"""
import argparse
import math
import signal
import sys
import threading
import time

import rclpy
from asv_interfaces.action import FollowPath, HoldPosition
from asv_interfaces.msg import FeatureStateArray
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from asv_system.core.registry import load
from asv_system.ros.feature_client import FeatureClient, FeatureUnavailable
from asv_system.ros.feature_manager_node import default_registry
from asv_system.ros.qos import FEATURES_QOS, TOPIC_FEATURES

LOCK = ('UNLOCKED', 'LOCKED', 'TURNING')


def _interrupt(*_):
    raise KeyboardInterrupt


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _auto_hold(node, action: str) -> int:
    """task auto-hold status | on | off: the manual switch of /guidance/auto_hold (T-412)."""
    from asv_interfaces.msg import AutoHoldStatus
    from std_srvs.srv import SetBool
    if action in ('on', 'off'):
        cli = node.create_client(SetBool, '/guidance/auto_hold/enable')
        if not cli.wait_for_service(timeout_sec=5.0):
            print('[task] /guidance/auto_hold not running (control.launch.py starts it)')
            return 2
        fut = cli.call_async(SetBool.Request(data=action == 'on'))
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 5:
            time.sleep(0.05)
        if not fut.done() or not fut.result().success:
            print('[task] auto-hold did not answer')
            return 1
        print(f'[task] {fut.result().message}')
        node.destroy_client(cli)
        time.sleep(1.0)                                   # let it decide once before showing the state
    got = {}
    sub = node.create_subscription(AutoHoldStatus, '/guidance/auto_hold/status', lambda m: got.__setitem__('s', m), 10)
    t0 = time.monotonic()
    while 's' not in got and time.monotonic() - t0 < 5:
        time.sleep(0.05)
    node.destroy_subscription(sub)                        # before the executor shuts down (no stray futures)
    if 's' not in got:
        print('[task] no /guidance/auto_hold/status (is it running and active?)')
        return 2
    m = got['s']
    print(f'[task] auto-hold {"enabled" if m.enabled else "disabled"}, '
          f'{"engaged" if m.engaged else "not engaged"}: {m.state} ({m.reason})')
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog='task', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    h = sub.add_parser('hold')
    h.add_argument('--duration', type=float, default=0.0, help='seconds, 0 = until Ctrl+C')
    h.add_argument('--stiff', action='store_true', help='wave filter bypassed (precision)')
    h.add_argument('--no-lock', action='store_true')
    h.add_argument('--margin', type=float, default=0.0, help='radius to stay inside [m], 0 = default (1.0)')
    only = h.add_mutually_exclusive_group()
    only.add_argument('--position-only', action='store_true', help='hold position, let the bow swing')
    only.add_argument('--heading-only', action='store_true', help='hold heading, let the boat drift')
    ah = sub.add_parser('auto-hold', help='hold station whenever no task moves the boat (T-412)')
    ah.add_argument('action', choices=['status', 'on', 'off'])
    p = sub.add_parser('path')
    p.add_argument('--square', type=float, default=0.0, help='side [m], first leg along the current heading')
    p.add_argument('--laps', type=int, default=1)
    p.add_argument('--waypoints', default='', help='"x,y;x,y" (relative to the boat unless --absolute)')
    p.add_argument('--absolute', action='store_true')
    p.add_argument('--speed', type=float, default=0.0)
    p.add_argument('--no-lock', action='store_true')
    p.add_argument('--hold-at-end', action='store_true')
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])
    signal.signal(signal.SIGTERM, _interrupt)

    rclpy.init()
    node = Node('task_cli')
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    got = {}
    node.create_subscription(Odometry, '/odometry/local', lambda m: got.__setitem__('odom', m),
                             QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(FeatureStateArray, TOPIC_FEATURES, lambda m: got.__setitem__('profile', m.profile),
                             FEATURES_QOS)
    rc = 0
    lease = None
    goal = None
    if a.cmd == 'auto-hold':
        try:
            return _auto_hold(node, a.action)
        finally:
            ex.shutdown(timeout_sec=1.0)
            th.join(timeout=2.0)
            node.destroy_node()
            rclpy.try_shutdown()
    try:
        t0 = time.monotonic()
        while 'profile' not in got and time.monotonic() - t0 < 5:
            time.sleep(0.05)
        profile = got.get('profile', 'boat')
        skill = 'station_keep' if a.cmd == 'hold' else 'transit'
        client = FeatureClient(node, registry=load(default_registry()))
        print(f'[task] skill {skill}: asking the feature manager (profile {profile}) ...')
        with client.use_skill(skill, profile=profile, timeout_s=15.0) as lease:
            print(f'[task] active for this task: {", ".join(lease.active)}')
            t0 = time.monotonic()
            while 'odom' not in got and time.monotonic() - t0 < 5:
                time.sleep(0.05)
            if 'odom' not in got:
                print('[task] no /odometry/local: is localization (or the boat simulator) running?')
                return 2
            od = got['odom']
            x0, y0, psi0 = od.pose.pose.position.x, od.pose.pose.position.y, yaw_of(od.pose.pose.orientation)
            if a.cmd == 'hold':
                ac = ActionClient(node, HoldPosition, '/guidance/hold')
                g = HoldPosition.Goal(use_current=True, hold_position=not a.heading_only,
                                      hold_heading=not a.position_only, heading_lock=not a.no_lock,
                                      duration_s=a.duration, wave_filter=1 if a.stiff else 0, margin_m=a.margin)
            else:
                ac = ActionClient(node, FollowPath, '/guidance/follow_path')
                if a.square > 0:
                    c, s = math.cos(psi0), math.sin(psi0)
                    corners = [(a.square, 0), (a.square, a.square), (0, a.square), (0, 0)] * a.laps
                    pts = [(x0 + c * u - s * v, y0 + s * u + c * v) for u, v in corners]
                elif a.waypoints:
                    raw = [tuple(float(v) for v in w.split(',')) for w in a.waypoints.split(';') if w.strip()]
                    pts = raw if a.absolute else [(x0 + u, y0 + v) for u, v in raw]
                else:
                    print('[task] path needs --square or --waypoints')
                    return 2
                g = FollowPath.Goal(waypoints=[Point(x=float(x), y=float(y)) for x, y in pts], speed=a.speed,
                                    heading_lock=not a.no_lock, final_heading=float('nan'),
                                    hold_at_end=a.hold_at_end)
            if not ac.wait_for_server(timeout_sec=5.0):
                print('[task] guidance action server not available')
                return 2
            last = {'lock': None, 'margin': None}

            def fb(msg):
                f = msg.feedback
                lk = getattr(f, 'heading_lock', None)
                if lk is None:
                    lk = 1 if f.heading_locked else 0
                if lk != last['lock']:
                    last['lock'] = lk
                    print(f'[task] heading {LOCK[lk]}', flush=True)
                if hasattr(f, 'inside_margin'):
                    m = 'overpowered' if f.overpowered else ('inside' if f.inside_margin else 'outside, recovering')
                    if m != last['margin']:
                        if last['margin'] is not None or m != 'inside':
                            print(f'[task] margin: {m} ({f.position_error:.2f} m)', flush=True)
                        last['margin'] = m
            fut = ac.send_goal_async(g, feedback_callback=fb)
            while not fut.done():
                time.sleep(0.05)
            goal = fut.result()
            if not goal.accepted:
                print('[task] goal rejected (see /system/events)')
                return 1
            print('[task] goal accepted; Ctrl+C stops')
            res_fut = goal.get_result_async()
            while not res_fut.done():
                if lease.lost:
                    print(f'[task] lease lost: {lease.lost}')
                    rc = 1
                    break
                time.sleep(0.1)
            if res_fut.done():
                r = res_fut.result().result
                print(f'[task] result: {r.message}; ' + (
                    f'position RMS {r.position_rms:.2f} m, heading RMS {math.degrees(r.heading_rms):.1f} deg, '
                    f'locked {r.time_locked_s:.0f} s, farthest {r.max_excursion:.2f} m, '
                    f'{r.excursions} excursion(s), {r.time_outside_s:.0f} s outside' if a.cmd == 'hold' else
                    f'cross-track RMS {r.cross_track_rms:.2f} m, heading RMS {math.degrees(r.heading_rms):.1f} deg, '
                    f'{r.time_s:.0f} s, locked {r.time_locked_s:.0f} s in {r.locks} lock(s)'))
                if r.message != 'done':
                    rc = 1
    except FeatureUnavailable as e:
        print(f'[task] refused: {e}')
        rc = 1
    except KeyboardInterrupt:
        if goal is not None:
            goal.cancel_goal_async()
            time.sleep(0.5)
        print('[task] stopped; features released')
    finally:
        ex.shutdown(timeout_sec=1.0)
        th.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
