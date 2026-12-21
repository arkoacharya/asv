"""`ros2 run asv_system features ...`: look at and exercise features from a terminal.

    features status                 table of every feature (state, health, holders, reason)
    features hold NAME [NAME ...]   acquire as holder "cli" and keep them until Ctrl+C
    features skill SKILL            what a skill needs, and whether each can run (no ROS)
"""
import argparse
import signal
import sys
import threading
import time

import rclpy
from asv_interfaces.msg import FeatureStateArray
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from ..core.manager import HEALTH_NAMES, STATE_NAMES
from ..core.registry import load
from .feature_client import FeatureClient, FeatureUnavailable
from .feature_manager_node import default_registry
from .qos import FEATURES_QOS, TOPIC_FEATURES


_EXECUTORS = []


def _interrupt(*_):
    raise KeyboardInterrupt


def _spin(node):
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    _EXECUTORS.append((ex, th))
    return ex


def status(node, timeout):
    got = []
    node.create_subscription(FeatureStateArray, TOPIC_FEATURES, got.append, FEATURES_QOS)
    _spin(node)
    t0 = time.monotonic()
    while not got and time.monotonic() - t0 < timeout:
        time.sleep(0.05)
    if not got:
        print(f'no message on {TOPIC_FEATURES} within {timeout:.0f} s: is feature_manager running?')
        return 1
    m = got[-1]
    print(f'profile {m.profile}, {len(m.features)} features')
    print(f'{"feature":26s} {"id":7s} {"state":11s} {"health":8s} {"holders":30s} reason')
    for f in sorted(m.features, key=lambda f: (-f.state, f.name)):
        print(f'{f.name:26s} {f.id:7s} {STATE_NAMES[f.state]:11s} {HEALTH_NAMES[f.health]:8s} '
              f'{",".join(f.holders)[:30]:30s} {f.reason}')
    return 0


def hold(node, names, timeout):
    _spin(node)
    try:
        lease = FeatureClient(node).acquire(names, holder='cli', timeout_s=timeout)
    except FeatureUnavailable as e:
        print(f'refused: {e}')
        return 1
    print(f'lease {lease.id}: active {", ".join(lease.active)}. Ctrl+C releases.')
    try:
        while not lease.lost:
            time.sleep(0.5)
        print(f'lease lost: {lease.lost}')
        return 1
    except KeyboardInterrupt:
        lease.release()
        print('released')
        return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog='features', description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('status').add_argument('--timeout', type=float, default=5.0)
    h = sub.add_parser('hold')
    h.add_argument('names', nargs='+')
    h.add_argument('--timeout', type=float, default=15.0)
    s = sub.add_parser('skill')
    s.add_argument('skill')
    s.add_argument('--profile', default='boat')
    s.add_argument('--registry', default='')
    a = ap.parse_args(argv if argv is not None else sys.argv[1:])
    signal.signal(signal.SIGPIPE, signal.SIG_DFL)                       # `| head` is fine
    signal.signal(signal.SIGTERM, _interrupt)                           # `timeout`/systemd stop: release too
    if a.cmd == 'skill':
        reg = load(a.registry or default_registry())
        sk = reg.skills.get(a.skill)
        if sk is None:
            print(f'unknown skill; known: {", ".join(sorted(reg.skills))}')
            return 1
        req, opt, why = reg.skill_features(a.skill, a.profile)
        print(f'{a.skill} ({sk.id}) {sk.title}')
        print(f'  can run under profile {a.profile}: {"yes" if not why else "no: " + why}')
        closure, why2 = reg.closure(req, a.profile) if not why else ([], why)
        print('  starts: ' + (', '.join(closure) if closure else '-') + (f'   ({why2})' if why2 and not why else ''))
        print('  optional now available: ' + (', '.join(opt) or '-'))
        return 0 if not why else 2
    rclpy.init()
    node = Node('features_cli')
    try:
        return status(node, a.timeout) if a.cmd == 'status' else hold(node, a.names, a.timeout)
    finally:
        for ex, th in _EXECUTORS:       # stop spinning before tearing down (no abort at exit)
            ex.shutdown(timeout_sec=1.0)
            th.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
