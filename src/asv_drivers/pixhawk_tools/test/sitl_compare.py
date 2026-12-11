#!/usr/bin/env python3
"""Run the probe scenarios against real ArduPilot SITL and print the verdicts next to what
the simulator gives (test_sim_probe.py). Manual, not part of colcon test: SITL takes ~10
minutes to build. How it was run (sandbox, 2026-11-30, Rover 4.7.2):

    ./waf configure --board sitl && ./waf rover
    ardurover --model motorboat -I0 --defaults rover.parm,motorboat.parm   (serial0 on TCP 5760)
    pixhawk_probe --url tcp:127.0.0.1:5760 --transport usb --apply-link-params --reboot --sitl
        (with a baseline whose jetson_ip/pixhawk_ip are 127.0.0.1)
    python3 sitl_compare.py --baseline link_sitl.yaml --tools udpout:127.0.0.1:14560

Each scenario sets parameters over the tools port, runs the probe, then restores them.
"""

import argparse
import json
import os
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pixhawk_tools import probe  # noqa: E402
from pixhawk_tools.mavio import MavIO  # noqa: E402

SCENARIOS = [
    ('linked', {}, {'override handshake': 'PASS', 'override timeout': 'PASS'}),
    ('wrong GCS id', {'MAV_GCS_SYSID': 255}, {'override handshake': 'FAIL', 'param MAV_GCS_SYSID': 'FAIL'}),
    ('override time 0', {'RC_OVERRIDE_TIME': 0}, {'override handshake': 'FAIL', 'hazard RC_OVERRIDE_TIME': 'FAIL'}),
    ('ignore overrides', {'RC_OPTIONS': 32 | 2}, {'override handshake': 'FAIL', 'hazard RC_OPTIONS': 'FAIL'}),
    ('switch on RC16 (SITL RC at 1500 = MIDDLE)', {'RC16_OPTION': 46},
     {'override handshake': 'PASS'}),   # middle = no change; test picks RC15
]


def set_params(url, values):
    io = MavIO(url)
    io.wait_heartbeat(5)
    old, _ = io.get_params(list(values))
    for k, v in values.items():
        io.set_param(k, v)
    io.close()
    return old


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--baseline', required=True)
    ap.add_argument('--tools', default='udpout:127.0.0.1:14560')
    a = ap.parse_args()
    rows = []
    for name, values, expect in SCENARIOS:
        old = set_params(a.tools, values) if values else {}
        time.sleep(0.5)
        out = tempfile.mktemp(suffix='.json')
        probe.main(['--url', a.tools, '--baseline', a.baseline, '--seconds', '3', '--sitl', '--json', out])
        checks = {c['name']: c for c in json.load(open(out))['checks']}
        got = {k: checks.get(k, {}).get('level', '-') for k in expect}
        ok = got == expect
        rows.append((name, ok, got, checks.get('override handshake', {}).get('detail', '')))
        if old:
            set_params(a.tools, old)
    print('\nSITL vs expected (= simulator behaviour)')
    for name, ok, got, detail in rows:
        print('  %-4s %-40s %s' % ('OK' if ok else 'DIFF', name, got))
        if detail:
            print('        ' + detail[:160])
    return 0 if all(r[1] for r in rows) else 1


if __name__ == '__main__':
    sys.exit(main())
