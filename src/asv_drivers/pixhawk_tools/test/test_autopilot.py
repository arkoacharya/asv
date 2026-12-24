"""The Vehicle panel's autopilot link (T-414) against the simulator: read the mapping, apply a
configuration (write, reboot, read back), motor tests (which output moves, stop, refusals),
live sticks. Each ArduPilot behaviour the simulator models was seen on Rover 4.7.3 SITL first
(test/sitl_vehicle.py). Needs pymavlink (skipped without it)."""

import json
import os
import socket
import subprocess
import sys
import time

import pytest

pytest.importorskip('pymavlink')

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
SRC = os.path.abspath(os.path.join(PKG, '..', '..'))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(SRC, 'asv_common'))

from asv_common import vehicle as V  # noqa: E402
from pixhawk_tools.autopilot import AutopilotLink, candidates  # noqa: E402


def free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


@pytest.fixture
def sim(tmp_path):
    port = free_port()
    rc = tmp_path / 'rc.json'
    rc.write_text(json.dumps({'1': 1500, '3': 1500, '4': 1500, '5': 1000, '6': 1900}))
    cmd = [sys.executable, '-m', 'pixhawk_tools.sim', '--usb', str(port), '--quiet', '--state', str(tmp_path / 's.json'),
           '--rc-file', str(rc), '--param', 'SERVO1_FUNCTION=26', '--param', 'SERVO2_FUNCTION=0',
           '--param', 'SERVO3_FUNCTION=0', '--param', 'SERVO4_FUNCTION=0', '--param', 'RC6_OPTION=46']
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([PKG, os.path.join(SRC, 'asv_common'), os.environ.get('PYTHONPATH', '')]))
    proc = subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    time.sleep(1.2)
    link = AutopilotLink('tcp:127.0.0.1:%d' % port, connect_s=3.0).start()
    end = time.time() + 10
    while time.time() < end and not link.status().get('connected'):
        time.sleep(0.1)
    assert link.status().get('connected'), link.status()
    yield link, rc
    link.close()
    proc.terminate()
    try:
        proc.wait(5)
    except subprocess.TimeoutExpired:
        proc.kill()


def read_all(link, cfg):
    values, refused = link.read_params(V.params_to_read())
    assert not refused, refused
    more, refused = link.read_params(V.params_to_read(cfg, values))
    assert not refused, refused
    values.update(more)
    return values


def wait_for(fn, t=5.0):
    end = time.time() + t
    while time.time() < end:
        v = fn()
        if v:
            return v
        time.sleep(0.05)
    return fn()


def test_candidates():
    assert candidates('/dev/ttyACM0,57600') == [('usb', '/dev/ttyACM0', 57600)]
    assert candidates('tcp:127.0.0.1:5760')[0][0] == 'url'
    auto = candidates('auto')
    assert auto[0][0] == 'mavros' and auto[0][1].startswith('udpout:127.0.0.1:')


def test_read_apply_reboot_read_back(sim):
    link, _ = sim
    cfg = V.builtin_default()
    values = read_all(link, cfg)
    plan = V.plan(cfg, values)
    names = set(plan.changed())
    # this factory-like Pixhawk: Motor1-4 on nothing, GroundSteering on output 1, frame type 0
    assert {'SERVO3_FUNCTION', 'SERVO6_FUNCTION', 'SERVO1_FUNCTION', 'PILOT_STEER_TYPE'} <= names   # FRAME_TYPE: the simulator's factory has 2 since T-203
    results = link.write_params([(w.name, w.new) for w in plan.writes])
    assert all(got is not None and abs(got - want) < 1e-3 for _, want, got in results), results
    ok, msg = link.reboot(wait_s=20)
    assert ok, msg
    assert wait_for(lambda: link.status().get('connected'))
    back = read_all(link, cfg)
    assert V.plan(cfg, back).matches


def test_motor_test_moves_the_right_output_and_stops(sim):
    link, _ = sim
    cfg = V.builtin_default()
    values = read_all(link, cfg)
    link.write_params([(w.name, w.new) for w in V.plan(cfg, values).writes])
    ok, msg = link.motor_test(V.MOTOR_OF['rear_left'], 10, 1.0)          # rear left = Motor3 = output 5
    assert ok, msg
    out = wait_for(lambda: (link.status().get('servo') or {}).get('values', [0] * 16)[4] == 1540)
    assert out, link.status().get('servo')
    assert link.status()['servo']['values'][2:6] == [1500, 1500, 1540, 1500]
    assert wait_for(lambda: link.status()['armed'], 1.5)                   # the test armed it (1 Hz heartbeat)
    assert wait_for(lambda: not link.status()['armed'], 3.0)               # the autopilot's own timeout
    # a long test stopped early
    assert link.motor_test(1, 10, 5.0)[0]
    assert wait_for(lambda: link.status()['servo']['values'][2] == 1540)
    ok, msg = link.motor_stop(1)
    assert ok, msg
    assert wait_for(lambda: link.status()['servo']['values'][2] == 1500, 1.5)
    # a reversed output spins the other way
    link.write_params([('SERVO5_REVERSED', 1)])
    assert link.motor_test(3, 10, 0.6)[0]
    assert wait_for(lambda: link.status()['servo']['values'][4] == 1460)


def test_motor_test_refusals_carry_the_reason(sim):
    link, _ = sim
    ok, msg = link.motor_test(9, 10, 1.0)
    assert not ok and 'invalid motor' in msg
    ok, msg = link.motor_test(1, 150, 1.0)
    assert not ok and 'too high' in msg


def test_live_sticks(sim):
    link, rc = sim
    assert wait_for(lambda: (link.status().get('rc') or {}).get('values', [0])[5] == 1900)
    rc.write_text(json.dumps({'1': 1800, '3': 1500, '4': 1500, '5': 1000, '6': 1000}))
    assert wait_for(lambda: link.status()['rc']['values'][0] == 1800 and link.status()['rc']['values'][5] == 1000)
