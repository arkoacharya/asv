"""Vehicle panel (T-414): the core runner on the simulated Pixhawk (a hull wired wrong on
purpose), then the console operations with their authority classes and guards."""
import os
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, '..', 'asv_common'))

from asv_console.core import vehicle as veh  # noqa: E402
from asv_console.core.sim_vehicle import SimAutopilot  # noqa: E402
from asv_common import vehicle as V  # noqa: E402

FREE = {'autonomous': False, 'competition': False, 'holding': False, 'movers': [], 'mission_state': 'IDLE',
        'gate_active': False}


def wait_job(vs, t=20.0):
    end = time.time() + t
    while time.time() < end:
        if not vs.job.get('running'):
            return vs.job
        time.sleep(0.02)
    raise AssertionError('job still running: %s' % vs.job)


def until(fn, t=5.0, tick=None):
    end = time.time() + t
    while time.time() < end:
        if tick:
            tick()
        if fn():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def panel(tmp_path):
    ap = SimAutopilot(reboot_s=0.2, latency_s=0.0)
    vs = veh.VehicleSetup(lambda: ap, str(tmp_path / 'vehicle'), spin_default_s=0.6, spin_max_s=5.0)
    vs.limits['s_min'] = 0.2
    ok, why = vs.watch(FREE)
    assert ok, why
    yield vs, ap
    vs.shutdown()


def spin_and_answer(vs, ap, corner, seconds=0.3):
    """Spin, let it end, answer with what the simulated hull shows."""
    ok, msg = vs.spin_start(FREE, corner, 10, seconds)
    assert ok, msg
    job = wait_job(vs)
    assert job['ok'], job
    seen = []
    until(lambda: (seen.extend(ap.hull_view()['spinning']) or bool(seen)), 2.0, lambda: vs.tick(FREE))
    assert until(lambda: vs.pending is not None, 3.0, lambda: vs.tick(FREE))
    s = seen[0] if seen else {'corner': 'none', 'push': 'unknown'}
    time.sleep(veh.SPIN_GAP_S)
    return vs.observe(s['corner'], s['push'] if s['corner'] != 'none' else 'unknown')


def test_read_then_apply_then_fix_the_miswired_hull(panel, tmp_path):
    vs, ap = panel
    assert vs.read(FREE)[0]
    job = wait_job(vs)
    assert job['ok'] is True, job
    assert not vs.pixhawk['matches_active']            # the boat's PILOT_STEER_TYPE is still 0
    assert vs.pixhawk['plan_active'].changed() == ['PILOT_STEER_TYPE']
    assert not vs.apply(FREE, power_off=False)[0]       # the operator must say thruster power is off
    assert vs.apply(FREE, power_off=True)[0]
    job = wait_job(vs)
    assert job['ok'], job
    assert ap.params['PILOT_STEER_TYPE'] == 3
    assert os.path.exists(V.active_path(vs.dir)) and vs.active.applied['changes'] == ['PILOT_STEER_TYPE']
    assert vs.pixhawk['matches_active']

    # spins need the "clear" tick
    assert 'thrusters clear' in vs.spin_start(FREE, 'front_right', 10, 0.3)[1]
    vs.clear(True)
    answers = [spin_and_answer(vs, ap, c) for c in V.CORNERS]
    assert all(ok for ok, _ in answers), answers
    assert 'confirmed' in answers[1][1]                 # rear right is wired right: confirmed at once
    assert vs.active.thrusters['rear_right'].verified and not vs.active.thrusters['front_right'].verified
    sol = vs.solution()
    assert sol.complete and not sol.all_match
    assert vs.use_fix()[0]
    assert {c: (t.output, t.reversed) for c, t in vs.draft.thrusters.items()} == {
        'front_right': (6, False), 'rear_right': (4, False), 'rear_left': (5, True), 'front_left': (3, False)}
    assert vs.apply(FREE, power_off=True)[0]
    assert wait_job(vs)['ok']
    assert vs.active.thrusters['rear_right'].verified       # its output and direction did not change
    assert not vs.active.thrusters['front_right'].verified  # moved: must be confirmed again
    assert vs.obs == {}                                     # the mapping under test changed
    answers = [spin_and_answer(vs, ap, c) for c in V.CORNERS]
    assert all('confirmed' in m for _, m in answers), answers
    assert all(t.verified for t in vs.active.thrusters.values())
    saved, _ = V.load(V.active_path(vs.dir))
    assert all(t.verified for t in saved.thrusters.values())
    assert any(i['kind'] == 'history' for i in vs.saved())


def test_spin_guards(panel):
    vs, ap = panel
    vs.read(FREE)
    wait_job(vs)
    vs.clear(True)
    for ctx, needle in (({'competition': True}, 'competition mode'), ({'holding': True}, 'holding'),
                        ({'movers': ['pass_gates']}, 'pass_gates'), ({'mission_state': 'RUNNING'}, 'mission'),
                        ({'gate_active': True}, 'gate'), ({'autonomous': True, 'why': 'mission x'}, 'autonomous')):
        ok, msg = vs.spin_start(dict(FREE, **ctx), 'front_right', 10, 0.5)
        assert not ok and needle in msg, (ctx, msg)
    assert 'allowed' in vs.spin_start(FREE, 'front_right', 50, 0.5)[1]
    assert 'allowed' in vs.spin_start(FREE, 'front_right', 10, 9.0)[1]
    assert vs.spin_start(FREE, 'front_right', 10, 2.0)[0]
    wait_job(vs)
    ok, msg = vs.spin_start(FREE, 'rear_left', 10, 0.5)
    assert not ok and 'running' in msg                    # one at a time
    assert 'a spin is running' in vs.apply(FREE, True)[1]
    ok, msg = vs.spin_stop()
    assert ok, msg
    assert until(lambda: ap.hull_view()['spinning'] == [], 1.0)
    assert until(lambda: vs.pending is not None, 1.0, lambda: vs.tick(FREE))
    assert 'say what the last spin did' in vs.spin_start(FREE, 'rear_left', 10, 0.5)[1]
    assert vs.observe('skip', 'unknown')[0]


def test_armed_pixhawk_refuses_spin_and_apply(panel):
    vs, ap = panel
    vs.read(FREE)
    wait_job(vs)
    vs.clear(True)
    ap.armed = True                                        # a pilot armed it with the switch
    assert 'ARMED' in vs.spin_start(FREE, 'front_right', 10, 0.5)[1]
    assert 'ARMED' in vs.apply(FREE, True)[1]


def test_overlapping_spin_would_run_both_motors_so_the_gap_is_enforced(panel):
    vs, ap = panel
    vs.read(FREE)
    wait_job(vs)
    vs.clear(True)
    assert vs.spin_start(FREE, 'front_right', 10, 0.3)[0]
    wait_job(vs)
    until(lambda: vs.pending is not None, 2.0, lambda: vs.tick(FREE))
    vs.observe('skip', 'unknown')
    ok, msg = vs.spin_start(FREE, 'rear_right', 10, 0.3)
    assert not ok and 'still ending' in msg
    # what the gap prevents (ArduPilot [SITL]): a second test while one runs keeps the first running
    ap.motor_test(1, 10, 1.0)
    ap.motor_test(2, 10, 1.0)
    assert {s['output'] for s in ap.hull_view()['spinning']} == {3, 4}
    ap.motor_stop(2)


def test_detect_sticks_and_switches(panel):
    vs, ap = panel
    assert vs.detect_start('lateral')[0]
    ap.set_rc(4, 1100)                                     # pushed right, PWM went down
    assert until(lambda: vs.detect.get('state') == 'done', 3.0, lambda: vs.tick(FREE))
    assert vs.draft.rc['lateral'].channel == 4 and vs.draft.rc['lateral'].reversed is True
    ap.set_rc(4, 1500)
    assert vs.detect_start('steering')[0]
    ap.set_rc(2, 1900)                                     # the turn stick is really on channel 2
    assert until(lambda: vs.detect.get('state') == 'done', 3.0, lambda: vs.tick(FREE))
    assert vs.draft.rc['steering'].channel == 2 and vs.draft.rc['steering'].reversed is False
    assert 'takes channel' not in vs.detect['changed']     # 2 was free (pitch is not a function)
    ap.set_rc(2, 1500)
    assert vs.detect_start('takeover')[0]
    ap.set_rc(6, 1000)                                     # flipped to the JETSON side, reads LOW
    assert until(lambda: vs.detect.get('state') == 'done', 3.0, lambda: vs.tick(FREE))
    assert vs.detect['channel'] == 6 and 'ON THE TRANSMITTER' in vs.detect['text']
    assert vs.draft.rc['takeover'].reversed is False       # never reversed on the Pixhawk


def test_edit_swaps_and_refusals(panel):
    vs, _ = panel
    ok, msg = vs.edit('thruster.front_left.output', 3)
    assert ok and 'front right takes output 6' in msg
    assert vs.draft.thrusters['front_right'].output == 6
    ok, msg = vs.edit('rc.takeover.channel', 3)
    assert ok and 'Forward / back takes channel 6' in msg
    ok, msg = vs.edit('rc.arm.reversed', True)
    assert not ok and 'transmitter' in msg
    assert not vs.edit('thruster.front_left.output', 0)[0]
    assert not vs.edit('rc.throttle.channel', 0)[0]
    assert vs.edit('rc.mode.channel', 0)[0]
    assert not vs.edit('colour', 'red')[0]
    assert vs.revert()[0] and vs.draft.rc['mode'].channel == vs.active.rc['mode'].channel


def test_files(panel):
    vs, _ = panel
    vs.edit('thruster.front_left.label', 'T4')
    assert vs.save('bench wiring')[0]
    assert not vs.save('bench wiring')[0]
    assert vs.save('bench wiring', overwrite=True)[0]
    assert not vs.save('../etc/passwd')[0]
    vs.edit('thruster.front_left.label', 'X')
    assert vs.load('bench wiring')[0] and vs.draft.thrusters['front_left'].label == 'T4'
    assert vs.reset()[0] and vs.draft.thrusters['front_left'].output == 6
    assert [i['name'] for i in vs.saved() if i['kind'] == 'saved'] == ['bench wiring']
    assert vs.delete('bench wiring')[0] and not vs.load('bench wiring')[0]


def test_link_closes_when_unwatched_and_during_autonomy(panel, monkeypatch):
    vs, ap = panel
    assert vs.port is not None
    ok, why = vs.watch(dict(FREE, autonomous=True, why='mission m'))
    assert not ok and 'autonomous' in why and vs.port is None
    vs.watch(FREE)
    monkeypatch.setattr(veh, 'WATCH_S', 0.05)
    vs.watch(FREE)
    time.sleep(0.1)
    vs.tick(FREE)
    assert vs.port is None


# ---------------------------------------------------------------- through the console's operations
@pytest.fixture
def app(tmp_path):
    from asv_console.core.app import App
    from asv_console.core.sim import SimBackend
    from asv_console.sim_main import web_dir
    a = App({'data_dir': str(tmp_path / 'c'), 'vehicle_dir': str(tmp_path / 'v'), 'bag_dir': str(tmp_path / 'b'),
             'video_dir': str(tmp_path / 'vid')}, SimBackend(), web_dir())
    a.backend.vehicle_port().reboot_s = 0.2
    a.start()
    yield a
    a.stop()


def test_ops_classes_and_guards(app):
    assert app.handle_op('vehicle_watch', {}, 'c1')[0]                     # anyone may watch
    ok, msg, _ = app.handle_op('vehicle_read', {}, 'c1')
    assert not ok and 'take control' in msg
    assert app.handle_op('lease_take', {'name': 'apon'}, 'c1')[0]
    assert app.handle_op('vehicle_read', {}, 'c1')[0]
    wait_job(app.vehicle)
    ok, msg, frame = app.handle_op('vehicle_status', {}, 'c2')
    assert ok and frame['pixhawk'] and frame['draft']['motor'] == {'front_right': 1, 'rear_right': 2, 'rear_left': 3,
                                                                   'front_left': 4}
    assert frame['live']['functions']['takeover']['meaning'] == 'JETSON side'
    assert not app.handle_op('vehicle_edit', {'path': 'thruster.front_left.output', 'value': 3}, 'c2')[0]   # no lease
    assert app.handle_op('vehicle_edit', {'path': 'thruster.front_left.output', 'value': 3}, 'c1')[0]
    assert app.handle_op('competition_mode', {'on': True}, 'c1')[0]
    ok, msg, _ = app.handle_op('vehicle_spin', {'corner': 'front_right'}, 'c1')
    assert not ok and 'competition mode' in msg
    assert app.handle_op('competition_mode', {'on': False}, 'c1')[0]
    app.handle_op('vehicle_clear', {'on': True}, 'c1')
    ok, msg, _ = app.handle_op('vehicle_spin', {'corner': 'front_right', 'pct': 10, 'seconds': 1.0}, 'c1')
    assert ok, msg
    wait_job(app.vehicle)
    ok, msg, _ = app.handle_op('hold_start', {}, 'c1')
    assert not ok and 'spin test' in msg                                     # nothing else moves the boat meanwhile
    assert app.handle_op('vehicle_stop', {}, 'c1')[0]
    assert app.handle_op('sim_rc', {'channel': 1, 'pwm': 1800}, 'c1')[0]
    assert app.handle_op('vehicle_save', {'name': 'test'}, 'c1')[0]
    assert any(i['name'] == 'test' for i in app.handle_op('vehicle_saved', {}, 'c2')[2]['items'])
