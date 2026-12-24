"""Console hold (T-413): the runner against a fake port, the request rules, readiness, and the
whole thing through the app against the laptop simulator (real guidance, controller and boat
model cores when importable)."""
import os
import sys
import threading
import time
from types import SimpleNamespace as NS

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)

from asv_console.core import hold as hld  # noqa: E402
from asv_console.ros import convert as cv  # noqa: E402


class FakePort(hld.HoldPort):
    def __init__(self, refuse_acquire='', refuse_send='', acquire_s=0.0):
        self.refuse_acquire, self.refuse_send, self.acquire_s = refuse_acquire, refuse_send, acquire_s
        self.calls = []
        self.goals = []
        self.leases = 0

    def acquire(self, holder):
        self.calls.append(('acquire', holder))
        time.sleep(self.acquire_s)
        if self.refuse_acquire:
            raise hld.HoldRefused(self.refuse_acquire)
        self.leases += 1
        return f'lease{self.leases}'

    def send(self, req, on_feedback, on_done):
        self.calls.append(('send', req.describe()))
        if self.refuse_send:
            raise hld.HoldRefused(self.refuse_send)
        g = NS(req=req, on_done=on_done, on_feedback=on_feedback, cancelled=False)
        if self.goals and not self.goals[-1].cancelled:
            self.goals[-1].on_done('replaced', {})       # guidance replaces the running goal
        self.goals.append(g)
        return g

    def cancel(self, goal):
        self.calls.append(('cancel',))
        goal.cancelled = True
        goal.on_done('canceled', {'position_rms': 0.1})

    def release(self, lease):
        self.calls.append(('release', lease))


def wait(fn, t=3.0):
    end = time.time() + t
    while time.time() < end:
        if fn():
            return True
        time.sleep(0.01)
    return fn()


def test_request_rules():
    ok, why = hld.HoldRequest.parse({}, 900)
    assert ok and ok.position and ok.heading and ok.heading_lock and why == ''
    assert hld.HoldRequest.parse({'position': False, 'heading': False}, 900)[0] is None
    assert 'margin' in hld.HoldRequest.parse({'margin_m': 0.1}, 900)[1]
    assert 'margin' in hld.HoldRequest.parse({'margin_m': 25}, 900)[1]
    assert 'time limit' in hld.HoldRequest.parse({'duration_s': 1000}, 900)[1]
    assert 'true or false' in hld.HoldRequest.parse({'position': 'yes'}, 900)[1]
    r, _ = hld.HoldRequest.parse({'heading': False, 'heading_lock': True}, 900)
    assert r.heading_lock is False                       # the lock needs the heading held
    assert r.describe() == 'position, default margin'


def test_start_hold_release():
    port = FakePort()
    h = hld.ConsoleHold(port, max_s=900)
    ok, msg = h.start(hld.HoldRequest())
    assert ok and h.active
    assert wait(lambda: h.status()['state'] == hld.HOLDING)
    assert port.calls[:2] == [('acquire', 'console'), ('send', 'position + heading, default margin, lock on')]
    port.goals[-1].on_feedback({'position_error': 0.2})
    assert h.status()['feedback'] == {'position_error': 0.2}
    ok, msg = h.stop()
    assert ok and wait(lambda: h.status()['state'] == hld.IDLE)
    assert ('cancel',) in port.calls and ('release', 'lease1') in port.calls
    assert h.status()['reason'] == 'released by the operator'
    assert not h.stop()[0]                               # nothing left to release
    h.shutdown()


def test_reanchor_keeps_the_lease_and_ignores_the_replaced_goal():
    port = FakePort()
    h = hld.ConsoleHold(port)
    h.start(hld.HoldRequest())
    assert wait(lambda: h.status()['state'] == hld.HOLDING)
    ok, msg = h.start(hld.HoldRequest(heading=False))
    assert ok and 're-anchoring' in msg
    assert wait(lambda: h.status()['state'] == hld.HOLDING and h.status()['describe'].startswith('position,'))
    time.sleep(0.1)
    assert h.status()['state'] == hld.HOLDING            # the old goal's 'replaced' did not end the new one
    assert [c[0] for c in port.calls].count('acquire') == 1
    h.shutdown()


def test_goal_ending_on_its_own_releases_the_lease():
    port = FakePort()
    h = hld.ConsoleHold(port)
    h.start(hld.HoldRequest())
    assert wait(lambda: h.status()['state'] == hld.HOLDING)
    port.goals[-1].on_done('replaced', {'max_excursion': 0.4})        # a task's goal took over guidance
    assert wait(lambda: h.status()['state'] == hld.IDLE)
    assert 'another goal' in h.status()['reason'] and h.status()['result']['max_excursion'] == 0.4
    assert ('release', 'lease1') in port.calls
    port2 = FakePort()
    h2 = hld.ConsoleHold(port2)
    h2.start(hld.HoldRequest())
    assert wait(lambda: h2.status()['state'] == hld.HOLDING)
    port2.goals[-1].on_done('aborted', {})
    assert wait(lambda: h2.status()['state'] == hld.FAILED)
    h.shutdown()
    h2.shutdown()


def test_refusals_are_reported_and_nothing_is_left_held():
    h = hld.ConsoleHold(FakePort(refuse_acquire='guidance: status sim-verified is below profile boat'))
    h.start(hld.HoldRequest())
    assert wait(lambda: h.status()['state'] == hld.FAILED)
    assert 'below profile boat' in h.status()['reason'] and not h.active
    port = FakePort(refuse_send='guidance is not serving /guidance/hold')
    h2 = hld.ConsoleHold(port)
    h2.start(hld.HoldRequest())
    assert wait(lambda: h2.status()['state'] == hld.FAILED)
    assert ('release', 'lease1') in port.calls           # the lease went back
    assert not hld.ConsoleHold(None).start(hld.HoldRequest())[0]
    h.shutdown()
    h2.shutdown()


def test_release_while_leasing():
    port = FakePort(acquire_s=0.3)
    h = hld.ConsoleHold(port)
    h.start(hld.HoldRequest())
    time.sleep(0.05)
    assert not h.start(hld.HoldRequest())[0]             # one start at a time
    assert h.stop()[0]
    assert wait(lambda: h.status()['state'] == hld.IDLE)
    assert not any(c[0] == 'send' for c in port.calls)   # no goal sent after the release
    assert ('release', 'lease1') in port.calls
    h.shutdown()


def test_time_limit():
    clock = [0.0]
    port = FakePort()
    h = hld.ConsoleHold(port, max_s=60, clock=lambda: clock[0])
    h.start(hld.HoldRequest(duration_s=10))
    assert wait(lambda: h.status()['state'] == hld.HOLDING)
    clock[0] = 9.0
    h.tick()
    assert h.status()['state'] == hld.HOLDING
    clock[0] = 10.5
    h.tick()
    assert wait(lambda: h.status()['state'] == hld.IDLE) and 'time limit' in h.status()['reason']
    h.start(hld.HoldRequest())                           # 0 = until released, capped at max_s
    assert wait(lambda: h.status()['state'] == hld.HOLDING)
    clock[0] = 71.0
    h.tick()
    assert wait(lambda: h.status()['state'] == hld.IDLE) and '60 s' in h.status()['reason']
    h.shutdown()


def test_movers_and_readiness():
    feats = {'profile': 'boat', 'items': {
        'guidance': {'state': 'unavailable', 'status': 'sim-verified', 'holders': ['pass_gates#3'],
                     'reason': 'status sim-verified is below profile boat'},
        'hold_fast': {'state': 'idle', 'holders': ['dependency of pass_gates', 'console#2', 'auto_hold#1']},
        'localization': {'state': 'active'}, 'actuator_gate': {'state': 'unavailable', 'reason': 'planned'}}}
    assert hld.movers(feats) == ['pass_gates']
    assert hld.holder_name('dependency of guidance') == '' and hld.holder_name('x#4') == 'x'
    r = {x['id']: x for x in hld.readiness(None, feats, {'shadow': True}, None, False, 'IDLE')}
    assert r['odom']['level'] == 'bad'
    assert r['features']['level'] == 'bad' and 'profile bench' in r['features']['why']
    assert r['output']['level'] == 'warn' and 'SHADOW' in r['output']['why']
    r = {x['id']: x for x in hld.readiness({'x': 1, 'y': 2}, None, None, None, True, 'IDLE')}
    assert r['features']['level'] == 'bad' and r['mode']['level'] == 'bad'
    assert 'T-203' in r['output']['why']
    sim = {'profile': 'sim', 'items': {n: {'state': 'idle', 'status': 'sim-verified'} for n in hld.NEEDED}}
    r = {x['id']: x for x in hld.readiness({'x': 0, 'y': 0}, sim, None, None, False, 'IDLE')}
    assert all(x['level'] == 'ok' for x in r.values())
    reg = os.path.join(PKG, '..', 'asv_bringup', 'config', 'features.yaml')
    if os.path.exists(reg):
        assert {'hold_fast', 'guidance'} <= set(hld.motion_features(reg))
    assert hld.motion_features('/nonexistent.yaml') == hld.DEFAULT_MOTION


def test_converters():
    g = NS(mode='HOLD', goal_id='hold-1', heading_lock=1, lock_heading=1.5, lock_reason='settled', position_error=0.4,
           heading_error=0.02, margin=1.0, inside_margin=True, overpowered=False, max_excursion=1.2, excursions=2,
           time_outside=3.0, target=NS(x=1.0, y=2.0, theta=0.5), hold_position=True, hold_heading=False, segment=0,
           remaining=0.0, cross_track=0.0, speed_ref=0.0)
    d = cv.guidance_status(g)
    assert d['lock'] == 'LOCKED' and d['target'] == {'x': 1.0, 'y': 2.0, 'yaw': 0.5} and d['excursions'] == 2
    assert abs(d['heading_error_deg'] - 1.1) < 0.05
    c = cv.control_status(NS(mode='SHADOW', reference_source='g', position_error_m=0.1, heading_error_rad=float('nan'),
                             disturbance=NS(x=1, y=2, z=3), thrust_used=0.2, saturated=False, reference_stale=False,
                             heading_locked=False, wave_filter='SMOOTH', shadow=True))
    assert c['shadow'] and c['heading_error_deg'] is None and c['disturbance'] == [1.0, 2.0, 3.0]
    q = NS(x=0.0, y=0.0, z=0.0, w=1.0)
    o = cv.odometry(NS(header=NS(frame_id='odom'), pose=NS(pose=NS(position=NS(x=1, y=2, z=0), orientation=q)),
                       twist=NS(twist=NS(linear=NS(x=0.5, y=0, z=0), angular=NS(x=0, y=0, z=0.1)))))
    assert o['x'] == 1 and o['yaw'] == 0.0 and o['yaw_deg'] == 90.0
    f = cv.features(NS(profile='sim', features=[NS(name='guidance', id='T-407', state=4, status='sim-verified',
                                                    reason='', holders=['console#1'], health=0)]))
    assert f['items']['guidance']['state'] == 'active' and f['profile'] == 'sim'
    a = cv.auto_hold_status(NS(enabled=True, engaged=False, state='not_engaged', reason='r', holding=False, yielded_to=[]))
    assert a['state'] == 'not_engaged'


# ---------------------------------------------------------------------- through the app (laptop simulator)
@pytest.fixture(scope='module')
def app(tmp_path_factory):
    from asv_console.core.app import App
    from asv_console.core.sim import SimBackend
    from asv_console.core.sim_hold import cores
    from asv_console.sim_main import build_config, default_paths, web_dir
    if cores()[0] is None:
        pytest.skip(cores()[1])
    d = tmp_path_factory.mktemp('hold')
    paths = default_paths()
    cfg = build_config(paths, sim=True)
    cfg.update(data_dir=str(d), bag_dir=str(d / 'bags'), port=0)
    be = SimBackend(os.path.join(paths['bringup_cfg'], 'course', 'sim_lake.yaml'))
    a = App(cfg, be, web_dir())
    a.start()
    time.sleep(1.0)
    a.authority.take('A', 'tester')
    stop = threading.Event()

    def renew():
        while not stop.is_set():
            a.authority.renew('A')
            time.sleep(1.0)
    threading.Thread(target=renew, daemon=True).start()
    yield a, be
    stop.set()
    a.stop()


def op(a, name, client='A', **args):
    return a.handle_op(name, args, client)


def frame(a):
    return a._hold_frame(a.backend.now_ns())


def test_ops_need_control_and_are_audited(app):
    a, _ = app
    for name in ('hold_start', 'hold_stop', 'auto_hold_set', 'sim_push'):
        ok, why, _ = op(a, name, client='B')
        assert not ok and 'take control' in why
    assert a.ops['hold_stop'][0] == 'abort' and a.ops['hold_start'][0] == 'operate'
    assert any(r['op'] == 'hold_start' and not r['ok'] for r in a.audit.recent())


def test_hold_push_recover_release(app):
    a, be = app
    ok, msg, _ = op(a, 'hold_start', margin_m=1.0)
    assert ok, msg
    assert wait(lambda: frame(a)['console']['state'] == 'holding', 5.0)
    assert wait(lambda: [h[:8] for h in frame(a)['station']['guidance']['holders']] == ['console#'], 2.0)
    f = frame(a)
    assert all(r['level'] == 'ok' for r in f['ready'])
    assert f['guidance']['mode'] == 'HOLD' and f['guidance']['hold_position']
    time.sleep(2.0)
    t = time.time()
    ok, msg, _ = op(a, 'sim_push', toward_deg=90, force_n=150, seconds=2)
    assert ok, msg
    kinds = lambda: [e['kind'] for e in a.hold_events if e['t'] >= t - 0.5]       # noqa: E731
    assert wait(lambda: 'hold.left_margin' in kinds(), 6.0), kinds()
    assert wait(lambda: 'hold.recovered' in kinds(), 15.0), kinds()
    assert 'hold.overpowered' not in kinds()
    g = frame(a)['guidance']
    assert g['excursions'] >= 1 and g['max_excursion'] > 1.0
    # guards while holding
    assert 'release the hold first' in op(a, 'mission_start', mission='x')[1]
    assert not op(a, 'competition_mode', on=True)[0]
    ok, msg, _ = op(a, 'hold_stop')
    assert ok and wait(lambda: frame(a)['console']['state'] == 'idle', 5.0)
    r = frame(a)['console']['result']
    assert r['outcome'] == 'canceled' and r['excursions'] >= 1
    assert wait(lambda: frame(a)['station']['guidance']['holders'] == [], 2.0)


def test_auto_hold_yields_to_the_console_and_resumes(app):
    a, _ = app
    assert op(a, 'auto_hold_set', on=True)[0]
    assert wait(lambda: (frame(a)['auto'] or {}).get('state') == 'holding', 5.0)
    assert op(a, 'hold_start', heading=False)[0]
    assert wait(lambda: frame(a)['console']['state'] == 'holding', 5.0)
    assert wait(lambda: frame(a)['auto']['state'] == 'yielded', 3.0)
    assert op(a, 'hold_stop')[0]
    assert wait(lambda: frame(a)['auto']['state'] == 'holding', 5.0)
    assert op(a, 'auto_hold_set', on=False)[0]
    assert wait(lambda: frame(a)['auto']['state'] == 'off', 3.0)


def test_competition_mode_refuses_console_holds(app):
    a, _ = app
    assert op(a, 'competition_mode', on=True)[0]
    ok, why, _ = op(a, 'hold_start')
    assert not ok and 'competition mode' in why
    assert any(r['id'] == 'mode' and r['level'] == 'bad' for r in frame(a)['ready'])
    assert op(a, 'competition_mode', on=False)[0]


def test_push_rules(app):
    a, _ = app
    assert not op(a, 'sim_push', force_n=900, toward_deg=0)[0]
    assert not op(a, 'sim_push', force_n='x')[0]
    assert op(a, 'sim_push', force_n=0, moment_nm=10, seconds=1)[0]
