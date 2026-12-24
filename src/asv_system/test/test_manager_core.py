"""Feature manager core against a fake lifecycle driver and a fake clock (no ROS)."""
import copy
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from asv_system.core import manager as M  # noqa: E402
from asv_system.core.registry import parse  # noqa: E402

REG = {
    'version': 1,
    'budgets': {'gpu_mb': 1000, 'cpu_cores': 2.0},
    'defaults': {'linger_s': 2.0, 'lease_ttl_s': 3.0, 'activate_timeout_s': 1.0},
    'features': {
        'imu': {'id': 'T-101', 'title': 'IMU', 'layer': 'drivers', 'activation': 'boot', 'managed': False,
                'nodes': ['/vn200/vn200'], 'status': 'bench-verified'},
        'localization': {'id': 'T-301', 'title': 'loc', 'layer': 'localization', 'activation': 'boot',
                         'nodes': ['/localization/ekf'], 'requires': ['imu'], 'status': 'bench-verified'},
        'detector_classical': {'id': 'A-06', 'title': 'blobs', 'layer': 'perception', 'activation': 'on_demand',
                               'nodes': ['/perception/blob'], 'status': 'bench-verified',
                               'resources': {'cpu_cores': 0.5}},
        'detector_yolo': {'id': 'F-14', 'title': 'yolo', 'layer': 'perception', 'activation': 'on_demand',
                          'nodes': ['/perception/yolo'], 'status': 'bench-verified', 'unload_when_idle': True,
                          'resources': {'gpu_mb': 900, 'cpu_cores': 0.5}},
        'segmentation': {'id': 'F-15', 'title': 'seg', 'layer': 'perception', 'activation': 'on_demand',
                         'nodes': ['/perception/seg'], 'status': 'bench-verified',
                         'resources': {'gpu_mb': 600}},
        'tracker': {'id': 'T-506', 'title': 'tracker', 'layer': 'world', 'activation': 'on_demand',
                    'nodes': ['/world/tracker'], 'status': 'bench-verified',
                    'requires': ['localization', {'any_of': ['detector_yolo', 'detector_classical']}]},
        'hold_fast': {'id': 'F-01', 'title': 'hold', 'layer': 'control', 'activation': 'on_demand',
                      'nodes': ['/control/dp'], 'status': 'sim-verified', 'requires': ['localization'],
                      'motion': True},
        'planned_thing': {'id': 'F-02', 'title': 'later', 'layer': 'control', 'activation': 'on_demand',
                          'status': 'planned'},
    },
    'skills': {'pass_gates': {'id': 'T-603', 'requires': ['tracker'], 'optional': ['segmentation']}},
}


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeDriver:
    """Lifecycle nodes in memory. Active managed nodes report health OK through `core`."""

    def __init__(self, clock, nodes=(), plain=()):
        self.clock = clock
        self.state = {n: M.L_UNCONFIGURED for n in nodes}
        self.plain = set(plain)
        self.refuse = {}          # (node, transition) -> reason
        self.log = []
        self.core = None
        self.silent = set()       # active but never report health

    def lifecycle_state(self, node):
        return self.state.get(node, M.L_MISSING)

    def present(self, node):
        return node in self.plain

    def transition(self, node, t, timeout_s):
        self.log.append((node, t))
        if (node, t) in self.refuse:
            return False, self.refuse[(node, t)]
        s = self.state.get(node, M.L_MISSING)
        nxt = {('unconfigured', 'configure'): 'inactive', ('inactive', 'activate'): 'active',
               ('active', 'deactivate'): 'inactive', ('inactive', 'cleanup'): 'unconfigured'}.get((s, t))
        if nxt is None:
            return False, f'cannot {t} from {s}'
        self.state[node] = nxt
        if nxt == 'active' and node not in self.silent:
            self.core.on_health(node, M.H_OK, '')
        return True, ''


def make(profile='bench', reg=REG):
    clock = Clock()
    r = parse(reg)
    nodes = [n for f in r.features.values() if f.managed for n in f.nodes]
    drv = FakeDriver(clock, nodes, plain=['/vn200/vn200'])
    events = []
    core = M.FeatureManagerCore(r, profile, drv, clock, emit=lambda k, s, m, **d: events.append((k, m)))
    drv.core = core

    def wait(s):
        clock.t += s
    core._wait = wait
    return core, drv, clock, events


def states(core):
    return {d['name']: M.STATE_NAMES[d['state']] for d in core.snapshot()}


def test_boot_brings_up_boot_features_and_preloads_on_demand_ones():
    core, drv, clock, ev = make()
    assert core.boot() == []
    s = states(core)
    assert s['imu'] == 'ACTIVE' and s['localization'] == 'ACTIVE'
    assert s['detector_classical'] == 'IDLE' and s['tracker'] == 'IDLE'          # configured, inactive
    assert s['detector_yolo'] == 'STOPPED'                                       # unload_when_idle: not preloaded
    assert s['planned_thing'] == 'UNAVAILABLE'
    assert drv.state['/perception/blob'] == 'inactive' and drv.state['/perception/yolo'] == 'unconfigured'


def test_on_demand_feature_not_launched_is_stopped_not_failed_at_boot():
    core, drv, clock, ev = make()
    del drv.state['/perception/seg']                      # its node was not launched
    assert core.boot() == []
    d = [x for x in core.snapshot() if x['name'] == 'segmentation'][0]
    assert M.STATE_NAMES[d['state']] == 'STOPPED' and 'not running' in d['reason']
    assert not any(k == 'feature.failed' for k, _ in ev)
    ok, _, msg, _ = core.acquire(['segmentation'], 'x')   # a task asking for it is told why
    assert not ok and 'not running' in msg


def test_nothing_on_demand_runs_until_a_task_asks():
    core, drv, clock, ev = make()
    core.boot()
    for _ in range(5):
        clock.t += 1
        core.tick()
    active = {n for n, s in states(core).items() if s == 'ACTIVE'}
    assert active == {'imu', 'localization'}


def test_acquire_activates_closure_in_dependency_order_and_release_lingers_then_stops():
    core, drv, clock, ev = make()
    core.boot()
    ok, lid, msg, held = core.acquire(['tracker'], 'pass_gates')
    assert ok, msg
    assert held == ['imu', 'localization', 'detector_yolo', 'tracker']       # any_of: first available
    order = [n for n, t in drv.log if t == 'activate']
    assert order.index('/perception/yolo') < order.index('/world/tracker')
    assert states(core)['tracker'] == 'ACTIVE'
    core.release(lid)
    clock.t += 1.0
    core.tick()
    assert states(core)['tracker'] == 'ACTIVE'           # lingering (2 s)
    clock.t += 1.5
    core.tick()
    s = states(core)
    assert s['tracker'] == 'IDLE' and s['detector_yolo'] == 'STOPPED'        # yolo unloaded
    assert s['localization'] == 'ACTIVE'                                      # boot: never stopped
    deact = [n for n, t in drv.log if t == 'deactivate']
    assert deact.index('/world/tracker') < deact.index('/perception/yolo')    # dependants first
    assert ('/perception/yolo', 'cleanup') in drv.log


def test_any_of_prefers_the_option_already_running():
    core, drv, clock, ev = make()
    core.boot()
    ok, l1, _, _ = core.acquire(['detector_classical'], 'test')
    ok, l2, _, held = core.acquire(['tracker'], 'pass_gates')
    assert ok and 'detector_classical' in held and 'detector_yolo' not in held


def test_shared_feature_stays_while_any_lease_needs_it():
    core, drv, clock, ev = make()
    core.boot()
    _, a, _, _ = core.acquire(['tracker'], 'a')
    _, b, _, _ = core.acquire(['tracker'], 'b')
    core.release(a)
    clock.t += 10
    core.renew(b)
    core.tick()
    assert states(core)['tracker'] == 'ACTIVE'
    holders = {d['name']: d['holders'] for d in core.snapshot()}['tracker']
    assert holders == [b]


def test_lease_expires_when_holder_stops_renewing():
    core, drv, clock, ev = make()
    core.boot()
    _, lid, _, _ = core.acquire(['detector_classical'], 'crashy_skill')
    clock.t += 2.0
    assert core.renew(lid)[0]
    clock.t += 3.5
    core.tick()                                            # expired -> released, lingering
    assert not core.renew(lid)[0]
    clock.t += 2.5
    core.tick()
    assert states(core)['detector_classical'] == 'IDLE'
    assert any(k == 'lease.expired' for k, _ in ev)


def test_profile_boat_refuses_features_below_bench_verified():
    core, drv, clock, ev = make('boat')
    core.boot()
    ok, _, msg, _ = core.acquire(['hold_fast'], 'station_keep')
    assert not ok and 'sim-verified is below bench-verified' in msg
    ok, _, msg, _ = core.acquire(['planned_thing'], 'x')
    assert not ok and 'planned' in msg


def test_budget_refuses_two_gpu_models_at_once():
    core, drv, clock, ev = make()
    core.boot()
    assert core.acquire(['detector_yolo'], 'a')[0]
    ok, _, msg, _ = core.acquire(['segmentation'], 'b')
    assert not ok and 'gpu_mb 1500 > 1000' in msg


def test_refused_activation_fails_cleanly_and_stops_what_it_started():
    core, drv, clock, ev = make()
    core.boot()
    drv.refuse[('/world/tracker', 'activate')] = 'camera topic missing'
    ok, lid, msg, _ = core.acquire(['tracker'], 'pass_gates')
    assert not ok and 'camera topic missing' in msg and lid == ''
    assert core.leases == {}
    clock.t += 3
    core.tick()
    assert drv.state['/perception/yolo'] != 'active'       # the dependency it started is stopped again


def test_node_that_never_reports_health_is_not_trusted():
    core, drv, clock, ev = make()
    core.boot()
    drv.silent.add('/perception/blob')
    ok, _, msg, _ = core.acquire(['detector_classical'], 'x', timeout_s=0.5)
    assert not ok and 'no health report' in msg


def test_failed_feature_is_restarted_while_needed_then_left_failed():
    core, drv, clock, ev = make()
    core.boot()
    _, lid, _, _ = core.acquire(['detector_classical'], 'x', ttl_s=100)
    for i in range(3):                                      # max_restarts 2 (default)
        core.on_health('/perception/blob', M.H_FAILED, 'no frames for 2 s')
        clock.t += 0.5
        core.tick()
    s = core.snapshot()
    d = [x for x in s if x['name'] == 'detector_classical'][0]
    assert d['restarts'] == 2 and M.STATE_NAMES[d['state']] == 'FAILED' and 'no frames' in d['reason']
    assert sum(1 for k, _ in ev if k == 'feature.restart') == 2


def test_crashed_plain_driver_shows_failed_and_recovers():
    core, drv, clock, ev = make()
    core.boot()
    drv.plain.discard('/vn200/vn200')
    core.tick()
    assert states(core)['imu'] == 'FAILED'
    drv.plain.add('/vn200/vn200')
    core.tick()
    assert states(core)['imu'] == 'ACTIVE'


def test_skill_features_from_registry():
    core, *_ = make()
    req, opt, why = core.reg.skill_features('pass_gates', 'bench')
    assert req == ['tracker'] and opt == ['segmentation'] and not why


@pytest.mark.parametrize('bad, msg', [
    ({'features': {'a': {'id': 'x', 'title': 't', 'layer': 'l', 'activation': 'on_demand', 'status': 'planned',
                         'requires': ['a']}}}, 'requires itself'),
    ({'features': {'a': {'id': 'x', 'title': 't', 'layer': 'l', 'activation': 'later', 'status': 'planned'}}},
     'activation must be'),
    ({'features': {'a': {'id': 'x', 'title': 't', 'layer': 'l', 'activation': 'boot', 'status': 'planned',
                         'nodes': ['vn200']}}}, 'fully qualified'),
    ({'features': {'a': {'id': 'x', 'title': 't', 'layer': 'l', 'activation': 'on_demand', 'status': 'planned',
                         'managed': False}}}, 'unmanaged'),
    ({'features': {'a': {'id': 'x', 'title': 't', 'layer': 'l', 'activation': 'boot', 'status': 'planned',
                         'requires': ['b']},
                   'b': {'id': 'y', 'title': 't', 'layer': 'l', 'activation': 'on_demand', 'status': 'planned'}}},
     'boot feature cannot require'),
    ({'features': {'a': {'id': 'x', 'title': 't', 'layer': 'l', 'activation': 'on_demand', 'status': 'planned',
                         'requires': ['b']},
                   'b': {'id': 'y', 'title': 't', 'layer': 'l', 'activation': 'on_demand', 'status': 'planned',
                         'requires': ['a']}}}, 'cycle'),
    ({'features': {'a': {'id': 'x', 'title': 't', 'layer': 'l', 'activation': 'on_demand', 'status': 'planned',
                         'speed': 3}}}, 'unknown keys'),
])
def test_registry_rejects_mistakes(bad, msg):
    from asv_system.core.registry import RegistryError
    with pytest.raises(RegistryError, match=msg):
        parse(dict({'version': 1}, **bad))


def test_the_repo_registry_is_valid():
    from asv_system.core.registry import load
    here = os.path.dirname(os.path.abspath(__file__))
    reg = load(os.path.join(here, '..', '..', 'asv_bringup', 'config', 'features.yaml'))
    assert reg.features and reg.skills
    for s in reg.skills:                                   # every skill names real features
        reg.skill_features(s, 'sim')


def test_a_plain_boat_node_may_have_a_lifecycle_stand_in_in_sim():
    """Navigation on the boat is a plain node; the boat simulator that replaces it is a feature node."""
    reg = copy.deepcopy(REG)
    reg['features']['localization'].update(managed=False, nodes=['/loc/nav'], sim_nodes=['/sim/boat'], sim_managed=True)
    f = parse(reg).features['localization']
    assert (f.managed_for('boat'), f.managed_for('bench'), f.managed_for('sim')) == (False, False, True)
    assert all(parse(REG).features[n].managed_for('sim') == parse(REG).features[n].managed for n in REG['features'])
    core, drv, clock, _ = make('sim', reg)
    drv.state['/sim/boat'] = M.L_UNCONFIGURED
    core.boot()
    assert drv.state['/sim/boat'] == 'active' and states(core)['localization'] == 'ACTIVE'


def test_a_takeover_ends_only_the_tasks_that_move_the_boat():
    clock = Clock()
    hold = {**REG['features']['hold_fast'], 'status': 'bench-verified'}
    reg = parse({**REG, 'features': {**REG['features'], 'hold_fast': hold}})
    events = []
    drv = FakeDriver(clock, nodes=['/localization/ekf', '/perception/blob', '/perception/yolo', '/perception/seg',
                                   '/world/tracker', '/control/dp'], plain=['/vn200/vn200'])
    core = M.FeatureManagerCore(reg, 'boat', drv, clock, emit=lambda kind, *a, **k: events.append(kind))
    drv.core = core
    core.boot()
    ok, move, msg, _ = core.acquire(['hold_fast'], 'square')
    assert ok, msg
    ok, look, msg, _ = core.acquire(['detector_classical'], 'look')
    assert ok, msg
    assert core.revoke_motion('the pilot took over') == ['square']
    assert core.renew(move) == (False, 'the pilot took over')    # the mover is told why at its next renew
    assert core.renew(look)[0]
    assert 'lease.revoked' in events and core.revoke_motion('again') == []


def test_boot_waits_for_a_node_that_is_still_starting():
    """The actuator gate's process came up 0.3 s after the manager looked: it was declared failed
    and retried only 22 s later, after the timeouts of every missing sensor (T-203, SITL)."""
    clock = Clock()
    drv = FakeDriver(clock, nodes=['/perception/blob', '/perception/yolo', '/perception/seg', '/world/tracker',
                                   '/control/dp'], plain=['/vn200/vn200'])
    core = M.FeatureManagerCore(parse(REG), 'bench', drv, clock)
    drv.core = core

    def wait(s):
        clock.t += s
        if clock.t > 100.35:
            drv.state.setdefault('/localization/ekf', M.L_UNCONFIGURED)
    core._wait = wait
    problems = core.boot()
    assert core.rt['localization'].state == M.ACTIVE and not any('localization' in p for p in problems)
