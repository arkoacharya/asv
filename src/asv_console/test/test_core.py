"""Unit tests of the console's ROS-free core: telemetry, verdicts, parameters, missions,
authority, the event hub, processes and the recorder."""
import ast
import json
import os
import subprocess
import sys
import time

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)

from asv_console.core import authority as au  # noqa: E402
from asv_console.core import missions as msn  # noqa: E402
from asv_console.core import params as prm  # noqa: E402
from asv_console.core import verdicts as vd  # noqa: E402
from asv_console.core.hub import Hub, encode  # noqa: E402
from asv_console.core.processes import ProcessManager, ProcSpec, load_registry  # noqa: E402
from asv_console.core.recorder import Recorder  # noqa: E402
from asv_console.core.telemetry import Series, Telemetry  # noqa: E402

BRINGUP = os.path.join(os.path.dirname(PKG), 'asv_bringup', 'config')
S = 1_000_000_000


# ------------------------------------------------------------------------------ telemetry
def test_fresh_then_stale_and_rate():
    t = Telemetry({'imu': 0.5})
    for i in range(11):
        t.put('imu', {'i': i}, now_ns=i * S // 10)
    assert t.fresh('imu', 10 * S // 10) == {'i': 10}
    assert abs(t.hz('imu', S) - 10.0) < 0.01
    assert t.fresh('imu', 2 * S) is None            # 1 s old > 0.5 s
    assert t.latest('imu') == {'i': 10}
    assert t.age_s('imu', 2 * S) == pytest.approx(1.0)
    assert t.fresh('never', 0) is None


def test_series_decimates_and_resumes():
    s = Series(period_s=0.2, capacity=5)
    for i in range(20):
        s.add(i * S // 10, {'v': i})                 # 10 Hz in, 5 Hz kept
    seq, pts = s.since(0)
    assert seq == 10 and len(pts) == 5               # capacity bounds the replay
    seq2, pts2 = s.since(seq)
    assert pts2 == [] and seq2 == seq


# ------------------------------------------------------------------------------ verdicts
def ctx(fresh, latest=None, th=None):
    latest = dict(fresh, **(latest or {}))
    return vd.Context(fresh, latest, {k: 0.1 for k in latest}, th)


def gstat(**kw):
    d = {'link': 2, 'position_status': 0, 'position_type': 16, 'sats_used': 20, 'sats_tracked': 30, 'lat_sd': 0.8,
         'lon_sd': 0.9, 'heading_valid': True, 'heading_type': 50, 'heading_sd_deg': 0.1, 'baseline_m': 1.0,
         'time_fine': True, 'host_minus_gnss_ms': 0.3}
    d.update(kw)
    return d


def src(name, quality=2, reason='good'):
    return {'name': name, 'quality': quality, 'reason': reason}


def nav(**kw):
    d = {'level': 0, 'message': '', 'lat': 23.78, 'lon': 90.42, 'sig': 1.5, 'hdg': 60.0, 'hdg_sd': 1.0, 'sog': 0.0, 'cog': None,
         'pos_src': 'vn200', 'hdg_src': 'vn200', 'pos_sel': 'vn200', 'hdg_sel': 'vn200', 'pos_fallback': False,
         'hdg_fallback': False, 'pos': [src('vn200'), src('um982')], 'hdgs': [src('vn200'), src('um982')]}
    d.update(kw)
    return d


def test_gnss_levels():
    # judged on the position in use (T-301): fine on the VN-200 alone, no UM982 needed
    t = vd.gnss(ctx({'nav.state': nav()}))
    assert (t.level, t.value) == ('ok', 'VN-200')
    assert vd.gnss(ctx({'nav.state': nav(sig=3.0)})).level == 'warn'
    assert vd.gnss(ctx({'nav.state': nav(sig=6.0)})).level == 'bad'
    t = vd.gnss(ctx({'nav.state': nav(lat=None, pos_src='', pos=[src('vn200', 0, 'no GNSS fix'), src('um982', 0, 'no position received yet')])}))
    assert t.level == 'bad' and 'VN-200: no GNSS fix' in t.why and t.checks
    t = vd.gnss(ctx({'nav.state': nav(pos_src='um982', pos_fallback=True, pos=[src('vn200', 0, 'no position for 1.2 s'), src('um982')])}))
    assert (t.level, t.value) == ('warn', 'UM982') and t.why == 'on the UM982, not the selected VN-200 (VN-200: no position for 1.2 s)'
    t = vd.gnss(ctx({'nav.state': nav(pos_src='um982', pos_sel='um982'), 'gnss.status': gstat(sats_used=5)}))
    assert t.level == 'bad' and 'only 5 satellites' in t.why
    assert vd.gnss(ctx({'gnss.status': gstat()})).level == 'off'            # a sensor alone is not a position


def test_heading_in_use():
    assert vd.heading(ctx({'nav.state': nav()})).level == 'ok'
    t = vd.heading(ctx({'nav.state': nav(hdgs=[src('vn200', 1, 'compass heading only, INS ALIGNING'), src('um982', 0, 'x')])}))
    assert t.level == 'warn' and 'compass heading only' in t.why
    t = vd.heading(ctx({'nav.state': nav(hdg=None, hdg_src='', hdgs=[src('vn200', 0, 'link STALE'), src('um982', 0, 'baseline 0.93 m, expected 1.00 m')])}))
    assert t.level == 'bad' and 'baseline 0.93' in t.why and t.checks


def test_off_versus_stale():
    t = vd.imu(vd.Context({}, {}, {}))
    assert t.level == 'off' and 'not running' in t.why
    t = vd.imu(vd.Context({'imu.status': None}, {'imu.status': {'link': 2}}, {'imu.status': 7.0}))
    assert t.level == 'stale' and t.age_s == 7.0


def test_clock_thresholds():
    assert vd.time_sync(ctx({'gnss.status': gstat(host_minus_gnss_ms=0.4)})).level == 'ok'
    assert vd.time_sync(ctx({'gnss.status': gstat(host_minus_gnss_ms=8.0)})).sub == 'SHM'
    assert vd.time_sync(ctx({'gnss.status': gstat(host_minus_gnss_ms=60.0)})).level == 'bad'
    assert vd.time_sync(ctx({'gnss.status': gstat(time_fine=False)})).level == 'warn'


def test_rule_failure_never_raises():
    tiles = vd.evaluate(ctx({'nav.state': nav(pos_src='um982'), 'gnss.status': {'link': 2, 'position_type': 16, 'sats_used': 'x'}}))
    g = next(t for t in tiles if t.id == 'gnss')
    assert g.level == 'bad' and 'failed' in g.why
    assert vd.worst(tiles) == 'bad'


# ------------------------------------------------------------------------------ params
def row(name='kp', type_='double', value=0.7, lo=0.0, hi=3.0, ro=False):
    return prm.ParamRow(name=name, type=type_, value=value, read_only=ro, lo=lo, hi=hi)


def test_coerce_is_strict():
    assert prm.coerce('true', 'bool') is True
    with pytest.raises(ValueError):
        prm.coerce(1, 'bool')
    with pytest.raises(ValueError):
        prm.coerce(3.7, 'integer')
    assert prm.coerce(4.0, 'integer') == 4
    with pytest.raises(ValueError):
        prm.coerce('nan', 'double')
    assert prm.coerce('1, 2,3', 'integer_array') == [1, 2, 3]


def test_check_range_and_read_only():
    assert prm.check(row(), 1.2)[0]
    ok, why, _ = prm.check(row(), 3.5)
    assert not ok and 'outside' in why
    ok, why, _ = prm.check(row(ro=True), 1.0)
    assert not ok and 'read-only' in why


def test_export_nests_and_marks_changes():
    rows = [row('rgb.r_iso', 'integer', 400, 100, 1600), row('rgb.r_exposure', 'integer', 1000, 1, 33000)]
    rows[0].baseline, rows[1].baseline = 800, 1000
    text = prm.export_yaml('/oak', rows, only_changed=True)
    data = yaml.safe_load(text)
    assert data == {'/oak': {'ros__parameters': {'rgb': {'r_iso': 400}}}}


def test_panels_resolve_candidates_and_missing(tmp_path):
    panels, problems = prm.load_panels(os.path.join(PKG, 'config', 'panels.yaml'))
    assert not problems and panels
    f = tmp_path / 'panels.yaml'
    f.write_text(yaml.safe_dump({'panels': [{'id': 'p', 'node': '/oak', 'items': [
        {'param': 'rgb.r_set_man_exposure', 'label': 'Manual exposure'},
        {'param': ['rgb.r_set_ae_limit_v1', 'rgb.r_set_auto_exposure_limit'], 'label': 'Cap auto shutter'},
        {'param': 'rgb.r_auto_exposure_limit', 'label': 'Auto shutter cap',
         'enable': ['rgb.r_set_ae_limit_v1', 'rgb.r_set_auto_exposure_limit']}]}]}))
    cam = prm.load_panels(str(f))[0][0]
    rows = {'rgb.r_set_auto_exposure_limit': row('rgb.r_set_auto_exposure_limit', 'bool', True, None, None),
            'rgb.r_auto_exposure_limit': row('rgb.r_auto_exposure_limit', 'integer', 3000, 1, 33000)}
    r = prm.resolve_panel(cam, rows)
    cap = next(i for i in r['items'] if i['label'] == 'Cap auto shutter')
    assert cap['param'] == 'rgb.r_set_auto_exposure_limit'      # second candidate found
    lim = next(i for i in r['items'] if i['label'] == 'Auto shutter cap')
    assert lim['enable'] == 'rgb.r_set_auto_exposure_limit'
    man = next(i for i in r['items'] if i['label'] == 'Manual exposure')
    assert man['missing'] and man['param'] is None


def test_camera_panels_use_the_names_on_the_jetson():
    """depthai_ros_driver_v3 on the Jetson, `ros2 param list /oak` 2026-11-30 (rgb.* subset)."""
    jetson = {'rgb.i_add_exposure_offset', 'rgb.i_exposure_offset', 'rgb.r_auto_exposure_limit',
              'rgb.r_chroma_denoise', 'rgb.r_exposure', 'rgb.r_iso', 'rgb.r_luma_denoise',
              'rgb.r_set_auto_exp_region', 'rgb.r_set_auto_exposure_limit', 'rgb.r_set_chroma_denoise',
              'rgb.r_set_luma_denoise', 'rgb.r_set_man_exposure', 'rgb.r_set_man_focus',
              'rgb.r_set_man_whitebalance', 'rgb.r_set_sharpness', 'rgb.r_sharpness'}
    panels, _ = prm.load_panels(os.path.join(PKG, 'config', 'panels.yaml'))
    rows = {n: row(n, 'bool' if '.r_set_' in n else 'integer', 1, None, None) for n in jetson}
    for p in panels:
        if p.id not in ('cam_exposure', 'cam_colour'):
            continue
        missing = [i['label'] for i in prm.resolve_panel(p, rows)['items'] if i['missing']]
        assert missing == (['White balance'] if p.id == 'cam_colour' else []), (p.id, missing)


def test_switch_without_its_value_is_refused():
    panels, _ = prm.load_panels(os.path.join(PKG, 'config', 'panels.yaml'))
    deps = prm.enable_deps(panels)['/oak']
    assert deps['rgb.r_set_man_whitebalance'] == [['rgb.r_whitebalance']]
    rows = {'rgb.r_set_man_whitebalance': row('rgb.r_set_man_whitebalance', 'bool', False, None, None),
            'rgb.r_set_man_exposure': row('rgb.r_set_man_exposure', 'bool', False, None, None),
            'rgb.r_exposure': row('rgb.r_exposure', 'integer', 1000, 1, 33000),
            'rgb.r_iso': row('rgb.r_iso', 'integer', 800, 100, 1600)}
    bad = prm.unbacked_switches({'rgb.r_set_man_whitebalance': True, 'rgb.r_set_man_exposure': True}, rows, deps)
    assert list(bad) == ['rgb.r_set_man_whitebalance'] and 'oak.yaml' in bad['rgb.r_set_man_whitebalance']
    assert prm.unbacked_switches({'rgb.r_set_man_whitebalance': False}, rows, deps) == {}
    send, skipped = prm.apply_plan({'rgb.r_set_man_whitebalance': True, 'rgb.r_whitebalance': 5500,
                                    'rgb.r_set_man_exposure': True, 'rgb.r_exposure': 1000}, rows, deps)
    assert send == {'rgb.r_exposure': 1000, 'rgb.r_set_man_exposure': True}
    assert any('r_set_man_whitebalance left as it is' in x for x in skipped)
    rows['rgb.r_whitebalance'] = row('rgb.r_whitebalance', 'integer', 5500, 1000, 12000)   # started on manual WB
    assert prm.unbacked_switches({'rgb.r_set_man_whitebalance': True}, rows, deps) == {}


def test_profiles_layering(tmp_path):
    stock = tmp_path / 'stock.yaml'
    stock.write_text(yaml.safe_dump({'groups': {'g': {'base': {'about': 's', 'values': {'a': 1}}}}}))
    st = prm.ProfileStore(str(stock), str(tmp_path / 'saved.yaml'))
    assert [p['origin'] for p in st.listing('g')] == ['stock']
    assert st.save('g', 'base', {'a': 2})[0]
    assert st.get('g', 'base')['origin'] == 'override' and st.get('g', 'base')['values'] == {'a': 2}
    ok, msg = st.delete('g', 'base')
    assert ok and 'reverted' in msg and st.get('g', 'base')['values'] == {'a': 1}
    assert not st.delete('g', 'base')[0]                      # stock cannot be deleted here
    assert not st.save('g', 'bad name!', {'a': 1})[0]


def test_apply_plan_skips_and_orders_switches_last():
    rows = {'rgb.r_exposure': row('rgb.r_exposure', 'integer', 1000, 1, 33000),
            'rgb.r_set_man_exposure': row('rgb.r_set_man_exposure', 'bool', False, None, None)}
    send, skipped = prm.apply_plan({'rgb.r_set_man_exposure': True, 'rgb.r_exposure': 2000, 'rgb.r_gone': 1}, rows)
    assert list(send) == ['rgb.r_exposure', 'rgb.r_set_man_exposure']
    assert skipped and 'no such parameter' in skipped[0]


# ------------------------------------------------------------------------------ missions
def catalogue():
    return msn.Catalogue([os.path.join(BRINGUP, 'missions')], [], [os.path.join(BRINGUP, 'course')], list(vd.RULES))


def test_repo_missions_are_valid():
    ms = catalogue().all()
    assert {m.id for m in ms} >= {'run_a_gates_channel', 'run_b_speed', 'run_c_dock', 'semis_full_run'}
    for m in ms:
        assert m.runnable, (m.id, m.errors)
        assert any('tree' in w for w in m.warnings)          # trees come with T-701


def test_bad_manifest_reports_every_problem(tmp_path):
    (tmp_path / 'bad_one.yaml').write_text(yaml.safe_dump({'mission': {
        'id': 'other', 'tasks': [{'id': 'T1', 'tier': 'heroic'}], 'requires': ['gnss', 'sonar'],
        'params': {'v': {'type': 'double', 'default': 9, 'max': 2}, 'w': {'type': 'colour'}}}}))
    m = msn.load_mission(str(tmp_path / 'bad_one.yaml'), [], [], list(vd.RULES))
    text = ' '.join(m.errors)
    for frag in ('differs from the file name', 'heroic', 'sonar', 'default 9', 'colour', 'no behaviour tree'):
        assert frag in text
    assert not m.runnable


def test_overrides_checked():
    m = catalogue().get('run_b_speed')
    vals, errs = msn.resolve_overrides(m, {'commit_m': 9.5, 'unknown_colour': 'cw'})
    assert not errs and vals['commit_m'] == 9.5 and vals['cruise_speed_mps'] == 1.6
    vals, errs = msn.resolve_overrides(m, {'commit_m': 50, 'typo_m': 1, 'unknown_colour': 'left'})
    assert len(errs) == 3


def test_preflight_needs_tiles_and_ticks():
    m = catalogue().get('test_square_path')
    tiles = {k: {'level': 'ok', 'label': k} for k in m.requires}
    go, items = msn.preflight(m, tiles, {}, True)
    assert not go and all(i.state == 'todo' for i in items if i.kind == 'manual')
    go, _ = msn.preflight(m, tiles, {f'check{i}': True for i in range(len(m.checklist))}, True)
    assert go
    tiles['heading'] = {'level': 'bad', 'label': 'Heading', 'why': 'NARROW_FLOAT'}
    go, items = msn.preflight(m, tiles, {f'check{i}': True for i in range(len(m.checklist))}, True)
    assert not go and next(i for i in items if i.id == 'heading').detail == 'NARROW_FLOAT'
    go, _ = msn.preflight(m, {k: {'level': 'ok'} for k in m.requires}, {f'check{i}': True for i in range(9)}, False)
    assert not go                                            # no executive


# ------------------------------------------------------------------------------ authority
class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def test_lease_take_renew_expire_takeover():
    c = Clock()
    a = au.Authority(lease_s=10, clock=c)
    assert a.may(au.OPERATE, 'A') == (False, 'take control first')
    assert a.take('A', 'Apon')[0]
    assert a.may(au.OPERATE, 'A')[0] and not a.may(au.OPERATE, 'B')[0]
    ok, msg = a.take('B', 'Ruhi')
    assert not ok and 'Apon has control' in msg
    c.t = 8.0
    assert a.renew('A')[0]
    c.t = 17.0
    assert a.holder() is not None
    c.t = 18.5
    assert a.holder() is None                               # lapsed: page closed
    assert a.take('B', 'Ruhi')[0] and a.take('A', 'Apon', force=True)[1].startswith('control taken from Ruhi')


def test_run_lock_in_competition_mode():
    a = au.Authority(competition_mode=True)
    a.take('A', 'Apon')
    a.set_autonomous(True, 'mission run_b_speed running')
    ok, why = a.may(au.OPERATE, 'A')
    assert not ok and 'RUN LOCK' in why and 'RC takeover' in why
    assert not a.may(au.ABORT, 'A')[0]                       # handbook 5.3: no abort over Wi-Fi either
    assert a.may(au.SHORE, 'A')[0] and a.may(au.READ, 'Z')[0]
    assert not a.set_competition_mode(False)[0]
    a.set_autonomous(False)
    assert a.set_competition_mode(False)[0]
    a.set_autonomous(True, 'x')
    assert a.may(au.ABORT, 'A')[0] and a.may(au.OPERATE, 'A')[0]   # practice


def test_lease_id_is_not_the_client_id():
    a = au.Authority()
    a.take('secret-client', 'Apon')
    st = a.state()
    assert st['lease_id'] and 'secret-client' not in json.dumps(st)


def test_audit_file(tmp_path):
    log = au.AuditLog(str(tmp_path / 'a' / 'audit.jsonl'))
    log.write('Apon@1', 'params_set', {'client': 'secret', 'values': {'kp': 1}}, True, 'set kp')
    rec = json.loads((tmp_path / 'a' / 'audit.jsonl').read_text().splitlines()[0])
    assert rec['op'] == 'params_set' and 'client' not in rec['args']


# ------------------------------------------------------------------------------ hub
def test_hub_latest_wins_and_ring_replay():
    hub = Hub()
    hub.append('log', {'msg': 'old'})
    c = hub.connect('x')
    for i in range(5):
        hub.publish('state', {'i': i})
    frames = c.take(0.01)
    assert len(frames) == 2                                  # replayed log + newest state only
    assert b'"i":4' in frames[1] and b'old' in frames[0]


def test_hub_cuts_a_client_that_falls_behind():
    hub = Hub()
    c = hub.connect('slow')
    for i in range(c.max_ring + 1):
        hub.send_ring_to('slow', 'series', {'i': i})
    assert c.closed and c.overflowed


def test_encode_blanks_nan():
    assert b'null' in encode('state', {'v': float('nan')})


# ------------------------------------------------------------------------------ processes
def test_processes_protected_conflicts_planned(tmp_path):
    pm = ProcessManager([ProcSpec('a', 'sleep 30', exclusive='oak'), ProcSpec('b', 'sleep 30', exclusive='vn200,oak'),
                         ProcSpec('g', 'sleep 30', protected=True), ProcSpec('p', 'true', planned='T-701')],
                        str(tmp_path))
    assert pm.start('a')[0]
    ok, msg = pm.start('b')
    assert not ok and 'a' in msg
    assert not pm.start('p')[0]
    assert pm.start('g')[0]
    ok, msg = pm.stop('g')
    assert not ok and 'safety layer' in msg
    assert pm.stop('a')[0]
    t0 = time.time()
    while 'a' in pm.running() and time.time() - t0 < 5:
        time.sleep(0.1)
    assert 'a' not in pm.running()
    st = {s['name']: s for s in pm.status([])}
    assert st['g']['owned'] and st['p']['planned'] == 'T-701'
    os.killpg(os.getpgid(pm._procs['g'].popen.pid), 9)


def test_processes_refuse_a_device_held_outside_the_console(tmp_path):
    graph = ['/vn200/vn200', '/attitude_tf', '/console']
    pm = ProcessManager([ProcSpec('sensors', 'sleep 30', exclusive='vn200,um982,oak'),
                         ProcSpec('um982', 'sleep 30', exclusive='um982', nodes=['/um982/um982']),
                         ProcSpec('viewer', 'sleep 30', nodes=['/web_viewer'])],
                        str(tmp_path), devices={'vn200': '/vn200/vn200', 'um982': '/um982/um982', 'oak': '/oak'},
                        graph=lambda: graph)
    ok, msg = pm.start('sensors')                  # the VN-200 driver runs from a terminal
    assert not ok and '/vn200/vn200' in msg and 'outside the console' in msg
    graph.append('/web_viewer')
    assert not pm.start('viewer')[0]               # its own node is already up
    assert pm.start('um982')[0]                    # its device is free
    graph.append('/um982/um982')                   # ...and now its driver is in the graph:
    st = {s['name']: s for s in pm.status(graph)}  # ours, so not "outside"
    assert st['um982']['state'] == 'running' and pm.up_outside(pm.specs['um982']) == []
    assert ProcessManager([ProcSpec('sensors', 'sleep 30', exclusive='vn200')],
                          graph=lambda: 1 / 0).up_outside(ProcSpec('sensors', 'x', exclusive='vn200')) == []
    pm.stop('um982')


def _launch_node_names(launch_dir):
    """Full names of the nodes the launch files declare (Node, ComposableNode, containers)."""
    names = set()
    for f in os.listdir(launch_dir):
        if not f.endswith('.launch.py'):
            continue
        with open(os.path.join(launch_dir, f), encoding='utf-8') as fh:
            tree = ast.parse(fh.read())
        for call in ast.walk(tree):
            fn = getattr(call, 'func', None)
            kind = getattr(fn, 'id', None) or getattr(fn, 'attr', None)
            if not isinstance(call, ast.Call) or kind not in ('Node', 'ComposableNode', 'ComposableNodeContainer'):
                continue
            kw = {k.arg: k.value.value for k in call.keywords if isinstance(k.value, ast.Constant)}
            if isinstance(kw.get('name'), str):
                ns = (kw.get('namespace') or '').strip('/')
                names.add(('/' + ns if ns else '') + '/' + kw['name'])
    return names


def test_process_registry_names_match_the_launch_files():
    """The registry's node names are how the console sees a driver started from a terminal; a
    wrong name (/vn200 for /vn200/vn200) makes it invisible and lets a second copy start."""
    launch_dir = os.path.join(os.path.dirname(PKG), 'asv_bringup', 'launch')
    if not os.path.isdir(launch_dir):
        pytest.skip('asv_bringup sources not next to asv_console')
    declared = _launch_node_names(launch_dir)
    assert '/vn200/vn200' in declared and '/um982/um982' in declared      # the parser sees namespaces
    specs, _, devices, problems = load_registry(os.path.join(PKG, 'config', 'processes.yaml'))
    assert not problems
    wrong = [f'{sp.name}: {n}' for sp in specs if not sp.planned for n in sp.nodes if n not in declared]
    wrong += [f'devices.{t}: {n}' for t, n in devices.items() if n not in declared]
    assert not wrong, f'not declared by any launch file: {wrong}'


def test_recorder_session_and_metadata(tmp_path):
    def runner(cmd):
        out = cmd[cmd.index('-o') + 1]
        return subprocess.Popen([sys.executable, '-c', 'import os,sys,time,signal;os.makedirs(sys.argv[1]);'
                                 'signal.signal(signal.SIGINT,lambda *a:sys.exit(0));time.sleep(30)', out],
                                start_new_session=True)
    rec = Recorder(str(tmp_path), {'nav': {'title': 'n', 'note': '', 'topics': ['/a'], 'all': False}}, 0.0, runner=runner)
    assert not rec.start('x', 'nope', 'Apon')[0]
    assert rec.start('lake test', 'nav', 'Apon')[0]
    assert not rec.start('again', 'nav', 'Apon')[0]
    rec.note({'op': 'params_set'})
    time.sleep(0.3)
    ok, msg = rec.stop('done')
    assert ok
    meta = json.load(open(os.path.join(rec.last and str(tmp_path), rec.last, 'console.json')))
    assert meta['preset'] == 'nav' and meta['events'][0]['op'] == 'params_set' and rec.last.endswith('lake-test')
    assert rec.sessions()[0]['name'] == rec.last
    assert '--topics' in rec.command('o', {'topics': ['/a'], 'all': False})


# ------------------------------------------------------------------------------ image source
DEC, RAW = '/oak/rgb/image_decoded', '/oak/rgb/image_raw'


def test_image_source_h265_mode_uses_the_decoded_stream():
    from asv_console.core.image_source import SourcePicker
    sp = SourcePicker([DEC, RAW])
    assert sp.update(0.0, {}) == DEC                          # nothing yet: wait on the preferred
    assert 'is the camera running' in sp.status(0.0)
    assert sp.update(1.0, {DEC: 1}) == DEC
    sp.received(1.5)
    assert sp.update(5.0, {DEC: 1}) == DEC and sp.status(5.0) == f'showing {DEC}'


def test_image_source_raw_mode_with_an_idle_decoder_falls_back_to_raw():
    """The case on the Jetson: camera raw, decoder running with nothing to decode."""
    from asv_console.core.image_source import SourcePicker
    sp = SourcePicker([DEC, RAW], silence_s=4.0)
    assert sp.update(0.0, {DEC: 1, RAW: 1}) == DEC
    assert sp.update(3.0, {DEC: 1, RAW: 1}) == DEC            # still within the grace
    assert 'no H.265 input' in sp.status(3.0) or 'no frames' in sp.status(3.0)
    assert sp.update(4.5, {DEC: 1, RAW: 1}) == RAW            # decoded stayed silent
    sp.received(5.0)
    for t in range(6, 120):                                   # and is not retried on a timer
        assert sp.update(float(t), {DEC: 1, RAW: 1}) == RAW
        sp.received(float(t))
    assert sp.status(120.0) == f'showing {RAW}'


def test_image_source_goes_back_up_when_the_better_source_restarts():
    from asv_console.core.image_source import SourcePicker
    sp = SourcePicker([DEC, RAW])
    sp.update(0.0, {DEC: 1, RAW: 1})
    sp.update(5.0, {DEC: 1, RAW: 1})                          # DEC silent -> RAW
    sp.received(5.5)
    assert sp.update(6.0, {RAW: 1}) == RAW                    # decoder stopped
    assert sp.update(7.0, {DEC: 1, RAW: 1}) == DEC            # decoder restarted: try it at once
    sp.received(7.5)
    sp.received(19.9)                                         # frames keep arriving
    assert sp.update(20.0, {DEC: 1, RAW: 1}) == DEC


def test_image_source_follows_the_publisher_when_the_preferred_one_disappears():
    from asv_console.core.image_source import SourcePicker
    sp = SourcePicker([DEC, RAW, DEC])                        # duplicates ignored
    assert sp.candidates == [DEC, RAW]
    assert sp.update(0.0, {RAW: 1}) == RAW                    # raw mode, no decoder at all
    sp.received(0.5)
    assert sp.update(1.0, {RAW: 1}) == RAW
    assert sp.update(2.0, {}) == RAW                          # camera restarting: stay put
    assert 'is the camera running' in sp.status(2.0)


def test_image_source_cycles_when_everything_is_silent():
    from asv_console.core.image_source import SourcePicker
    sp = SourcePicker([DEC, RAW], silence_s=4.0)
    seen = {sp.update(float(t), {DEC: 1, RAW: 1}) for t in range(0, 30)}
    assert seen == {DEC, RAW}                                 # neither delivers: keep trying both
