"""The console application against its simulator, end to end over HTTP: the same requests a
browser makes. Covers the safety rules where they matter (lease, run lock, protected nodes,
preflight override) and the mission flow."""
import http.client
import json
import os
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)

from asv_console.core.app import App  # noqa: E402
from asv_console.core.server import ConsoleServer  # noqa: E402
from asv_console.core.sim import SimBackend  # noqa: E402
from asv_console.sim_main import build_config, default_paths, web_dir  # noqa: E402


@pytest.fixture(scope='module')
def console(tmp_path_factory):
    d = tmp_path_factory.mktemp('console')
    paths = default_paths()
    cfg = build_config(paths, sim=True)
    cfg.update(data_dir=str(d), bag_dir=str(d / 'bags'), port=0, host='127.0.0.1')
    be = SimBackend(os.path.join(paths['bringup_cfg'], 'course', 'sim_lake.yaml'))
    app = App(cfg, be, web_dir())
    srv = ConsoleServer(app, web_dir(), '127.0.0.1', 0)
    app.start()
    srv.start()
    time.sleep(1.5)
    yield app, srv, be
    srv.stop()
    app.stop()


def req(srv, method, path, body=None):
    c = http.client.HTTPConnection('127.0.0.1', srv.port, timeout=10)
    c.request(method, path, body=json.dumps(body) if body is not None else None,
              headers={'Content-Type': 'application/json'} if body is not None else {})
    r = c.getresponse()
    data = r.read()
    c.close()
    return r.status, r.getheader('Content-Type'), data


def op(srv, op_name, client='A', **args):
    st, _, data = req(srv, 'POST', '/api/op', dict(args, op=op_name, client=client))
    assert st == 200
    return json.loads(data)


def test_page_and_static_files(console):
    _, srv, _ = console
    st, ctype, body = req(srv, 'GET', '/')
    assert st == 200 and b'app.js' in body and ctype.startswith('text/html')
    st, ctype, _ = req(srv, 'GET', '/views/conn.js')
    assert st == 200 and 'javascript' in ctype
    assert req(srv, 'GET', '/../../etc/passwd')[0] == 404
    assert req(srv, 'GET', '/%2e%2e/%2e%2e/etc/passwd')[0] == 404


def test_event_stream_starts_with_frames(console):
    _, srv, _ = console
    c = http.client.HTTPConnection('127.0.0.1', srv.port, timeout=5)
    c.request('GET', '/api/events?client=watcher')
    r = c.getresponse()
    assert r.getheader('Content-Type') == 'text/event-stream'
    buf = b''
    t0 = time.time()
    while time.time() - t0 < 3 and not all(k in buf for k in (b'event: hello', b'event: state', b'event: ping')):
        buf += r.read1(65536)
    c.close()
    assert b'event: hello' in buf and b'event: state' in buf and b'event: ping' in buf


def test_state_frame_is_complete_json(console):
    app, _, _ = console
    st = json.loads(json.dumps(app._state_frame(app.backend.now_ns()), allow_nan=False))
    ids = {t['id'] for t in st['tiles']}
    assert {'gnss', 'heading', 'imu', 'camera', 'time', 'mission'} <= ids
    assert st['nav']['hdg_valid'] is True and 'lat' in st['nav']


def test_camera_views_and_depth(console):
    _, srv, _ = console
    for view in ('annotated', 'colour', 'blend', 'depth'):
        req(srv, 'GET', f'/api/frame.jpg?view={view}&w=640')
    time.sleep(0.5)
    for view in ('annotated', 'depth'):
        st, ctype, body = req(srv, 'GET', f'/api/frame.jpg?view={view}&w=640')
        assert st == 200 and ctype == 'image/jpeg' and body[:2] == b'\xff\xd8'
    st, _, body = req(srv, 'GET', '/api/depth?u=0.5&v=0.9')
    d = json.loads(body)
    assert st == 200 and d['metres'] is not None and 0.5 < d['metres'] < 6
    assert req(srv, 'GET', '/api/depth?u=2&v=0.5')[0] == 400


def test_everything_that_changes_needs_the_lease(console):
    _, srv, _ = console
    r = op(srv, 'params_set', client='nobody', node='/detector', values={'conf_threshold': 0.3})
    assert not r['ok'] and 'take control' in r['msg']
    assert op(srv, 'params_list', client='nobody', node='/detector')['ok']        # reading is free


def test_params_set_range_readonly_protected(console):
    _, srv, be = console
    assert op(srv, 'lease_take', name='Apon')['ok']
    r = op(srv, 'params_set', node='/detector', values={'conf_threshold': 0.35})
    assert r['ok'] and be.pv('/detector', 'conf_threshold') == 0.35
    r = op(srv, 'params_set', node='/detector', values={'conf_threshold': 2.0})
    assert not r['ok'] and 'outside' in r['msg']
    r = op(srv, 'params_set', node='/vn200/vn200', values={'baud': 115200})
    assert not r['ok'] and 'read-only' in r['msg']
    r = op(srv, 'params_set', node='/control/actuator_gate', values={'stale_command_s': 0.5})
    assert not r['ok'] and 'safety node' in r['msg']
    rows = op(srv, 'params_list', node='/detector')['data']['rows']
    assert next(x for x in rows if x['name'] == 'conf_threshold')['changed']
    assert op(srv, 'params_revert', node='/detector')['ok']
    assert be.pv('/detector', 'conf_threshold') == 0.25


def test_camera_profile_apply_and_export(console):
    _, srv, be = console
    op(srv, 'lease_take', name='Apon')
    r = op(srv, 'profile_apply', group='oak_rgb', name='bright_noon')
    assert r['ok'], r['msg']
    assert be.pv('/oak', 'rgb.r_set_man_exposure') is True and be.pv('/oak', 'rgb.r_iso') == 100
    # the camera has no r_whitebalance while it started on auto WB: the switch is left alone
    assert 'r_set_man_whitebalance left as it is' in r['msg']
    assert be.pv('/oak', 'rgb.r_set_man_whitebalance') is False
    r = op(srv, 'params_set', node='/oak', values={'rgb.r_set_man_whitebalance': True})
    assert not r['ok'] and 'undefined value' in r['msg'] and be.pv('/oak', 'rgb.r_set_man_whitebalance') is False
    assert op(srv, 'params_set', node='/oak', values={'rgb.r_set_man_whitebalance': False})['ok']   # off is always fine
    st, ctype, body = req(srv, 'GET', '/api/download?what=params&node=/oak&changed=1')
    assert st == 200 and b'r_iso: 100' in body
    op(srv, 'profile_apply', group='oak_rgb', name='as_shipped')
    assert be.pv('/oak', 'rgb.r_set_man_exposure') is False


def test_mission_flow_preflight_runlock_abort(console):
    app, srv, be = console
    op(srv, 'lease_take', name='Apon')
    r = op(srv, 'mission_start', mission='test_square_path')
    assert not r['ok'] and 'Give a reason' in r['msg']                   # manual checklist open
    r = op(srv, 'mission_start', mission='test_square_path', overrides={'side_m': 99})
    assert not r['ok'] and 'side_m' in r['msg']
    m = app.catalogue.get('test_square_path')
    for i in range(len(m.checklist)):
        assert op(srv, 'checklist_tick', mission=m.id, key=f'check{i}', value=True)['ok']
    r = op(srv, 'mission_get', id=m.id)
    assert r['data']['go'], r['data']['preflight']
    assert op(srv, 'competition_mode', on=True)['ok']
    r = op(srv, 'mission_start', mission=m.id, overrides={'side_m': 6}, wait_for_run_start=True)
    assert r['ok'], r['msg']
    run_id = r['data']['run_id']
    t0 = time.time()        # poll, not a fixed sleep: under a loaded colcon test the sim is slower
    while (app.telemetry.latest('mission') or {}).get('state') != 'WAITING_RUN_START' and time.time() - t0 < 5:
        time.sleep(0.05)
    assert (app.telemetry.latest('mission') or {}).get('state') == 'WAITING_RUN_START'
    assert op(srv, 'mission_release')['ok']
    t0 = time.time()
    while not app.authority.state()['run_lock'] and time.time() - t0 < 3:
        time.sleep(0.1)
    assert app.authority.state()['run_lock']
    r = op(srv, 'params_set', node='/detector', values={'conf_threshold': 0.3})
    assert not r['ok'] and 'RUN LOCK' in r['msg']
    assert not op(srv, 'mission_abort')['ok']
    assert not op(srv, 'competition_mode', on=False)['ok']
    assert op(srv, 'note', text='boat looks fine')['ok']                  # shore-side: allowed
    be.mission_abort()                                                    # the safety pilot's RC takeover, in sim terms
    t0 = time.time()
    while app.authority.state()['run_lock'] and time.time() - t0 < 3:
        time.sleep(0.1)
    assert op(srv, 'competition_mode', on=False)['ok']
    audit = op(srv, 'audit')['data']['items']
    assert any(a['op'] == 'mission_abort' and not a['ok'] for a in audit)
    assert os.path.exists(os.path.join(app.data_dir, 'runs', run_id + '.json'))


def test_snapshot_and_processes(console):
    app, srv, _ = console
    op(srv, 'lease_take', name='Apon')
    req(srv, 'GET', '/api/frame.jpg?view=colour&w=640')
    time.sleep(0.4)
    r = op(srv, 'snapshot', label='buoys')
    assert r['ok'] and os.path.exists(os.path.join(app.data_dir, 'snapshots', r['data']['file']))
    r = op(srv, 'process_stop', name='actuator_gate')
    assert not r['ok']
    assert not op(srv, 'process_start', name='mission')['ok']            # planned
    assert op(srv, 'lease_release')['ok']
