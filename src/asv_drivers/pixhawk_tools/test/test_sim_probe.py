"""The probe against the simulator, one scenario per refusal the real ArduPilot makes.

Each scenario was first seen against ArduPilot Rover 4.7.2 SITL with the same probe
(docs/sensors/pixhawk.md, "Simulator vs SITL"); these tests keep the simulator honest and
the probe's diagnoses right. Needs pymavlink (CI installs it; skipped without it).
"""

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
sys.path.insert(0, PKG)
REPO = os.path.abspath(os.path.join(PKG, '..', '..', '..'))
BASELINE = os.path.join(REPO, 'src', 'asv_bringup', 'config', 'boat', 'ardupilot_link.yaml')

from pixhawk_tools import probe  # noqa: E402


def free_port(kind=socket.SOCK_STREAM):
    s = socket.socket(socket.AF_INET, kind)
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


class Sim:
    def __init__(self, tmp_path, *args, linked=False):
        self.usb = free_port()
        self.p1 = free_port(socket.SOCK_DGRAM)
        self.p2 = free_port(socket.SOCK_DGRAM)
        self.state = str(tmp_path / 'sim_state.json')
        self.baseline = BASELINE
        self.pty = str(tmp_path / 'fake_pixhawk') if '@pty' in args else None
        if (linked or self.pty) and os.path.exists(BASELINE):
            import yaml
            with open(BASELINE) as f:
                d = yaml.safe_load(f)
            d['network'].update(mavros_port=self.p1, tools_port=self.p2)
            if self.pty:
                d['link'].update(type='usb', usb_device=self.pty)
            self.baseline = str(tmp_path / 'link.yaml')
            with open(self.baseline, 'w') as f:
                yaml.safe_dump(d, f)
        cmd = [sys.executable, '-m', 'pixhawk_tools.sim', '--usb', str(self.usb), '--loopback', '--quiet',
               '--state', self.state]
        if linked:
            cmd += ['--preset', 'linked', '--param', 'NET_P1_PORT=%d' % self.p1, '--param', 'NET_P2_PORT=%d' % self.p2]
        cmd += [str(tmp_path / 'fake_pixhawk') if x == '@pty' else x for x in args]
        env = dict(os.environ, PYTHONPATH=PKG + os.pathsep + os.environ.get('PYTHONPATH', ''))
        self.proc = subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        time.sleep(1.2)

    def close(self):
        self.proc.terminate()
        try:
            self.proc.wait(5)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def run_probe(tmp_path, url, *extra, transport='usb', baseline=BASELINE, link='eth'):
    if not os.path.exists(BASELINE):
        pytest.skip('asv_bringup sources not next to pixhawk_tools')
    out = str(tmp_path / 'probe.json')
    args = ['--transport', transport, '--baseline', baseline, '--seconds', '2', '--json', out, '--timeout', '5',
            '--link', link] + list(extra)
    if url:
        args = ['--url', url] + args
    rc = probe.main(args)
    with open(out) as f:
        d = json.load(f)
    checks = {c['name']: c for c in d['checks']}
    return rc, checks, d['facts']


@pytest.fixture
def sim_factory(tmp_path):
    sims = []

    def make(*args, linked=False):
        s = Sim(tmp_path, *args, linked=linked)
        sims.append(s)
        return s
    yield make
    for s in sims:
        s.close()


def test_factory_board_configured_over_usb(tmp_path, sim_factory):
    s = sim_factory()
    rc, c, f = run_probe(tmp_path, 'tcp:127.0.0.1:%d' % s.usb, '--apply-link-params', '--reboot', '--no-override')
    # The link is set up; PILOT_STEER_TYPE stays 0 until the vehicle mapping is applied (console
    # Vehicle view, T-414: its only writer), so that is the one FAIL left.
    fails = [k for k, v in c.items() if v['level'] == 'FAIL']
    assert rc == 1 and fails == ['hazard PILOT_STEER_TYPE'], fails
    assert 'Vehicle view' in c['hazard PILOT_STEER_TYPE']['detail']
    for n in ('NET_ENABLE', 'NET_P1_TYPE', 'NET_P1_PORT', 'NET_P1_IP3', 'NET_P2_PORT', 'MAV_GCS_SYSID', 'RC_OVERRIDE_TIME'):
        assert c['param ' + n]['level'] == 'PASS', (n, c['param ' + n])
    assert c['set NET_ENABLE']['level'] == 'PASS' and c['set NET_P1_PORT']['level'] == 'PASS'
    assert f['params']['NET_P1_IP3'] == 10 and f['params']['MAV_GCS_SYSID'] == 245
    with open(s.state) as fh:
        assert json.load(fh)['params']['NET_P2_TYPE'] == 2          # persisted like the board's flash


def test_linked_board_over_tools_port(tmp_path, sim_factory):
    s = sim_factory(linked=True)
    rc, c, f = run_probe(tmp_path, 'udpout:127.0.0.1:%d' % s.p2, transport='eth', baseline=s.baseline)
    assert rc == 0
    assert c['rate RC_CHANNELS']['level'] == 'PASS' and c['rate SERVO_OUTPUT_RAW']['level'] == 'PASS'
    assert c['packet loss']['level'] == 'PASS' and c['round trip']['level'] == 'PASS'
    assert c['override handshake']['level'] == 'PASS'
    assert c['override timeout']['level'] == 'PASS' and 0.4 < f['override']['measured_timeout_s'] < 0.75
    assert f['override']['channel'] == 16


def test_override_refused_wrong_gcs_id(tmp_path, sim_factory):
    s = sim_factory('--param', 'MAV_GCS_SYSID=255', linked=True)
    rc, c, _ = run_probe(tmp_path, 'udpout:127.0.0.1:%d' % s.p2, transport='eth', baseline=s.baseline)
    assert rc == 1
    h = c['override handshake']
    assert h['level'] == 'FAIL' and 'REFUSED' in h['value'] and 'MAV_GCS_SYSID = 255' in h['detail']
    assert c['param MAV_GCS_SYSID']['level'] == 'FAIL'


def test_apply_without_reboot_judges_the_new_values(tmp_path, sim_factory):
    # bench 2026-12-24: params set "ok" but RESULT stayed FAIL on the values read before the write
    s = sim_factory('--param', 'MAV_GCS_SYSID=255', '--param', 'RC_OVERRIDE_TIME=3', linked=True)
    rc, c, _ = run_probe(tmp_path, 'udpout:127.0.0.1:%d' % s.p2, '--apply-link-params', transport='eth',
                         baseline=s.baseline)
    assert c['set MAV_GCS_SYSID']['level'] == 'PASS' and c['set RC_OVERRIDE_TIME']['level'] == 'PASS'
    assert c['param MAV_GCS_SYSID']['level'] == 'PASS' and c['param RC_OVERRIDE_TIME']['level'] == 'PASS'
    assert c['hazard RC_OVERRIDE_TIME']['level'] == 'PASS'
    assert c['override handshake']['level'] == 'PASS' and rc == 0


def test_override_refused_switch_low(tmp_path, sim_factory):
    s = sim_factory('--param', 'RC12_OPTION=46', '--switch', 'low', linked=True)
    rc, c, f = run_probe(tmp_path, 'udpout:127.0.0.1:%d' % s.p2, transport='eth', baseline=s.baseline)
    h = c['override handshake']
    assert h['level'] == 'FAIL' and 'RC12 is LOW' in h['detail']
    assert c['override switch']['level'] == 'PASS' and f['override_switch_channel'] == 12


def test_switch_high_accepts_and_skips_its_channel(tmp_path, sim_factory):
    s = sim_factory('--param', 'RC16_OPTION=46', '--switch', 'high', linked=True)
    rc, c, f = run_probe(tmp_path, 'udpout:127.0.0.1:%d' % s.p2, transport='eth', baseline=s.baseline)
    assert c['override handshake']['level'] == 'PASS' and f['override']['channel'] == 15


def test_no_receiver(tmp_path, sim_factory):
    s = sim_factory('--rc', 'none', linked=True)
    rc, c, f = run_probe(tmp_path, 'udpout:127.0.0.1:%d' % s.p2, transport='eth', baseline=s.baseline)
    assert c['override handshake']['level'] == 'PASS'
    t = c['override timeout']
    assert t['level'] == 'WARN' and 'no RC receiver' in t['value'] and 'bound receiver' in t['detail']
    assert c['override release']['level'] == 'INFO'          # value held: ArduPilot's no-receiver behaviour


def test_override_time_zero_is_refused_and_flagged(tmp_path, sim_factory):
    s = sim_factory('--param', 'RC_OVERRIDE_TIME=0', linked=True)
    rc, c, _ = run_probe(tmp_path, 'udpout:127.0.0.1:%d' % s.p2, transport='eth', baseline=s.baseline)
    assert rc == 1 and c['hazard RC_OVERRIDE_TIME']['level'] == 'FAIL'
    assert 'RC_OVERRIDE_TIME = 0' in c['override handshake']['detail']


def test_firmware_46_old_names(tmp_path, sim_factory):
    s = sim_factory('--firmware', '4.6.3', linked=True)
    rc, c, f = run_probe(tmp_path, 'udpout:127.0.0.1:%d' % s.p2, transport='eth', baseline=s.baseline)
    assert rc == 0
    assert c['param SYSID_MYGCS']['level'] == 'PASS' and 'param MAV_GCS_SYSID' not in c
    assert f['firmware'] == '4.6.3' and c['override handshake']['level'] == 'PASS'


def test_firmware_without_networking(tmp_path, sim_factory):
    s = sim_factory('--firmware', '4.4.4')
    rc, c, _ = run_probe(tmp_path, 'tcp:127.0.0.1:%d' % s.usb, '--no-override')
    assert rc == 1 and c['firmware']['level'] == 'FAIL' and '4.5' in c['firmware']['detail']


def test_lossy_link(tmp_path, sim_factory):
    s = sim_factory('--drop', '0.05', linked=True)
    rc, c, f = run_probe(tmp_path, 'udpout:127.0.0.1:%d' % s.p2, '--no-override', transport='eth', baseline=s.baseline)
    assert c['packet loss']['level'] in ('WARN', 'FAIL') and f['loss']['lost'] > 0


def test_nothing_answers(tmp_path):
    if not os.path.exists(BASELINE):
        pytest.skip('no baseline')
    rc = probe.main(['--url', 'udpout:127.0.0.1:%d' % free_port(socket.SOCK_DGRAM), '--baseline', BASELINE,
                     '--timeout', '1.5'])
    assert rc == 2


# --------------------------------------------------------------------------- USB link (C-020)
def test_usb_link_over_a_tty(tmp_path, sim_factory):
    """The boat link as configured (link.type usb): the probe finds the device from the
    baseline, nobody holds it, it opens it directly; USB-only settings checked."""
    s = sim_factory('--pty', '@pty', linked=True)
    rc, c, f = run_probe(tmp_path, None, transport='auto', baseline=s.baseline, link='usb')
    assert rc == 0, c
    assert f['transport'] == 'usb' and f['url'] == s.pty
    assert c['param SERIAL0_PROTOCOL']['level'] == 'PASS' and 'param NET_ENABLE' not in c
    assert c['override handshake']['level'] == 'PASS' and c['packet loss']['level'] == 'PASS'


def test_usb_link_refuses_a_held_device(tmp_path, sim_factory):
    s = sim_factory('--pty', '@pty', linked=True)
    holder = subprocess.Popen(['sleep', '30'], stdin=open(s.pty, 'rb'))
    try:
        time.sleep(0.3)
        rc = probe.main(['--baseline', s.baseline, '--link', 'usb', '--timeout', '2'])
        assert rc == 2                                   # refused before touching the port
    finally:
        holder.kill()


def test_usb_unplug_and_replug(tmp_path, sim_factory):
    """Pulling the cable removes the device; after the replug it is back under the same name
    (udev symlink), and a fresh connection gets heartbeats again."""
    from pixhawk_tools.mavio import MavIO
    s = sim_factory('--pty', '@pty', '--unplug-at', '2.5', '--replug-after', '2', linked=True)
    io = MavIO(s.pty, 115200)
    assert io.wait_heartbeat(3)
    io.close()
    time.sleep(2.0)                                       # inside the unplugged window
    assert not os.path.exists(s.pty)
    time.sleep(2.5)
    assert os.path.exists(s.pty)                         # same name again (the kernel may reuse the tty)
    io = MavIO(s.pty, 115200)
    assert io.wait_heartbeat(3)
    io.close()
