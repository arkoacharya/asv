"""pixhawk_relay: framing (no dependencies) and the relay against the simulator's pty
(pymavlink), including the unplug -> reopen time that motivated it (E-030)."""

import os
import socket
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)

from pixhawk_tools.core.framing import Framer, frame_length  # noqa: E402


def v2(payload_len, signed=False, fill=0x55):
    hdr = bytes([0xFD, payload_len, 0x01 if signed else 0x00, 0, 7, 1, 1, 0, 0, 0])
    return hdr + bytes([fill]) * payload_len + b'\x00\x00' + (bytes(13) if signed else b'')


def v1(payload_len):
    return bytes([0xFE, payload_len, 3, 1, 1, 0]) + bytes(payload_len) + b'\x00\x00'


def test_frame_lengths():
    assert frame_length(v2(9)) == 21 and frame_length(v2(9, signed=True)) == 34 and frame_length(v1(9)) == 17
    assert frame_length(bytes([0xFD, 9])) is None


def test_framer_splits_joins_and_resyncs():
    f = Framer()
    a, b, c = v2(9), v2(28, signed=True), v1(3)
    stream = b'\x00garbage' + a + b + c
    out = []
    for i in range(0, len(stream), 5):           # arrives in 5-byte pieces
        out += f.feed(stream[i:i + 5])
    assert out == [a, b, c] and f.skipped == 8 and f.frames == 3
    assert f.feed(a[:7]) == [] and f.buf
    f.reset()                                     # device reopened mid-frame
    assert not f.buf and f.feed(a) == [a]


pytest.importorskip('pymavlink')


def free_udp():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


class Client:
    """Stands in for MAVROS: a fixed local port talking to the relay."""

    def __init__(self, port, relay_port):
        from pymavlink.dialects.v20 import ardupilotmega as d
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', port))
        self.sock.settimeout(0.1)
        self.relay = ('127.0.0.1', relay_port)
        self.mav = d.MAVLink(None, srcSystem=245, srcComponent=191)
        self.mav.robust_parsing = True

    def heartbeats(self, seconds):
        n, end = 0, time.monotonic() + seconds
        while time.monotonic() < end:
            self.sock.sendto(self.mav.heartbeat_encode(18, 8, 0, 0, 4).pack(self.mav), self.relay)
            try:
                data, _ = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            for m in self.mav.parse_buffer(data) or []:
                if m.get_type() == 'HEARTBEAT' and m.get_srcSystem() == 1:
                    n += 1
        return n

    def drain(self):
        self.sock.settimeout(0.0)
        try:
            while True:
                self.sock.recvfrom(4096)
        except (BlockingIOError, socket.timeout):
            pass
        finally:
            self.sock.settimeout(0.1)

    def first_heartbeat(self, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.heartbeats(0.2):
                return time.monotonic() - t0
        return None


@pytest.fixture
def setup(tmp_path):
    pty_link = str(tmp_path / 'fake_pixhawk')
    env = dict(os.environ, PYTHONPATH=PKG + os.pathsep + os.environ.get('PYTHONPATH', ''))
    procs = []

    def start(*sim_args):
        relay_port, mavros_port = free_udp(), free_udp()
        procs.append(subprocess.Popen([sys.executable, '-m', 'pixhawk_tools.sim', '--pty', pty_link, '--preset',
                                       'linked', '--param', 'NET_ENABLE=0', '--quiet'] + list(sim_args), env=env))
        time.sleep(1.0)
        procs.append(subprocess.Popen([sys.executable, '-m', 'pixhawk_tools.relay', '--device', pty_link,
                                       '--relay-port', str(relay_port), '--mavros-port', str(mavros_port)],
                                      env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True))
        time.sleep(0.5)
        return Client(mavros_port, relay_port), procs[-1]
    yield start
    for p in procs:
        p.terminate()
        try:
            p.wait(5)
        except subprocess.TimeoutExpired:
            p.kill()


def test_relay_passes_both_ways(setup):
    client, _ = setup()
    assert client.heartbeats(2.5) >= 2


def test_relay_drops_strangers(setup):
    client, relay = setup()
    stranger = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    stranger.sendto(client.mav.heartbeat_encode(6, 8, 0, 0, 4).pack(client.mav), client.relay)
    assert client.heartbeats(1.5) >= 1                 # the real peer still works
    relay.terminate()
    out = relay.communicate(timeout=5)[0]
    assert 'UP:' in out


def test_relay_reopens_quickly_after_unplug(setup):
    """MAVROS alone: up to 30 s after a replug (E-030). The relay: well under 1 s."""
    client, relay = setup('--unplug-at', '4', '--replug-after', '3')    # sim clock: unplugged 4 -> 7 s
    assert client.heartbeats(1.0) >= 1                  # sim t ~ 2.5
    time.sleep(2.1)                                     # sim t ~ 4.6: unplugged
    client.drain()                                      # datagrams queued before the unplug
    assert client.heartbeats(0.6) == 0
    t = client.first_heartbeat(6.0)                     # from sim t ~ 5.2; replug at 7 (+ <= 1 s to a heartbeat)
    assert t is not None and t < 4.5, t
    relay.terminate()
    out = relay.communicate(timeout=5)[0]
    assert 'DOWN:' in out and 'reopened' in out
    import re
    outage = float(re.search(r'reopened, after ([0-9.]+) s', out).group(1))
    assert 2.9 <= outage <= 3.5, out                    # the 3 s unplug plus at most one 0.2 s retry
