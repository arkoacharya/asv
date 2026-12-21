"""Recorder with a stand-in for `ros2 bag record`: a Python child that creates the bag
directory, writes into it until SIGINT, then closes (or, for one test, ignores SIGINT)."""
import json
import re
import os
import sys
import time
import urllib.request

import pytest

from asv_viewer.core import recorder as rec
from asv_viewer.core.recorder import Recorder
from asv_viewer.core.server import Source, ViewerServer

FAKE_BAG = r'''
import os, signal, sys, time
out, mode = sys.argv[1], sys.argv[2]
os.makedirs(out)
stop = []
if mode == 'stubborn':
    signal.signal(signal.SIGINT, signal.SIG_IGN)
else:
    signal.signal(signal.SIGINT, lambda *a: stop.append(1))
with open(os.path.join(out, 'bag_0.mcap'), 'wb') as f:
    while not stop:
        f.write(b'x' * 1000); f.flush(); time.sleep(0.02)
    f.write(b'closed')
with open(os.path.join(out, 'metadata.yaml'), 'w') as f:
    f.write('ok')
'''


def fake(mode='normal'):
    return lambda out, preset: [sys.executable, '-c', FAKE_BAG, out, mode]


def wait_idle(r, timeout=10.0):
    t = time.monotonic()
    while r.state()['state'] != rec.IDLE:
        assert time.monotonic() - t < timeout, r.state()
        time.sleep(0.05)
    return r.state()


def test_records_for_the_requested_time_and_closes_cleanly(tmp_path):
    r = Recorder(str(tmp_path), min_free_gb=0.0, command=fake())
    t0 = time.monotonic()
    s = r.start(1.5, 'wall 3m!', 'camera')
    assert s['state'] == rec.RECORDING and s['name'].endswith('_wall_3m')
    with pytest.raises(RuntimeError):
        r.start(5)                               # one at a time
    last = wait_idle(r)['last']
    took = time.monotonic() - t0
    assert 1.4 < took < 3.0
    assert last['ok'] and last['reason'] == 'time up' and last['bytes'] > 0
    with open(os.path.join(last['path'], 'bag_0.mcap'), 'rb') as f:
        assert f.read().endswith(b'closed')      # stopped by SIGINT, not killed
    assert r.recent()[0]['name'] == last['name']


def test_stop_early(tmp_path):
    r = Recorder(str(tmp_path), min_free_gb=0.0, command=fake())
    r.start(60)
    time.sleep(0.5)
    r.stop()
    last = wait_idle(r)['last']
    assert last['ok'] and last['reason'] == 'stopped by operator' and last['recorded_s'] < 5


def test_recorder_that_ignores_sigint_is_killed_after_grace(tmp_path):
    r = Recorder(str(tmp_path), min_free_gb=0.0, command=fake('stubborn'), stop_grace_s=0.5)
    r.start(1)
    last = wait_idle(r)['last']
    assert last['recorded_s'] < 4


def test_child_that_fails_reports_its_output(tmp_path):
    r = Recorder(str(tmp_path), min_free_gb=0.0,
                 command=lambda out, p: [sys.executable, '-c', 'print("no such topic"); raise SystemExit(3)'])
    r.start(5)
    last = wait_idle(r)['last']
    assert not last['ok'] and 'rc 3' in last['reason'] and 'no such topic' in last['error']


@pytest.mark.parametrize('secs', [0, -1, 3601, 'abc', None])
def test_bad_durations_refused(tmp_path, secs):
    with pytest.raises(ValueError):
        Recorder(str(tmp_path), min_free_gb=0.0, command=fake()).start(secs)


def test_bad_preset_and_full_disk_refused(tmp_path):
    with pytest.raises(ValueError):
        Recorder(str(tmp_path), min_free_gb=0.0, command=fake()).start(5, preset='video')
    with pytest.raises(RuntimeError):
        Recorder(str(tmp_path), min_free_gb=1e9, command=fake()).start(5)


def test_commands():
    cam = rec.default_command('/b/x', 'camera')                       # H.265 mode
    assert cam[:4] == ['ros2', 'bag', 'record', '-s'] and '/oak/rgb/image_raw/ffmpeg' in cam
    assert '/oak/rgb/image_raw' not in cam and '/oak/stereo/image_raw' not in cam
    raw = rec.default_command('/b/x', 'camera', colour_raw=True)      # rgb:=raw, simulation
    assert '/oak/rgb/image_raw' in raw and not any(t.endswith('/ffmpeg') for t in raw)
    assert '/oak/stereo/image_raw' in rec.default_command('/b/x', 'camera_depth', colour_raw=True)
    allc = rec.default_command('/b/x', 'all')
    assert '--all' in allc and rec.exclude_all(False) in allc
    assert rec.exclude_all(True) in rec.default_command('/b/x', 'all', colour_raw=True)
    assert rec.safe_label('../../etc passwd') == 'etc_passwd' and rec.safe_label('') == 'viewer'
    assert 'raw' in rec.preset_titles(True)['camera'] and 'H.265' in rec.preset_titles(False)['camera']


@pytest.mark.parametrize('topic, raw_mode_kept, h265_mode_kept', [
    ('/oak/rgb/image_raw', True, True),
    ('/oak/rgb/image_raw/ffmpeg', False, True),        # on-demand encoder in raw mode, the camera's own in H.265 mode
    ('/oak/rgb/image_raw/compressed', False, False),
    ('/oak/stereo/image_raw', True, True),
    ('/oak/stereo/image_raw/compressedDepth', False, False),
    ('/oak/stereo/image_raw/ffmpeg', False, False),
    ('/oak/stereo/image_raw/zstd', False, False),
    ('/oak/rgb/image_decoded', False, False),
    ('/vn200/imu', True, True),
    ('/tf', True, True),
])
def test_record_all_never_wakes_an_encoder(topic, raw_mode_kept, h265_mode_kept):
    # rosbag2 matches --exclude-regex against the whole topic name (std::regex_match)
    assert (re.fullmatch(rec.exclude_all(True), topic) is None) == raw_mode_kept
    assert (re.fullmatch(rec.exclude_all(False), topic) is None) == h265_mode_kept


class RecSource(Source):
    def __init__(self, r):
        self.recorder = r

    def jpeg(self, mode):
        return 0, b''

    def depth(self, u, v):
        return {}

    def status(self):
        return {}


def call(port, path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request('http://127.0.0.1:%d%s' % (port, path), data=data,
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, json.loads(resp.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_http_start_status_stop(tmp_path):
    s = ViewerServer(RecSource(Recorder(str(tmp_path), min_free_gb=0.0, command=fake())),
                     host='127.0.0.1', port=0)
    s.start()
    try:
        assert call(s.port, '/record')[1]['state'] == 'idle'
        code, st = call(s.port, '/record/start', {'seconds': 30, 'label': 'x', 'preset': 'camera'})
        assert code == 200 and st['state'] == 'recording'
        assert call(s.port, '/record/start', {'seconds': 30})[0] == 409
        assert call(s.port, '/record/start', {'seconds': 'x'})[0] in (400, 409)
        time.sleep(0.3)
        st = call(s.port, '/record')[1]
        assert st['state'] == 'recording' and 0 < st['elapsed_s'] < 30
        assert call(s.port, '/record/stop', {})[0] == 200
        last = wait_idle(s.source.recorder)['last']
        assert last['ok'] and call(s.port, '/record')[1]['recent'][0]['name'] == last['name']
    finally:
        s.stop()


def test_without_recorder_panel_is_hidden():
    s = ViewerServer(RecSource(None), host='127.0.0.1', port=0)
    s.start()
    try:
        assert call(s.port, '/record')[1]['state'] == 'unavailable'
        assert call(s.port, '/record/start', {'seconds': 5})[0] == 404
    finally:
        s.stop()
