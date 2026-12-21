"""Video recording (core/video.py): both ways of making the file, against a real H.265 stream
cut into per-frame packets like the camera driver sends them, and over HTTP against the
simulator. Needs the ffmpeg program (a package dependency); skipped without it."""
import http.client
import json
import os
import shutil
import subprocess
import sys
import threading
import time

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)

from asv_console.core.backend import Frame  # noqa: E402
from asv_console.core.video import HEVC, VideoRecorder, nal_type, split_nals  # noqa: E402

FFMPEG = shutil.which('ffmpeg')
pytestmark = pytest.mark.skipif(FFMPEG is None or shutil.which('ffprobe') is None, reason='needs ffmpeg + ffprobe')


def hevc_stream(tmp, repeat_headers: bool, frames: int = 90):
    """A 30 fps H.265 stream with a keyframe every 30 frames (as oak.yaml sets), cut into
    access units: [(bytes, keyframe)]."""
    out = os.path.join(str(tmp), f'src_{int(repeat_headers)}.h265')
    subprocess.run([FFMPEG, '-hide_banner', '-loglevel', 'error', '-y', '-f', 'lavfi', '-i',
                    f'testsrc=size=320x200:rate=30', '-frames:v', str(frames), '-c:v', 'libx265',
                    '-x265-params', f'keyint=30:min-keyint=30:bframes=0:repeat-headers={int(repeat_headers)}:log-level=error',
                    '-f', 'hevc', out], check=True)
    data = open(out, 'rb').read()
    aus, cur, has_vcl = [], [], False
    for a, b in split_nals(data):
        t = nal_type(data, a, b, HEVC)
        first_slice = t < 32 and data[data.find(b'\x00\x00\x01', a) + 5] & 0x80
        if has_vcl and (t in (32, 33, 34, 35, 39) or first_slice):
            aus.append(cur)
            cur, has_vcl = [], False
        cur.append((t, data[a:b]))
        has_vcl = has_vcl or t < 32
    aus.append(cur)
    return [(b''.join(n for _, n in au), any(16 <= t <= 21 for t, _ in au)) for au in aus]


def decoder_errors(path):
    """What a decoder says about the file (missing references, broken slices), nothing else."""
    r = subprocess.run(['ffprobe', '-v', 'error', '-count_frames', '-show_entries', 'stream=nb_read_frames',
                        '-of', 'csv=p=0', path], capture_output=True, text=True)
    return r.stderr.strip()


def probe(path):
    r = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-count_frames', '-show_entries',
                        'stream=codec_name,width,height,nb_read_frames:format=duration', '-of', 'json', path],
                       capture_output=True, text=True, check=True)
    j = json.loads(r.stdout)
    st = j['streams'][0]
    return st['codec_name'], st['width'], st['height'], int(st['nb_read_frames']), float(j['format']['duration'])


class FakeCamera:
    """Backend stand-in: encoded packets at 30 Hz (or none) and colour frames."""

    def __init__(self, packets=None, start_at=0, colour=True, pause=None):
        self.packets, self.i = packets, start_at
        self.pause = pause            # (from_s, to_s): camera gone; packets in between are lost
        self.cb = None
        self.colour_on = colour
        self.seq = 0
        self.stop_evt = threading.Event()
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def video_packets(self, cb):
        if cb is None:
            self.cb = None
            return True, 'stopped'
        if not self.packets:
            return False, 'no H.265 publisher (raw mode)'
        self.cb = cb
        return True, '/oak/rgb/image_raw/ffmpeg'

    def _run(self):
        t0 = time.monotonic()
        k = 0
        while not self.stop_evt.is_set():
            k += 1
            self.seq += 1
            gone = self.pause and self.pause[0] <= time.monotonic() - t0 < self.pause[1]
            if self.cb and self.packets:
                data, key = self.packets[self.i % len(self.packets)]
                self.i += 1
                if not gone:
                    self.cb(data, key, int(1e9 * (1000 + k / 30.0)), 'hevc')
            time.sleep(max(0.0, t0 + k / 30.0 - time.monotonic()))

    def colour(self):
        if not self.colour_on:
            return None
        img = np.zeros((400, 640, 3), np.uint8)
        img[:, (self.seq * 7) % 640] = 255
        return Frame(self.seq, 0, img)

    def image_lease(self, kind):
        pass

    def image_status(self, kind):
        return 'no image publisher on /oak/rgb/image_raw' if not self.colour_on else ''

    def close(self):
        self.stop_evt.set()


def wait_idle(rec, timeout=20.0):
    t = time.monotonic() + timeout
    while rec.busy and time.monotonic() < t:
        rec.tick()
        time.sleep(0.05)
    assert not rec.busy, rec.status()


def test_camera_stream_written_without_reencoding_from_a_keyframe(tmp_path):
    pk = hevc_stream(tmp_path, repeat_headers=True)
    cam = FakeCamera(pk, start_at=10)                     # joins in the middle of a GOP
    rec = VideoRecorder(str(tmp_path / 'v'), FFMPEG)
    ok, msg = rec.start(cam, 2.0, 'gate test', 'apon')
    assert ok and 'full quality' in msg
    wait_idle(rec)
    cam.close()
    items = rec.videos()
    assert len(items) == 1 and items[0]['file'].endswith('_gate-test.mp4'), items
    codec, w, h, n, dur = probe(rec.path(items[0]['file']))
    assert (codec, w, h) == ('hevc', 320, 200)
    assert 50 <= n <= 66 and 1.6 <= dur <= 2.3, (n, dur)       # ~2 s at 30 fps, from the first keyframe
    meta = json.load(open(os.path.join(rec.video_dir, items[0]['name'] + '.json')))
    assert meta['mode'] == 'camera' and meta['who'] == 'apon' and meta['stop_reason'] == 'time up'
    assert abs(meta['fps_out'] - 30.0) < 0.5
    assert not os.path.exists(os.path.join(rec.video_dir, items[0]['name'] + '.h265'))   # converted


def test_keyframes_without_headers_fall_back_to_reencoding(tmp_path):
    pk = hevc_stream(tmp_path, repeat_headers=False)      # headers only at the very start
    cam = FakeCamera(pk, start_at=40)                      # joined later: never sees them
    rec = VideoRecorder(str(tmp_path / 'v'), FFMPEG, wait_key_s=1.5, fps=10, width=320)
    assert rec.start(cam, 2.0, '', 'apon')[0]
    wait_idle(rec)
    cam.close()
    it = rec.videos()[0]
    assert 'stream headers' in it['reason'] and it['mode'] == 'encode' and not it['note']
    codec, w, h, n, dur = probe(rec.path(it['file']))
    assert (codec, w, h) == ('h264', 320, 200) and 18 <= n <= 22, (codec, w, h, n)


def test_raw_mode_encodes_and_camera_mode_refuses(tmp_path):
    cam = FakeCamera(None)
    rec = VideoRecorder(str(tmp_path / 'v'), FFMPEG, fps=10, width=640)
    ok, msg = rec.start(cam, 1.0, 'raw', 'apon', mode='camera')
    assert not ok and 'raw mode' in msg
    ok, msg = rec.start(cam, 1.5, 'raw', 'apon')
    assert ok and 're-encoded on the Jetson' in msg
    st = None
    for _ in range(40):
        rec.tick()
        st = rec.status()
        if st['state'] == 'recording':
            break
        time.sleep(0.05)
    assert st['mode'] == 'encode' and 'not re-encoded' not in st['mode_text']
    wait_idle(rec)
    codec, w, h, n, dur = probe(rec.path(rec.videos()[0]['file']))
    assert (codec, w, h) == ('h264', 640, 400) and 13 <= n <= 17 and 1.2 <= dur <= 1.8, (n, dur)
    cam.close()


def test_refusals_cancel_no_picture_and_files(tmp_path):
    cam = FakeCamera(hevc_stream(tmp_path, True), start_at=5, colour=False)
    rec = VideoRecorder(str(tmp_path / 'v'), FFMPEG, max_s=600, wait_frame_s=1.0)
    assert not rec.start(cam, 0, '', 'a')[0] and not rec.start(cam, 601, '', 'a')[0]
    assert not rec.start(cam, 'x', '', 'a')[0] and not rec.start(cam, 5, '', 'a', mode='bogus')[0]
    big = VideoRecorder(str(tmp_path / 'v'), FFMPEG, min_free_gb=1e9)
    ok, msg = big.start(cam, 5, '', 'a')
    assert not ok and 'free' in msg
    # stop before the first keyframe arrives: nothing left behind
    cam.cb = None
    cam.packets_saved, cam.packets = cam.packets, [(b'\x00\x00\x01\x02\x01xx', False)] * 3   # never a keyframe
    assert rec.start(cam, 5, 'cancel', 'a')[0]
    ok, msg = rec.stop()
    assert ok and 'cancelled' in msg and not rec.busy and os.listdir(rec.video_dir) == []
    # no packets and no picture: an error, not a hang
    cam.packets = None
    ok, _ = rec.start(cam, 5, 'nopic', 'a')
    assert ok
    wait_idle(rec, 5)
    assert 'no camera picture' in rec.status()['error'] and rec.videos() == []
    # file names: only plain names inside the folder
    assert rec.path('../etc/passwd') is None and rec.path('/etc/passwd') is None and rec.path('x.txt') is None
    assert not rec.delete('nothing.mp4')[0]
    cam.close()


def test_video_over_http_against_the_simulator(tmp_path):
    from asv_console.core.app import App
    from asv_console.core.server import ConsoleServer
    from asv_console.core.sim import SimBackend
    from asv_console.sim_main import build_config, default_paths, web_dir
    paths = default_paths()
    cfg = build_config(paths, sim=True)
    cfg.update(data_dir=str(tmp_path), bag_dir=str(tmp_path / 'bags'), video_dir=str(tmp_path / 'videos'),
               port=0, host='127.0.0.1', video_fps=10.0, video_width=640)
    app = App(cfg, SimBackend(os.path.join(paths['bringup_cfg'], 'course', 'sim_lake.yaml')), web_dir())
    srv = ConsoleServer(app, web_dir(), '127.0.0.1', 0)
    app.start()
    srv.start()

    def call(op_name, client='A', **a):
        c = http.client.HTTPConnection('127.0.0.1', srv.port, timeout=10)
        c.request('POST', '/api/op', json.dumps(dict(a, op=op_name, client=client)), {'Content-Type': 'application/json'})
        out = json.loads(c.getresponse().read())
        c.close()
        return out

    def get(path, headers=None):
        c = http.client.HTTPConnection('127.0.0.1', srv.port, timeout=10)
        c.request('GET', path, headers=headers or {})
        r = c.getresponse()
        body = r.read()
        c.close()
        return r.status, dict(r.getheaders()), body
    try:
        time.sleep(1.0)
        assert not call('video_start', duration_s=2)['ok']                 # needs control
        assert call('lease_take', name='Apon')['ok']
        r = call('video_start', duration_s=2, label='sim')
        assert r['ok'], r['msg']
        assert not call('video_start', duration_s=2)['ok']                 # one at a time
        t = time.monotonic() + 15
        while app.video.busy and time.monotonic() < t:
            time.sleep(0.1)
        items = call('video_list')['data']['items']
        assert len(items) == 1 and items[0]['mode'] == 'encode', items
        fn = items[0]['file']
        meta = json.load(open(os.path.join(str(tmp_path / 'videos'), items[0]['name'] + '.json')))
        assert 'rgb.r_iso' in meta['meta']['camera']                      # camera settings at the start
        st, hd, body = get(f'/api/video?file={fn}', {'Range': 'bytes=0-99'})
        assert st == 206 and len(body) == 100 and hd['Content-Range'].endswith('/' + str(os.path.getsize(app.video.path(fn))))
        st, hd, body = get(f'/api/video?file={fn}&dl=1')
        assert st == 200 and body[4:8] == b'ftyp' and 'attachment' in hd['Content-Disposition']
        assert get('/api/video?file=../console.yaml')[0] == 404
        assert not call('video_delete', client='B', file=fn)['ok']        # control again
        assert call('video_delete', file=fn)['ok'] and call('video_list')['data']['items'] == []
    finally:
        srv.stop()
        app.stop()


def test_keyframes_found_without_the_driver_flag_and_clear_waiting_reasons(tmp_path):
    pk = [(data, False) for data, _ in hevc_stream(tmp_path, repeat_headers=True)]   # flag never set
    cam = FakeCamera(pk, start_at=10)
    rec = VideoRecorder(str(tmp_path / 'v'), FFMPEG)
    assert rec.start(cam, 1.5, 'noflag', 'a')[0]
    wait_idle(rec)
    it = rec.videos()[0]
    assert it['mode'] == 'camera' and probe(rec.path(it['file']))[0] == 'hevc'
    # a publisher but no packets at all: says so (and re-encodes in auto mode)
    silent = FakeCamera(None)
    silent.video_packets = lambda cb: (True, '/oak/rgb/image_raw/ffmpeg') if cb else (True, 'stopped')
    rec2 = VideoRecorder(str(tmp_path / 'w'), FFMPEG, wait_key_s=1.0, fps=10, width=320)
    assert rec2.start(silent, 3, '', 'a', mode='camera')[0]
    wait_idle(rec2, 5)
    assert 'no H.265 packets from the camera within 1 s' in rec2.status()['error']
    cam.close()
    silent.close()


def test_camera_dropout_mid_recording_resumes_at_a_keyframe_and_keeps_real_time(tmp_path):
    """The camera vanishes for 1.5 s and comes back mid-GOP (packets lost while ROS re-discovers
    it): no broken frames, the video keeps its real length (the gap is a frozen frame)."""
    pk = hevc_stream(tmp_path, True, frames=90)
    cam = FakeCamera(pk, start_at=0, pause=(2.0, 3.5))
    rec = VideoRecorder(str(tmp_path / 'v'), FFMPEG)
    assert rec.start(cam, 5.0, 'dropout', 'a')[0]
    wait_idle(rec)
    cam.close()
    it = rec.videos()[0]
    path = rec.path(it['file'])
    assert decoder_errors(path) == '', decoder_errors(path)
    codec, w, h, n, dur = probe(path)
    assert codec == 'hevc' and 4.5 <= dur <= 5.5, dur            # real time, not frames/30
    assert 'interrupted 1x' in it['note'], it
    meta = json.load(open(os.path.join(rec.video_dir, it['name'] + '.json')))
    assert len(meta['gaps']) == 1 and 1.2 <= meta['gaps'][0]['len_s'] <= 1.8, meta['gaps']
    assert not os.path.exists(path[:-4] + '.h265')                # the backup was removed


def test_live_writer_dies_mp4_rebuilt_from_the_backup(tmp_path):
    pk = hevc_stream(tmp_path, True, frames=90)
    cam = FakeCamera(pk, start_at=5)
    rec = VideoRecorder(str(tmp_path / 'v'), FFMPEG)
    assert rec.start(cam, 3.0, 'muxdies', 'a')[0]
    t = time.monotonic() + 5
    while rec._mux is None and time.monotonic() < t:
        time.sleep(0.05)
    time.sleep(1.0)
    rec._mux.kill()                                               # the live ffmpeg dies
    wait_idle(rec)
    cam.close()
    it = rec.videos()[0]
    assert it['file'].endswith('.mp4') and 'made from the backup stream' in it['note'], it
    assert decoder_errors(rec.path(it['file'])) == '' and probe(rec.path(it['file']))[3] >= 60
