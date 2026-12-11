"""MP4 recorder with a real ffmpeg: frames pushed like the colour callback does, then the file
checked with ffprobe (frame count, size, codec, index at the front) and the frame CSV."""
import csv
import json
import os
import shutil
import subprocess
import threading
import time
import urllib.request

import pytest

from asv_viewer.core import video as vmod
from asv_viewer.core.server import Source, ViewerServer
from asv_viewer.core.video import VideoRecorder

pytestmark = pytest.mark.skipif(shutil.which('ffmpeg') is None or shutil.which('ffprobe') is None,
                                reason='needs ffmpeg and ffprobe')
W, H = 320, 200


def frame(i, w=W, h=H):
    return bytes([(i * 7) % 256, (i * 13) % 256, 128]) * (w * h)


def feed(rec, n, hz=30.0, start_ns=1_765_000_000_000_000_000, w=W, h=H):
    for i in range(n):
        rec.add_frame(frame(i, w, h), w, h, start_ns + int(i * 1e9 / hz))
        time.sleep(1.0 / hz)


def wait_idle(rec, timeout=30.0):
    t = time.monotonic()
    while rec.state()['state'] != vmod.IDLE:
        assert time.monotonic() - t < timeout, rec.state()
        time.sleep(0.05)
    return rec.state()['last']


def probe(path):
    out = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-count_frames',
                          '-show_entries', 'stream=codec_name,width,height,nb_read_frames,avg_frame_rate',
                          '-of', 'json', path], capture_output=True, text=True, check=True).stdout
    return json.loads(out)['streams'][0]


def test_records_every_frame_for_the_set_time(tmp_path):
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0, threads=2)
    s = rec.start(1.0, 'bench wall', fps_hint=30.0)
    assert s['state'] == vmod.WAITING and s['name'].endswith('_bench_wall')
    assert rec.wants_frames
    feed(rec, 60)                                  # 2 s offered, 1 s wanted
    last = wait_idle(rec)
    assert last['ok'] and last['reason'] == 'time up' and last['dropped'] == 0, last
    assert 25 <= last['frames'] <= 35 and last['fps'] == pytest.approx(30.0, rel=0.05)
    mp4 = os.path.join(str(tmp_path), last['file'])
    st = probe(mp4)
    assert st['codec_name'] == 'h264' and (st['width'], st['height']) == (W, H)
    assert int(st['nb_read_frames']) == last['frames']                 # every frame, none added
    data = open(mp4, 'rb').read(1 << 16)
    assert data.find(b'moov') < data.find(b'mdat') or data.find(b'mdat') < 0   # index first
    rows = list(csv.DictReader(open(os.path.join(str(tmp_path), last['file'][:-4] + '_frames.csv'))))
    assert len(rows) == last['frames'] and rows[0]['frame'] == '0'
    assert int(rows[1]['stamp_ns']) - int(rows[0]['stamp_ns']) == int(1e9 / 30)
    assert not any(f.endswith('.part.mp4') for f in os.listdir(str(tmp_path)))
    assert not rec.wants_frames
    assert rec.recent()[0]['file'] == last['file'] and rec.recent()[0]['csv']


def test_real_rate_corrects_the_nominal_one(tmp_path):
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0, threads=2)
    rec.start(1.0, fps_hint=30.0)                 # camera actually sends 15 fps
    feed(rec, 30, hz=15.0)
    last = wait_idle(rec)
    st = probe(os.path.join(str(tmp_path), last['file']))
    num, den = st['avg_frame_rate'].split('/')
    assert float(num) / float(den) == pytest.approx(15.0, rel=0.05)


def test_stop_early_and_odd_size(tmp_path):
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0, threads=2)
    rec.start(60)
    t = threading.Thread(target=feed, args=(rec, 20), kwargs={'w': 321, 'h': 201})
    t.start()
    t.join()
    rec.stop()
    last = wait_idle(rec)
    assert last['ok'] and last['reason'] == 'stopped by operator' and last['frames'] == 20
    assert int(probe(os.path.join(str(tmp_path), last['file']))['nb_read_frames']) == 20


def test_no_frames_fails_with_a_reason(tmp_path):
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0, first_frame_timeout_s=0.5)
    rec.start(10)
    last = wait_idle(rec)
    assert not last['ok'] and 'no colour frames' in last['error']


def test_encoder_behind_drops_and_counts_instead_of_buffering(tmp_path):
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0, queue_frames=2, threads=1)
    rec.start(60)
    for i in range(200):                           # a burst far faster than encoding
        rec.add_frame(frame(i, 640, 400), 640, 400, i * 1000)
    time.sleep(0.5)
    rec.stop()
    last = wait_idle(rec)
    assert last['dropped'] > 0 and last['frames'] + last['dropped'] == 200
    assert int(probe(os.path.join(str(tmp_path), last['file']))['nb_read_frames']) == last['frames']


def test_size_change_mid_recording_is_skipped(tmp_path):
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0, threads=2)
    rec.start(60)
    feed(rec, 10)
    feed(rec, 5, w=160, h=100)
    rec.stop()
    last = wait_idle(rec)
    assert last['frames'] == 10 and '5 frames of another size' in last['note']


def test_refusals(tmp_path):
    for bad in (0, 'x', None, 4000):
        with pytest.raises(ValueError):
            VideoRecorder(str(tmp_path), min_free_gb=0.0).start(bad)
    with pytest.raises(RuntimeError, match='free'):
        VideoRecorder(str(tmp_path), min_free_gb=1e9).start(5)
    with pytest.raises(RuntimeError, match='ffmpeg'):
        _no_ffmpeg(tmp_path)
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0, first_frame_timeout_s=0.3)
    rec.start(5)
    with pytest.raises(RuntimeError, match='already'):
        rec.start(5)
    wait_idle(rec)


def _no_ffmpeg(tmp_path):
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0)
    rec.ffmpeg = None
    rec.start(5)


def test_file_path_only_serves_finished_videos_and_csvs(tmp_path):
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0)
    for f in ('a.mp4', 'a_frames.csv', 'b.part.mp4', 'notes.txt'):
        open(os.path.join(str(tmp_path), f), 'w').close()
    assert rec.file_path('a.mp4') and rec.file_path('a_frames.csv')
    for bad in ('b.part.mp4', 'notes.txt', '../a.mp4', '/etc/passwd', '.hidden.mp4', '', 'x/a.mp4'):
        assert rec.file_path(bad) is None, bad


class VideoSource(Source):
    def __init__(self, video):
        self.video = video

    def jpeg(self, mode):
        return 0, b''

    def depth(self, u, v):
        return {}

    def status(self):
        return {}

    def video_fps_hint(self):
        return 30.0


def call(port, path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request('http://127.0.0.1:%d%s' % (port, path), data=data,
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return r.status, r.headers, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.headers, e.read()


def test_http_record_and_download(tmp_path):
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0, threads=2)
    s = ViewerServer(VideoSource(rec), host='127.0.0.1', port=0)
    s.start()
    try:
        code, _, body = call(s.port, '/video/start', {'seconds': 30, 'label': 'buoys'})
        assert code == 200 and json.loads(body)['state'] == 'waiting'
        assert call(s.port, '/video/start', {'seconds': 30})[0] == 409
        feed(rec, 15)
        st = json.loads(call(s.port, '/video')[2])
        assert st['state'] == 'recording' and st['frames'] > 5 and st['size'] == '%dx%d' % (W, H)
        assert call(s.port, '/video/stop', {})[0] == 200
        last = wait_idle(rec)
        st = json.loads(call(s.port, '/video')[2])
        assert st['recent'][0]['file'] == last['file'] and st['transport_warning'] == ''
        code, headers, body = call(s.port, '/files/' + last['file'])
        assert code == 200 and headers['Content-Type'] == 'video/mp4' and len(body) == last['bytes']
        assert 'attachment' in headers['Content-Disposition']
        code, headers, body = call(s.port, '/files/' + last['file'][:-4] + '_frames.csv')
        assert code == 200 and body.startswith(b'frame,stamp_ns,t_s')
        for bad in ('../x.mp4', '%2e%2e%2fx.mp4', 'nothere.mp4'):
            assert call(s.port, '/files/' + bad)[0] == 404
        assert call(s.port, '/video/start', {'seconds': 'x'})[0] == 400
    finally:
        s.stop()


def test_without_video_recorder():
    s = ViewerServer(VideoSource(None), host='127.0.0.1', port=0)
    s.start()
    try:
        assert json.loads(call(s.port, '/video')[2])['state'] == 'unavailable'
        assert call(s.port, '/video/start', {'seconds': 5})[0] == 404
        assert call(s.port, '/files/a.mp4')[0] == 404
    finally:
        s.stop()


def test_transport_warning_reaches_the_page():
    src = VideoSource(VideoRecorder('/tmp', min_free_gb=0.0))
    src.transport_warning = 'Fast DDS here'
    s = ViewerServer(src, host='127.0.0.1', port=0)
    s.start()
    try:
        assert json.loads(call(s.port, '/video')[2])['transport_warning'] == 'Fast DDS here'
        assert b'recWarn' in call(s.port, '/')[2]
    finally:
        s.stop()


def _grey_roundtrip(tmp_path, exact):
    """Record flat greys and colours through the recorder, decode with ffmpeg: (worst grey, worst colour) error."""
    levels = [(16, 16, 16), (100, 100, 100), (200, 200, 200), (40, 60, 200), (30, 180, 60)]   # BGR; last two ~red, ~green
    rec = VideoRecorder(str(tmp_path), min_free_gb=0.0, threads=2, exact_colour=exact)
    rec.start(30.0, 'colour', fps_hint=10.0)
    for i, c in enumerate(levels * 3):
        rec.add_frame(bytes(c) * (W * H), W, H, 1_765_000_000_000_000_000 + i * 100_000_000)
        time.sleep(0.1)
    rec.stop()
    last = wait_idle(rec)
    assert last['ok'] and last['frames'] == 15, last
    out = subprocess.run(['ffmpeg', '-v', 'error', '-i', os.path.join(str(tmp_path), last['file']),
                          '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-'], capture_output=True, check=True).stdout
    assert len(out) == 15 * W * H * 3
    worst = {True: 0.0, False: 0.0}                                                  # key: is grey
    for i, c in enumerate(levels * 3):
        px = out[i * W * H * 3:(i + 1) * W * H * 3]
        mean = [sum(px[k::3][::97]) / len(px[k::3][::97]) for k in range(3)]       # sampled channel means
        grey = len(set(c)) == 1
        worst[grey] = max(worst[grey], max(abs(m - v) for m, v in zip(mean, c)))
    return worst[True], worst[False]


def test_colours_come_back_exact(tmp_path):
    grey, colour = _grey_roundtrip(tmp_path, exact=True)
    assert grey <= 0.5 and colour <= 2.5          # measured 0.0 and 2.0 (8-bit YUV rounding of saturated colours)
    assert vmod.EXACT_COLOUR_FLAGS[0] in vmod.encode_command('ffmpeg', 'o.mp4', W, H, 30.0)
    assert vmod.EXACT_COLOUR_FLAGS[0] not in vmod.encode_command('ffmpeg', 'o.mp4', W, H, 30.0, exact_colour=False)


def test_fast_colour_path_really_is_off(tmp_path):
    # Guards the test above: ffmpeg's default conversion is measurably darker (about 3 levels).
    grey, _ = _grey_roundtrip(tmp_path, exact=False)
    assert grey >= 3.0                            # measured 4-5 (16 -> 12)


def _fake_ffmpeg(tmp_path, stderr_line):
    """An ffmpeg that behaves like JetPack 7.2's reduced NVIDIA build (8.0.1-nvidia1)."""
    f = tmp_path / 'ffmpeg'
    f.write_text('#!/bin/sh\ncase "$*" in *-version*) echo "ffmpeg version 8.0.1-nvidia1 Copyright"; exit 0;; esac\n'
                 'cat >/dev/null\necho "%s" >&2\nexit 1\n' % stderr_line)
    f.chmod(0o755)
    return str(f)


def test_ffmpeg_check_names_what_is_missing(tmp_path):
    assert vmod.check_ffmpeg(shutil.which('ffmpeg')) is None                  # a full build passes
    no_x264 = vmod.check_ffmpeg(_fake_ffmpeg(tmp_path, "Unknown encoder 'libx264'"))
    assert '8.0.1-nvidia1' in no_x264 and 'no libx264' in no_x264 and 'setup_ffmpeg_host.sh' in no_x264
    no_sws = vmod.check_ffmpeg(_fake_ffmpeg(tmp_path, "'scale' filter not present, cannot convert formats."))
    assert 'no swscale' in no_sws
    other = vmod.check_ffmpeg(_fake_ffmpeg(tmp_path, 'something odd'))
    assert 'something odd' in other
    assert 'not installed' in vmod.check_ffmpeg(None)


def test_reduced_ffmpeg_refuses_before_recording_and_shows_on_the_page(tmp_path):
    rec = VideoRecorder(str(tmp_path / 'v'), ffmpeg=_fake_ffmpeg(tmp_path, "Unknown encoder 'libx264'"),
                        min_free_gb=0.0)
    assert rec.state()['ffmpeg_problem'] is None                              # not tested yet
    with pytest.raises(RuntimeError, match='no libx264'):
        rec.start(5)
    assert rec.state()['state'] == 'idle' and 'no libx264' in rec.state()['ffmpeg_problem']
    s = ViewerServer(VideoSource(rec), host='127.0.0.1', port=0)
    s.start()
    try:
        code, _, body = call(s.port, '/video/start', {'seconds': 5})
        assert code == 409 and b'no libx264' in body
        assert 'no libx264' in json.loads(call(s.port, '/video')[2])['ffmpeg_problem']
    finally:
        s.stop()
