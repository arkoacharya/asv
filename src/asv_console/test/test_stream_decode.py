"""The console's own H.265 decoder (core/stream_decode.py), fed a real H.265 stream cut into
per-frame packets like the camera driver sends them."""
import os
import sys
import threading
import time


HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

from asv_console.core.stream_decode import StreamDecoder  # noqa: E402
from test_video import FFMPEG, hevc_stream, pytestmark  # noqa: E402,F401


def feed(dec, packets, start=0, n=90, rate=30.0, flag=True, stop=None):
    t0 = time.monotonic()
    for k in range(n):
        if stop is not None and stop(k):
            break
        data, key = packets[(start + k) % len(packets)]
        dec.feed(data, key and flag, 'hevc', 320, 200, int(1e9 * k / rate))
        time.sleep(max(0.0, t0 + (k + 1) / rate - time.monotonic()))


def test_decodes_from_mid_gop_at_the_requested_rate(tmp_path):
    pk = hevc_stream(tmp_path, True, frames=90)
    got = []
    dec = StreamDecoder(FFMPEG, width=1280, fps=15, on_frame=got.append)
    feed(dec, pk, start=12, n=120)                     # joins mid-GOP, 4 s at 30 Hz
    time.sleep(0.5)
    st = dec.status()
    dec.close()
    assert st['size'] == [320, 200] and not st['error'], st
    f = got[-1]
    assert f.bgr.shape == (200, 320, 3) and f.bgr.std() > 20     # a real picture, not grey
    # first keyframe arrives at packet 18 (k=18 -> 0.6 s); then ~15 fps for ~3.4 s
    assert 40 <= len(got) <= 60, len(got)
    assert len({id(x.bgr) for x in got}) == len(got) and got[-1].seq == len(got)


def test_recovers_after_the_decoder_dies_and_without_the_keyframe_flag(tmp_path):
    pk = hevc_stream(tmp_path, True, frames=90)
    got = []
    dec = StreamDecoder(FFMPEG, width=160, fps=10, on_frame=got.append)
    killer = threading.Timer(1.5, lambda: dec._proc.kill())
    killer.start()
    feed(dec, pk, n=150, flag=False)                   # 5 s, keyframes found from the slices
    time.sleep(0.5)
    st = dec.status()
    dec.close()
    assert st['restarts'] == 1 and st['size'] == [160, 100]
    assert got[-1].bgr.shape == (100, 160, 3)
    late = [f for f in got if f.seq > 0]
    assert len(late) >= 30, len(late)                  # kept going after the restart


def test_overload_skips_to_the_next_keyframe_not_behind(tmp_path):
    """A decoder slower than the camera (ffmpeg reading at half speed, camera at 30 Hz): the
    picture keeps up by skipping to keyframes, instead of lagging further every second."""
    pk = hevc_stream(tmp_path, True, frames=90)
    got = []
    dec = StreamDecoder(FFMPEG, width=320, fps=15, max_queue=6, input_args=['-readrate', '0.5'], on_frame=got.append)
    seq_at = {}
    feed(dec, pk, n=180, stop=lambda k: seq_at.setdefault(k, dec.stats['packets']) and False)   # 6 s
    time.sleep(0.3)
    st = dec.status()
    dec.close()
    assert st['dropped'] > 0 and not st['error'], st
    assert len(got) >= 15, len(got)                    # a moving picture throughout
    # behind by at most about a queue's worth: frames still arrived in the last second
    assert got[-1].seq == len(got)


def test_no_headers_and_wrong_codec_say_why(tmp_path):
    pk = hevc_stream(tmp_path, False, frames=90)       # headers only in the first packet
    dec = StreamDecoder(FFMPEG)
    for data, key in pk[35:70]:
        dec.feed(data, key, 'hevc', 320, 200)
    assert 'no stream headers' in dec.status()['error'] and dec.latest() is None
    dec.feed(b'\x00\x00\x01xx', True, 'vp9', 320, 200)
    assert 'not H.265' in dec.status()['error']
    dec.close()
    assert 'not installed' in StreamDecoder(None).status()['error']


def _live(cache, packets, stop_at, rate=30.0, t_attach=None, on_attach=None):
    """Camera at `rate` into the cache; at packet t_attach call on_attach() (a page opens)."""
    t0 = time.monotonic()
    for k in range(stop_at):
        if k == t_attach and on_attach:
            on_attach()
        data, key = packets[k % len(packets)]
        cache.add(data, key, int(1e9 * k / rate), 'hevc', 320, 200)
        time.sleep(max(0.0, t0 + (k + 1) / rate - time.monotonic()))


def _headers_once(pk):
    """Stream headers (VPS/SPS/PPS) on the first keyframe only, as some encoders send them."""
    from asv_console.core.video import HEVC, nal_type, split_nals
    out = []
    for i, (d, key) in enumerate(pk):
        if i and key:
            d = b''.join(d[a:b] for a, b in split_nals(d) if nal_type(d, a, b, HEVC) not in (32, 33, 34))
        out.append((d, key))
    return out


def _first_frame_after_open(tmp_path, use_cache, headers_once=False):
    from asv_console.core.stream_decode import GopCache
    pk = hevc_stream(tmp_path, True, frames=90)
    pk = _headers_once(pk) if headers_once else pk
    cache, got, opened = GopCache(), [], {}
    dec = StreamDecoder(FFMPEG, width=320, fps=15, on_frame=lambda f: got.append(time.monotonic()))

    def open_page():
        opened['t'] = time.monotonic()
        fn = lambda d, k, st, enc, w, h: dec.feed(d, k, enc, w, h, st)   # noqa: E731
        if use_cache:
            opened['replayed'] = cache.attach('decoder', fn)
        else:                               # what the console did before: live packets only
            cache._subs['decoder'] = fn
    _live(cache, pk, stop_at=110, t_attach=34, on_attach=open_page)      # page opens 4 frames into GOP 2
    time.sleep(0.4)
    dec.close()
    return (got[0] - opened['t']) if got else None, opened.get('replayed')


def test_cache_shows_the_picture_at_once(tmp_path):
    with_cache, replayed = _first_frame_after_open(tmp_path, True)
    without, _ = _first_frame_after_open(tmp_path, False)
    assert replayed == 4                                    # GOP 2's keyframe + 3 P-frames
    assert with_cache is not None and with_cache < 0.35, with_cache
    assert without is not None and without > 0.8, without   # waited for the next keyframe (26 frames)


def test_cache_supplies_headers_the_keyframe_lacks(tmp_path):
    # headers only on the stream's first keyframe: a decoder joining later never sees them,
    # the cache remembers them and puts them in front of the replayed keyframe
    with_cache, replayed = _first_frame_after_open(tmp_path, True, headers_once=True)
    assert replayed == 4 and with_cache is not None and with_cache < 0.35, with_cache
    without, _ = _first_frame_after_open(tmp_path, False, headers_once=True)
    # live packets alone: no picture until the clip loops back to its first keyframe (~1.9 s
    # here); a camera that sends headers once would never come round to it
    assert without is None or without > 1.5, without


def test_cache_no_loss_or_double_at_attach_and_no_stale_replay(tmp_path):
    from asv_console.core.stream_decode import GopCache
    pk = hevc_stream(tmp_path, True, frames=60)
    now = [0.0]
    cache, seen = GopCache(clock=lambda: now[0]), []
    for k in range(40):                     # GOP 2 holds packets 30..39
        cache.add(pk[k][0], pk[k][1], k, 'hevc', 320, 200)
    assert cache.attach('a', lambda d, key, st, *_: seen.append(st)) == 10
    for k in range(40, 45):
        cache.add(pk[k][0], pk[k][1], k, 'hevc', 320, 200)
    assert seen == list(range(30, 45))      # replay then live, each packet once, in order
    cache.detach('a')
    now[0] = 5.0                            # camera silent for 5 s
    assert cache.attach('b', lambda *a: None) == 0     # an old picture is not replayed as live
