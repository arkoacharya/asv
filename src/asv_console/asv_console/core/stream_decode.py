"""The camera's own H.265 (or H.264) packets -> BGR frames for the console, by an ffmpeg
process. ROS-free.

Why: in the boat mode the camera sends only encoded packets (D-009). Until now the console
showed a picture only if a separate decoder node ran (`oak.launch.py viewer:=true` or
`console.launch.py decoder:=true`); without it the camera view was black. The console now
decodes the packets itself, only while a page shows the camera.

  - ffmpeg in its own process (no GIL, its own threads), fed through a pipe, scaled down and
    rate-limited inside ffmpeg (1280 px, 15 fps default), raw BGR frames read back.
  - Starts at a keyframe carrying the stream headers (VPS/SPS/PPS), like the video recorder.
  - Never falls behind: if the queue to ffmpeg fills (busy CPU), packets are dropped up to the
    next keyframe (dropping a P-frame alone would smear the picture until then).
  - If ffmpeg exits (corrupt input, killed), it is started again at the next keyframe, with a
    back-off; the reason is kept for the NO CAMERA line.
"""
import queue
import subprocess
import threading
import time
from typing import Callable, Dict, Optional

import numpy as np

from .backend import Frame
from .video import HEVC, _HEADERS, _KEYS, codec_of, nal_type, split_nals


class GopCache:
    """The camera's packets since the last keyframe, kept while nobody watches, so a decoder
    started later begins at once instead of waiting up to a keyframe interval (D-027).

    Cheap: no decoding, ~2.5 MB/s through ROS, at most one GOP (~1 s, ~2.5 MB) held. A decoder
    `attach`es: the cached packets are replayed to it (the stream headers first if the keyframe
    lacks them), then every new packet is forwarded, all under one lock so none is lost or
    doubled at the switch. A cache older than `max_age_s` (camera stopped) is not replayed: an
    old picture must not look live.
    """

    def __init__(self, max_packets: int = 150, max_bytes: int = 16_000_000, max_age_s: float = 2.0,
                 clock=time.monotonic):
        self.max_packets, self.max_bytes, self.max_age_s = max_packets, max_bytes, max_age_s
        self._clock = clock
        self._lock = threading.Lock()
        self._gop = []                    # [(data, keyframe, stamp_ns, encoding, w, h)]
        self._bytes = 0
        self._last = 0.0
        self._headers: Dict[int, bytes] = {}
        self._subs: Dict[str, Callable] = {}
        self.stats = {'packets': 0, 'gops': 0, 'replayed': 0}

    def add(self, data: bytes, keyframe: bool, stamp_ns: int, encoding: str, w: int, h: int) -> None:
        codec = codec_of(encoding)
        key = keyframe
        if codec is not None:
            nals = split_nals(data)
            types = [nal_type(data, a, b, codec) for a, b in nals]
            key = key or bool(_KEYS[codec] & set(types))
        with self._lock:
            self.stats['packets'] += 1
            self._last = self._clock()
            if codec is not None:
                for (a, b), t in zip(nals, types):
                    if t in _HEADERS[codec]:
                        self._headers[t] = data[a:b]
            pkt = (data, key, stamp_ns, encoding, w, h)
            if key:
                self._gop, self._bytes = [pkt], len(data)
                self.stats['gops'] += 1
            elif self._gop and len(self._gop) < self.max_packets and self._bytes + len(data) <= self.max_bytes:
                self._gop.append(pkt)
                self._bytes += len(data)
            else:
                self._gop, self._bytes = [], 0   # no keyframe yet, or too long: wait for the next
            for fn in list(self._subs.values()):
                fn(*pkt)

    def attach(self, name: str, fn: Callable) -> int:
        """Replay the cached GOP to fn(data, keyframe, stamp_ns, encoding, w, h), then forward
        new packets. Returns how many packets were replayed."""
        with self._lock:
            gop = self._gop if self._gop and self._clock() - self._last <= self.max_age_s else []
            for i, (data, key, st, enc, w, h) in enumerate(gop):
                if i == 0:
                    codec = codec_of(enc)
                    have = {nal_type(data, a, b, codec) for a, b in split_nals(data)} if codec else set()
                    missing = [self._headers[t] for t in sorted(_HEADERS.get(codec, ())) if t in self._headers
                               and t not in have]
                    data = b''.join(missing) + data
                fn(data, key, st, enc, w, h)
            self._subs[name] = fn
            self.stats['replayed'] += len(gop)
            return len(gop)

    def detach(self, name: str) -> None:
        with self._lock:
            self._subs.pop(name, None)

    def status(self) -> Dict:
        with self._lock:
            return dict(self.stats, cached=len(self._gop), age_s=round(self._clock() - self._last, 2) if self._last else None)


class StreamDecoder:

    def __init__(self, ffmpeg: Optional[str], width: int = 1280, fps: float = 15.0, threads: int = 2,
                 on_frame: Optional[Callable[[Frame], None]] = None, max_queue: int = 45, input_args=()):
        self.ffmpeg = ffmpeg
        self.width, self.fps, self.threads = int(width), float(fps), int(threads)
        self.on_frame = on_frame
        self.input_args = list(input_args)     # tests: e.g. ['-readrate', '0.5'] for a slow decoder
        self._q: 'queue.Queue[Optional[bytes]]' = queue.Queue(max_queue)
        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self._size = None                 # (in_w, in_h, out_w, out_h, codec)
        self._headers: Dict[int, bytes] = {}
        self._skipping = True             # until a usable keyframe
        self._seq = 0
        self._stamp = 0
        self._latest: Optional[Frame] = None
        self._next_try = 0.0
        self._fails = []
        self.stats = {'packets': 0, 'frames': 0, 'dropped': 0, 'restarts': 0}
        self.error = '' if ffmpeg else 'ffmpeg is not installed (sudo apt install ffmpeg)'
        self._closed = False

    # ------------------------------------------------------------------ input
    def feed(self, data: bytes, keyframe: bool, encoding: str, width: int, height: int, stamp_ns: int = 0) -> None:
        if self._closed or not self.ffmpeg:
            return
        codec = codec_of(encoding)
        if codec is None:
            self.error = f'camera stream is {encoding!r}, not H.265/H.264'
            return
        self.stats['packets'] += 1
        self._stamp = stamp_ns
        alive = self._proc is not None and self._proc.poll() is None
        key_start = False
        if self._skipping or not alive:
            nals = split_nals(data)
            types = [nal_type(data, a, b, codec) for a, b in nals]
            for (a, b), t in zip(nals, types):
                if t in _HEADERS[codec]:
                    self._headers[t] = data[a:b]
            if not (keyframe or _KEYS[codec] & set(types)):
                return                                         # wait for a keyframe
            if not _HEADERS[codec] <= set(self._headers):
                self.error = 'camera keyframes carry no stream headers (VPS/SPS/PPS): cannot start decoding'
                return
            want = self._out_size(width, height) + (codec,)
            if not alive or self._size != (width, height) + want[:2] + (codec,):
                if time.monotonic() < self._next_try:
                    return
                self._start(width, height, codec)
                if self._proc is None:
                    return
            missing = [self._headers[t] for t in sorted(_HEADERS[codec]) if t not in types]
            data = b''.join(missing) + data
            self._skipping = False
            key_start = True
        try:
            self._q.put_nowait(data)
        except queue.Full:
            if key_start:
                # a fresh keyframe beats the stale packets queued before it: drop those
                while True:
                    try:
                        self._q.get_nowait()
                        self.stats['dropped'] += 1
                    except queue.Empty:
                        break
                self._q.put_nowait(data)
            else:                                              # ffmpeg is behind: skip to the next keyframe
                self.stats['dropped'] += 1
                self._skipping = True

    def _out_size(self, w: int, h: int):
        ow = max(2, min(self.width, w) // 2 * 2)
        return ow, max(2, int(round(h * ow / w / 2)) * 2)

    # ------------------------------------------------------------------ ffmpeg
    def _start(self, w: int, h: int, codec: str) -> None:
        self._stop_proc()
        ow, oh = self._out_size(w, h)
        # -analyzeduration 0 would mean "the default" (5 s of stream): measured 1.7 s to the first
        # frame; 32 bytes / 1 us start at the first keyframe (0.2 s). low_delay/nobuffer: no gain,
        # and "could not find ref" errors.
        cmd = [self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-fflags', '+discardcorrupt',
               '-probesize', '32', '-analyzeduration', '1', '-threads', str(self.threads), *self.input_args,
               '-framerate', '30', '-f', 'hevc' if codec == HEVC else 'h264', '-i', 'pipe:0',
               '-vf', f'fps={self.fps:g},scale={ow}:{oh}:flags=fast_bilinear', '-f', 'rawvideo', '-pix_fmt', 'bgr24', 'pipe:1']
        try:
            proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                    bufsize=0, start_new_session=True)
        except OSError as e:
            self.error = f'cannot start ffmpeg: {e}'
            self._next_try = time.monotonic() + 5.0
            return
        try:   # the OS pipe buffer (64 KB) would hide a backlog from the drop logic: keep it minimal
            import fcntl   # noqa: PLC0415
            fcntl.fcntl(proc.stdin.fileno(), 1031, 4096)       # F_SETPIPE_SZ
        except (ImportError, OSError):
            pass
        self._q = queue.Queue(self._q.maxsize)
        with self._lock:
            self._proc, self._size = proc, (w, h, ow, oh, codec)
        if self.stats['frames'] or self._fails:
            self.stats['restarts'] += 1
        err = []
        threading.Thread(target=self._writer, args=(proc, self._q), daemon=True, name='decode-in').start()
        threading.Thread(target=self._reader, args=(proc, ow, oh, err), daemon=True, name='decode-out').start()
        threading.Thread(target=lambda: err.extend(l.decode(errors='replace').strip() for l in proc.stderr),
                         daemon=True, name='decode-err').start()

    def _writer(self, proc, q) -> None:
        while True:
            data = q.get()
            if data is None:
                break
            try:
                proc.stdin.write(data)
            except (BrokenPipeError, OSError, ValueError):
                break
        try:
            proc.stdin.close()
        except OSError:
            pass

    def _reader(self, proc, ow, oh, err) -> None:
        n = ow * oh * 3
        buf = bytearray(n)
        view = memoryview(buf)
        got_any = False
        while True:
            k = 0
            while k < n:
                r = proc.stdout.readinto(view[k:])
                if not r:
                    break
                k += r
            if k < n:
                break
            got_any = True
            self._seq += 1
            f = Frame(self._seq, self._stamp, np.frombuffer(bytes(buf), np.uint8).reshape(oh, ow, 3))
            self.stats['frames'] += 1
            self._latest = f
            self.error = ''
            if self.on_frame:
                self.on_frame(f)
        # ffmpeg ended: closed by us, or it failed (corrupt stream, killed)
        if self._closed or self._proc is not proc:
            return
        time.sleep(0.05)
        why = '; '.join(e for e in err if e)[-200:] or f'ffmpeg exited ({proc.poll()})'
        now = time.monotonic()
        self._fails = [t for t in self._fails if now - t < 30] + [now]
        self.error = f'decoder stopped: {why}' + ('' if got_any else ' (no frame decoded)')
        self._next_try = now + (1.0 if len(self._fails) < 3 else 10.0)
        self._skipping = True                                  # restart at the next keyframe

    def _stop_proc(self) -> None:
        with self._lock:
            p, self._proc = self._proc, None
        if p is None:
            return
        try:
            self._q.put_nowait(None)
        except queue.Full:
            pass
        try:
            p.kill()
            p.wait(2)
        except (OSError, subprocess.TimeoutExpired):
            pass

    # ------------------------------------------------------------------ output
    def latest(self) -> Optional[Frame]:
        return self._latest

    def status(self) -> Dict:
        return dict(self.stats, error=self.error, running=self._proc is not None and self._proc.poll() is None,
                    size=list(self._size[2:4]) if self._size else None)

    def close(self) -> None:
        self._closed = True
        self._stop_proc()
