"""Video recorder: the camera feed to a video file for a time the operator chooses. ROS-free.

Two ways to make the file, chosen at start (mode `auto`), shown on the page:

  camera   The camera already encodes H.265 on its own chip (oak.yaml: 20 Mbit/s, one keyframe
           per second). Its packets are written to `<name>.h265` as they arrive, starting at a
           keyframe that carries the stream headers (VPS/SPS/PPS), and turned into `<name>.mp4`
           without re-encoding when the recording ends (`ffmpeg -c copy`). Full resolution and
           rate, almost no CPU, and exactly the pixels the detector sees (D-009).
  encode   No H.265 from the camera (it runs `rgb:=raw`), or its keyframes lack the headers: the
           newest colour frame is taken at a fixed rate, scaled, and piped to an `ffmpeg`
           process (libx264, veryfast, 2 threads) writing fragmented MP4. The Jetson Orin Nano
           has no hardware video encoder, so this path is downscaled (1280 px, 15 fps default).

Robustness: a recording never starts mid-GOP (the file would open on grey smear); the `.h265`
is written as it goes and fragmented MP4 is playable when cut off, so a console crash still
leaves a video; free disk is checked before and during; a maximum length; each video gets a
`<name>.json` beside it (who, when, how, camera settings at start), like console.json for bags.
"""
import io
import json
import os
import queue
import re
import shutil
import subprocess
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

LABEL_RE = re.compile(r'[^A-Za-z0-9_\-]+')
VIDEO_EXT = ('.mp4', '.h265', '.h264')
HEVC, H264 = 'hevc', 'h264'
_HEADERS = {HEVC: {32, 33, 34}, H264: {7, 8}}         # VPS SPS PPS / SPS PPS
_KEYS = {HEVC: set(range(16, 22)), H264: {5}}          # IRAP (BLA/IDR/CRA) / IDR slices


def fmt_len(s: float) -> str:
    s = int(round(s))
    return f'{s} s' if s < 60 else f'{s // 60} min' + (f' {s % 60} s' if s % 60 else '')


def codec_of(encoding: str) -> Optional[str]:
    e = (encoding or '').lower()
    if 'hevc' in e or '265' in e:
        return HEVC
    if '264' in e or 'avc' in e:
        return H264
    return None


def split_nals(data: bytes) -> List[Tuple[int, int]]:
    """(start, end) of each NAL unit in an Annex B byte stream, start codes included."""
    starts = []
    i = 0
    while True:
        j = data.find(b'\x00\x00\x01', i)
        if j < 0:
            break
        s = j - 1 if j > 0 and data[j - 1] == 0 else j            # 4-byte start code
        starts.append((s, j + 3))
        i = j + 3
    out = []
    for k, (s, _) in enumerate(starts):
        out.append((s, starts[k + 1][0] if k + 1 < len(starts) else len(data)))
    return out


def nal_type(data: bytes, start: int, end: int, codec: str) -> int:
    j = data.find(b'\x00\x00\x01', start, end)
    if j < 0 or j + 3 >= end:
        return -1
    b = data[j + 3]
    return (b >> 1) & 0x3F if codec == HEVC else b & 0x1F


class VideoRecorder:
    """One recording at a time. `backend` is the console Backend (video_packets, colour,
    image_lease, image_status); the app calls tick() at ~10 Hz."""

    def __init__(self, video_dir: str, ffmpeg: str = 'ffmpeg', min_free_gb: float = 2.0, max_s: float = 1800.0,
                 width: int = 1280, fps: float = 15.0, wait_key_s: float = 3.0, wait_frame_s: float = 6.0,
                 log: Optional[Callable[[int, str], None]] = None):
        self.video_dir = os.path.expanduser(video_dir)
        self.ffmpeg = shutil.which(ffmpeg) or (ffmpeg if os.path.isfile(ffmpeg) else None)
        self.min_free_gb = float(min_free_gb)
        self.max_s = float(max_s)
        self.width, self.fps = int(width), float(fps)
        self.wait_key_s, self.wait_frame_s = float(wait_key_s), float(wait_frame_s)
        self._log = log or (lambda level, msg: None)
        self._lock = threading.RLock()
        self.state = 'idle'                 # idle | waiting | recording | finishing
        self.s: Optional[Dict[str, Any]] = None
        self.last = ''
        self.error = ''
        self._backend = None
        self._file = None
        self._headers: Dict[int, bytes] = {}
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._proc: Optional[subprocess.Popen] = None
        self._mux = None
        self._mux_q = None
        self._mux_err: List[str] = []
        self._free_t = 0.0
        self._free = None

    # ---------------------------------------------------------------- helpers
    def free_gb(self) -> Optional[float]:
        try:
            os.makedirs(self.video_dir, exist_ok=True)
            return shutil.disk_usage(self.video_dir).free / 1e9
        except OSError:
            return None

    @property
    def busy(self) -> bool:
        return self.state != 'idle'

    def _path(self, ext: str) -> str:
        return os.path.join(self.video_dir, self.s['name'] + ext)

    # ---------------------------------------------------------------- start / stop
    def start(self, backend, duration_s: float, label: str = '', who: str = '?', mode: str = 'auto',
              width: Optional[int] = None, fps: Optional[float] = None, meta: Optional[Dict] = None) -> Tuple[bool, str]:
        with self._lock:
            if self.busy:
                return False, f'already recording video {self.s["name"]}' if self.s else 'video recorder busy'
            try:
                duration_s = float(duration_s)
            except (TypeError, ValueError):
                return False, 'duration must be a number of seconds'
            if not 1.0 <= duration_s <= self.max_s:
                return False, f'duration must be 1 s to {self.max_s / 60:.0f} min'
            if mode not in ('auto', 'camera', 'encode'):
                return False, f'unknown mode {mode!r} (auto, camera, encode)'
            free = self.free_gb()
            if free is None:
                return False, f'cannot write to {self.video_dir}'
            if free < self.min_free_gb:
                return False, f'only {free:.1f} GB free in {self.video_dir} (< {self.min_free_gb:g})'
            if mode == 'encode' and not self.ffmpeg:
                return False, 'ffmpeg is not installed (sudo apt install ffmpeg): it encodes the video'
            name = time.strftime('%Y%m%d-%H%M%S') + ('_' + LABEL_RE.sub('-', label).strip('-')[:40] if label.strip() else '')
            self.s = {'name': name, 'who': who, 'requested_s': duration_s, 'mode': None, 'requested_mode': mode,
                      'width': int(width or self.width), 'fps': float(fps or self.fps), 'meta': meta or {},
                      'asked': time.time(), 'started': None, 'frames': 0, 'bytes': 0, 'dups': 0, 'late': 0,
                      'first_stamp': None, 'last_stamp': None, 'last_rx': None, 'note': '', 'reason': '', 'codec': None,
                      'waited_packets': 0, 'resync': False, 'gaps': [], 'mux_error': ''}
            self.error = ''
            self._backend = backend
            self._headers = {}
            self._stop_evt.clear()
            if mode in ('auto', 'camera'):
                ok, why = backend.video_packets(self._on_packet)
                if ok:
                    self.s.update(mode='camera', source=why)
                    self.state = 'waiting'
                    self._wait_t = time.monotonic()
                    return True, f'recording {fmt_len(duration_s)} of camera video (camera H.265, full quality)'
                if mode == 'camera':
                    self.s = None
                    return False, f'no H.265 from the camera: {why}'
                self.s['reason'] = why
            return self._start_encode()

    def _start_encode(self) -> Tuple[bool, str]:
        if not self.ffmpeg:
            msg = 'no H.265 from the camera, and ffmpeg is not installed to encode (sudo apt install ffmpeg)'
            self._fail(msg)
            return False, msg
        self.s['mode'] = 'encode'
        self.state = 'waiting'
        self._wait_t = time.monotonic()
        self._thread = threading.Thread(target=self._encode_loop, name='video-encode', daemon=True)
        self._thread.start()
        return True, f'recording {fmt_len(self.s["requested_s"])} of camera video (re-encoded on the Jetson: ' + \
            (self.s['reason'] or 'asked for') + ')'

    def stop(self, reason: str = 'stopped by the operator') -> Tuple[bool, str]:
        with self._lock:
            if self.state in ('idle', 'finishing'):
                return False, 'not recording video' if self.state == 'idle' else 'already finishing the video'
            s = self.s
            s['stop_reason'] = reason
            if self.state == 'waiting' and s['mode'] == 'camera':
                self._backend.video_packets(None)
                self._abandon('stopped before the first keyframe')
                return True, f'video {s["name"]} cancelled (nothing recorded yet)'
            self.state = 'finishing'
        if s['mode'] == 'camera':
            self._backend.video_packets(None)
            threading.Thread(target=self._finish_camera, name='video-finish', daemon=True).start()
        else:
            self._stop_evt.set()
        return True, f'video {s["name"]}: stopping ({reason}), finishing the file'

    # ---------------------------------------------------------------- camera (H.265 passthrough)
    def _on_packet(self, data: bytes, keyframe: bool, stamp_ns: int, encoding: str) -> None:
        """Called by the backend for every encoded packet (from its own thread)."""
        with self._lock:
            s = self.s
            if s is None or s.get('mode') != 'camera' or self.state not in ('waiting', 'recording'):
                return
            codec = codec_of(encoding)
            if codec is None:
                s['bad_codec'] = encoding
                return
            s['codec'] = codec
            now = time.monotonic()
            if self.state == 'recording' and not s['resync'] and s['last_stamp'] is not None:
                # a gap (camera restarted, unplugged, packets lost while ROS re-discovered it): the
                # next packets may reference frames we never got, so resume at a keyframe
                gap = (stamp_ns - s['last_stamp']) / 1e9
                if gap > 0.25 or now - s['last_rx'] > 0.5:
                    s['resync'] = True
                    s['gaps'].append({'at_s': round(now - self._t0, 2), 'len_s': round(max(gap, now - s['last_rx']), 2)})
            if self.state == 'waiting' or s['resync']:
                if self.state == 'waiting':
                    s['waited_packets'] += 1
                nals = split_nals(data)
                types = [nal_type(data, a, b, codec) for a, b in nals]
                for (a, b), t in zip(nals, types):
                    if t in _HEADERS[codec]:
                        self._headers[t] = data[a:b]
                # a keyframe by the driver's flag, or by its own slices (a driver version that
                # leaves the flag at 0 must not keep us waiting forever)
                if not (keyframe or _KEYS[codec] & set(types)):
                    s['last_rx'] = now
                    s['last_stamp'] = stamp_ns if self.state == 'recording' else s['last_stamp']
                    return
                if not _HEADERS[codec] <= set(self._headers):
                    s['note'] = 'camera keyframes carry no stream headers yet'
                    return
                missing = [self._headers[t] for t in sorted(_HEADERS[codec]) if t not in types]
                data = b''.join(missing) + data             # headers from an earlier keyframe
                if self.state == 'waiting' and not self._open_camera_files(codec):
                    return
                s['resync'] = False
                if self.state == 'waiting':
                    self.state = 'recording'
                    s.update(started=time.time(), first_stamp=stamp_ns, note='')
                    self._t0 = now
            self._write(data)
            s['frames'] += 1
            s['bytes'] += len(data)
            s['last_stamp'] = stamp_ns
            s['last_rx'] = now

    def _open_camera_files(self, codec: str) -> bool:
        """The backup elementary stream, and a live ffmpeg writing the .mp4 with the arrival time of
        each frame (gaps stay gaps; fragmented MP4 plays when cut off; nothing re-encoded)."""
        try:
            os.makedirs(self.video_dir, exist_ok=True)
            self._file = open(self._path('.' + ('h265' if codec == HEVC else 'h264')), 'wb')
        except OSError as e:
            self._backend.video_packets(None)
            self._fail(f'cannot write the video: {e}')
            return False
        self._mux, self._mux_q, self.s['mux_error'] = None, None, ''
        if self.ffmpeg:
            cmd = [self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-y', '-use_wallclock_as_timestamps', '1',
                   '-probesize', '32', '-analyzeduration', '1', '-f', 'hevc' if codec == HEVC else 'h264', '-i', 'pipe:0',
                   '-c', 'copy'] + (['-tag:v', 'hvc1'] if codec == HEVC else []) + \
                  ['-movflags', '+frag_keyframe+empty_moov+default_base_moof', self._path('.mp4')]
            try:
                self._mux = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                             start_new_session=True)
                self._mux_q = queue.Queue(150)               # 5 s at 30 fps
                err = self._mux_err = []
                threading.Thread(target=self._mux_writer, args=(self._mux, self._mux_q), daemon=True).start()
                threading.Thread(target=lambda m=self._mux: err.extend(l.decode(errors='replace').strip() for l in m.stderr),
                                 daemon=True).start()
            except OSError as e:
                self.s['mux_error'] = f'cannot start ffmpeg: {e}'
        return True

    def _mux_writer(self, proc, q) -> None:
        while True:
            data = q.get()
            if data is None:
                break
            try:
                proc.stdin.write(data)
                proc.stdin.flush()
            except (BrokenPipeError, OSError, ValueError):
                self.s['mux_error'] = 'ffmpeg stopped: ' + ('; '.join(self._mux_err)[-200:] or f'exit {proc.poll()}')
                break
        try:
            proc.stdin.close()
        except OSError:
            pass

    def _write(self, data: bytes) -> None:
        try:
            self._file.write(data)
        except OSError as e:
            self.s['note'] = f'write failed: {e}'
        if self._mux_q is not None and not self.s['mux_error']:
            try:
                self._mux_q.put_nowait(data)
            except queue.Full:
                self.s['mux_error'] = 'ffmpeg fell more than 5 s behind'

    def _measured_fps(self) -> Optional[float]:
        s = self.s
        if s['frames'] < 2 or not s['first_stamp'] or not s['last_stamp']:
            return None
        span = (s['last_stamp'] - s['first_stamp']) / 1e9 - sum(g['len_s'] for g in s.get('gaps', []))
        return (s['frames'] - 1) / span if span > 0.2 else None

    def _finish_camera(self) -> None:
        with self._lock:
            s, f, mux, q = self.s, self._file, self._mux, self._mux_q
            self._file = self._mux = self._mux_q = None
        try:
            if f:
                f.close()
        except OSError:
            pass
        raw = self._path('.' + ('h265' if s['codec'] == HEVC else 'h264'))
        mp4 = self._path('.mp4')
        fps = self._measured_fps() or 30.0
        s['fps_out'] = round(fps, 2)
        live_ok = False
        if mux is not None:
            try:
                q.put(None, timeout=10)
                mux.wait(60)
                live_ok = mux.returncode == 0 and not s['mux_error'] and os.path.getsize(mp4) > 0
            except (queue.Full, subprocess.TimeoutExpired, OSError):
                mux.kill()
            if not live_ok and not s['mux_error']:
                s['mux_error'] = 'ffmpeg: ' + ('; '.join(self._mux_err)[-200:] or f'exit {mux.returncode}')
        out = raw
        if live_ok:
            os.remove(raw)                                   # the backup is not needed
            out = mp4
        elif self.ffmpeg and s['frames'] > 0:
            # the live file failed: make the .mp4 from the backup (constant rate: gaps are not kept)
            cmd = [self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-y', '-framerate', f'{fps:.3f}',
                   '-f', 'hevc' if s['codec'] == HEVC else 'h264', '-i', raw, '-c', 'copy'] + \
                  (['-tag:v', 'hvc1'] if s['codec'] == HEVC else []) + ['-movflags', '+faststart', mp4]
            try:
                r = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
                if r.returncode == 0 and os.path.getsize(mp4) > 0:
                    os.remove(raw)
                    out = mp4
                    s['note'] = (s['mux_error'] + '; ' if s['mux_error'] else '') + 'made from the backup stream'
                else:
                    s['note'] = 'kept the .h265 (conversion to .mp4 failed: ' + (r.stderr.strip()[-200:] or str(r.returncode)) + ')'
                    if os.path.exists(mp4):
                        os.remove(mp4)
            except (OSError, subprocess.TimeoutExpired) as e:
                s['note'] = f'kept the .h265 (conversion to .mp4 failed: {e})'
        elif not self.ffmpeg:
            s['note'] = 'kept the .h265 (install ffmpeg for .mp4; VLC plays .h265)'
        if s['gaps']:
            lost = sum(g['len_s'] for g in s['gaps'])
            s['note'] = (s['note'] + '; ' if s['note'] else '') + \
                f'camera stream interrupted {len(s["gaps"])}x ({lost:.1f} s frozen in the video)'
        self._finish(out, duration=(s['last_stamp'] - s['first_stamp']) / 1e9 + 1 / fps if s['frames'] else 0.0)

    # ---------------------------------------------------------------- encode (raw frames -> ffmpeg)
    def _encode_loop(self) -> None:
        import cv2   # noqa: PLC0415  only this path needs it
        s, be = self.s, self._backend
        deadline = time.monotonic() + self.wait_frame_s
        frame = None
        while frame is None and not self._stop_evt.is_set():
            be.image_lease('colour')
            frame = be.colour()
            if frame is None:
                if time.monotonic() > deadline:
                    why = be.image_status('colour') or 'no colour frames'
                    self._fail(f'no camera picture to record: {why}')
                    return
                time.sleep(0.2)
        if frame is None:                      # stopped while waiting
            with self._lock:
                self._abandon('stopped before the first frame')
            return
        fh, fw = frame.bgr.shape[:2]
        w = min(s['width'], fw) // 2 * 2
        h = max(2, int(round(fh * w / fw / 2)) * 2)
        out = self._path('.mp4')
        cmd = [self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
               '-s', f'{w}x{h}', '-framerate', f'{s["fps"]:g}', '-i', 'pipe:0', '-c:v', 'libx264', '-preset', 'veryfast',
               '-crf', '23', '-pix_fmt', 'yuv420p', '-threads', '2',
               '-movflags', '+frag_keyframe+empty_moov+default_base_moof', out]
        try:
            os.makedirs(self.video_dir, exist_ok=True)
            proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                    start_new_session=True)
        except OSError as e:
            self._fail(f'cannot start ffmpeg: {e}')
            return
        err: List[str] = []
        threading.Thread(target=lambda: err.extend(l.decode(errors='replace') for l in proc.stderr), daemon=True).start()
        self._proc = proc
        with self._lock:
            self.state = 'recording'
            s.update(started=time.time(), out_size=[w, h])
            self._t0 = time.monotonic()
        period = 1.0 / s['fps']
        nxt = time.monotonic()
        last_seq, img = None, None
        while not self._stop_evt.is_set():
            be.image_lease('colour')
            f = be.colour()
            if f is not None and f.seq != last_seq:
                last_seq = f.seq
                img = cv2.resize(f.bgr, (w, h), interpolation=cv2.INTER_AREA) if f.bgr.shape[1] != w or f.bgr.shape[0] != h else f.bgr
                s['last_rx'] = time.monotonic()
            elif img is not None:
                s['dups'] += 1                      # camera slower than the video: repeat the frame
            try:
                proc.stdin.write(img.tobytes())
            except (BrokenPipeError, OSError, ValueError):
                s['note'] = 'ffmpeg stopped: ' + (''.join(err).strip()[-200:] or 'unknown')
                break
            s['frames'] += 1
            s['bytes'] = os.path.getsize(out) if os.path.exists(out) else 0
            nxt += period
            lag = time.monotonic() - nxt
            if lag > 1.0:                          # fell behind (busy CPU): keep the clock, not every frame
                skip = int(lag / period)
                nxt += skip * period
                s['late'] += skip
            else:
                self._stop_evt.wait(max(0.0, -lag))
        with self._lock:
            self.state = 'finishing'
        try:
            proc.stdin.close()
        except OSError:
            pass
        try:
            proc.wait(30)
        except subprocess.TimeoutExpired:
            proc.kill()
            s['note'] = 'ffmpeg did not finish in 30 s and was killed'
        self._proc = None
        if proc.returncode not in (0, None) and not s['note']:
            s['note'] = 'ffmpeg: ' + (''.join(err).strip()[-200:] or f'exit {proc.returncode}')
        s['fps_out'] = s['fps']
        self._finish(out)

    # ---------------------------------------------------------------- end states
    def _finish(self, out: str, duration: Optional[float] = None) -> None:
        s = self.s
        s['stopped'] = time.time()
        s['file'] = os.path.basename(out)
        if duration is None:
            duration = s['frames'] / s['fps_out'] if s.get('fps_out') else None
        s['duration_s'] = round(duration, 2) if duration is not None else None
        try:
            s['size_mb'] = round(os.path.getsize(out) / 1e6, 2)
        except OSError:
            s['size_mb'] = 0.0
        self._write_meta(s)
        msg = f'video {s["file"]}: {s["frames"]} frames, {s["size_mb"]:.0f} MB' + (f' ({s["note"]})' if s['note'] else '')
        self._log(30 if s['note'] else 20, msg)
        with self._lock:
            self.last, self.error = s['file'], ''
            self.s, self.state = None, 'idle'

    def _fail(self, msg: str) -> None:
        with self._lock:
            s = self.s
            self.error = msg
            if self._file:
                try:
                    self._file.close()
                except OSError:
                    pass
                self._file = None
            if self._mux is not None:
                self._mux.kill()
                self._mux = self._mux_q = None
            if s is not None:
                for ext in VIDEO_EXT:
                    p = self._path(ext)
                    if os.path.exists(p) and s['frames'] == 0:
                        os.remove(p)
            self.s, self.state = None, 'idle'
        self._log(40, f'video not recorded: {msg}')

    def _abandon(self, why: str) -> None:
        self._fail(why)
        self.error = ''

    def _write_meta(self, s: Dict) -> None:
        keep = {k: v for k, v in s.items() if k not in ('last_rx',)}
        try:
            with io.open(self._path('.json'), 'w', encoding='utf-8') as f:
                json.dump(keep, f, indent=1, default=str)
        except OSError as e:
            s['note'] = (s['note'] + '; ' if s['note'] else '') + f'{s["name"]}.json not written: {e}'

    # ---------------------------------------------------------------- periodic
    def tick(self) -> None:
        with self._lock:
            s, st = self.s, self.state
        if s is None or st in ('idle', 'finishing'):
            return
        now = time.monotonic()
        if st == 'waiting' and s['mode'] == 'camera' and now - self._wait_t > self.wait_key_s:
            self._backend.video_packets(None)
            n = s['waited_packets']
            why = (f'camera stream is {s["bad_codec"]!r}, not H.265/H.264' if s.get('bad_codec')
                   else s['note'] or (f'no H.265 packets from the camera within {self.wait_key_s:.0f} s' if n == 0
                                      else f'{n} H.265 packets but no keyframe within {self.wait_key_s:.0f} s'))
            with self._lock:
                self._headers = {}
                if s['requested_mode'] == 'camera':
                    self._fail(why)
                    return
                s['note'], s['reason'] = '', why
            self._log(20, f'video {s["name"]}: re-encoding the picture instead ({why})')
            self._start_encode()
            return
        if st != 'recording':
            return
        if now - self._t0 >= s['requested_s']:
            self.stop('time up')
            return
        if now - self._free_t > 2.0:
            self._free_t, self._free = now, self.free_gb()
            if self._free is not None and self._free < min(1.0, self.min_free_gb / 2):
                self.stop(f'disk nearly full ({self._free:.1f} GB free)')

    def status(self) -> Dict[str, Any]:
        with self._lock:
            s, st = self.s, self.state
            if s is None:
                return {'state': 'idle', 'last': self.last, 'error': self.error, 'free_gb': self._free,
                        'ffmpeg': bool(self.ffmpeg), 'max_s': self.max_s}
            now = time.monotonic()
            elapsed = now - self._t0 if st in ('recording', 'finishing') and s['started'] else 0.0
            silent = s['last_rx'] is not None and now - s['last_rx'] > 2.0
            mode_text = {'camera': f'camera {(s["codec"] or "H.265").upper()}, not re-encoded',
                         'encode': f're-encoded {s["width"]} px, {s["fps"]:g} fps'}.get(s['mode'], '')
            return {'state': st, 'name': s['name'], 'who': s['who'], 'mode': s['mode'], 'mode_text': mode_text,
                    'elapsed_s': elapsed, 'requested_s': s['requested_s'],
                    'remaining_s': max(0.0, s['requested_s'] - elapsed) if st == 'recording' else None,
                    'frames': s['frames'], 'size_mb': s['bytes'] / 1e6, 'fps': self._measured_fps() if s['mode'] == 'camera' else None,
                    'dups': s['dups'], 'late': s['late'], 'note': ('camera frames stopped arriving; ' if silent else '') + s['note'],
                    'reason': s['reason'],
                    'error': self.error, 'free_gb': self._free, 'ffmpeg': bool(self.ffmpeg), 'max_s': self.max_s}

    # ---------------------------------------------------------------- files
    def videos(self, limit: int = 100) -> List[Dict[str, Any]]:
        try:
            names = os.listdir(self.video_dir)
        except OSError:
            return []
        cur = self.s['name'] if self.s else None
        out = []
        for fn in sorted((n for n in names if n.endswith(VIDEO_EXT)), reverse=True)[:limit]:
            base = fn.rsplit('.', 1)[0]
            if base == cur:
                continue
            meta: Dict[str, Any] = {}
            try:
                with io.open(os.path.join(self.video_dir, base + '.json'), encoding='utf-8') as f:
                    meta = json.load(f)
            except (OSError, ValueError):
                pass
            try:
                size = os.path.getsize(os.path.join(self.video_dir, fn)) / 1e6
            except OSError:
                continue
            out.append({'file': fn, 'name': base, 'size_mb': round(size, 1), 'duration_s': meta.get('duration_s'),
                        'mode': meta.get('mode'), 'codec': meta.get('codec') or ('h264' if meta.get('mode') == 'encode' else None),
                        'who': meta.get('who', ''), 'note': meta.get('note', ''), 'reason': meta.get('reason', ''),
                        'stop_reason': meta.get('stop_reason', '')})
        return out

    def path(self, fn: str) -> Optional[str]:
        """The file `fn` in the video folder, or None (no paths, no other extensions)."""
        if not fn or fn != os.path.basename(fn) or not fn.endswith(VIDEO_EXT + ('.json',)):
            return None
        p = os.path.join(self.video_dir, fn)
        return p if os.path.isfile(p) else None

    def delete(self, fn: str) -> Tuple[bool, str]:
        p = self.path(fn)
        if p is None or fn.endswith('.json'):
            return False, f'no video {fn!r}'
        base = fn.rsplit('.', 1)[0]
        if self.s and base == self.s['name']:
            return False, 'that video is being recorded'
        for ext in VIDEO_EXT + ('.json',):
            q = os.path.join(self.video_dir, base + ext)
            if os.path.exists(q):
                os.remove(q)
        return True, f'deleted {fn}'
