"""Live MP4 recording of the colour feed, for a time set on the page. ROS-free.

Every colour frame the viewer receives (raw BGR, as the camera runs with `rgb:=raw`) is piped,
unscaled and in order, to an `ffmpeg` process encoding H.264 into `<name>.mp4`. Nothing is
resampled or duplicated: frame N of the MP4 is the N-th frame that arrived, and
`<name>_frames.csv` gives its ROS timestamp, so a frame extracted for labelling can be traced
back to the moment (and later to depth, attitude and position) it shows.

Robustness:
  * The ROS callback never waits: frames go into a short queue (default 8 frames, ~55 MB at
    1920x1200); if the encoder falls behind, new frames are dropped and counted on the page,
    not buffered until the Jetson runs out of memory.
  * ffmpeg writes a fragmented MP4 while recording, so a crash or power cut still leaves a
    playable file; at the end it is rewritten (no re-encoding) into a normal MP4 with its index
    at the front and the real frame rate.
  * Colours are converted exactly (EXACT_COLOUR_FLAGS); only H.264 compression remains (crf 18).
  * Free disk is checked before starting and every second (stops early when low); maximum
    length; one recording at a time; recording starts with the first frame, not the button.
"""
import collections
import csv
import os
import re
import shutil
import subprocess
import threading
import time
from typing import Dict, List, Optional

IDLE, WAITING, RECORDING, FINISHING = 'idle', 'waiting', 'recording', 'finishing'


def safe_label(text: str) -> str:
    s = re.sub(r'[^A-Za-z0-9_-]+', '_', (text or '').strip()).strip('_')
    return s[:40] or 'video'


# ffmpeg's default BGR -> YUV conversion truncates: every level came back ~3 lower (grey 100 ->
# 96.3, measured T-110). Accurate rounding + full chroma interpolation make it exact (100 -> 100)
# for ~18% more encode time (83 -> 68 fps at 1920x1200 on 2 cores). Buoy colour is what the
# detector learns from these frames, so exact is the default.
EXACT_COLOUR_FLAGS = ['-sws_flags', 'accurate_rnd+full_chroma_int']


def encode_command(ffmpeg: str, out: str, width: int, height: int, fps: float,
                   crf: int = 18, preset: str = 'ultrafast', threads: int = 4,
                   exact_colour: bool = True) -> List[str]:
    return [ffmpeg, '-hide_banner', '-loglevel', 'error', '-y',
            '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', '%dx%d' % (width, height),
            '-framerate', '%.3f' % fps, '-i', '-',
            '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2',        # H.264 4:2:0 needs even sizes
            '-c:v', 'libx264', '-preset', preset, '-crf', str(crf), '-threads', str(threads),
            '-g', str(max(1, int(round(2 * fps)))),        # a keyframe every 2 s: quick seeking
            '-pix_fmt', 'yuv420p', *(EXACT_COLOUR_FLAGS if exact_colour else []),
            '-movflags', '+frag_keyframe+empty_moov+default_base_moof', out]


def finalize_command(ffmpeg: str, part: str, out: str, scale: float) -> List[str]:
    """Fragmented MP4 -> normal MP4 (index first), timestamps scaled to the measured rate."""
    cmd = [ffmpeg, '-hide_banner', '-loglevel', 'error', '-y']
    if abs(scale - 1.0) > 0.005:
        cmd += ['-itsscale', '%.6f' % scale]
    return cmd + ['-i', part, '-c', 'copy', '-movflags', '+faststart', out]


FFMPEG_FIX = 'Fix: sudo ./scripts/setup_ffmpeg_host.sh --fix (installs a full ffmpeg build).'


def check_ffmpeg(ffmpeg: Optional[str], exact_colour: bool = True, timeout_s: float = 30.0) -> Optional[str]:
    """None if this ffmpeg can make our MP4 (a real 4-frame encode + finalize), else why not.

    JetPack 7.2 pins NVIDIA's ffmpeg 8.0.1-nvidia1 over Ubuntu's; that build is configured with
    --disable-gpl --disable-swscale --disable-everything: no libx264, no pixel-format
    conversion. Testing the exact commands catches that and any other reduced build."""
    if not ffmpeg:
        return 'ffmpeg is not installed. ' + FFMPEG_FIX
    import tempfile
    try:
        ver = subprocess.run([ffmpeg, '-hide_banner', '-version'], capture_output=True, text=True,
                             timeout=timeout_s).stdout.splitlines()
        version = ver[0].strip() if ver else ffmpeg
    except (OSError, subprocess.SubprocessError) as e:
        return 'cannot run %s (%s). %s' % (ffmpeg, e, FFMPEG_FIX)
    w, h = 64, 48
    with tempfile.TemporaryDirectory(prefix='asv_ffmpeg_check_') as d:
        part, out = os.path.join(d, 'c.part.mp4'), os.path.join(d, 'c.mp4')
        try:
            r = subprocess.run(encode_command(ffmpeg, part, w, h, 10.0, threads=1, exact_colour=exact_colour),
                               input=bytes(range(64)) * (w * h * 3 * 4 // 64), capture_output=True,
                               timeout=timeout_s)
            if r.returncode == 0:
                r = subprocess.run(finalize_command(ffmpeg, part, out, 1.0), capture_output=True,
                                   timeout=timeout_s)
        except (OSError, subprocess.SubprocessError) as e:
            return '%s: test encode failed (%s). %s' % (version, e, FFMPEG_FIX)
        if r.returncode == 0 and os.path.getsize(out) > 0:
            return None
        err = r.stderr.decode('utf-8', 'replace')
    missing = []
    if re.search(r"libx264|Unknown encoder|Encoder .* not found", err):
        missing.append('no libx264 (H.264 encoder)')
    if re.search(r"filter not present|No such filter|swscale|sws_flags|cannot convert formats", err):
        missing.append('no swscale (pixel-format conversion)')
    if re.search(r"suitable output format|Unknown output format|mp4", err) and not missing:
        missing.append('no MP4 muxer')
    if not missing:
        tail = [l for l in err.strip().splitlines() if l.strip()]
        missing.append('test encode failed: %s' % (tail[-1] if tail else 'exit %d' % r.returncode))
    return '%s cannot record: %s. %s' % (version, ', '.join(missing), FFMPEG_FIX)


class VideoRecorder:

    def __init__(self, video_dir: str, ffmpeg: Optional[str] = None, min_free_gb: float = 2.0,
                 max_s: float = 3600.0, crf: int = 18, preset: str = 'ultrafast', threads: int = 4,
                 queue_frames: int = 8, first_frame_timeout_s: float = 5.0, clock=time.monotonic,
                 exact_colour: bool = True):
        self.video_dir = os.path.abspath(os.path.expanduser(video_dir))
        self.ffmpeg = ffmpeg or shutil.which('ffmpeg')
        self.min_free_gb = float(min_free_gb)
        self.max_s = float(max_s)
        self.crf, self.preset, self.threads = int(crf), preset, int(threads)
        self.exact_colour = bool(exact_colour)
        self.first_frame_timeout_s = float(first_frame_timeout_s)
        self._clock = clock
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._q = collections.deque()
        self._qmax = int(queue_frames)
        self._state = IDLE
        self._cur: Dict = {}
        self._last: Optional[Dict] = None
        self._ffmpeg_checked = False
        self.ffmpeg_problem: Optional[str] = None

    # ------------------------------------------------------------------ helpers
    def probe_ffmpeg(self) -> Optional[str]:
        """Test ffmpeg once (cached); the node calls this at start so the page can say why
        recording will not work before anyone presses Record."""
        if not self._ffmpeg_checked:
            self.ffmpeg_problem = check_ffmpeg(self.ffmpeg, self.exact_colour)
            self._ffmpeg_checked = True
        return self.ffmpeg_problem

    def free_gb(self) -> float:
        os.makedirs(self.video_dir, exist_ok=True)
        return shutil.disk_usage(self.video_dir).free / 1e9

    @property
    def wants_frames(self) -> bool:
        """Cheap check for the ROS callback: skip the copy when nothing records."""
        return self._state in (WAITING, RECORDING)

    # -------------------------------------------------------------------- start
    def start(self, seconds, label: str = '', fps_hint: float = 30.0) -> Dict:
        try:
            seconds = float(seconds)
        except (TypeError, ValueError):
            raise ValueError('duration must be a number of seconds')
        if not 1.0 <= seconds <= self.max_s:
            raise ValueError('duration must be 1 s to %d min' % (self.max_s / 60))
        problem = self.probe_ffmpeg()
        if problem:
            raise RuntimeError(problem)
        with self._lock:
            if self._state != IDLE:
                raise RuntimeError('already recording %s' % self._cur.get('name', ''))
            free = self.free_gb()
            if free < self.min_free_gb:
                raise RuntimeError('only %.1f GB free in %s (need %.1f)' % (free, self.video_dir, self.min_free_gb))
            name = time.strftime('%Y-%m-%d_%H%M%S') + '_' + safe_label(label)
            self._q.clear()
            self._cur = {'name': name, 'seconds': seconds, 'fps_hint': fps_hint if fps_hint and fps_hint > 1 else 30.0,
                         'asked': self._clock(), 't0': None, 'frames': 0, 'dropped': 0, 'stamps': [],
                         'size': None, 'reason': None, 'skipped_size': 0}
            self._state = WAITING
        threading.Thread(target=self._run, name='video-recorder', daemon=True).start()
        return self.state()

    # ------------------------------------------------------------ frames (ROS)
    def add_frame(self, bgr: bytes, width: int, height: int, stamp_ns: int) -> None:
        """From the colour callback. Never blocks; drops the frame if the encoder is behind."""
        with self._cond:
            if self._state not in (WAITING, RECORDING):
                return
            if len(self._q) >= self._qmax:
                self._cur['dropped'] += 1
                return
            self._q.append((bgr, width, height, stamp_ns))
            self._cond.notify()

    # --------------------------------------------------------------------- stop
    def stop(self, reason: str = 'stopped by operator') -> Dict:
        with self._cond:
            if self._state in (WAITING, RECORDING) and not self._cur.get('reason'):
                self._cur['reason'] = reason
                self._cond.notify()
        return self.state()

    def stop_all(self, timeout: float = 30.0) -> None:
        self.stop('viewer shutting down')
        t = time.monotonic()
        while self._state != IDLE and time.monotonic() - t < timeout:
            time.sleep(0.05)

    # ------------------------------------------------------------------ worker
    def _run(self):
        cur = self._cur
        part = os.path.join(self.video_dir, cur['name'] + '.part.mp4')
        out = os.path.join(self.video_dir, cur['name'] + '.mp4')
        proc = None
        error = None
        last_disk = 0.0
        try:
            while True:
                with self._cond:
                    if not self._q and not cur['reason']:
                        self._cond.wait(0.2)
                    item = self._q.popleft() if self._q else None
                    now = self._clock()
                    if cur['t0'] is None and not cur['reason'] and now - cur['asked'] > self.first_frame_timeout_s:
                        cur['reason'] = 'no colour frames arrived (is the camera running?)'
                    if cur['t0'] is not None and not cur['reason'] and now - cur['t0'] >= cur['seconds']:
                        cur['reason'] = 'time up'
                    reason = cur['reason']
                if item is not None and not reason:
                    bgr, w, h, stamp = item
                    if proc is None:
                        cur['size'] = (w, h)
                        proc = subprocess.Popen(
                            encode_command(self.ffmpeg, part, w, h, cur['fps_hint'], self.crf, self.preset,
                                           self.threads, self.exact_colour),
                            stdin=subprocess.PIPE, stderr=subprocess.PIPE)
                        with self._lock:
                            cur['t0'] = self._clock()
                            self._state = RECORDING
                    if (w, h) != cur['size']:
                        cur['skipped_size'] += 1        # camera size changed mid-recording
                        continue
                    try:
                        proc.stdin.write(bgr)
                    except (BrokenPipeError, ValueError):
                        error = 'ffmpeg stopped: ' + self._stderr(proc)
                        break
                    cur['frames'] += 1
                    cur['stamps'].append(stamp)
                if reason:
                    break
                if now - last_disk > 1.0:
                    last_disk = now
                    try:
                        if self.free_gb() < self.min_free_gb / 2:
                            with self._lock:
                                cur['reason'] = 'disk nearly full: stopped early'
                    except OSError:
                        pass
        finally:
            with self._lock:
                self._state = FINISHING
                self._q.clear()
        result = self._finish(proc, part, out, error)
        with self._lock:
            self._last = result
            self._cur = {}
            self._state = IDLE

    @staticmethod
    def _stderr(proc) -> str:
        try:
            return (proc.stderr.read() or b'').decode(errors='replace').strip()[-300:]
        except (OSError, ValueError):
            return ''

    def _finish(self, proc, part, out, error) -> Dict:
        cur = self._cur
        res = {'name': cur['name'], 'requested_s': cur['seconds'], 'frames': cur['frames'],
               'dropped': cur['dropped'], 'reason': error or cur['reason'], 'ok': False, 'note': ''}
        if proc is None:
            res['error'] = error or cur['reason']
            return res
        try:
            proc.stdin.close()
        except (OSError, ValueError):
            pass
        try:
            rc = proc.wait(timeout=120)
        except subprocess.TimeoutExpired:
            proc.kill()
            rc = -9
        if rc != 0 and not error:
            error = 'ffmpeg failed (rc %d): %s' % (rc, self._stderr(proc))
        stamps = cur['stamps']
        span = (stamps[-1] - stamps[0]) / 1e9 if len(stamps) > 1 else 0.0
        fps = (len(stamps) - 1) / span if span > 0.2 else cur['fps_hint']
        if os.path.exists(part) and os.path.getsize(part) > 0:
            r = subprocess.run(finalize_command(self.ffmpeg, part, out, cur['fps_hint'] / fps),
                               capture_output=True, text=True)
            if r.returncode == 0 and os.path.getsize(out) > 0:
                os.remove(part)
            else:                                    # keep the fragmented file: it plays
                os.replace(part, out)
                res['note'] = 'kept the recording-time MP4 (final rewrite failed: %s)' % r.stderr.strip()[-150:]
        if os.path.exists(out):
            csv_path = os.path.join(self.video_dir, cur['name'] + '_frames.csv')
            with open(csv_path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['frame', 'stamp_ns', 't_s'])
                for i, s in enumerate(stamps):
                    w.writerow([i, s, '%.4f' % ((s - stamps[0]) / 1e9)])
            res.update(ok=error is None, file=os.path.basename(out), bytes=os.path.getsize(out),
                       seconds=round(span, 2), fps=round(fps, 2),
                       width=cur['size'][0], height=cur['size'][1])
        if cur['skipped_size']:
            res['note'] = (res['note'] + '; ' if res['note'] else '') + \
                '%d frames of another size skipped' % cur['skipped_size']
        if error:
            res['error'] = error
        return res

    # -------------------------------------------------------------------- state
    def state(self) -> Dict:
        with self._lock:
            s = {'state': self._state, 'video_dir': self.video_dir, 'last': self._last,
                 'ffmpeg': bool(self.ffmpeg), 'ffmpeg_problem': self.ffmpeg_problem}
            try:
                s['free_gb'] = round(self.free_gb(), 1)
            except OSError:
                s['free_gb'] = None
            c = self._cur
            if c:
                el = self._clock() - c['t0'] if c['t0'] is not None else 0.0
                part = os.path.join(self.video_dir, c['name'] + '.part.mp4')
                s.update(name=c['name'], seconds=c['seconds'], elapsed_s=round(el, 1),
                         frames=c['frames'], dropped=c['dropped'],
                         bytes=os.path.getsize(part) if os.path.exists(part) else 0,
                         size='%dx%d' % c['size'] if c['size'] else None)
            return s

    def recent(self, n: int = 10) -> List[Dict]:
        try:
            names = [f for f in os.listdir(self.video_dir) if f.endswith('.mp4') and not f.endswith('.part.mp4')]
        except OSError:
            return []
        items = []
        for f in names:
            p = os.path.join(self.video_dir, f)
            stem = f[:-4]
            items.append({'file': f, 'bytes': os.path.getsize(p), 'mtime': os.path.getmtime(p),
                          'csv': stem + '_frames.csv' if os.path.exists(os.path.join(self.video_dir, stem + '_frames.csv')) else None})
        return sorted(items, key=lambda x: x['mtime'], reverse=True)[:n]

    def file_path(self, name: str) -> Optional[str]:
        """A finished video or its frame CSV in video_dir, by file name only (download)."""
        if not name or name != os.path.basename(name) or name.startswith('.') or name.endswith('.part.mp4'):
            return None
        if not (name.endswith('.mp4') or name.endswith('_frames.csv')):
            return None
        p = os.path.join(self.video_dir, name)
        return p if os.path.isfile(p) else None
