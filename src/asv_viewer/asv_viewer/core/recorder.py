"""Timed recordings started from the viewer page. ROS-free: it runs `ros2 bag record` as a
child process and stops it with SIGINT when the time is up, so the MCAP file is closed
cleanly (a killed recorder leaves a bag without its index).

One recording at a time. Disk space is checked before starting and every second while
recording: below `min_free_gb` the recording is stopped early, so a full disk cannot take
the Jetson's logging (and the rest of the stack) down with it.
"""
import os
import re
import shutil
import signal
import subprocess
import threading
import time
from typing import Callable, Dict, List, Optional

# What can be recorded depends on how the camera runs (the viewer knows: raw colour topic or
# the decoded one). Never a topic that makes the camera driver encode on the Jetson's CPU:
# with rgb:=raw the driver publishes through image_transport, which also advertises
# /oak/rgb/image_raw/ffmpeg, /compressed, ... and encodes each one only while someone
# subscribes (console E-024). In H.265 mode /oak/rgb/image_raw/ffmpeg is the camera's own
# stream (encoded on the camera), and the decoded image is never recorded (same picture, ~80x
# the size).
H265_COLOUR = '/oak/rgb/image_raw/ffmpeg'   # H.265 from the camera (boat default), ~2.5 MB/s
RAW_COLOUR = '/oak/rgb/image_raw'           # rgb:=raw and simulation: ~200 MB/s at 1920x1200x30
CAMERA_TOPICS = ['/oak/rgb/camera_info', '/oak/status', '/tf', '/tf_static', '/diagnostics']
DEPTH_TOPICS = [
    '/oak/stereo/image_raw',        # 16UC1 mm, ~46 MB/s raw at 1920x1200 x 10 Hz (C-014)
    '/oak/stereo/camera_info',
]
PRESETS = ('camera', 'camera_depth', 'all')
# image_transport plugin sub-topics (each one an encoder in the publisher, run on demand)
_PLUGINS = r'(compressed|compressedDepth|theora|zstd|ffmpeg)'


def colour_topic(colour_raw: bool) -> str:
    return RAW_COLOUR if colour_raw else H265_COLOUR


def preset_topics(preset: str, colour_raw: bool) -> Optional[List[str]]:
    if preset == 'all':
        return None
    topics = [colour_topic(colour_raw)] + CAMERA_TOPICS
    return topics + DEPTH_TOPICS if preset == 'camera_depth' else topics


def exclude_all(colour_raw: bool) -> str:
    """--all minus decoded images and every image_transport plugin sub-topic, except the
    camera's own H.265 stream in H.265 mode."""
    if colour_raw:
        return r'.*image_decoded.*|.*/%s' % _PLUGINS
    return r'.*image_decoded.*|.*/(compressed|compressedDepth|theora|zstd)|/oak/stereo/.*/ffmpeg'


def preset_titles(colour_raw: bool) -> Dict[str, str]:
    c = 'raw colour, ~200 MB/s' if colour_raw else 'H.265 colour'
    return {'camera': 'Camera (%s)' % c, 'camera_depth': 'Camera (%s) + depth' % c,
            'all': 'Every topic (no decoded images, no on-demand encoders)'}

MIN_SECONDS, MAX_SECONDS = 1, 3600
IDLE, STARTING, RECORDING, STOPPING = 'idle', 'starting', 'recording', 'stopping'


def safe_label(text: str) -> str:
    """A label usable in a directory name: letters, digits, '-', '_' only, at most 40 chars."""
    s = re.sub(r'[^A-Za-z0-9_-]+', '_', (text or '').strip()).strip('_')
    return s[:40] or 'viewer'


def default_command(out_dir: str, preset: str, colour_raw: bool = False) -> List[str]:
    cmd = ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'zstd_fast', '-o', out_dir]
    topics = preset_topics(preset, colour_raw)
    if topics is None:
        return cmd + ['--all', '--exclude-regex', exclude_all(colour_raw)]
    return cmd + ['--topics'] + topics


def dir_size(path: str) -> int:
    total = 0
    for root, _, files in os.walk(path):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return total


class Recorder:

    def __init__(self, bag_dir: str, min_free_gb: float = 2.0,
                 command: Optional[Callable[[str, str], List[str]]] = None,
                 stop_grace_s: float = 15.0, clock=time.monotonic, wall=time.time,
                 colour_raw: bool = False):
        self.bag_dir = os.path.abspath(os.path.expanduser(bag_dir))
        self.min_free_gb = float(min_free_gb)
        self.colour_raw = bool(colour_raw)
        self._command = command or (lambda out, preset: default_command(out, preset, self.colour_raw))
        self._grace = stop_grace_s
        self._clock, self._wall = clock, wall
        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self._state = IDLE
        self._cur: Dict = {}
        self._last: Optional[Dict] = None
        self._log: List[str] = []

    # ------------------------------------------------------------------ helpers
    def free_gb(self) -> float:
        os.makedirs(self.bag_dir, exist_ok=True)
        return shutil.disk_usage(self.bag_dir).free / 1e9

    # -------------------------------------------------------------------- start
    def start(self, seconds, label: str = '', preset: str = 'camera') -> Dict:
        try:
            seconds = float(seconds)
        except (TypeError, ValueError):
            raise ValueError('duration must be a number of seconds')
        if not (MIN_SECONDS <= seconds <= MAX_SECONDS):
            raise ValueError('duration must be %d-%d s' % (MIN_SECONDS, MAX_SECONDS))
        if preset not in PRESETS:
            raise ValueError('unknown preset %r (use %s)' % (preset, ', '.join(PRESETS)))
        with self._lock:
            if self._state != IDLE:
                raise RuntimeError('already recording (%s)' % self._cur.get('name', ''))
            free = self.free_gb()
            if free < self.min_free_gb:
                raise RuntimeError('only %.1f GB free in %s (need %.1f)' % (free, self.bag_dir, self.min_free_gb))
            name = time.strftime('%Y-%m-%d_%H%M%S', time.localtime(self._wall())) + '_' + safe_label(label)
            out = os.path.join(self.bag_dir, name)
            cmd = self._command(out, preset)
            log_path = os.path.join(self.bag_dir, name + '.log')
            log = open(log_path, 'w')
            try:
                # Own session: Ctrl-C in the launch terminal reaches the viewer, which then
                # stops the recorder cleanly itself (stop_all), instead of both racing.
                self._proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                              stdin=subprocess.DEVNULL, start_new_session=True)
            except OSError as e:
                log.close()
                raise RuntimeError('could not start %s: %s' % (cmd[0], e))
            log.close()
            self._state = RECORDING
            self._cur = {'name': name, 'path': out, 'log': log_path, 'preset': preset,
                         'seconds': seconds, 't0': self._clock(), 'wall0': self._wall(),
                         'reason': None}
        threading.Thread(target=self._watch, name='recorder', daemon=True).start()
        return self.state()

    # --------------------------------------------------------------------- stop
    def stop(self, reason: str = 'stopped by operator') -> Dict:
        with self._lock:
            if self._state not in (RECORDING, STARTING):
                return self.state_locked()
            self._cur['reason'] = reason
            self._state = STOPPING
            proc = self._proc
        self._interrupt(proc)
        return self.state()

    def stop_all(self, timeout: float = 15.0) -> None:
        """For shutdown: stop and wait until the bag is closed."""
        self.stop('viewer shutting down')
        t = self._clock()
        while self._state != IDLE and self._clock() - t < timeout:
            time.sleep(0.05)

    @staticmethod
    def _interrupt(proc):
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def _watch(self):
        proc = self._proc
        stop_sent = None
        while True:
            rc = proc.poll()
            if rc is not None:
                break
            now = self._clock()
            with self._lock:
                elapsed = now - self._cur['t0']
                if self._state == RECORDING:
                    reason = None
                    if elapsed >= self._cur['seconds']:
                        reason = 'time up'
                    else:
                        try:
                            if self.free_gb() < self.min_free_gb / 2:
                                reason = 'disk nearly full: stopped early'
                        except OSError:
                            pass
                    if reason:
                        self._cur['reason'] = reason
                        self._state = STOPPING
                if self._state == STOPPING and stop_sent is None:
                    stop_sent = now
                    self._interrupt(proc)
            if stop_sent is not None and now - stop_sent > self._grace:
                try:  # recorder ignores SIGINT: last resort
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            time.sleep(0.05)
        with self._lock:
            cur = self._cur
            dur = self._clock() - cur['t0']
            ok = os.path.isdir(cur['path'])
            reason = cur['reason'] or ('recorder exited by itself (rc %d)' % rc)
            self._last = {
                'name': cur['name'], 'path': cur['path'], 'preset': cur['preset'],
                'requested_s': cur['seconds'], 'recorded_s': round(dur, 1),
                'bytes': dir_size(cur['path']) if ok else 0, 'reason': reason,
                'ok': ok and cur['reason'] is not None,
                'error': None if ok else self._tail(cur['log']),
            }
            self._proc = None
            self._cur = {}
            self._state = IDLE

    @staticmethod
    def _tail(path, n=600):
        try:
            with open(path, errors='replace') as f:
                return f.read()[-n:].strip()
        except OSError:
            return ''

    # -------------------------------------------------------------------- state
    def state(self) -> Dict:
        with self._lock:
            return self.state_locked()

    def state_locked(self) -> Dict:
        s = {'state': self._state, 'bag_dir': self.bag_dir, 'last': self._last,
             'presets': preset_titles(self.colour_raw)}
        try:
            s['free_gb'] = round(self.free_gb(), 1)
        except OSError:
            s['free_gb'] = None
        if self._cur:
            el = self._clock() - self._cur['t0']
            s.update({'name': self._cur['name'], 'preset': self._cur['preset'],
                      'seconds': self._cur['seconds'], 'elapsed_s': round(el, 1),
                      'remaining_s': round(max(0.0, self._cur['seconds'] - el), 1),
                      'bytes': dir_size(self._cur['path'])})
        return s

    def recent(self, n: int = 10) -> List[Dict]:
        """Newest bags in bag_dir (name, size, modified time)."""
        try:
            names = [d for d in os.listdir(self.bag_dir) if os.path.isdir(os.path.join(self.bag_dir, d))]
        except OSError:
            return []
        items = []
        for d in names:
            p = os.path.join(self.bag_dir, d)
            items.append({'name': d, 'bytes': dir_size(p), 'mtime': os.path.getmtime(p)})
        return sorted(items, key=lambda x: x['mtime'], reverse=True)[:n]
