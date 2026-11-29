"""Recorder: rosbag2 sessions started from the console. ROS-free (it runs `ros2 bag record`).

One session at a time, MCAP with the zstd_fast preset (like scripts/record_vn200.sh), named
<YYYYmmdd-HHMMSS>_<label>, in `bag_dir`, with a `console.json` beside the bag that says who
started it, why, which mission and which console-side parameter changes happened during it
(so a log on the laptop explains itself months later).

Auto-record: a mission started from the console records itself when its manifest says
`record: {auto: true}`; a recording the operator started by hand is never stopped by a
mission. The always-on recorder (T-107) is a separate process; this is for deliberate
sessions (bench tests, practice runs, dataset collection).
"""
import io
import json
import os
import re
import shutil
import signal
import subprocess
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

import yaml

LABEL_RE = re.compile(r'[^A-Za-z0-9_\-]+')


def load_presets(path: str) -> Tuple[Dict[str, Dict], List[str]]:
    try:
        with io.open(path, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as e:
        return {}, [f'{path}: {e}']
    out = {}
    for name, p in (raw.get('presets') or {}).items():
        if isinstance(p, dict) and isinstance(p.get('topics'), list):
            out[str(name)] = {'title': p.get('title', name), 'note': p.get('note', ''),
                              'topics': [str(t) for t in p['topics']], 'all': bool(p.get('all', False))}
    return out, []


def dir_size_mb(path: str) -> float:
    total = 0
    for root, _, files in os.walk(path):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return total / 1e6


class Recorder:

    def __init__(self, bag_dir: str, presets: Dict[str, Dict], min_free_gb: float = 5.0,
                 runner: Optional[Callable[[List[str]], subprocess.Popen]] = None, setup: str = ''):
        self.bag_dir = os.path.expanduser(bag_dir)
        self.presets = presets
        self.min_free_gb = min_free_gb
        self.setup = setup              # shell prefix, e.g. "source ~/asv/install/setup.bash &&"
        self._runner = runner
        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self.session: Optional[Dict] = None
        self.last = ''
        self.error = ''
        self._tail: List[str] = []

    @property
    def recording(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def free_gb(self) -> Optional[float]:
        try:
            os.makedirs(self.bag_dir, exist_ok=True)
            return shutil.disk_usage(self.bag_dir).free / 1e9
        except OSError:
            return None

    def command(self, out: str, preset: Dict) -> List[str]:
        cmd = ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'zstd_fast', '-o', out]
        if preset.get('all'):
            cmd += ['--all', '--exclude-topics', '/oak/stereo/image_raw', '/oak/rgb/image_decoded']
        else:
            cmd += ['--topics'] + preset['topics']
        return cmd

    def start(self, label: str, preset_name: str, who: str, auto: str = '', meta: Optional[Dict] = None) -> Tuple[bool, str]:
        with self._lock:
            if self.recording:
                return False, f'already recording {self.session["name"]}'
            preset = self.presets.get(preset_name)
            if preset is None:
                return False, f'no recording preset {preset_name!r}'
            free = self.free_gb()
            if free is not None and free < self.min_free_gb:
                return False, f'only {free:.1f} GB free in {self.bag_dir} (< {self.min_free_gb})'
            name = time.strftime('%Y%m%d-%H%M%S') + ('_' + LABEL_RE.sub('-', label).strip('-') if label else '')
            out = os.path.join(self.bag_dir, name)
            cmd = self.command(out, preset)
            try:
                if self._runner:
                    proc = self._runner(cmd)
                else:
                    shell = (self.setup + ' ' if self.setup else '') + 'exec ' + ' '.join(_quote(c) for c in cmd)
                    proc = subprocess.Popen(['bash', '-c', shell], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                            stdin=subprocess.DEVNULL, text=True, start_new_session=True)
            except OSError as e:
                self.error = str(e)
                return False, f'could not start ros2 bag: {e}'
            self._proc = proc
            self.error = ''
            self._tail = []
            self.session = {'name': name, 'path': out, 'preset': preset_name, 'who': who, 'auto': auto,
                            'started': time.time(), 'meta': meta or {}, 'events': []}
            if proc.stdout is not None:
                threading.Thread(target=self._pump, args=(proc,), daemon=True).start()
            return True, f'recording {name}'

    def _pump(self, proc):
        try:
            for line in proc.stdout:
                self._tail.append(line.rstrip()[:300])
                del self._tail[:-40]
                if 'error' in line.lower() or 'failed' in line.lower():
                    self.error = line.strip()[:200]
        except (OSError, ValueError):
            pass

    def note(self, event: Dict) -> None:
        """Something worth knowing about this session (a parameter change, a mission event)."""
        with self._lock:
            if self.session is not None:
                self.session['events'].append(dict(event, t=time.time()))

    def stop(self, reason: str = '') -> Tuple[bool, str]:
        with self._lock:
            if not self.recording:
                return False, 'not recording'
            proc, sess = self._proc, self.session
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except OSError:
            proc.send_signal(signal.SIGINT)
        try:
            proc.wait(10)
        except subprocess.TimeoutExpired:
            proc.kill()
        sess['stopped'] = time.time()
        sess['stop_reason'] = reason
        try:
            os.makedirs(sess['path'], exist_ok=True)
            with io.open(os.path.join(sess['path'], 'console.json'), 'w', encoding='utf-8') as f:
                json.dump(sess, f, indent=1, default=str)
        except OSError as e:
            self.error = f'console.json not written: {e}'
        with self._lock:
            self._proc = None
            self.last = sess['name']
            self.session = None
        return True, f'stopped {sess["name"]} after {sess["stopped"] - sess["started"]:.0f} s'

    def status(self) -> Dict:
        s = self.session
        if not self.recording or s is None:
            if s is not None and self._proc is not None and self._proc.poll() is not None:
                self.error = self.error or f'ros2 bag exited ({self._proc.returncode})'
                with self._lock:
                    self._proc, self.session, self.last = None, None, s['name']
            return {'recording': False, 'last': self.last, 'error': self.error, 'free_gb': self.free_gb()}
        return {'recording': True, 'name': s['name'], 'preset': s['preset'], 'auto': s['auto'], 'who': s['who'],
                'elapsed_s': time.time() - s['started'], 'size_mb': dir_size_mb(s['path']) if os.path.isdir(s['path']) else 0.0,
                'error': self.error, 'free_gb': self.free_gb(), 'tail': self._tail[-5:]}

    def sessions(self, limit: int = 60) -> List[Dict]:
        try:
            names = sorted((d for d in os.listdir(self.bag_dir) if os.path.isdir(os.path.join(self.bag_dir, d))), reverse=True)
        except OSError:
            return []
        out = []
        for d in names[:limit]:
            p = os.path.join(self.bag_dir, d)
            meta = {}
            try:
                with io.open(os.path.join(p, 'console.json'), encoding='utf-8') as f:
                    meta = json.load(f)
            except (OSError, ValueError):
                pass
            out.append({'name': d, 'size_mb': round(dir_size_mb(p), 1), 'preset': meta.get('preset', ''),
                        'who': meta.get('who', ''), 'auto': meta.get('auto', ''),
                        'duration_s': (meta['stopped'] - meta['started']) if 'stopped' in meta else None,
                        'events': len(meta.get('events', []))})
        return out


def _quote(s: str) -> str:
    return "'" + s.replace("'", "'\\''") + "'" if re.search(r'[^\w@%+=:,./-]', s) else s
