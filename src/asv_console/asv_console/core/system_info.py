"""Jetson (or any Linux host) health from /proc and /sys. ROS-free, no subprocess in the
fast path: CPU per core, memory, temperatures, GPU load, disk, uptime, power mode.

Every reader returns None when its file is absent (a laptop has no GPU load file), so the
same code runs on the boat, on a laptop and in CI.
"""
import glob
import os
import shutil
import subprocess
import time
from typing import Dict, List, Optional


class CpuMeter:
    """CPU load from /proc/stat deltas between calls."""

    def __init__(self, stat_path: str = '/proc/stat'):
        self.path = stat_path
        self._prev: Optional[Dict[str, tuple]] = None

    def _read(self) -> Dict[str, tuple]:
        out = {}
        try:
            with open(self.path) as f:
                for line in f:
                    if not line.startswith('cpu'):
                        break
                    parts = line.split()
                    vals = [int(x) for x in parts[1:]]
                    idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
                    out[parts[0]] = (sum(vals), idle)
        except (OSError, ValueError, IndexError):
            pass
        return out

    def sample(self) -> Dict[str, float]:
        cur = self._read()
        prev, self._prev = self._prev, cur
        if not prev:
            return {}
        out = {}
        for k, (tot, idle) in cur.items():
            if k in prev:
                dt, di = tot - prev[k][0], idle - prev[k][1]
                if dt > 0:
                    out[k] = 100.0 * (1.0 - di / dt)
        return out


def _read_float(path: str, scale: float = 1.0) -> Optional[float]:
    try:
        with open(path) as f:
            return float(f.read().strip()) * scale
    except (OSError, ValueError):
        return None


def temperatures() -> Dict[str, float]:
    out = {}
    for zone in sorted(glob.glob('/sys/class/thermal/thermal_zone*')):
        t = _read_float(os.path.join(zone, 'temp'), 0.001)
        try:
            with open(os.path.join(zone, 'type')) as f:
                name = f.read().strip()
        except OSError:
            name = os.path.basename(zone)
        if t is not None and -40 < t < 150:
            out[name] = round(t, 1)
    return out


def gpu_load() -> Optional[float]:
    """Orin: /sys/devices/platform/gpu.0/load (per mille) or the older path."""
    for p in ('/sys/devices/platform/gpu.0/load', '/sys/devices/gpu.0/load',
              '/sys/devices/platform/bus@0/17000000.gpu/load'):
        v = _read_float(p, 0.1)
        if v is not None:
            return v
    return None


def memory() -> Dict[str, float]:
    info = {}
    try:
        with open('/proc/meminfo') as f:
            for line in f:
                k, v = line.split(':', 1)
                info[k] = float(v.split()[0]) / 1048576.0   # kB -> GB
    except (OSError, ValueError):
        return {}
    total = info.get('MemTotal', 0.0)
    avail = info.get('MemAvailable', 0.0)
    return {'mem_total_gb': round(total, 2), 'mem_used_gb': round(total - avail, 2),
            'swap_used_gb': round(info.get('SwapTotal', 0.0) - info.get('SwapFree', 0.0), 2)}


def uptime_s() -> Optional[float]:
    try:
        with open('/proc/uptime') as f:
            return float(f.read().split()[0])
    except (OSError, ValueError, IndexError):
        return None


class PowerMode:
    """`nvpmodel -q` is a subprocess: asked once a minute at most."""

    def __init__(self, period_s: float = 60.0):
        self.period = period_s
        self._t = 0.0
        self._v: Optional[str] = None

    def get(self) -> Optional[str]:
        now = time.monotonic()
        if now - self._t < self.period:
            return self._v
        self._t = now
        if not shutil.which('nvpmodel'):
            self._v = None
            return None
        try:
            out = subprocess.run(['nvpmodel', '-q'], capture_output=True, text=True, timeout=2).stdout
            line = next((x for x in out.splitlines() if 'Power Mode' in x), '')
            self._v = line.split(':', 1)[-1].strip() or None
        except (OSError, subprocess.SubprocessError):
            self._v = None
        return self._v


class SystemInfo:

    def __init__(self, disk_path: str = '/'):
        self.disk_path = disk_path
        self.cpu = CpuMeter()
        self.power = PowerMode()

    def snapshot(self) -> Dict[str, object]:
        cpu = self.cpu.sample()
        temps = temperatures()
        hot = [v for k, v in temps.items() if any(s in k.lower() for s in ('cpu', 'soc', 'tj', 'gpu'))] or list(temps.values())
        try:
            du = shutil.disk_usage(self.disk_path)
            disk_free = du.free / 1e9
            disk_total = du.total / 1e9
        except OSError:
            disk_free = disk_total = None
        cores: List[float] = [round(v, 0) for k, v in sorted(cpu.items(), key=lambda kv: (len(kv[0]), kv[0])) if k != 'cpu']
        try:
            load = os.getloadavg()[0]
        except OSError:
            load = None
        snap = {'cpu_percent': round(cpu['cpu'], 1) if 'cpu' in cpu else None, 'cores': cores,
                'temp_c': max(hot) if hot else None, 'temps': temps, 'gpu_percent': gpu_load(),
                'disk_free_gb': round(disk_free, 1) if disk_free is not None else None,
                'disk_total_gb': round(disk_total, 1) if disk_total is not None else None,
                'uptime_s': uptime_s(), 'load1': load, 'power_mode': self.power.get()}
        snap.update(memory())
        return snap
