"""Who holds a serial device: one tty, one reader.

Linux does not stop two processes from opening the same USB-serial port, and MAVROS does not
open it exclusively. If the probe opened the Pixhawk's port while MAVROS had it, the two would
split the incoming bytes between them: both see broken packets, and the overrides MAVROS sends
compete with the probe's. So the probe looks first, and goes through MAVROS's GCS endpoint
instead when MAVROS is the holder (C-020). No ROS, no pymavlink.
"""

import os
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class Holder:
    pid: int
    name: str        # /proc/<pid>/comm
    cmdline: str

    @property
    def is_mavros(self) -> bool:
        """MAVROS itself, or the relay that feeds it (C-020): either way the probe goes through
        MAVROS's tools endpoint."""
        return 'mavros' in self.name or 'mavros_node' in self.cmdline or 'pixhawk_relay' in self.cmdline \
            or 'pixhawk_tools.relay' in self.cmdline

    def __str__(self):
        return '%s (pid %d)' % (self.cmdline[:80] or self.name, self.pid)


def resolve(path: str) -> Optional[str]:
    """Real device node behind a udev symlink (/dev/asv/pixhawk -> /dev/ttyACM0), or None."""
    try:
        real = os.path.realpath(path)
    except OSError:
        return None
    return real if os.path.exists(real) else None


def holders(path: str, proc: str = '/proc', skip_pid: Optional[int] = None) -> List[Holder]:
    """Processes with `path` (or what it points to) open. Processes of other users whose fds
    we may not read are not seen; on the Jetson MAVROS runs as the same user."""
    real = resolve(path)
    if real is None:
        return []
    skip = os.getpid() if skip_pid is None else skip_pid
    out = []
    try:
        pids = [int(p) for p in os.listdir(proc) if p.isdigit()]
    except OSError:
        return []
    for pid in pids:
        if pid == skip:
            continue
        fd_dir = os.path.join(proc, str(pid), 'fd')
        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue
        for fd in fds:
            try:
                target = os.readlink(os.path.join(fd_dir, fd))
            except OSError:
                continue
            if target == real:
                out.append(Holder(pid, _read(os.path.join(proc, str(pid), 'comm')),
                                  _read(os.path.join(proc, str(pid), 'cmdline')).replace('\x00', ' ').strip()))
                break
    return out


def _read(p: str) -> str:
    try:
        with open(p, 'rb') as f:
            return f.read().decode(errors='replace').strip()
    except OSError:
        return ''
