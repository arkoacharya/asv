"""Processes: start and stop parts of the stack from the console. ROS-free (subprocess).

The registry (config/processes.yaml) lists what may be started: a name, a command, a group,
and two flags taken from Team Inspiration's rx26 ground station:

  protected   startable here, never stoppable here. Wi-Fi is a convenience, never a safety
              path: a network-reachable stop button on the safety supervisor or the actuator
              gate would let anyone on the boat's Wi-Fi switch off a safety layer.
  exclusive   a device tag; two entries sharing one cannot run together (one owner of the
              camera), and the console says which one to stop first.

Presence and ownership are different questions: a node started by systemd or a terminal is
running (the ROS graph says so), but the console stops only processes it started itself;
killing a PID guessed from a node name could kill something else.

Stopping is SIGINT (what Ctrl-C sends: ros2 launch shuts its children down cleanly), then
SIGTERM, then SIGKILL for a process that stopped answering.
"""
import io
import os
import shlex
import signal
import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import yaml

GRACE_INT_S = 8.0
GRACE_TERM_S = 4.0


@dataclass
class ProcSpec:
    name: str
    command: str
    group: str = 'other'
    title: str = ''
    note: str = ''
    protected: bool = False
    exclusive: str = ''
    nodes: List[str] = field(default_factory=list)   # ROS nodes this process brings up (for presence)
    planned: str = ''                                 # not built yet: the task that builds it

    @property
    def tags(self) -> set:
        return {t.strip() for t in self.exclusive.split(',') if t.strip()}


def load_registry(path: str) -> Tuple[List[ProcSpec], List[Dict[str, str]], List[str]]:
    """(specs, groups, problems)"""
    try:
        with io.open(path, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as e:
        return [], [], [f'{path}: {e}']
    specs, problems = [], []
    for i, p in enumerate(raw.get('processes') or []):
        try:
            specs.append(ProcSpec(name=p['name'], command=p['command'], group=p.get('group', 'other'),
                                  title=p.get('title', p['name']), note=p.get('note', ''),
                                  protected=bool(p.get('protected', False)), exclusive=p.get('exclusive', ''),
                                  nodes=[n if n.startswith('/') else '/' + n for n in p.get('nodes') or []],
                                  planned=str(p.get('planned', '') or '')))
        except (KeyError, TypeError) as e:
            problems.append(f'process #{i + 1}: missing {e}')
    groups = [{'id': g.get('id'), 'title': g.get('title', g.get('id')), 'note': g.get('note', '')}
              for g in raw.get('groups') or [] if isinstance(g, dict)]
    return specs, groups, problems


class Managed:
    def __init__(self, spec: ProcSpec, popen: subprocess.Popen):
        self.spec = spec
        self.popen = popen
        self.started = time.time()
        self.tail: deque = deque(maxlen=80)
        self.stopping = False
        self.exit_code: Optional[int] = None
        self.ended: Optional[float] = None


class ProcessManager:

    def __init__(self, specs: List[ProcSpec], log_dir: Optional[str] = None, env: Optional[Dict[str, str]] = None):
        self.specs = {s.name: s for s in specs}
        self.log_dir = log_dir
        self.env = env
        self._lock = threading.Lock()
        self._procs: Dict[str, Managed] = {}

    def running(self) -> List[str]:
        with self._lock:
            return [n for n, m in self._procs.items() if m.popen.poll() is None]

    def conflicts(self, name: str) -> List[str]:
        spec = self.specs.get(name)
        if not spec or not spec.tags:
            return []
        return [o for o in self.running() if o != name and self.specs[o].tags & spec.tags]

    def start(self, name: str) -> Tuple[bool, str]:
        spec = self.specs.get(name)
        if spec is None:
            return False, f'no process {name!r} in the registry'
        if spec.planned:
            return False, f'{name} is not built yet ({spec.planned})'
        with self._lock:
            m = self._procs.get(name)
            if m and m.popen.poll() is None:
                return False, f'{name} is already running (pid {m.popen.pid})'
        busy = self.conflicts(name)
        if busy:
            return False, f'{name} shares a device ({spec.exclusive}) with {", ".join(busy)}: stop it first'
        try:
            popen = subprocess.Popen(['bash', '-c', 'exec ' + spec.command], stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True, bufsize=1,
                                     start_new_session=True, env=self.env)
        except OSError as e:
            return False, f'could not start {name}: {e}'
        m = Managed(spec, popen)
        with self._lock:
            self._procs[name] = m
        threading.Thread(target=self._pump, args=(m,), daemon=True, name=f'proc-{name}').start()
        return True, f'started {name} (pid {popen.pid})'

    def _pump(self, m: Managed) -> None:
        logf = None
        if self.log_dir:
            try:
                os.makedirs(self.log_dir, exist_ok=True)
                logf = io.open(os.path.join(self.log_dir, f'{m.spec.name}.log'), 'a', encoding='utf-8')
                logf.write(f'\n===== {time.strftime("%Y-%m-%d %H:%M:%S")} start: {m.spec.command}\n')
            except OSError:
                logf = None
        try:
            for line in m.popen.stdout:
                m.tail.append(line.rstrip('\n')[:400])
                if logf:
                    logf.write(line)
        except (OSError, ValueError):
            pass
        m.exit_code = m.popen.wait()
        m.ended = time.time()
        if logf:
            logf.write(f'===== exit {m.exit_code}\n')
            logf.close()

    def may_stop(self, name: str) -> Tuple[bool, str]:
        spec = self.specs.get(name)
        if spec is None:
            return False, f'no process {name!r}'
        if spec.protected:
            return False, (f'{name} is a safety layer and cannot be stopped from the console: Wi-Fi is never '
                           'a safety path. Stop it from a terminal on the boat if you really mean to.')
        return True, ''

    def stop(self, name: str) -> Tuple[bool, str]:
        ok, why = self.may_stop(name)
        if not ok:
            return ok, why
        with self._lock:
            m = self._procs.get(name)
        if not m or m.popen.poll() is not None:
            return False, f'{name} was not started by this console (or has ended)'
        m.stopping = True
        threading.Thread(target=self._escalate, args=(m,), daemon=True).start()
        return True, f'stopping {name}'

    @staticmethod
    def _escalate(m: Managed) -> None:
        try:
            pgid = os.getpgid(m.popen.pid)
        except OSError:
            return
        for sig, grace in ((signal.SIGINT, GRACE_INT_S), (signal.SIGTERM, GRACE_TERM_S), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(pgid, sig)
            except OSError:
                return
            try:
                m.popen.wait(grace)
                return
            except subprocess.TimeoutExpired:
                continue

    def stop_all(self, timeout: float = 10.0) -> None:
        for name in self.running():
            if not self.specs[name].protected:
                self.stop(name)
        t0 = time.time()
        while self.running() and time.time() - t0 < timeout:
            time.sleep(0.2)

    def status(self, graph_nodes: Optional[List[str]] = None) -> List[Dict[str, object]]:
        graph = set(graph_nodes or [])
        out = []
        with self._lock:
            procs = dict(self._procs)
        for name, spec in self.specs.items():
            m = procs.get(name)
            alive = bool(m and m.popen.poll() is None)
            present = [n for n in spec.nodes if n in graph]
            out.append({'name': name, 'title': spec.title, 'group': spec.group, 'note': spec.note,
                        'protected': spec.protected, 'exclusive': spec.exclusive, 'command': spec.command,
                        'owned': alive, 'pid': m.popen.pid if alive else None,
                        'started': m.started if m else None, 'stopping': bool(m and m.stopping and alive),
                        'exit_code': m.exit_code if m and not alive else None,
                        'nodes': spec.nodes, 'nodes_up': present, 'planned': spec.planned,
                        'state': 'running' if alive else ('up (external)' if spec.nodes and len(present) == len(spec.nodes)
                                                          else 'partial' if present else 'stopped'),
                        'tail': list(m.tail)[-25:] if m else []})
        return out

    @staticmethod
    def split(command: str) -> List[str]:
        return shlex.split(command)
