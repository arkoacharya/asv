"""Feature manager core (D-022): leases in, lifecycle transitions out. ROS-free.

A task (skill) asks for features with a lease; the manager activates them and everything they
need, and stops them again when no lease (and no boot rule) needs them. The ROS node
(`ros/feature_manager_node.py`) supplies a `Driver` that performs lifecycle transitions over
ROS services; the tests supply a fake one.

Rules (docs/architecture/FEATURES.md):
- boot features come up at start and are never stopped by a lease ending;
- on_demand features run only while a lease needs them; when the last lease ends they linger
  `linger_s` (consecutive skills do not thrash), then deactivate (or clean up, with
  `unload_when_idle`), dependants before their dependencies;
- every managed on_demand feature is configured at start ("preloaded": heavy setup such as a
  TensorRT engine happens once), so activation later takes milliseconds;
- a lease expires when its holder stops renewing (a crashed skill cannot keep a detector
  running for ever);
- a feature that fails (refused transition, crashed node, health FAILED) is restarted up to
  `max_restarts` times while needed; the holders see FAILED on /system/features and decide
  (retry, lower tier: F-23);
- nothing here moves the boat; motion features are still behind the actuator gate (D-015).
"""
from __future__ import annotations

import dataclasses
import itertools
import threading
from typing import Callable, Dict, Iterable, List, Optional, Protocol, Set, Tuple

from .registry import Feature, Registry

# Feature states (mirror asv_interfaces/FeatureState)
UNAVAILABLE, STOPPED, IDLE, STARTING, ACTIVE, STOPPING, FAILED = range(7)
STATE_NAMES = ('UNAVAILABLE', 'STOPPED', 'IDLE', 'STARTING', 'ACTIVE', 'STOPPING', 'FAILED')
# Health levels (mirror asv_interfaces/Health)
H_OK, H_DEGRADED, H_FAILED, H_UNKNOWN = range(4)
HEALTH_NAMES = ('OK', 'DEGRADED', 'FAILED', 'UNKNOWN')

# Lifecycle states as the driver reports them
L_MISSING, L_UNCONFIGURED, L_INACTIVE, L_ACTIVE, L_FINALIZED, L_TRANSITIONING = (
    'missing', 'unconfigured', 'inactive', 'active', 'finalized', 'transitioning')

HEALTH_STALE_S = 3.0          # an active managed node that has not reported for this long: UNKNOWN


class Driver(Protocol):
    """How the core touches nodes. Implemented over ROS lifecycle services, or faked in tests."""

    def lifecycle_state(self, node: str) -> str:
        """One of L_*: the node's lifecycle state, L_MISSING if it does not answer."""

    def transition(self, node: str, transition: str, timeout_s: float) -> Tuple[bool, str]:
        """configure | activate | deactivate | cleanup. (ok, why not)."""

    def present(self, node: str) -> bool:
        """Is a plain (unmanaged) node in the ROS graph?"""


Emit = Callable[..., None]    # emit(kind, severity, message, task='', **data); severity 0-3


@dataclasses.dataclass
class Lease:
    id: str
    holder: str
    requested: Tuple[str, ...]
    closure: Tuple[str, ...]
    ttl_s: float
    expires: float


@dataclasses.dataclass
class Runtime:
    state: int = STOPPED
    reason: str = ''
    since: float = 0.0
    restarts: int = 0
    idle_since: Optional[float] = None     # when it stopped being needed (linger)


class FeatureManagerCore:

    def __init__(self, registry: Registry, profile: str, driver: Driver,
                 clock: Callable[[], float], emit: Optional[Emit] = None):
        self.reg = registry
        self.profile = profile
        self.drv = driver
        self.now = clock
        self._emit = emit or (lambda *a, **k: None)
        self._lock = threading.RLock()            # bookkeeping (leases, runtime, health)
        self._tlock = threading.Lock()            # one lifecycle change sequence at a time
        self.leases: Dict[str, Lease] = {}
        self._ids = itertools.count(1)
        self._ended: Dict[str, str] = {}          # lease -> why it was taken away (told at the next renew)
        self.rt: Dict[str, Runtime] = {n: Runtime(since=clock()) for n in registry.features}
        self.health: Dict[str, Tuple[int, str, float]] = {}       # node -> (level, message, time)
        self.changed = True                                        # snapshot worth publishing
        self._order = self._global_order()
        for n in registry.features:
            ok, why = registry.availability(n, profile)
            if not ok:
                self._set(n, UNAVAILABLE, why, quiet=True)

    # ------------------------------------------------------------------ helpers
    def _global_order(self) -> List[str]:
        """All features, dependencies before dependants (every any_of option counted)."""
        out: List[str] = []
        seen: Set[str] = set()

        def visit(n: str) -> None:
            if n in seen:
                return
            seen.add(n)
            f = self.reg.features[n]
            for r in f.requires:
                for m in (r.options if hasattr(r, 'options') else (r,)):
                    visit(m)
            out.append(n)

        for n in sorted(self.reg.features):
            visit(n)
        return out

    def _set(self, name: str, state: int, reason: str = '', quiet: bool = False) -> None:
        with self._lock:
            rt = self.rt[name]
            if rt.state == state and rt.reason == reason:
                return
            old = rt.state
            rt.state, rt.reason, rt.since = state, reason, self.now()
            self.changed = True
        if quiet:
            return
        if state == ACTIVE and old != ACTIVE:
            self._emit('feature.activated', 1, f'{name} active', feature=name)
        elif state == FAILED:
            self._emit('feature.failed', 3, f'{name} failed: {reason}', feature=name)
        elif state in (IDLE, STOPPED) and old in (ACTIVE, STOPPING):
            self._emit('feature.stopped', 1, f'{name} stopped' + (f': {reason}' if reason else ''),
                       feature=name)

    def _why(self, node: str, msg: str) -> str:
        """A refusal with the node's own last health message, if it sent one."""
        h = self.health.get(node)
        return msg + (f' ({h[1]})' if h and h[1] and h[0] == H_FAILED else '')

    def _f(self, name: str) -> Feature:
        return self.reg.features[name]

    def _nodes(self, name: str) -> Tuple[str, ...]:
        return self._f(name).nodes_for(self.profile)

    def active_names(self) -> List[str]:
        with self._lock:
            return [n for n, r in self.rt.items() if r.state == ACTIVE]

    def desired(self) -> Set[str]:
        """Features that must run now: boot closure + every lease's closure."""
        with self._lock:
            want: Set[str] = set(self._boot_closure)
            for ls in self.leases.values():
                want.update(ls.closure)
            return want

    # ------------------------------------------------------------------ start-up
    def boot(self) -> List[str]:
        """Bring up boot features, preload (configure) on_demand ones. Returns problems."""
        boot = [n for n in self._order if self._f(n).activation == 'boot'
                and self.reg.availability(n, self.profile)[0]]
        self._boot_closure, why = self.reg.closure(boot, self.profile)
        problems = [why] if why else []
        if why:     # a boot feature needs something unavailable: bring up what can run
            self._boot_closure = [n for n in boot if not self.reg.closure([n], self.profile)[1]]
            self._boot_closure, _ = self.reg.closure(self._boot_closure, self.profile)
        with self._tlock:
            for n in self._boot_closure:
                ok, msg = self._bring_up(n, self.now() + self._f(n).activate_timeout_s, wait_missing=True)
                if not ok:
                    problems.append(msg)
            for n in self._order:
                f = self._f(n)
                if f.activation == 'on_demand' and f.managed_for(self.profile) and not f.unload_when_idle \
                        and self.reg.availability(n, self.profile)[0]:
                    ok, msg = self._configure(n, self.now() + f.activate_timeout_s, preload=True)
                    if not ok and self.rt[n].state == FAILED:
                        problems.append(msg)
        for p in problems:
            self._emit('feature.boot_problem', 2, p)
        return problems

    _boot_closure: List[str] = []

    # ------------------------------------------------------------------ leases
    def acquire(self, features: Iterable[str], holder: str, timeout_s: float = 0.0,
                ttl_s: float = 0.0) -> Tuple[bool, str, str, List[str]]:
        """(ok, lease_id, message, features held). Blocks while features start."""
        features = list(dict.fromkeys(features))
        if not features:
            return False, '', 'no features asked for', []
        if not holder:
            return False, '', 'holder is required (which task asks)', []
        closure, why = self.reg.closure(features, self.profile, prefer=self.active_names())
        if why:
            self._emit('lease.denied', 2, f'{holder}: {why}', task=holder)
            return False, '', why, []
        over = self.reg.over_budget(self.desired() | set(closure))
        if over:
            msg = f'over budget with {", ".join(features)}: {over}'
            self._emit('lease.denied', 2, f'{holder}: {msg}', task=holder)
            return False, '', msg, []
        ttl = ttl_s if ttl_s > 0 else self.reg.defaults['lease_ttl_s']
        with self._lock:
            lid = f'{holder}#{next(self._ids)}'
            self.leases[lid] = Lease(lid, holder, tuple(features), tuple(closure), ttl, self.now() + ttl)
            for n in closure:
                self.rt[n].idle_since = None
            self.changed = True
        deadline = self.now() + (timeout_s if timeout_s > 0 else
                                 max(self._f(n).activate_timeout_s for n in closure) + 1.0)
        with self._tlock:
            for n in closure:
                ok, msg = self._bring_up(n, deadline)
                if not ok:
                    with self._lock:
                        self.leases.pop(lid, None)
                        self.changed = True
                    self._emit('lease.denied', 3, f'{holder}: {msg}', task=holder, feature=n)
                    self._stop_unneeded(force=False)
                    return False, '', msg, []
            with self._lock:        # starting took time: count the ttl from now
                if lid in self.leases:
                    self.leases[lid].expires = self.now() + ttl
        self._emit('lease.granted', 1, f'{holder}: {", ".join(closure)}', task=holder,
                   lease=lid, requested=','.join(features))
        return True, lid, 'active', list(closure)

    def lease_ttl(self, lease_id: str) -> float:
        with self._lock:
            ls = self.leases.get(lease_id)
            return ls.ttl_s if ls else 0.0

    def renew(self, lease_id: str) -> Tuple[bool, str]:
        with self._lock:
            ls = self.leases.get(lease_id)
            if ls is None:
                return False, self._ended.get(lease_id, 'unknown or expired lease')
            ls.expires = self.now() + ls.ttl_s
            return True, ''

    def release(self, lease_id: str, why: str = 'released') -> Tuple[bool, str]:
        with self._lock:
            ls = self.leases.pop(lease_id, None)
            if ls is None:
                return False, 'unknown or expired lease'
            self.changed = True
            if why != 'released':
                self._ended[lease_id] = why
                while len(self._ended) > 50:
                    self._ended.pop(next(iter(self._ended)))
            want = self.desired()
            t = self.now()
            for n in ls.closure:
                if n not in want and self.rt[n].idle_since is None:
                    self.rt[n].idle_since = t
        kind = 'released' if why == 'released' else 'expired' if why.startswith('expired') else 'revoked'
        self._emit('lease.' + kind, 1 if why == 'released' else 2, f'{ls.holder}: {why}', task=ls.holder,
                   lease=lease_id)
        return True, ''

    def revoke_motion(self, why: str) -> List[str]:
        """End every lease that holds a `motion` feature (the pilot took over, the gate let go).
        Its holder sees the lease lost and ends as taken over; nothing resumes it. Returns holders."""
        with self._lock:
            hit = [(ls.id, ls.holder) for ls in self.leases.values() if any(self._f(n).motion for n in ls.closure)]
        for lid, _ in hit:
            self.release(lid, why=why)
        return [h for _, h in hit]

    # ------------------------------------------------------------------ health
    def on_health(self, node: str, level: int, message: str) -> None:
        with self._lock:
            old = self.health.get(node)
            self.health[node] = (level, message, self.now())
            if old is None or old[0] != level:
                self.changed = True

    def feature_health(self, name: str) -> Tuple[int, str]:
        f = self._f(name)
        nodes = self._nodes(name)
        if not f.managed_for(self.profile):
            return (H_OK, '') if self.rt[name].state == ACTIVE else (H_UNKNOWN, '')
        worst, msg = H_OK, ''
        t = self.now()
        with self._lock:
            for n in nodes:
                h = self.health.get(n)
                if h is None or t - h[2] > HEALTH_STALE_S:
                    lvl, m = H_UNKNOWN, f'{n}: no health report'
                else:
                    lvl, m = h[0], (f'{n}: {h[1]}' if h[1] else '')
                if lvl == H_FAILED or (lvl > worst and worst != H_FAILED):
                    worst, msg = lvl, m
        return worst, msg

    # ------------------------------------------------------------------ periodic
    def tick(self) -> None:
        """Expire leases, watch running features, restart or stop them. Call at ~2-5 Hz."""
        t = self.now()
        with self._lock:
            expired = [ls.id for ls in self.leases.values() if ls.expires < t]
        for lid in expired:
            self.release(lid, why='expired: holder stopped renewing')
        if not self._tlock.acquire(blocking=False):
            return                                   # an acquire is changing states: next tick
        try:
            self._watch()
            self._stop_unneeded(force=False)
        finally:
            self._tlock.release()

    def _watch(self) -> None:
        want = self.desired()
        for n in self._order:
            rt = self.rt[n]
            if rt.state not in (ACTIVE, FAILED):
                continue
            f = self._f(n)
            problem = ''
            if f.managed_for(self.profile):
                for node in self._nodes(n):
                    s = self.drv.lifecycle_state(node)
                    if s != L_ACTIVE:
                        problem = f'{node} is {s}'
                        break
                if not problem:
                    lvl, msg = self.feature_health(n)
                    if lvl == H_FAILED:
                        problem = msg or 'health FAILED'
            else:
                missing = [node for node in self._nodes(n) if not self.drv.present(node)]
                if missing:
                    problem = f'{", ".join(missing)} not running'
            if problem and rt.state == ACTIVE:
                self._set(n, FAILED, problem)
            if rt.state == FAILED and n in want:
                if not problem and not f.managed_for(self.profile):
                    self._set(n, ACTIVE, '')            # plain node came back
                elif f.managed_for(self.profile) and rt.restarts < f.max_restarts:
                    rt.restarts += 1
                    self._emit('feature.restart', 2, f'{n}: restart {rt.restarts}/{f.max_restarts} '
                               f'({rt.reason})', feature=n)
                    for node in reversed(self._nodes(n)):
                        if self.drv.lifecycle_state(node) == L_ACTIVE:
                            self.drv.transition(node, 'deactivate', f.activate_timeout_s)
                    self._bring_up(n, self.now() + f.activate_timeout_s, restart=True)

    def _stop_unneeded(self, force: bool) -> None:
        want = self.desired()
        t = self.now()
        for n in reversed(self._order):
            rt, f = self.rt[n], self._f(n)
            if n in want or rt.state not in (ACTIVE, FAILED, STARTING):
                continue
            if not f.managed_for(self.profile):
                continue
            if rt.idle_since is None:
                rt.idle_since = t
            if not force and t - rt.idle_since < f.linger_s:
                continue
            # dependants first: anything active that needs n and is still wanted keeps it
            self._set(n, STOPPING, '', quiet=True)
            ok_all, why = True, ''
            for node in reversed(self._nodes(n)):
                if self.drv.lifecycle_state(node) == L_ACTIVE:
                    ok, msg = self.drv.transition(node, 'deactivate', f.activate_timeout_s)
                    if not ok:
                        ok_all, why = False, f'{node}: deactivate refused: {msg}'
                if f.unload_when_idle and self.drv.lifecycle_state(node) == L_INACTIVE:
                    self.drv.transition(node, 'cleanup', f.activate_timeout_s)
            rt.idle_since = None
            rt.restarts = 0
            if ok_all:
                self._set(n, STOPPED if f.unload_when_idle else IDLE, 'no task needs it')
            else:
                self._set(n, FAILED, why)

    # ------------------------------------------------------------------ transitions
    def _configure(self, name: str, deadline: float, preload: bool = False,
                   wait_missing: bool = False) -> Tuple[bool, str]:
        for node in self._nodes(name):
            s = self.drv.lifecycle_state(node)
            while s == L_MISSING and wait_missing and self.now() < deadline:
                self._wait(0.1)      # at boot its process may still be starting (the gate must not wait for a retry)
                s = self.drv.lifecycle_state(node)
            if s == L_UNCONFIGURED:
                ok, msg = self.drv.transition(node, 'configure', max(0.1, deadline - self.now()))
                msg = self._why(node, msg)
                if not ok:
                    self._set(name, FAILED, f'{node}: configure refused: {msg}')
                    return False, f'{name}: {node} configure refused: {msg}'
            elif s == L_MISSING:
                if preload:      # not launched: a problem only when a task asks for it
                    self._set(name, STOPPED, f'{node} is not running (launch it)', quiet=True)
                else:
                    self._set(name, FAILED, f'{node} is not running (launch it)')
                return False, f'{name}: {node} is not running'
        if self.rt[name].state in (STOPPED, FAILED):
            self._set(name, IDLE, '', quiet=True)
        return True, ''

    def _bring_up(self, name: str, deadline: float, restart: bool = False,
                  wait_missing: bool = False) -> Tuple[bool, str]:
        f = self._f(name)
        rt = self.rt[name]
        if rt.state == ACTIVE and not restart:
            return True, ''
        if not f.managed_for(self.profile):
            # plain nodes come from launch files that may start after us: wait for them up to
            # the deadline before calling them missing (no false FAILED at start-up)
            missing = [n for n in self._nodes(name) if not self.drv.present(n)]
            while missing and self.now() < deadline:
                self._wait(0.1)
                missing = [n for n in missing if not self.drv.present(n)]
            if missing:
                self._set(name, FAILED, f'{", ".join(missing)} not running')
                return False, f'{name}: {", ".join(missing)} not running (start it: {f.note or "see its launch file"})'
            self._set(name, ACTIVE, '')
            return True, ''
        self._set(name, STARTING, '', quiet=True)
        ok, msg = self._configure(name, deadline, wait_missing=wait_missing)
        if not ok:
            return False, msg
        for node in self._nodes(name):
            s = self.drv.lifecycle_state(node)
            if s == L_INACTIVE:
                ok, why = self.drv.transition(node, 'activate', max(0.1, deadline - self.now()))
                why = self._why(node, why)
                if not ok:
                    self._set(name, FAILED, f'{node}: activate refused: {why}')
                    return False, f'{name}: {node} activate refused: {why}'
            elif s != L_ACTIVE:
                self._set(name, FAILED, f'{node} is {s}')
                return False, f'{name}: {node} is {s}'
        # an active node must say it is healthy (FeatureNode reports at once on activate)
        while True:
            lvl, why = self.feature_health(name)
            if lvl in (H_OK, H_DEGRADED):
                break
            if lvl == H_FAILED:
                self._set(name, FAILED, why)
                return False, f'{name}: {why}'
            if self.now() >= deadline:
                self._set(name, FAILED, why or 'no health report after activation')
                return False, f'{name}: no health report within its activation timeout ({why})'
            self._wait(0.02)
        self._set(name, ACTIVE, '')
        return True, ''

    def _wait(self, s: float) -> None:      # replaced in tests that drive a fake clock
        threading.Event().wait(s)

    # ------------------------------------------------------------------ reporting
    def snapshot(self) -> List[dict]:
        with self._lock:
            holders: Dict[str, List[str]] = {n: [] for n in self.reg.features}
            for ls in self.leases.values():
                for n in ls.closure:
                    holders[n].append(ls.id if n in ls.requested else f'dependency of {ls.holder}')
            for n in self._boot_closure:
                holders[n].append('boot')
            self.changed = False
            out = []
            for n in sorted(self.reg.features):
                f, rt = self._f(n), self.rt[n]
                lvl, msg = self.feature_health(n) if rt.state in (ACTIVE, FAILED, STARTING) else (H_UNKNOWN, '')
                out.append(dict(name=n, id=f.id, title=f.title, activation=f.activation, state=rt.state,
                                health=lvl, status=f.status_for(self.profile), reason=rt.reason or (msg if lvl else ''),
                                holders=sorted(set(holders[n])), nodes=list(self._nodes(n)),
                                restarts=rt.restarts, since=rt.since))
            return out
