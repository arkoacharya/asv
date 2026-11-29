"""Missions: the catalogue of runnable missions, their parameters, and the preflight gate.

ROS-free. A mission is a YAML manifest (asv_bringup/config/missions/<id>.yaml) that names a
behaviour tree (asv_mission/trees/<tree>.xml, run by the executive, T-701), a course file
(asv_bringup/config/course/), the tasks and tiers it attempts, the health it needs, a manual
checklist, and typed parameters the operator may change for one run. The console validates
the manifest, shows it, checks the overrides against the declared types and ranges, runs the
preflight, and sends the executive one goal (RunMission) with everything resolved.

Adding a mission or a mission parameter is a YAML edit: the console renders whatever the
manifest declares. The manifest layout is documented in config/missions/README.md.
"""
import io
import os
import re
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import yaml

from .params import coerce

TIERS = ('none', 'core', 'advanced', 'disruptive')
PARAM_TYPES = ('double', 'integer', 'bool', 'string', 'choice')
KINDS = ('competition', 'practice', 'test', 'bench')
ID_RE = re.compile(r'^[a-z0-9][a-z0-9_]{0,63}$')


@dataclass
class MissionParam:
    name: str
    type: str
    default: Any
    lo: Optional[float] = None
    hi: Optional[float] = None
    step: Optional[float] = None
    unit: str = ''
    choices: List[Any] = field(default_factory=list)
    description: str = ''
    group: str = ''

    def check(self, value: Any) -> Tuple[bool, str, Any]:
        if self.type == 'choice':
            if value not in self.choices:
                return False, f'{value!r} is not one of {self.choices}', None
            return True, '', value
        try:
            v = coerce(value, self.type)
        except ValueError as e:
            return False, str(e), None
        if self.type in ('double', 'integer'):
            if self.lo is not None and v < self.lo:
                return False, f'{v} is below {self.lo}', None
            if self.hi is not None and v > self.hi:
                return False, f'{v} is above {self.hi}', None
        return True, '', v

    def to_dict(self):
        return dict(self.__dict__)


@dataclass
class Mission:
    id: str
    title: str
    path: str
    description: str = ''
    kind: str = 'practice'
    tree: str = ''
    course: str = ''
    budget_s: float = 0.0
    tasks: List[Dict[str, Any]] = field(default_factory=list)
    requires: List[str] = field(default_factory=list)
    checklist: List[str] = field(default_factory=list)
    params: List[MissionParam] = field(default_factory=list)
    record: Dict[str, Any] = field(default_factory=dict)
    sequence: List[str] = field(default_factory=list)   # human-readable phase list for the timeline
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    mtime: float = 0.0

    @property
    def runnable(self) -> bool:
        return not self.errors

    def param(self, name) -> Optional[MissionParam]:
        return next((p for p in self.params if p.name == name), None)

    def to_dict(self, brief=False) -> Dict[str, Any]:
        d = {'id': self.id, 'title': self.title, 'kind': self.kind, 'description': self.description,
             'tasks': self.tasks, 'budget_s': self.budget_s, 'errors': self.errors,
             'warnings': self.warnings, 'runnable': self.runnable, 'file': os.path.basename(self.path)}
        if not brief:
            d.update(tree=self.tree, course=self.course, requires=self.requires, checklist=self.checklist,
                     params=[p.to_dict() for p in self.params], record=self.record, sequence=self.sequence,
                     path=self.path)
        return d


def _param(name: str, spec: Any, problems: List[str]) -> Optional[MissionParam]:
    if not isinstance(spec, dict):
        problems.append(f'param {name}: expected a mapping with type and default')
        return None
    t = spec.get('type', 'double')
    if t not in PARAM_TYPES:
        problems.append(f'param {name}: type {t!r} is not one of {PARAM_TYPES}')
        return None
    p = MissionParam(name=name, type=t, default=spec.get('default'), lo=spec.get('min'), hi=spec.get('max'),
                     step=spec.get('step'), unit=spec.get('unit', ''), choices=list(spec.get('choices') or []),
                     description=spec.get('description', ''), group=spec.get('group', ''))
    if t == 'choice' and not p.choices:
        problems.append(f'param {name}: a choice needs choices')
        return None
    ok, why, v = p.check(p.default)
    if not ok:
        problems.append(f'param {name}: default {p.default!r}: {why}')
        return None
    p.default = v
    return p


def load_mission(path: str, tree_dirs: List[str], course_dirs: List[str], known_checks: List[str]) -> Mission:
    stem = os.path.splitext(os.path.basename(path))[0]
    m = Mission(id=stem, title=stem, path=path)
    try:
        m.mtime = os.path.getmtime(path)
        with io.open(path, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as e:
        m.errors.append(f'unreadable: {e}')
        return m
    body = raw.get('mission')
    if not isinstance(body, dict):
        m.errors.append('no top-level "mission:" mapping')
        return m
    mid = body.get('id', stem)
    if mid != stem:
        m.errors.append(f'id {mid!r} differs from the file name {stem!r}')
    if not ID_RE.match(stem):
        m.errors.append('file name must be lower_case_with_underscores')
    m.title = body.get('title', stem)
    m.description = (body.get('description') or '').strip()
    m.kind = body.get('kind', 'practice')
    if m.kind not in KINDS:
        m.warnings.append(f'kind {m.kind!r} is not one of {KINDS}')
    m.tree = body.get('tree', '')
    m.course = body.get('course', '')
    try:
        m.budget_s = float(body.get('budget_s', 0) or 0)
    except (TypeError, ValueError):
        m.errors.append('budget_s is not a number')
    for t in body.get('tasks') or []:
        if not isinstance(t, dict) or 'id' not in t:
            m.errors.append(f'task {t!r}: needs at least an id')
            continue
        tier = t.get('tier', 'core')
        if tier not in TIERS:
            m.errors.append(f'task {t["id"]}: tier {tier!r} is not one of {TIERS}')
        m.tasks.append({'id': str(t['id']), 'name': t.get('name', str(t['id'])), 'tier': tier,
                        'skill': t.get('skill', '')})
    m.sequence = [str(s) for s in body.get('sequence') or []]
    m.requires = [str(r) for r in body.get('requires') or []]
    unknown = [r for r in m.requires if r not in known_checks]
    if unknown:
        m.errors.append(f'requires unknown checks {unknown}; known: {sorted(known_checks)}')
    m.checklist = [str(c) for c in body.get('checklist') or []]
    for name, spec in (body.get('params') or {}).items():
        p = _param(str(name), spec, m.errors)
        if p:
            m.params.append(p)
    m.record = dict(body.get('record') or {})
    if not m.tree:
        m.errors.append('no behaviour tree (tree:)')
    elif not _find(m.tree, tree_dirs):
        m.warnings.append(f'tree {m.tree} not found in {tree_dirs or "(no tree dirs)"}: '
                          'the executive will refuse it until it exists (T-701)')
    if m.course and not _find(m.course, course_dirs):
        m.warnings.append(f'course file {m.course} not found in {course_dirs}')
    return m


def _find(name: str, dirs: List[str]) -> Optional[str]:
    if os.path.isabs(name):
        return name if os.path.exists(name) else None
    for d in dirs:
        p = os.path.join(d, name)
        if os.path.exists(p):
            return p
    return None


class Catalogue:
    """Every manifest in `mission_dirs`, reloaded when a file changes."""

    def __init__(self, mission_dirs: List[str], tree_dirs: List[str], course_dirs: List[str], known_checks: List[str]):
        self.mission_dirs = [d for d in mission_dirs if d]
        self.tree_dirs = [d for d in tree_dirs if d]
        self.course_dirs = [d for d in course_dirs if d]
        self.known_checks = list(known_checks)
        self._missions: Dict[str, Mission] = {}
        self._stamp: Tuple = ()

    def _scan(self) -> List[str]:
        files = []
        for d in self.mission_dirs:
            if os.path.isdir(d):
                files += [os.path.join(d, f) for f in sorted(os.listdir(d)) if f.endswith(('.yaml', '.yml'))]
        return files

    def refresh(self) -> bool:
        files = self._scan()
        stamp = tuple((f, os.path.getmtime(f)) for f in files)
        if stamp == self._stamp:
            return False
        self._stamp = stamp
        out = {}
        for f in files:
            m = load_mission(f, self.tree_dirs, self.course_dirs, self.known_checks)
            if m.id in out:
                m.errors.append(f'duplicate id (also {out[m.id].path})')
            out.setdefault(m.id, m)
        self._missions = out
        return True

    def all(self) -> List[Mission]:
        self.refresh()
        order = {k: i for i, k in enumerate(KINDS)}
        return sorted(self._missions.values(), key=lambda m: (order.get(m.kind, 9), m.id))

    def get(self, mid: str) -> Optional[Mission]:
        self.refresh()
        return self._missions.get(mid)

    def course_path(self, name: str) -> Optional[str]:
        return _find(name, self.course_dirs) if name else None

    def tree_path(self, name: str) -> Optional[str]:
        return _find(name, self.tree_dirs) if name else None


def resolve_overrides(m: Mission, overrides: Dict[str, Any]) -> Tuple[Dict[str, Any], List[str]]:
    """Typed parameter values for one run: defaults, then the operator's overrides, each
    checked against its declaration. Unknown names are errors (a typo must not run with the
    default silently)."""
    values = {p.name: p.default for p in m.params}
    errors = []
    for k, v in (overrides or {}).items():
        p = m.param(k)
        if p is None:
            errors.append(f'{k}: {m.id} has no such parameter')
            continue
        ok, why, typed = p.check(v)
        if not ok:
            errors.append(f'{k}: {why}')
        else:
            values[k] = typed
    return values, errors


@dataclass
class PreflightItem:
    id: str
    label: str
    state: str          # pass | warn | fail | todo
    detail: str = ''
    kind: str = 'auto'  # auto (from telemetry) | manual (operator tick)


def preflight(m: Mission, tiles: Dict[str, Dict[str, Any]], ticks: Dict[str, bool],
              executive_ready: bool, extra: Optional[List[PreflightItem]] = None) -> Tuple[bool, List[PreflightItem]]:
    """(go, items). Automatic checks come from the status tiles the mission requires;
    manual ones are the manifest's checklist, ticked by the operator for this session."""
    items: List[PreflightItem] = []
    items.append(PreflightItem('manifest', 'Mission file valid',
                               'pass' if m.runnable else 'fail', '; '.join(m.errors) or
                               ('; '.join(m.warnings) if m.warnings else 'ok')))
    items.append(PreflightItem('executive', 'Mission executive ready', 'pass' if executive_ready else 'fail',
                               '' if executive_ready else 'no RunMission action server (T-701)'))
    for req in m.requires:
        t = tiles.get(req)
        if t is None:
            items.append(PreflightItem(req, req, 'fail', 'no such status'))
            continue
        lvl = t.get('level')
        state = 'pass' if lvl in ('ok', 'info') else 'warn' if lvl == 'warn' else 'fail'
        items.append(PreflightItem(req, t.get('label', req), state, t.get('why') or t.get('value', '')))
    for i, text in enumerate(m.checklist):
        key = f'check{i}'
        items.append(PreflightItem(key, text, 'pass' if ticks.get(key) else 'todo', '', 'manual'))
    items += extra or []
    go = all(it.state in ('pass', 'warn') for it in items)
    return go, items


def make_run_id(mission_id: str, now: Optional[float] = None) -> str:
    return time.strftime('%Y%m%d-%H%M%S', time.localtime(now)) + '-' + mission_id


def goal(m: Mission, values: Dict[str, Any], run_id: str, tree_path: Optional[str],
         course_path: Optional[str], wait_for_run_start: bool) -> Dict[str, Any]:
    """Everything the executive needs, resolved: it never reads the manifest itself."""
    return {'run_id': run_id, 'mission': m.id, 'title': m.title, 'tree_file': tree_path or m.tree,
            'course_file': course_path or m.course, 'budget_s': m.budget_s,
            'params': values, 'tasks': m.tasks, 'wait_for_run_start': bool(wait_for_run_start)}
