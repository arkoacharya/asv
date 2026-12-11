"""Parameters: the generic model behind the Parameters view, curated panels and profiles.

ROS-free. The console never keeps its own table of what a parameter is: every row comes from
the node's own ParameterDescriptor (type, range, read-only, description), so a parameter a
node declares tomorrow shows up in the console tomorrow with no change here (lesson from
Team Inspiration's rx26 ground station, and conventions section 6: every parameter is
declared with a description and a range).

On top of that generic layer:
  * panels   curated groups (panels.yaml): a label, a unit, a slider step, a warning, and a
             list of candidate names, so a panel survives a driver renaming a parameter
             between versions and says which candidates the live node lacks instead of
             showing a dead control. A switch whose value the node lacks is refused
             (unbacked_switches: depthai's r_set_man_whitebalance without r_whitebalance).
  * profiles named value sets for one node (camera profiles per light condition, gain sets
             for the controller). Two layers like rx26: stock (in git, read-only here) and
             saved (written by the console). Saved wins by name; deleting a saved profile
             that shadows a stock one reverts to stock.
  * export   the live values of a node as a ROS params file, to commit into config/boat/
             by hand: the console never rewrites a commented config file.
"""
import copy
import io
import math
import os
import re
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import yaml

# rcl_interfaces/msg/ParameterType values
TYPE_NAMES = {0: 'not_set', 1: 'bool', 2: 'integer', 3: 'double', 4: 'string', 5: 'byte_array',
              6: 'bool_array', 7: 'integer_array', 8: 'double_array', 9: 'string_array'}
TYPE_IDS = {v: k for k, v in TYPE_NAMES.items()}
SCALAR = ('bool', 'integer', 'double', 'string')
ARRAY_OF = {'bool_array': 'bool', 'integer_array': 'integer', 'double_array': 'double', 'string_array': 'string'}

# Nodes that are tooling, not the boat: never offered in the node list.
HIDDEN_PREFIXES = ('/_', '/ros2cli', '/launch_ros', '/transform_listener_impl', '/rqt', '/rviz')


@dataclass
class ParamRow:
    name: str
    type: str
    value: Any
    read_only: bool = False
    lo: Optional[float] = None
    hi: Optional[float] = None
    step: Optional[float] = None
    description: str = ''
    constraints: str = ''
    baseline: Any = None          # value when the console first saw this node instance

    def to_dict(self) -> Dict[str, Any]:
        d = dict(self.__dict__)
        d['value'] = jsonable(self.value)
        d['baseline'] = jsonable(self.baseline)
        d['changed'] = self.baseline is not None and jsonable(self.baseline) != d['value']
        d['init_only'] = is_init_only(self.name)
        return d


def jsonable(v):
    if isinstance(v, float) and not math.isfinite(v):
        return None
    if isinstance(v, (list, tuple)):
        return [jsonable(x) for x in v]
    if isinstance(v, bytes):
        return list(v)
    return v


def is_init_only(name: str) -> bool:
    """depthai convention: i_ parameters are read when the camera starts, r_ ones at runtime."""
    last = name.rsplit('.', 1)[-1]
    return last.startswith('i_')


def visible_nodes(names) -> List[str]:
    return sorted(n for n in set(names) if not any(n.startswith(p) for p in HIDDEN_PREFIXES))


def coerce(value: Any, type_name: str) -> Any:
    """A value from the browser (JSON) as the parameter's declared type, or ValueError.

    Strictness matters: '1' for a bool, 3.7 for an integer or 'abc' for a double are
    refused with a reason rather than rounded or guessed.
    """
    if type_name == 'bool':
        if isinstance(value, bool):
            return value
        if isinstance(value, str) and value.strip().lower() in ('true', 'false'):
            return value.strip().lower() == 'true'
        raise ValueError(f'{value!r} is not true or false')
    if type_name == 'integer':
        if isinstance(value, bool):
            raise ValueError(f'{value!r} is not an integer')
        if isinstance(value, int):
            return value
        if isinstance(value, float) and value.is_integer():
            return int(value)
        if isinstance(value, str) and re.fullmatch(r'\s*[+-]?\d+\s*', value):
            return int(value)
        raise ValueError(f'{value!r} is not an integer')
    if type_name == 'double':
        if isinstance(value, bool):
            raise ValueError(f'{value!r} is not a number')
        if isinstance(value, (int, float)):
            v = float(value)
        elif isinstance(value, str):
            try:
                v = float(value)
            except ValueError:
                raise ValueError(f'{value!r} is not a number') from None
        else:
            raise ValueError(f'{value!r} is not a number')
        if not math.isfinite(v):
            raise ValueError('NaN and infinity are not accepted from the console')
        return v
    if type_name == 'string':
        if not isinstance(value, str):
            raise ValueError(f'{value!r} is not a string')
        return value
    if type_name in ARRAY_OF:
        if isinstance(value, str):
            value = [x for x in re.split(r'[,\s]+', value.strip()) if x]
        if not isinstance(value, (list, tuple)):
            raise ValueError(f'{value!r} is not a list')
        return [coerce(x, ARRAY_OF[type_name]) for x in value]
    raise ValueError(f'parameters of type {type_name} cannot be set from the console')


def check(row: ParamRow, value: Any) -> Tuple[bool, str, Any]:
    """(ok, reason, typed value) for setting `row` to `value`, judged on the descriptor."""
    try:
        v = coerce(value, row.type)
    except ValueError as e:
        return False, str(e), None
    if row.read_only:
        return False, f'{row.name} is read-only (fixed at start)', v
    if row.type in ('integer', 'double') and row.lo is not None and row.hi is not None:
        if not (row.lo <= v <= row.hi):
            return False, f'{v} is outside {row.lo} … {row.hi}', v
        if row.step and row.step > 0 and row.type == 'integer':
            if (v - row.lo) % row.step:
                return False, f'{v} is not on the step {row.step} from {row.lo}', v
    return True, '', v


def nest(values: Dict[str, Any]) -> Dict[str, Any]:
    """{'rgb.r_iso': 400} -> {'rgb': {'r_iso': 400}}: the layout of a ROS params file."""
    out: Dict[str, Any] = {}
    for k, v in sorted(values.items()):
        parts = k.split('.')
        d = out
        for p in parts[:-1]:
            d = d.setdefault(p, {})
        d[parts[-1]] = jsonable(v)
    return out


def flatten(tree: Dict[str, Any], prefix: str = '') -> Dict[str, Any]:
    out = {}
    for k, v in tree.items():
        key = f'{prefix}.{k}' if prefix else str(k)
        if isinstance(v, dict):
            out.update(flatten(v, key))
        else:
            out[key] = v
    return out


def export_yaml(node: str, rows: List[ParamRow], only_changed: bool = False) -> str:
    """A ROS 2 params file for `node` with its live values (or only those that differ from the
    baseline the console first saw). For review and a hand commit into config/boat/."""
    values = {r.name: r.value for r in rows
              if r.name != 'use_sim_time' and (not only_changed or jsonable(r.baseline) != jsonable(r.value))}
    head = (f'# Exported by the operator console {time.strftime("%Y-%m-%d %H:%M:%S")}\n'
            f'# node {node}: {"values changed since the console first saw it" if only_changed else "all live values"}.\n'
            '# Review, then merge into the commented file under asv_bringup/config/boat/ by hand.\n')
    body = yaml.safe_dump({node: {'ros__parameters': nest(values)}}, sort_keys=True, default_flow_style=False)
    return head + body


# ------------------------------------------------------------------------------ panels

@dataclass
class PanelItem:
    candidates: List[str]
    label: str
    unit: str = ''
    kind: str = 'auto'            # auto | slider | toggle | choice | number
    lo: Optional[float] = None    # display range when the descriptor has none
    hi: Optional[float] = None
    step: Optional[float] = None
    choices: List[Any] = field(default_factory=list)
    note: str = ''
    warn: str = ''                # shown before the change is sent (e.g. training contract)
    enable: List[str] = field(default_factory=list)   # bool parameter(s) that must be true for this one to act


@dataclass
class Panel:
    id: str
    title: str
    node: str                     # fully qualified node name, e.g. /oak
    items: List[PanelItem]
    note: str = ''
    profiles: str = ''            # profile group id, if this panel has named profiles


def load_panels(path: str) -> Tuple[List[Panel], List[str]]:
    """(panels, problems) from panels.yaml. A bad panel is reported, never fatal."""
    problems: List[str] = []
    try:
        with io.open(path, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
    except FileNotFoundError:
        return [], [f'{path}: not found']
    except yaml.YAMLError as e:
        return [], [f'{path}: {e}']
    panels = []
    for i, p in enumerate(raw.get('panels') or []):
        try:
            items = []
            for it in p.get('items') or []:
                cands = it.get('param')
                cands = [cands] if isinstance(cands, str) else list(cands or [])
                if not cands:
                    raise ValueError('item without param')
                items.append(PanelItem(candidates=cands, label=it.get('label') or cands[0].rsplit('.', 1)[-1],
                                       unit=it.get('unit', ''), kind=it.get('kind', 'auto'),
                                       lo=it.get('min'), hi=it.get('max'), step=it.get('step'),
                                       choices=list(it.get('choices') or []), note=it.get('note', ''),
                                       warn=it.get('warn', ''),
                                       enable=[it['enable']] if isinstance(it.get('enable'), str) else list(it.get('enable') or [])))
            node = p['node'] if p['node'].startswith('/') else '/' + p['node']
            panels.append(Panel(id=p['id'], title=p.get('title', p['id']), node=node, items=items,
                                note=p.get('note', ''), profiles=p.get('profiles', '')))
        except (KeyError, TypeError, ValueError) as e:
            problems.append(f'panel #{i + 1}: {e}')
    return panels, problems


def enable_deps(panels: List[Panel]) -> Dict[str, Dict[str, List[List[str]]]]:
    """node -> switch -> the values it switches on (each a list of candidate names), from the
    panels' `enable` keys: rgb.r_set_man_whitebalance -> [[rgb.r_whitebalance]]."""
    out: Dict[str, Dict[str, List[List[str]]]] = {}
    for p in panels:
        for it in p.items:
            for e in it.enable:
                out.setdefault(p.node, {}).setdefault(e, []).append(list(it.candidates))
    return out


def unbacked_switches(values: Dict[str, Any], rows: Dict[str, 'ParamRow'],
                      deps: Dict[str, List[List[str]]]) -> Dict[str, str]:
    """Switches being turned on whose value the node does not have, with the reason.

    depthai declares some values only when their switch is on at start (r_whitebalance,
    r_focus). Turning the switch on later makes the driver read the undeclared value: it logs
    'not found' and applies an uninitialised number (the white balance becomes garbage). So
    such a switch is refused until the value exists."""
    out = {}
    for k, v in values.items():
        if v is not True:
            continue
        for cands in deps.get(k, []):
            if not any(c in rows for c in cands):
                out[k] = (f'{cands[0]} does not exist on this node, so turning {k} on would apply an undefined '
                          f'value. The driver declares {cands[0]} only when {k} is true at start: set both in '
                          f'the camera config (oak.yaml) and restart the camera')
                break
    return out


def resolve_panel(panel: Panel, rows: Dict[str, ParamRow]) -> Dict[str, Any]:
    """The panel as the browser draws it: each item bound to the first candidate the live node
    has, or marked missing with the candidates it tried."""
    out = []
    for it in panel.items:
        name = next((c for c in it.candidates if c in rows), None)
        d = {'label': it.label, 'unit': it.unit, 'kind': it.kind, 'note': it.note, 'warn': it.warn,
             'choices': it.choices, 'enable': next((e for e in it.enable if e in rows), ''),
             'candidates': it.candidates}
        if name is None:
            d.update(param=None, missing=True)
        else:
            r = rows[name]
            lo = r.lo if r.lo is not None else it.lo
            hi = r.hi if r.hi is not None else it.hi
            d.update(param=name, missing=False, row=r.to_dict(), lo=lo, hi=hi,
                     step=it.step if it.step is not None else r.step)
        out.append(d)
    return {'id': panel.id, 'title': panel.title, 'node': panel.node, 'note': panel.note,
            'profiles': panel.profiles, 'items': out}


# ------------------------------------------------------------------------------ profiles

NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_\-]{0,47}$')
STOCK, SAVED, OVERRIDE = 'stock', 'saved', 'override'


class ProfileStore:
    """Named value sets per group. stock_path is read-only (in git), saved_path is ours."""

    def __init__(self, stock_path: str, saved_path: str):
        self.stock_path = stock_path
        self.saved_path = saved_path
        self.problems: List[str] = []

    @staticmethod
    def _read(path) -> Tuple[Dict[str, Dict[str, Dict[str, Any]]], str]:
        try:
            with io.open(path, encoding='utf-8') as f:
                raw = yaml.safe_load(f) or {}
        except FileNotFoundError:
            return {}, ''
        except (OSError, yaml.YAMLError) as e:
            return {}, f'{os.path.basename(path)}: {e}'
        groups = raw.get('groups') or {}
        if not isinstance(groups, dict):
            return {}, f'{os.path.basename(path)}: no "groups:" mapping'
        out = {}
        for g, profs in groups.items():
            if isinstance(profs, dict):
                out[str(g)] = {str(n): p for n, p in profs.items() if isinstance(p, dict)}
        return out, ''

    def listing(self, group: str) -> List[Dict[str, Any]]:
        stock, e1 = self._read(self.stock_path)
        saved, e2 = self._read(self.saved_path)
        self.problems = [e for e in (e1, e2) if e]
        rows = {}
        for name, p in (stock.get(group) or {}).items():
            rows[name] = {'name': name, 'origin': STOCK, 'about': p.get('about', ''), 'values': p.get('values') or {}}
        for name, p in (saved.get(group) or {}).items():
            origin = OVERRIDE if name in rows else SAVED
            rows[name] = {'name': name, 'origin': origin, 'about': p.get('about', ''),
                          'values': p.get('values') or {}, 'saved_at': p.get('saved_at', '')}
        return [rows[k] for k in sorted(rows)]

    def get(self, group: str, name: str) -> Optional[Dict[str, Any]]:
        return next((r for r in self.listing(group) if r['name'] == name), None)

    def save(self, group: str, name: str, values: Dict[str, Any], about: str = '') -> Tuple[bool, str]:
        if not NAME_RE.match(name or ''):
            return False, 'a profile name is 1-48 letters, digits, - or _'
        if not values:
            return False, 'nothing to save'
        saved, err = self._read(self.saved_path)
        if err:
            return False, f'saved profiles unreadable, not overwriting: {err}'
        saved.setdefault(group, {})[name] = {'about': about, 'saved_at': time.strftime('%Y-%m-%d %H:%M:%S'),
                                             'values': {k: jsonable(v) for k, v in sorted(values.items())}}
        try:
            _atomic_write(self.saved_path, '# Written by the operator console. Stock profiles live in git.\n'
                          + yaml.safe_dump({'groups': saved}, sort_keys=True))
        except OSError as e:
            return False, f'could not write {self.saved_path}: {e}'
        return True, f'saved {group}/{name}'

    def delete(self, group: str, name: str) -> Tuple[bool, str]:
        saved, err = self._read(self.saved_path)
        if err:
            return False, err
        if name not in (saved.get(group) or {}):
            stock, _ = self._read(self.stock_path)
            if name in (stock.get(group) or {}):
                return False, f'{name} is a stock profile (in git): edit the file to remove it'
            return False, f'no profile {name}'
        del saved[group][name]
        try:
            _atomic_write(self.saved_path, '# Written by the operator console. Stock profiles live in git.\n'
                          + yaml.safe_dump({'groups': saved}, sort_keys=True))
        except OSError as e:
            return False, str(e)
        stock, _ = self._read(self.stock_path)
        return True, ('reverted to stock ' if name in (stock.get(group) or {}) else 'deleted ') + name


def _atomic_write(path: str, text: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + '.tmp'
    with io.open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
    os.replace(tmp, path)


def apply_plan(profile_values: Dict[str, Any], rows: Dict[str, ParamRow],
               deps: Optional[Dict[str, List[List[str]]]] = None) -> Tuple[Dict[str, Any], List[str]]:
    """Which values of a profile can be sent now, and the reasons for the rest. Values are
    ordered so enabling switches (r_set_*) go after the value they enable, matching depthai,
    which applies a manual exposure when the switch flips."""
    send, skipped = {}, []
    for name, v in profile_values.items():
        r = rows.get(name)
        if r is None:
            skipped.append(f'{name}: the node has no such parameter')
            continue
        ok, why, typed = check(r, v)
        if not ok:
            skipped.append(f'{name}: {why}')
            continue
        send[name] = typed
    for name, why in unbacked_switches(send, rows, deps or {}).items():
        send.pop(name)
        skipped.append(f'{name} left as it is: {why}')
    ordered = dict(sorted(send.items(), key=lambda kv: ('.r_set_' in kv[0] or kv[0].startswith('r_set_'), kv[0])))
    return ordered, skipped


def snapshot_rows(rows: List[ParamRow]) -> List[ParamRow]:
    return [copy.copy(r) for r in rows]
