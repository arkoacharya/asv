"""Feature registry: what features exist, what they need, and whether they may run here.

ROS-free. Loaded from `asv_bringup/config/features.yaml` by the feature manager, by
`tools/check_repo.py` (validation in CI) and by the executive (which features a skill needs).
The file format is documented at the top of that YAML and in `docs/architecture/FEATURES.md`.
"""
from __future__ import annotations

import dataclasses
from typing import Dict, Iterable, List, Optional, Sequence, Tuple, Union

import yaml

# The status ladder (docs/conventions.md section 3), lowest first.
LADDER = ('planned', 'skeleton', 'implemented', 'sim-verified', 'bench-verified', 'water-verified')

# Which statuses each run profile may activate. `boat` is the proven-only rule (C-007) at
# run time: nothing below bench-verified moves the real boat.
PROFILE_MIN_STATUS = {'boat': 'bench-verified', 'bench': 'implemented', 'sim': 'implemented'}

ACTIVATIONS = ('boot', 'on_demand')
RESOURCE_KEYS = ('gpu_mb', 'cpu_cores')


class RegistryError(ValueError):
    """The registry file is wrong. The message names the feature and the field."""


@dataclasses.dataclass(frozen=True)
class AnyOf:
    """A requirement met by any one of several features (diversity: two detectors)."""
    options: Tuple[str, ...]

    def __str__(self) -> str:
        return 'any_of(' + ', '.join(self.options) + ')'


Requirement = Union[str, AnyOf]


@dataclasses.dataclass(frozen=True)
class Feature:
    name: str
    id: str
    title: str
    layer: str
    activation: str                     # boot | on_demand
    managed: bool                       # lifecycle nodes the manager drives, or plain nodes it watches
    nodes: Tuple[str, ...]
    requires: Tuple[Requirement, ...]
    status: str
    enabled: bool
    motion: bool                        # commands motion: only with the supervisor's consent
    resources: Dict[str, float]
    sim_nodes: Tuple[str, ...]          # stand-ins used with profile sim (empty: same nodes)
    sim_status: str                     # status of the stand-ins ('' = same as status)
    sim_managed: bool                   # are the stand-ins lifecycle nodes? (default: as `managed`)
    activate_timeout_s: float
    linger_s: float
    max_restarts: int
    unload_when_idle: bool              # cleanup (free memory) when idle, not just deactivate
    note: str

    def nodes_for(self, profile: str) -> Tuple[str, ...]:
        return self.sim_nodes if (profile == 'sim' and self.sim_nodes) else self.nodes

    def managed_for(self, profile: str) -> bool:
        return self.sim_managed if (profile == 'sim' and self.sim_nodes) else self.managed

    def status_for(self, profile: str) -> str:
        """Under profile sim a feature with stand-ins (a simulator in place of localization) has
        the stand-ins' status, so the rest of the stack can be exercised before it exists."""
        if profile == 'sim' and self.sim_nodes and self.sim_status:
            return self.sim_status
        return self.status


@dataclasses.dataclass(frozen=True)
class Skill:
    """What a task skill needs. The executive acquires `requires` before running the skill;
    `optional` features are acquired when available and the skill degrades without them."""
    name: str
    id: str
    title: str
    requires: Tuple[Requirement, ...]
    optional: Tuple[str, ...]


@dataclasses.dataclass(frozen=True)
class Registry:
    version: int
    features: Dict[str, Feature]
    skills: Dict[str, Skill]
    budgets: Dict[str, float]
    defaults: Dict[str, float]

    # ------------------------------------------------------------------ queries
    def availability(self, name: str, profile: str) -> Tuple[bool, str]:
        """(may this feature run under `profile`, why not)."""
        f = self.features.get(name)
        if f is None:
            return False, f'{name}: not in the registry'
        if profile not in PROFILE_MIN_STATUS:
            return False, f'unknown profile {profile!r}'
        if not f.enabled:
            return False, f'{name}: disabled in the registry'
        if not f.nodes_for(profile):
            return False, f'{name}: {f.status}, no nodes yet'
        need = PROFILE_MIN_STATUS[profile]
        status = f.status_for(profile)
        if LADDER.index(status) < LADDER.index(need):
            return False, f'{name}: status {status} is below {need} (profile {profile})'
        return True, ''

    def closure(self, names: Iterable[str], profile: str,
                prefer: Iterable[str] = ()) -> Tuple[List[str], str]:
        """Every feature needed to run `names`, dependencies first (topological order).

        An `any_of` picks the first option that is available, preferring one in `prefer`
        (already active) so a running detector is not swapped for another.
        Returns ([], reason) when something needed cannot run here.
        """
        prefer = set(prefer)
        order: List[str] = []
        state: Dict[str, int] = {}          # 1 = visiting, 2 = done

        def visit(n: str, chain: Tuple[str, ...]) -> Optional[str]:
            if state.get(n) == 2:
                return None
            if state.get(n) == 1:
                return 'dependency cycle: ' + ' -> '.join(chain + (n,))
            ok, why = self.availability(n, profile)
            if not ok:
                return why + (f' (needed by {chain[-1]})' if chain else '')
            state[n] = 1
            for req in self.features[n].requires:
                if isinstance(req, AnyOf):
                    choice = self._choose(req, profile, prefer)
                    if choice is None:
                        reasons = '; '.join(self.availability(o, profile)[1] for o in req.options)
                        return f'{n} needs {req}: none can run ({reasons})'
                    err = visit(choice, chain + (n,))
                else:
                    err = visit(req, chain + (n,))
                if err:
                    return err
            state[n] = 2
            order.append(n)
            return None

        for n in names:
            err = visit(n, ())
            if err:
                return [], err
        return order, ''

    def _choose(self, req: AnyOf, profile: str, prefer: set) -> Optional[str]:
        ok = [o for o in req.options if self.availability(o, profile)[0]]
        for o in ok:
            if o in prefer:
                return o
        return ok[0] if ok else None

    def dependants(self, name: str) -> List[str]:
        """Features that list `name` among their requirements (directly or in an any_of)."""
        out = []
        for f in self.features.values():
            for r in f.requires:
                if r == name or (isinstance(r, AnyOf) and name in r.options):
                    out.append(f.name)
                    break
        return out

    def resources(self, names: Iterable[str]) -> Dict[str, float]:
        tot = {k: 0.0 for k in RESOURCE_KEYS}
        for n in names:
            for k, v in self.features[n].resources.items():
                tot[k] += v
        return tot

    def over_budget(self, names: Iterable[str]) -> str:
        """'' if the features fit the budgets together, else which budget they exceed."""
        tot = self.resources(names)
        over = [f'{k} {tot[k]:g} > {self.budgets[k]:g}' for k in RESOURCE_KEYS
                if k in self.budgets and tot[k] > self.budgets[k] + 1e-9]
        return ', '.join(over)

    def skill_features(self, skill: str, profile: str) -> Tuple[List[str], List[str], str]:
        """(required features, available optional features, why not) for a skill."""
        s = self.skills.get(skill)
        if s is None:
            return [], [], f'skill {skill!r} not in the registry'
        req: List[str] = []
        for r in s.requires:
            if isinstance(r, AnyOf):
                c = self._choose(r, profile, set())
                if c is None:
                    return [], [], f'{skill} needs {r}: none can run'
                req.append(c)
            else:
                req.append(r)
        _, why = self.closure(req, profile)
        if why:
            return [], [], f'{skill}: {why}'
        opt = [o for o in s.optional if not self.closure([o], profile)[1]]
        return req, opt, ''


# ---------------------------------------------------------------------- loading
def _req(value, where: str) -> Requirement:
    if isinstance(value, str):
        return value
    if isinstance(value, dict) and set(value) == {'any_of'} and isinstance(value['any_of'], list) \
            and len(value['any_of']) >= 2 and all(isinstance(x, str) for x in value['any_of']):
        return AnyOf(tuple(value['any_of']))
    raise RegistryError(f'{where}: a requirement is a feature name or {{any_of: [a, b, ...]}}, got {value!r}')


_FEATURE_KEYS = {'id', 'title', 'layer', 'activation', 'managed', 'nodes', 'requires', 'status', 'enabled',
                 'motion', 'resources', 'sim_nodes', 'sim_status', 'sim_managed', 'activate_timeout_s', 'linger_s',
                 'max_restarts', 'unload_when_idle', 'note'}
_SKILL_KEYS = {'id', 'title', 'requires', 'optional'}


def _node_name(n, where: str) -> str:
    if not isinstance(n, str) or not n.startswith('/') or n.endswith('/') or '//' in n or ' ' in n:
        raise RegistryError(f'{where}: node names are fully qualified ("/ns/name"), got {n!r} (pitfall 21)')
    return n


def parse(data: dict) -> Registry:
    if not isinstance(data, dict):
        raise RegistryError('registry: top level must be a mapping')
    unknown = set(data) - {'version', 'budgets', 'defaults', 'features', 'skills'}
    if unknown:
        raise RegistryError(f'registry: unknown top-level keys {sorted(unknown)}')
    if data.get('version') != 1:
        raise RegistryError('registry: version must be 1')
    budgets = {k: float(v) for k, v in (data.get('budgets') or {}).items()}
    for k in budgets:
        if k not in RESOURCE_KEYS:
            raise RegistryError(f'budgets: unknown resource {k!r} (known: {RESOURCE_KEYS})')
    defaults = {'activate_timeout_s': 5.0, 'linger_s': 3.0, 'lease_ttl_s': 3.0, 'max_restarts': 2}
    for k, v in (data.get('defaults') or {}).items():
        if k not in defaults:
            raise RegistryError(f'defaults: unknown key {k!r}')
        defaults[k] = float(v)

    feats: Dict[str, Feature] = {}
    for name, d in (data.get('features') or {}).items():
        w = f'features.{name}'
        if not isinstance(d, dict):
            raise RegistryError(f'{w}: must be a mapping')
        bad = set(d) - _FEATURE_KEYS
        if bad:
            raise RegistryError(f'{w}: unknown keys {sorted(bad)}')
        for k in ('id', 'title', 'layer', 'activation', 'status'):
            if not isinstance(d.get(k), str) or not d[k]:
                raise RegistryError(f'{w}: {k} is required')
        if d['activation'] not in ACTIVATIONS:
            raise RegistryError(f'{w}: activation must be one of {ACTIVATIONS}')
        if d['status'] not in LADDER:
            raise RegistryError(f'{w}: status must be one of {LADDER}')
        if d.get('sim_status') and (d['sim_status'] not in LADDER or not d.get('sim_nodes')):
            raise RegistryError(f'{w}: sim_status needs sim_nodes and must be one of {LADDER}')
        res = {k: float(v) for k, v in (d.get('resources') or {}).items()}
        for k in res:
            if k not in RESOURCE_KEYS:
                raise RegistryError(f'{w}.resources: unknown resource {k!r}')
        managed = bool(d.get('managed', True))
        if not managed and d['activation'] != 'boot':
            raise RegistryError(f'{w}: an unmanaged feature (plain nodes) cannot be on_demand; '
                                'make its nodes lifecycle nodes first')
        feats[name] = Feature(
            name=name, id=d['id'], title=d['title'], layer=d['layer'], activation=d['activation'],
            managed=managed,
            nodes=tuple(_node_name(n, w) for n in (d.get('nodes') or [])),
            requires=tuple(_req(r, w) for r in (d.get('requires') or [])),
            status=d['status'], enabled=bool(d.get('enabled', True)), motion=bool(d.get('motion', False)),
            resources=res,
            sim_nodes=tuple(_node_name(n, w) for n in (d.get('sim_nodes') or [])),
            sim_status=str(d.get('sim_status', '')),
            sim_managed=bool(d.get('sim_managed', managed)),
            activate_timeout_s=float(d.get('activate_timeout_s', defaults['activate_timeout_s'])),
            linger_s=float(d.get('linger_s', defaults['linger_s'])),
            max_restarts=int(d.get('max_restarts', defaults['max_restarts'])),
            unload_when_idle=bool(d.get('unload_when_idle', False)),
            note=str(d.get('note', '')))

    skills: Dict[str, Skill] = {}
    for name, d in (data.get('skills') or {}).items():
        w = f'skills.{name}'
        bad = set(d or {}) - _SKILL_KEYS
        if bad:
            raise RegistryError(f'{w}: unknown keys {sorted(bad)}')
        skills[name] = Skill(name=name, id=str(d.get('id', '')), title=str(d.get('title', '')),
                             requires=tuple(_req(r, w) for r in (d.get('requires') or [])),
                             optional=tuple(d.get('optional') or []))

    reg = Registry(version=1, features=feats, skills=skills, budgets=budgets, defaults=defaults)
    _check_references(reg)
    return reg


def _names(reqs: Sequence[Requirement]) -> List[str]:
    out: List[str] = []
    for r in reqs:
        out.extend(r.options if isinstance(r, AnyOf) else [r])
    return out


def _check_references(reg: Registry) -> None:
    owners: Dict[str, str] = {}
    for f in reg.features.values():
        for n in _names(f.requires):
            if n not in reg.features:
                raise RegistryError(f'features.{f.name}: requires unknown feature {n!r}')
            if n == f.name:
                raise RegistryError(f'features.{f.name}: requires itself')
        if f.activation == 'boot':
            for n in _names(f.requires):
                if reg.features[n].activation != 'boot':
                    raise RegistryError(f'features.{f.name}: a boot feature cannot require the '
                                        f'on_demand feature {n!r}')
        for n in f.nodes:
            if n in owners:
                raise RegistryError(f'node {n} belongs to both {owners[n]} and {f.name}: '
                                    'one node, one feature (split the node or merge the features)')
            owners[n] = f.name
    # cycles over every option
    seen: Dict[str, int] = {}

    def dfs(n: str, chain: Tuple[str, ...]) -> None:
        if seen.get(n) == 2:
            return
        if seen.get(n) == 1:
            raise RegistryError('dependency cycle: ' + ' -> '.join(chain + (n,)))
        seen[n] = 1
        for m in _names(reg.features[n].requires):
            dfs(m, chain + (n,))
        seen[n] = 2

    for n in reg.features:
        dfs(n, ())
    for s in reg.skills.values():
        for n in list(_names(s.requires)) + list(s.optional):
            if n not in reg.features:
                raise RegistryError(f'skills.{s.name}: unknown feature {n!r}')


def load(path: str) -> Registry:
    with open(path, encoding='utf-8') as fh:
        return parse(yaml.safe_load(fh))


def main(argv: Optional[Sequence[str]] = None) -> int:
    """`python3 -m asv_system.core.registry FILE [--profile P]`: validate and print a table."""
    import argparse
    ap = argparse.ArgumentParser(description=main.__doc__)
    ap.add_argument('file')
    ap.add_argument('--profile', default='boat', choices=sorted(PROFILE_MIN_STATUS))
    a = ap.parse_args(argv)
    try:
        reg = load(a.file)
    except (RegistryError, OSError, yaml.YAMLError) as e:
        print(f'INVALID: {e}')
        return 1
    print(f'{len(reg.features)} features, {len(reg.skills)} skills; profile {a.profile}')
    for f in sorted(reg.features.values(), key=lambda f: (f.layer, f.name)):
        ok, why = reg.availability(f.name, a.profile)
        print(f'  {f.layer:12s} {f.name:24s} {f.id:8s} {f.activation:9s} {f.status:15s} '
              f'{"ok" if ok else "-- " + why}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
