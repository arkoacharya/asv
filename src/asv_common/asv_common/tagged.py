"""Hull and model numbers tagged with where they came from.

Rule (PROJECT_MEMORY.md C-007): every physical number about the boat in a config file says
how much to trust it, so nobody tunes against a guess thinking it is a measurement:

    mass_kg:      {value: 32.5, source: MEASURED, note: "scale, full battery, 2026-12-02"}
    added_mass_y: {value: 15.0, source: GUESS}

Sources, most to least trusted:
    MEASURED  measured on our boat (record how and when in `note`)
    TEAM      derived by us from measurements (system identification, CAD)
    SPEC      datasheet value
    GUESS     placeholder; must be replaced before it matters

`guesses()` lists every GUESS so a pre-run check can print them.
"""
from dataclasses import dataclass
from typing import Any, Dict, List

SOURCES = ('MEASURED', 'TEAM', 'SPEC', 'GUESS')


@dataclass(frozen=True)
class Tagged:
    value: Any
    source: str
    note: str = ''


def _is_tag(node: Any) -> bool:
    return isinstance(node, dict) and 'value' in node and 'source' in node


def load_tagged(tree: Any, path: str = '') -> Any:
    """Return a copy of `tree` with every {value, source[, note]} dict turned into Tagged.

    Raises ValueError naming the dotted path of any unknown source or unexpected key.
    """
    if _is_tag(tree):
        extra = set(tree) - {'value', 'source', 'note'}
        if extra:
            raise ValueError(f'{path or "<root>"}: unexpected keys {sorted(extra)}')
        src = str(tree['source']).upper()
        if src not in SOURCES:
            raise ValueError(f'{path or "<root>"}: source {tree["source"]!r} not in {SOURCES}')
        return Tagged(tree['value'], src, str(tree.get('note', '')))
    if isinstance(tree, dict):
        return {k: load_tagged(v, f'{path}.{k}' if path else str(k)) for k, v in tree.items()}
    if isinstance(tree, list):
        return [load_tagged(v, f'{path}[{i}]') for i, v in enumerate(tree)]
    return tree


def guesses(tree: Any, path: str = '') -> List[str]:
    """Dotted paths of every GUESS in a tree returned by load_tagged()."""
    if isinstance(tree, Tagged):
        return [path] if tree.source == 'GUESS' else []
    out: List[str] = []
    if isinstance(tree, dict):
        for k, v in tree.items():
            out += guesses(v, f'{path}.{k}' if path else str(k))
    elif isinstance(tree, list):
        for i, v in enumerate(tree):
            out += guesses(v, f'{path}[{i}]')
    return out


def untag(tree: Any) -> Any:
    """Plain values (what a node consumes) from a tree returned by load_tagged()."""
    if isinstance(tree, Tagged):
        return tree.value
    if isinstance(tree, dict):
        return {k: untag(v) for k, v in tree.items()}
    if isinstance(tree, list):
        return [untag(v) for v in tree]
    return tree


def summary(tree: Any) -> Dict[str, int]:
    """Count of tagged values per source."""
    counts = {s: 0 for s in SOURCES}

    def walk(node: Any) -> None:
        if isinstance(node, Tagged):
            counts[node.source] += 1
        elif isinstance(node, dict):
            for v in node.values():
                walk(v)
        elif isinstance(node, list):
            for v in node:
                walk(v)

    walk(tree)
    return counts
