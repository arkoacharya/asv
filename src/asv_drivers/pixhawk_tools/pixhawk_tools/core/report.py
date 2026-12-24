"""Check results shared by the probe (printed) and the monitor (diagnostics)."""

from dataclasses import dataclass
from typing import Iterable, List

PASS, WARN, FAIL, INFO = 'PASS', 'WARN', 'FAIL', 'INFO'
_ORDER = {INFO: 0, PASS: 0, WARN: 1, FAIL: 2}


@dataclass
class Check:
    name: str
    level: str
    value: str = ''
    detail: str = ''

    def line(self, width: int = 34) -> str:
        s = '  %-4s  %-*s %s' % (self.level, width, self.name, self.value)
        if self.detail and self.level in (WARN, FAIL, INFO):
            s += '\n        -> ' + self.detail
        return s


def worst(checks: Iterable[Check]) -> str:
    lv = PASS
    for c in checks:
        if _ORDER[c.level] > _ORDER[lv]:
            lv = c.level
    return lv


def render(title: str, checks: List[Check]) -> str:
    width = max([len(c.name) for c in checks] + [20]) + 1
    return '\n'.join(['%s' % title] + [c.line(width) for c in checks])
