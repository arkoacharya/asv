"""Which sensor is used for one quantity (position, or heading). ROS-free.

Two or more sources are judged from outside every step (core/rules.py): GOOD, WEAK (usable, but
only when nothing better exists) or NONE. The selector keeps one of them active:

- the selected source is used whenever it is as good as the others;
- if the active source becomes unusable, the best other one takes over at once;
- any other change (going back to the selected source, or leaving a WEAK source for a GOOD one)
  waits until the new source has been that good for `return_after_s` without a break, so a source
  that comes and goes cannot make the boat flip between the two;
- at start-up the selected source gets the same time to appear before another one is taken, so the
  sensor that happens to boot first does not win;
- with `auto_fallback` off only the selected source is ever used.
"""
from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

NONE, WEAK, GOOD = 0, 1, 2
QUALITY = {NONE: 'NONE', WEAK: 'WEAK', GOOD: 'GOOD'}


@dataclass(frozen=True)
class Reading:
    quality: int
    reason: str          # why it is not GOOD; for GOOD, what it is


@dataclass(frozen=True)
class Change:
    old: str             # '' = none
    new: str
    reason: str          # why the selected source is not the one in use
    fallback: bool       # the new source is not the selected one (or there is none)


class SourceSelector:

    def __init__(self, names: Sequence[str], selected: str, return_after_s: float = 5.0, auto_fallback: bool = True):
        self.names: Tuple[str, ...] = tuple(names)
        self.return_after_s, self.auto_fallback = return_after_s, auto_fallback
        self.active = ''
        self._since: Dict[Tuple[str, int], Optional[float]] = {}     # (source, quality) held since
        self._asked = False
        self._t0: Optional[float] = None                             # until something has been in use
        self._started = False
        self._check(selected)
        self.selected = selected

    def _check(self, name: str) -> None:
        if name not in self.names:
            raise ValueError(f'unknown source {name!r}: use one of {", ".join(self.names)}')

    def select(self, name: str) -> None:
        """The operator's choice: used from the next step, without the wait, if it is usable then.
        If it is not, it counts as a source that has to come back."""
        self._check(name)
        if name != self.selected:
            self.selected, self._asked = name, True

    def held_s(self, t: float, name: str, quality: int = WEAK) -> float:
        """How long `name` has been at least this good without a break."""
        since = self._since.get((name, quality))
        return 0.0 if since is None else max(0.0, t - since)

    def step(self, t: float, readings: Dict[str, Reading]) -> Optional[Change]:
        for n in self.names:
            for q in (WEAK, GOOD):
                if readings[n].quality < q:
                    self._since[(n, q)] = None
                elif self._since.get((n, q)) is None:
                    self._since[(n, q)] = t
        pool = self.names if self.auto_fallback else (self.selected,)
        usable = [n for n in pool if readings[n].quality > NONE]
        best = max(usable, key=lambda n: (readings[n].quality, n == self.selected)) if usable else ''
        asked, self._asked = self._asked, False
        if self._t0 is None:
            self._t0 = t
        if best == self.active or (not self._started and best != self.selected and t - self._t0 < self.return_after_s):
            return None
        if self.active in usable and not (asked and best == self.selected):
            if self.held_s(t, best, readings[best].quality) < self.return_after_s:
                return None
        old, self.active, self._started = self.active, best, True
        why = readings[self.selected].reason if best != self.selected else 'the selected source'
        return Change(old, best, why, best != self.selected)
