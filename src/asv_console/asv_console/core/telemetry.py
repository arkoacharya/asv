"""Telemetry store: the newest sample of every input, its age, its rate, and short histories.

ROS-free. Producers (the ROS node, the simulator, tests) put plain dicts under a key; the
console reads them back with `fresh(key, now)`, which returns None when the sample is older
than the key's max age (conventions section 7: a stale input is an explicit case, never a
silently reused value). Times are integer nanoseconds of one clock (ROS time on the boat).

Keys and their dict layouts are listed in the package README ("Telemetry keys"); the store
does not check layouts, the converters and the simulator are tested against the same
fixtures instead.
"""
import collections
import threading
from typing import Any, Dict, Iterable, List, Optional, Tuple

DEFAULT_MAX_AGE_S = 2.0


class RateMeter:
    """Arrivals per second over a sliding window."""

    def __init__(self, window_s: float = 3.0):
        self.window_ns = int(window_s * 1e9)
        self._t: collections.deque = collections.deque()

    def tick(self, now_ns: int) -> None:
        self._t.append(now_ns)
        self._trim(now_ns)

    def _trim(self, now_ns: int) -> None:
        while self._t and now_ns - self._t[0] > self.window_ns:
            self._t.popleft()

    def hz(self, now_ns: int) -> float:
        self._trim(now_ns)
        if len(self._t) < 2:
            return 0.0
        span = self._t[-1] - self._t[0]
        return (len(self._t) - 1) * 1e9 / span if span > 0 else 0.0


class Series:
    """Decimated time series for plots: at most one point per `period_s`, `capacity` points."""

    def __init__(self, period_s: float = 0.2, capacity: int = 3000):
        self.period_ns = int(period_s * 1e9)
        self.points: collections.deque = collections.deque(maxlen=capacity)
        self.seq = 0            # total points ever appended; lets clients ask for "since"

    def add(self, t_ns: int, value: Dict[str, float]) -> bool:
        if self.points and t_ns - self.points[-1][0] < self.period_ns:
            return False
        self.points.append((t_ns, value))
        self.seq += 1
        return True

    def since(self, seq: int) -> Tuple[int, List[Tuple[int, Dict[str, float]]]]:
        """(newest seq, points after `seq`); everything held when seq is too old."""
        n_new = self.seq - seq
        if n_new <= 0:
            return self.seq, []
        pts = list(self.points)
        return self.seq, pts[-min(n_new, len(pts)):]


class Telemetry:

    def __init__(self, max_age_s: Optional[Dict[str, float]] = None,
                 default_max_age_s: float = DEFAULT_MAX_AGE_S):
        self._lock = threading.Lock()
        self._max_age = {k: int(v * 1e9) for k, v in (max_age_s or {}).items()}
        self._default_age = int(default_max_age_s * 1e9)
        self._values: Dict[str, Tuple[int, int, Any]] = {}   # key -> (stamp, arrival, value)
        self._rates: Dict[str, RateMeter] = {}
        self._counts: Dict[str, int] = collections.Counter()
        self._series: Dict[str, Series] = {}

    def set_max_age(self, key: str, seconds: float) -> None:
        with self._lock:
            self._max_age[key] = int(seconds * 1e9)

    def max_age_ns(self, key: str) -> int:
        return self._max_age.get(key, self._default_age)

    def put(self, key: str, value: Any, now_ns: int, stamp_ns: Optional[int] = None) -> None:
        """Store `value` as the newest sample of `key`. `stamp_ns` is the measurement time
        when the producer has one; freshness is judged on arrival time (the console shows
        what it holds now), the stamp is passed on for display."""
        with self._lock:
            self._values[key] = (stamp_ns if stamp_ns is not None else now_ns, now_ns, value)
            self._rates.setdefault(key, RateMeter()).tick(now_ns)
            self._counts[key] += 1

    def fresh(self, key: str, now_ns: int) -> Optional[Any]:
        with self._lock:
            item = self._values.get(key)
            if item is None:
                return None
            if now_ns - item[1] > self.max_age_ns(key):
                return None
            return item[2]

    def latest(self, key: str) -> Optional[Any]:
        """Newest value however old (for 'last known' displays that also show the age)."""
        with self._lock:
            item = self._values.get(key)
            return None if item is None else item[2]

    def age_s(self, key: str, now_ns: int) -> Optional[float]:
        with self._lock:
            item = self._values.get(key)
            return None if item is None else max(0.0, (now_ns - item[1]) / 1e9)

    def stamp_ns(self, key: str) -> Optional[int]:
        with self._lock:
            item = self._values.get(key)
            return None if item is None else item[0]

    def hz(self, key: str, now_ns: int) -> float:
        with self._lock:
            r = self._rates.get(key)
            return r.hz(now_ns) if r else 0.0

    def count(self, key: str) -> int:
        with self._lock:
            return self._counts.get(key, 0)

    def keys(self) -> List[str]:
        with self._lock:
            return sorted(self._values)

    # ------------------------------------------------------------------ plot series
    def record(self, name: str, t_ns: int, value: Dict[str, float], period_s: float = 0.2) -> None:
        with self._lock:
            s = self._series.get(name)
            if s is None:
                s = self._series[name] = Series(period_s)
            s.add(t_ns, {k: v for k, v in value.items() if v is not None})

    def series_since(self, cursors: Dict[str, int]) -> Dict[str, Tuple[int, list]]:
        with self._lock:
            return {name: s.since(cursors.get(name, 0)) for name, s in self._series.items()}

    def series_names(self) -> Iterable[str]:
        with self._lock:
            return list(self._series)

    def summary(self, now_ns: int) -> List[Dict[str, Any]]:
        """One row per key: rate, age, count (the System view's input table)."""
        with self._lock:
            rows = []
            for key, (_, arrival, _) in sorted(self._values.items()):
                rows.append({'key': key, 'hz': round(self._rates[key].hz(now_ns), 2),
                             'age_s': round((now_ns - arrival) / 1e9, 2),
                             'count': self._counts[key],
                             'stale': now_ns - arrival > self.max_age_ns(key)})
            return rows
