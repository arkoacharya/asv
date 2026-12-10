"""Link meters: message rates, sequence-number loss, FCU reboot detection, round-trip time.

All take explicit times (seconds, any monotonic clock) so they are tested with synthetic data.
"""

import collections
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Tuple

# Link states, same numbering as asv_interfaces InertialStatus / GnssStatus / AutopilotStatus
LINK_DISCONNECTED, LINK_CONFIGURING, LINK_STREAMING, LINK_STALE = 0, 1, 2, 3
LINK_NAMES = {0: 'DISCONNECTED', 1: 'CONFIGURING', 2: 'STREAMING', 3: 'STALE'}


class RateMeter:
    """Arrivals per key over a sliding window; rate = (n - 1) / span, or 0 with < 2 samples.

    `rate()` over the window uses the first-to-last span (not the window length), so a stream
    that just started is not under-reported; `silence()` tells a stopped stream apart."""

    def __init__(self, window_s: float = 5.0):
        self.window_s = window_s
        self._t: Dict[object, Deque[float]] = collections.defaultdict(collections.deque)
        self.total: Dict[object, int] = collections.Counter()
        self.max_gap: Dict[object, float] = {}

    def add(self, key, t: float):
        q = self._t[key]
        if q:
            gap = t - q[-1]
            if gap > self.max_gap.get(key, 0.0):
                self.max_gap[key] = gap
        q.append(t)
        self.total[key] += 1
        self._trim(q, t)

    def _trim(self, q, now):
        while q and now - q[0] > self.window_s:
            q.popleft()

    def rate(self, key, now: float) -> float:
        q = self._t.get(key)
        if not q:
            return 0.0
        self._trim(q, now)
        if len(q) < 2:
            return 0.0
        if now - q[-1] > 3.0 * max(q[-1] - q[0], 1e-3) / max(len(q) - 1, 1) + 0.5:
            # stopped: decay the rate with the silence instead of reporting the old rate
            return (len(q) - 1) / (now - q[0])
        return (len(q) - 1) / max(q[-1] - q[0], 1e-6)

    def window_max_gap(self, key, now: float) -> Optional[float]:
        """Largest gap between arrivals inside the window, or the current silence if longer."""
        q = self._t.get(key)
        if not q:
            return None
        self._trim(q, now)
        if not q:
            return None
        gaps = [b - a for a, b in zip(list(q)[:-1], list(q)[1:])]
        return max(gaps + [now - q[-1]])

    def silence(self, key, now: float) -> Optional[float]:
        q = self._t.get(key)
        return None if not q else now - q[-1]

    def reset_gaps(self):
        self.max_gap.clear()


class SeqLoss:
    """MAVLink sequence numbers per sender (sysid, compid): packets lost on the way.

    One counter per sender because each sender numbers its own packets. A jump larger than
    `restart_jump` backwards is a sender restart, not loss."""

    def __init__(self):
        self.last: Dict[Tuple[int, int], int] = {}
        self.received: Dict[Tuple[int, int], int] = collections.Counter()
        self.lost: Dict[Tuple[int, int], int] = collections.Counter()
        self.restarts: Dict[Tuple[int, int], int] = collections.Counter()

    def add(self, sysid: int, compid: int, seq: int):
        k = (sysid, compid)
        self.received[k] += 1
        if k in self.last:
            d = (seq - self.last[k]) & 0xFF
            if d == 0:
                pass  # duplicate (e.g. the same packet seen twice through a router)
            elif d < 128:
                self.lost[k] += d - 1
            else:
                self.restarts[k] += 1
        self.last[k] = seq

    def loss_fraction(self, sysid: int, compid: int) -> float:
        k = (sysid, compid)
        n = self.received.get(k, 0) + self.lost.get(k, 0)
        return 0.0 if n == 0 else self.lost.get(k, 0) / n


class RebootDetector:
    """FCU boot time (SYSTEM_TIME.time_boot_ms, or any time_boot_ms field) going backwards."""

    def __init__(self, slack_ms: int = 2000):
        self.slack_ms = slack_ms
        self.last_boot_ms: Optional[int] = None
        self.reboots = 0

    def update(self, time_boot_ms: int) -> bool:
        rebooted = self.last_boot_ms is not None and time_boot_ms + self.slack_ms < self.last_boot_ms
        if rebooted:
            self.reboots += 1
        self.last_boot_ms = time_boot_ms
        return rebooted


@dataclass
class RttStats:
    samples: List[float] = field(default_factory=list)
    max_samples: int = 500

    def add(self, rtt_ms: float):
        self.samples.append(rtt_ms)
        if len(self.samples) > self.max_samples:
            del self.samples[0]

    def percentile(self, p: float) -> Optional[float]:
        if not self.samples:
            return None
        s = sorted(self.samples)
        i = min(len(s) - 1, max(0, int(round(p / 100.0 * (len(s) - 1)))))
        return s[i]


def link_state(connected: bool, heartbeat_age_s: Optional[float], streams_ok: bool,
               stale_after_s: float = 3.0) -> int:
    """Ladder used by the monitor: DISCONNECTED -> CONFIGURING (heartbeats, rates not yet
    as planned) -> STREAMING; STALE when heartbeats stop while the bridge still runs."""
    if heartbeat_age_s is None:
        return LINK_DISCONNECTED
    if heartbeat_age_s > stale_after_s:
        return LINK_STALE if connected else LINK_DISCONNECTED
    return LINK_STREAMING if streams_ok else LINK_CONFIGURING
