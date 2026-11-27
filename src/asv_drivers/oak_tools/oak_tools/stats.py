"""Stream statistics and the restart watchdog used by camera_monitor (pure, no ROS).

All times are seconds as floats. `recv` is the host time a message arrived (ROS clock),
`stamp` the message header time (capture time). age = recv - stamp is the end-to-end delay
from the middle of the exposure to arrival; a negative age means the timestamps are in
the future, i.e. the time mapping is broken.
"""

import bisect
from collections import deque


def percentile(values, q):
    """Linear-interpolated percentile of a non-empty sequence, q in [0, 100]."""
    s = sorted(values)
    if not s:
        return float("nan")
    if len(s) == 1:
        return float(s[0])
    pos = (len(s) - 1) * q / 100.0
    lo = int(pos)
    hi = min(lo + 1, len(s) - 1)
    return float(s[lo] + (s[hi] - s[lo]) * (pos - lo))


class StreamStats:
    """Rolling statistics of one stream over the last `window_s` seconds."""

    def __init__(self, window_s=10.0):
        self.window_s = window_s
        self._buf = deque()            # (recv, stamp)
        self.frames = 0
        self.stamp_regressions = 0
        self.last_recv = None
        self.last_stamp = None

    def add(self, recv, stamp):
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.stamp_regressions += 1
        self.last_recv = recv
        self.last_stamp = stamp
        self.frames += 1
        self._buf.append((recv, stamp))
        self._trim(recv)

    def _trim(self, now):
        while self._buf and now - self._buf[0][0] > self.window_s:
            self._buf.popleft()

    def seconds_since_last(self, now):
        return float("inf") if self.last_recv is None else max(0.0, now - self.last_recv)

    def rate_hz(self, now):
        """Frames per second over the window, counting the silence since the last frame."""
        self._trim(now)
        n = len(self._buf)
        if n < 2:
            return 0.0
        span = max(now, self._buf[-1][0]) - self._buf[0][0]
        span = max(span, self._buf[-1][1] - self._buf[0][1])
        return (n - 1) / span if span > 0 else 0.0

    def max_gap_s(self, now):
        """Largest interval between consecutive capture stamps in the window (or the
        current silence, if longer)."""
        self._trim(now)
        gaps = [b[1] - a[1] for a, b in zip(self._buf, list(self._buf)[1:])]
        gap = max(gaps) if gaps else 0.0
        return max(gap, self.seconds_since_last(now) if self._buf else 0.0)

    def ages_ms(self):
        return [1000.0 * (r - s) for r, s in self._buf]

    def stamps(self):
        return [s for _, s in self._buf]


def nearest_offsets_ms(a, b):
    """For each stamp in b, |difference| to the nearest stamp in a (both lists, seconds)."""
    a = sorted(a)
    if not a:
        return []
    out = []
    for t in b:
        i = bisect.bisect_left(a, t)
        cands = [a[j] for j in (i - 1, i) if 0 <= j < len(a)]
        out.append(1000.0 * min(abs(t - c) for c in cands))
    return out


class Watchdog:
    """Decides when to restart the camera driver.

    States: STARTING (no complete data yet), STREAMING (every required stream fresh),
    STALE (some stream silent), RESTARTING (restart requested, waiting for data).

    A restart is requested when any required stream has been silent for
    `restart_after_s`, or when nothing has arrived `startup_grace_s` after start. After a
    restart the watchdog waits `restart_grace_s` for data (the driver re-enumerates the
    USB device and rebuilds the pipeline, which takes several seconds), and successive
    restarts back off exponentially up to `backoff_max_s` so a dead camera does not cause
    a restart storm. Backoff resets after `healthy_reset_s` of clean streaming.
    """

    STARTING, STREAMING, STALE, RESTARTING = range(4)
    NAMES = ("starting", "streaming", "stale", "restarting")

    def __init__(self, stale_s=1.0, restart_after_s=5.0, startup_grace_s=30.0,
                 restart_grace_s=30.0, backoff_initial_s=10.0, backoff_max_s=120.0,
                 healthy_reset_s=60.0):
        self.stale_s = stale_s
        self.restart_after_s = restart_after_s
        self.startup_grace_s = startup_grace_s
        self.restart_grace_s = restart_grace_s
        self.backoff_initial_s = backoff_initial_s
        self.backoff_max_s = backoff_max_s
        self.healthy_reset_s = healthy_reset_s
        self.state = self.STARTING
        self.restarts = 0
        self._t0 = None
        self._restart_t = None
        self._next_allowed = 0.0
        self._backoff = backoff_initial_s
        self._healthy_since = None

    def update(self, now, silences):
        """`silences`: seconds since the last message of each required stream (inf if
        never). Returns "restart" when the caller should restart the driver, else None."""
        if self._t0 is None:
            self._t0 = now
        worst = max(silences) if silences else float("inf")
        all_fresh = worst <= self.stale_s

        if all_fresh:
            if self.state != self.STREAMING:
                self._healthy_since = now
            self.state = self.STREAMING
            if self._healthy_since is not None and now - self._healthy_since >= self.healthy_reset_s:
                self._backoff = self.backoff_initial_s
            return None

        self._healthy_since = None
        if self.state == self.RESTARTING:
            if now - self._restart_t < self.restart_grace_s:
                return None
        elif self.state == self.STARTING:
            if now - self._t0 < self.startup_grace_s:
                return None
        else:
            self.state = self.STALE
            if worst < self.restart_after_s:
                return None

        if now < self._next_allowed:
            return None
        self.state = self.RESTARTING
        self._restart_t = now
        self.restarts += 1
        self._next_allowed = now + self._backoff
        self._backoff = min(2.0 * self._backoff, self.backoff_max_s)
        return "restart"

    @property
    def state_name(self):
        return self.NAMES[self.state]
