"""Decisions of pixhawk_monitor, without ROS: link state, stream health, which message
intervals to (re-)request, and the levels and messages for /pixhawk/status and /diagnostics.

The node feeds events in (MAVROS topics arriving, MAVROS's own diagnostics) and calls
`tick(now)` once a second; everything that can be wrong in an interesting way is here.
"""

from dataclasses import dataclass, field
from typing import List, Optional

from . import ids, override
from .link import LINK_NAMES, LINK_STREAMING, RateMeter, link_state
from .report import FAIL, PASS, WARN
from .streams import PLAN, RequestPolicy, Stream

OK, WARN_LVL, ERROR = 0, 1, 2


@dataclass
class StreamHealth:
    name: str
    topic: str
    expected_hz: float
    rate_hz: float
    seconds_since_last: Optional[float]
    max_gap_s: Optional[float]
    frames: int
    required: bool
    level: str


@dataclass
class Snapshot:
    link: int
    link_name: str
    connected: bool
    armed: bool
    mode: str
    system_status: str
    heartbeat_age_s: Optional[float]
    rtt_ms: Optional[float]
    packets_received: int
    packets_dropped: int
    loss_percent: Optional[float]
    reconnects: int
    interval_requests: int
    rc_receiver_present: bool
    override_switch: int          # -1 unknown, 0 LOW (Jetson off), 1 MIDDLE (no change), 2 HIGH (Jetson allowed)
    battery_voltage: Optional[float]
    streams: List[StreamHealth]
    level: int
    message: str
    problems: List[str] = field(default_factory=list)


class MonitorCore:
    def __init__(self, plan: Optional[List[Stream]] = None, low_fraction: float = 0.6,
                 stale_after_s: float = 3.0, override_switch_channel: int = 0, window_s: float = 5.0,
                 manage_rates: bool = True, rtt_warn_ms: float = 20.0, loss_warn_percent: float = 1.0):
        self.plan = [s for s in (plan or PLAN) if s.topic]
        self.policy = RequestPolicy(low_fraction=low_fraction)
        self.stale_after_s = stale_after_s
        self.switch_ch = override_switch_channel
        self.manage_rates = manage_rates
        self.rtt_warn_ms = rtt_warn_ms
        self.loss_warn = loss_warn_percent
        self.rates = RateMeter(window_s)
        self.connected = False
        self.armed = False
        self.mode = '?'
        self.system_status = '?'
        self.last_hb_t: Optional[float] = None
        self.rtt_ms: Optional[float] = None
        self.rx = 0
        self.dropped = 0
        self._rx_dropped_hist: List = []
        self.reconnects = 0
        self.interval_requests = 0
        self.rc_channels: List[int] = []
        self.rc_t: Optional[float] = None
        self.battery_v: Optional[float] = None
        self._was_connected = False
        self._connected_since: Optional[float] = None

    # ------------------------------------------------------------------ events
    def on_state(self, t: float, connected: bool, armed: bool, mode: str, system_status: int):
        if connected and not self._was_connected:
            if self._connected_since is not None or self.last_hb_t is not None:
                self.reconnects += 1
            self._connected_since = t
            self.policy.reset()            # fresh link (or FCU rebooted): every interval is due
        self._was_connected = connected
        self.connected = connected
        self.armed, self.mode = armed, mode or '?'
        self.system_status = ids.MAV_STATE.get(int(system_status), str(system_status))
        if connected:
            self.last_hb_t = t

    def on_stream(self, topic: str, t: float):
        self.rates.add(topic, t)

    def on_rc_in(self, t: float, channels: List[int]):
        self.rc_channels = list(channels)
        self.rc_t = t

    def on_timesync(self, rtt_ms: float):
        self.rtt_ms = rtt_ms

    def on_router(self, t: float, received: int, dropped: int):
        self.rx, self.dropped = received, dropped
        self._rx_dropped_hist.append((t, received, dropped))
        while self._rx_dropped_hist and t - self._rx_dropped_hist[0][0] > 30.0:
            self._rx_dropped_hist.pop(0)

    def on_battery(self, voltage: float):
        self.battery_v = voltage

    # ------------------------------------------------------------------ evaluation
    def _loss_percent(self) -> Optional[float]:
        h = self._rx_dropped_hist
        if len(h) < 2:
            return None
        drx, ddr = h[-1][1] - h[0][1], h[-1][2] - h[0][2]
        if drx < 0 or ddr < 0:     # counters reset (MAVROS restarted)
            return None
        return 100.0 * ddr / max(1, drx + ddr)

    def switch_state(self) -> int:
        if not self.switch_ch or len(self.rc_channels) < self.switch_ch:
            return -1
        pos = override.switch_position(self.rc_channels[self.switch_ch - 1])
        return {'LOW': 0, 'MIDDLE': 1, 'HIGH': 2}.get(pos, -1)

    def tick(self, now: float):
        """-> (Snapshot, streams to request now)."""
        hb_age = None if self.last_hb_t is None else now - self.last_hb_t
        streams, requests, problems = [], [], []
        for s in self.plan:
            r = self.rates.rate(s.topic, now)
            since = self.rates.silence(s.topic, now)
            lvl = PASS
            if r < self.policy.low_fraction * s.rate_hz:
                lvl = FAIL if s.required else WARN
            elif r < 0.85 * s.rate_hz:
                lvl = WARN
            if self.connected and hb_age is not None and hb_age < self.stale_after_s and self.manage_rates:
                if self.policy.due(s, r if since is not None else None, now):
                    requests.append(s)
            streams.append(StreamHealth(s.name, s.topic, s.rate_hz, r, since, self.rates.window_max_gap(s.topic, now),
                                        self.rates.total.get(s.topic, 0), s.required, lvl))
        settled = self._connected_since is not None and now - self._connected_since > 5.0
        required_ok = all(h.level != FAIL for h in streams if h.required)
        state = link_state(self.connected, hb_age, required_ok and settled, self.stale_after_s)
        level, msg = OK, LINK_NAMES[state]
        if state != LINK_STREAMING:
            level = ERROR if state in (0, 3) or settled else WARN_LVL
            if state == 0:
                problems.append('no heartbeat from the Pixhawk' if self.last_hb_t is None else
                                'Pixhawk silent %.1f s' % hb_age)
            elif state == 3:
                problems.append('heartbeats stopped %.1f s ago (MAVROS still up)' % hb_age)
        if self.connected:
            for h in streams:
                if h.level == FAIL and settled:
                    problems.append('%s %.1f Hz (plan %.0f)' % (h.name, h.rate_hz, h.expected_hz))
                    level = max(level, ERROR if h.required else WARN_LVL)
                elif h.level == WARN and settled:
                    problems.append('%s %.1f Hz (plan %.0f)' % (h.name, h.rate_hz, h.expected_hz))
                    level = max(level, WARN_LVL)
            loss = self._loss_percent()
            if loss is not None and loss > self.loss_warn:
                problems.append('packet loss %.1f %%' % loss)
                level = max(level, WARN_LVL)
            if self.rtt_ms is not None and self.rtt_ms > self.rtt_warn_ms:
                problems.append('round trip %.0f ms' % self.rtt_ms)
                level = max(level, WARN_LVL)
            rx_present = bool(self.rc_channels)
            if not rx_present and settled:
                problems.append('no RC receiver (RC_CHANNELS chancount 0): no pilot takeover')
                level = max(level, WARN_LVL)
            sw = self.switch_state()
            if sw == 0:
                problems.append('override switch LOW: Jetson overrides disabled by the pilot')
        if problems:
            msg = msg + ': ' + '; '.join(problems)
        snap = Snapshot(state, LINK_NAMES[state], self.connected, self.armed, self.mode, self.system_status,
                        hb_age, self.rtt_ms, self.rx, self.dropped, self._loss_percent(), self.reconnects,
                        self.interval_requests, bool(self.rc_channels), self.switch_state(), self.battery_v,
                        streams, level, msg, problems)
        return snap, requests

    def requested(self, stream: Stream, now: float, ok: bool):
        self.interval_requests += 1
        self.policy.sent(stream, now, ok)
