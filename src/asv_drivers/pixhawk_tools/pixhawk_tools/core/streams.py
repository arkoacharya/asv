"""The message plan: what the Jetson asks the Pixhawk to send, at what rate, and why.

The Jetson owns these rates (docs/sensors/pixhawk.md, "Message rates"): it requests each
message with MAV_CMD_SET_MESSAGE_INTERVAL and re-requests any message that arrives at less
than `low_fraction` of its planned rate. Since ArduPilot 4.7 such requests are not saved
(they end at the next FCU reboot), and a network port's MAVn_ stream-rate group depends on
how many serial ports also run MAVLink, so parameters would be the fragile way to do this.

Link load at these rates is ~6 kB/s: nothing for Ethernet (100 Mbit/s), 6 % of a 921600
baud serial fallback, ~50 % of 115200 (the probe warns about that).
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional


@dataclass(frozen=True)
class Stream:
    name: str            # MAVLink message name
    msg_id: int
    rate_hz: float
    required: bool       # False: the Pixhawk may legitimately not send it (no GPS, no battery monitor)
    why: str
    topic: str = ''      # MAVROS topic it arrives on (monitor measures it there); '' = not measured
    payload_bytes: int = 0


# Message ids from the MAVLink common set; payload sizes (MAVLink2, no extensions trimmed).
PLAN: List[Stream] = [
    Stream('SYS_STATUS', 1, 2.0, True, 'sensor health, battery voltage/current, link drop counts',
           '/mavros/sys_status', 43),
    Stream('SYSTEM_TIME', 2, 1.0, True, 'FCU boot time: the probe sees FCU reboots (MAVROS publishes it only once the FCU has GNSS time)',
           '', 12),
    Stream('GPS_RAW_INT', 24, 5.0, False, "Pixhawk's own GNSS (UM982 COM2): cross-check, Phase 3",
           '/mavros/global_position/raw/fix', 52),
    Stream('ATTITUDE', 30, 10.0, True, "Pixhawk EKF attitude: cross-check of the VN-200 / UM982 (localization_monitor)",
           '/mavros/imu/data', 28),
    Stream('GLOBAL_POSITION_INT', 33, 5.0, False, 'Pixhawk EKF position: cross-check of our EKFs (Phase 3)',
           '/mavros/global_position/global', 28),
    Stream('SERVO_OUTPUT_RAW', 36, 20.0, True, 'what the thrusters were actually given: shadow mode, system ID, gate check',
           '/mavros/rc/out', 37),
    Stream('RC_CHANNELS', 65, 20.0, True, 'pilot sticks, mode and override switches: RC takeover detection (gate latch)',
           '/mavros/rc/in', 42),
    Stream('BATTERY_STATUS', 147, 1.0, False, 'battery (if a power module is configured)', '', 54),
    Stream('EKF_STATUS_REPORT', 193, 2.0, False, "health of the Pixhawk's EKF: is its estimate usable as a cross-check "
           "(MAVROS has no topic for this ArduPilot message: measured by the probe only)", '', 26),
]

HEARTBEAT_ID = 0
STATUSTEXT_ID = 253
MAVLINK2_OVERHEAD = 12  # header 10 + CRC 2, no signature


def by_name() -> Dict[str, Stream]:
    return {s.name: s for s in PLAN}


def by_id() -> Dict[int, Stream]:
    return {s.msg_id: s for s in PLAN}


def load_bytes_per_s(plan: Optional[List[Stream]] = None, override_hz: float = 50.0) -> float:
    """Approximate MAVLink2 bytes/s in both directions combined (plan + heartbeats + overrides)."""
    plan = PLAN if plan is None else plan
    down = sum(s.rate_hz * (s.payload_bytes + MAVLINK2_OVERHEAD) for s in plan) + 1.0 * (9 + MAVLINK2_OVERHEAD)
    up = override_hz * (38 + MAVLINK2_OVERHEAD) + 1.0 * (9 + MAVLINK2_OVERHEAD) + 10.0 * (16 + MAVLINK2_OVERHEAD)
    return down + up


def serial_capacity_bytes_per_s(baud: int) -> float:
    return baud / 10.0  # 8N1


@dataclass
class RequestPolicy:
    """When to (re-)request a message. Pure logic; the caller sends the command."""
    low_fraction: float = 0.6         # below this fraction of plan -> request again
    min_interval_s: float = 5.0       # never request the same message more often than this
    backoff_max_s: float = 60.0       # repeated failures back off up to this
    last_request: Dict[int, float] = field(default_factory=dict)
    failures: Dict[int, int] = field(default_factory=dict)

    def due(self, stream: Stream, measured_hz: Optional[float], now: float, force: bool = False) -> bool:
        if measured_hz is not None and measured_hz >= self.low_fraction * stream.rate_hz and not force:
            self.failures.pop(stream.msg_id, None)
            return False
        last = self.last_request.get(stream.msg_id)
        if last is None or force:
            return True
        wait = min(self.backoff_max_s, self.min_interval_s * (2 ** self.failures.get(stream.msg_id, 0)))
        return now - last >= wait

    def sent(self, stream: Stream, now: float, ok: bool):
        prev = self.last_request.get(stream.msg_id)
        self.last_request[stream.msg_id] = now
        if prev is not None or not ok:
            self.failures[stream.msg_id] = self.failures.get(stream.msg_id, 0) + 1

    def reset(self):
        """After a (re)connect or an FCU reboot: everything is due again."""
        self.last_request.clear()
        self.failures.clear()
