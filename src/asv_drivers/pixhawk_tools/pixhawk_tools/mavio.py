"""Thin pymavlink wrapper shared by the probe and its tests: one connection, meters fed from
every packet, parameter and command helpers with retries. No ROS.

pymavlink is not a rosdep dependency (its rosdep key installs with pip, which Ubuntu 24.04
refuses without --break-system-packages): scripts/setup_pixhawk_host.sh installs it for the
user, CI installs it in its own step.
"""

import os
import time
from typing import Callable, Dict, Iterable, List, Optional, Tuple

from .core import ids
from .core.link import RateMeter, RebootDetector, RttStats, SeqLoss

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil  # noqa: E402


def normalise_url(url: str, baud: int) -> Tuple[str, int]:
    """Accept pymavlink URLs and a few short forms: 'eth' handled by the caller,
    '/dev/ttyACM0,115200' or '/dev/ttyTHS1:921600' -> device + baud."""
    for sep in (',', ':'):
        if url.startswith('/dev/') and sep in url:
            dev, b = url.rsplit(sep, 1)
            if b.isdigit():
                return dev, int(b)
    return url, baud


class MavIO:
    def __init__(self, url: str, baud: int = 115200, sysid: int = ids.JETSON_SYSID,
                 compid: int = ids.PROBE_COMPID, target: Tuple[int, int] = (ids.VEHICLE_SYSID, ids.VEHICLE_COMPID),
                 window_s: float = 5.0, clock: Callable[[], float] = time.monotonic):
        url, baud = normalise_url(url, baud)
        self.url = url
        self.clock = clock
        self.m = mavutil.mavlink_connection(url, baud=baud, source_system=sysid, source_component=compid,
                                            autoreconnect=True, robust_parsing=True)
        self.sysid, self.compid = sysid, compid
        self.target_sys, self.target_comp = target
        self.rates = RateMeter(window_s)
        self.seq = SeqLoss()
        self.reboot = RebootDetector()
        self.rtt = RttStats()
        self.last_hb = None             # last HEARTBEAT message from the vehicle autopilot
        self.last_hb_t: Optional[float] = None
        self.latest: Dict[str, object] = {}
        self.latest_t: Dict[str, float] = {}     # when each `latest` message arrived (clock)
        self.statustext: List[Tuple[float, int, str]] = []
        self.others: Dict[Tuple[int, int], Tuple[int, float]] = {}   # other senders: (type, last seen)
        self._next_hb = 0.0
        self._ts_sent: Dict[int, float] = {}
        self.bad_data = 0
        self.reboots_seen = 0

    # ------------------------------------------------------------------ receive
    def _from_vehicle(self, msg) -> bool:
        return msg.get_srcSystem() == self.target_sys and msg.get_srcComponent() == self.target_comp

    def handle(self, msg, now: float):
        t = msg.get_type()
        if t == 'BAD_DATA':
            self.bad_data += 1
            return
        src = (msg.get_srcSystem(), msg.get_srcComponent())
        if not self._from_vehicle(msg):
            if t == 'HEARTBEAT':
                self.others[src] = (int(msg.type), now)
            return
        self.seq.add(src[0], src[1], msg.get_seq())
        self.rates.add(t, now)
        self.latest[t] = msg
        self.latest_t[t] = now
        if t == 'HEARTBEAT':
            self.last_hb, self.last_hb_t = msg, now
        elif t == 'SYSTEM_TIME':
            if self.reboot.update(int(msg.time_boot_ms)):
                self.reboots_seen += 1
        elif t == 'STATUSTEXT':
            self.statustext.append((now, int(msg.severity), str(msg.text)))
        elif t == 'TIMESYNC' and msg.tc1 != 0:
            sent = self._ts_sent.pop(int(msg.ts1), None)
            if sent is not None:
                self.rtt.add((now - sent) * 1000.0)

    def recv(self, timeout: float = 0.05):
        msg = self.m.recv_match(blocking=True, timeout=timeout)
        if msg is not None:
            self.handle(msg, self.clock())
        return msg

    def pump(self, seconds: float, every: Optional[Callable[[float], None]] = None,
             until: Optional[Callable[[], bool]] = None, heartbeat: bool = True) -> bool:
        """Receive for `seconds`; call every(now) each loop; stop early when until() is true."""
        end = self.clock() + seconds
        while True:
            now = self.clock()
            if heartbeat and now >= self._next_hb:
                self.send_heartbeat()
                self._next_hb = now + 1.0
            if every:
                every(now)
            if until and until():
                return True
            if now >= end:
                return False
            self.recv(min(0.02, max(0.0, end - now)))

    # ------------------------------------------------------------------ send
    def send_heartbeat(self):
        self.m.mav.heartbeat_send(ids.MAV_TYPE_ONBOARD_CONTROLLER, 8, 0, 0, 4)   # MAV_AUTOPILOT_INVALID, ACTIVE

    def send_timesync(self):
        ts1 = int(time.time() * 1e9) & 0x7FFFFFFFFFFFFFFF
        self._ts_sent[ts1] = self.clock()
        if len(self._ts_sent) > 200:
            for k in sorted(self._ts_sent)[:100]:
                self._ts_sent.pop(k, None)
        self.m.mav.timesync_send(0, ts1)

    def wait_heartbeat(self, timeout: float) -> bool:
        return self.pump(timeout, until=lambda: self.last_hb is not None)

    def command(self, cmd: int, params: Iterable[float], timeout: float = 1.5, retries: int = 3) -> Optional[int]:
        p = [float(x) for x in params]
        p += [0.0] * (7 - len(p))
        for attempt in range(retries):
            self.latest.pop('COMMAND_ACK', None)
            self.m.mav.command_long_send(self.target_sys, self.target_comp, cmd, attempt, *p[:7])
            got = []

            def done():
                a = self.latest.get('COMMAND_ACK')
                if a is not None and int(a.command) == cmd:
                    got.append(int(a.result))
                    return True
                return False
            if self.pump(timeout, until=done):
                return got[0]
        return None

    def request_message(self, msg_id: int, timeout: float = 2.0):
        cls = mavutil.mavlink.mavlink_map.get(msg_id)
        name = cls.msgname if cls is not None else None
        if name:
            self.latest.pop(name, None)
        self.command(ids.MAV_CMD_REQUEST_MESSAGE, [msg_id], timeout=timeout, retries=2)
        if name:
            self.pump(timeout, until=lambda: name in self.latest)
            return self.latest.get(name)
        return None

    def set_interval(self, msg_id: int, rate_hz: float) -> Optional[int]:
        interval_us = -1 if rate_hz <= 0 else int(round(1e6 / rate_hz))
        return self.command(ids.MAV_CMD_SET_MESSAGE_INTERVAL, [msg_id, interval_us])

    # ------------------------------------------------------------------ parameters
    def get_params(self, names: List[str], rounds: int = 3, round_s: float = 1.2) -> Tuple[Dict[str, float], List[str]]:
        """Read parameters by name. Returns (values, refused): `refused` are names the
        firmware answered PARAM_ERROR for (4.7+: does not exist); others missing = no answer."""
        values: Dict[str, float] = {}
        refused: List[str] = []
        pending = list(dict.fromkeys(names))
        for _ in range(rounds):
            if not pending:
                break
            want = set(pending)
            for i, n in enumerate(pending):
                self.m.mav.param_request_read_send(self.target_sys, self.target_comp, n.encode(), -1)
                if i % 8 == 7:
                    self._drain_params(values, refused, 0.03)
            end = self.clock() + round_s
            while self.clock() < end and not want.issubset(set(values) | set(refused)):
                self._drain_params(values, refused, 0.05)
            pending = [n for n in pending if n not in values and n not in refused]
        return values, refused

    def _drain_params(self, values, refused, seconds):
        end = self.clock() + seconds
        while self.clock() < end:
            msg = self.m.recv_match(blocking=True, timeout=0.01)
            if msg is None:
                continue
            self.handle(msg, self.clock())
            t = msg.get_type()
            if not self._from_vehicle(msg):
                continue
            if t == 'PARAM_VALUE':
                values[str(msg.param_id).rstrip('\x00')] = float(msg.param_value)
            elif t == 'PARAM_ERROR':
                refused.append(str(msg.param_id).rstrip('\x00'))

    def set_param(self, name: str, value: float, retries: int = 3) -> Optional[float]:
        for _ in range(retries):
            self.m.mav.param_set_send(self.target_sys, self.target_comp, name.encode(), float(value), 9)
            got: Dict[str, float] = {}
            self._drain_params(got, [], 0.6)
            if name in got and abs(got[name] - float(value)) <= 1e-4 * max(1.0, abs(float(value))):
                return got[name]
        vals, _ = self.get_params([name], rounds=1)
        return vals.get(name)

    def override(self, values: List[int]):
        self.m.mav.rc_channels_override_send(self.target_sys, self.target_comp, *values[:18])

    def close(self):
        try:
            self.m.close()
        except Exception:
            pass
