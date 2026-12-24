"""Actuator gate (T-203), ROS-free: may the Jetson drive, and as which RC values.

The only path from a controller to the thrusters. Two layers, and this is the upper one:

1. On the Pixhawk, `control_switch.lua` decides who may drive (channel 6), stops the motors
   (HOLD) whenever the Jetson side is silent, and holds even if this program crashes.
2. Here: engage only on a deliberate act and only when everything is right, pass on fresh,
   finite, single-source commands, send neutral otherwise, and let go for good (latch) on a
   takeover, a disarm, a mode change or a lost link.

States: IDLE (sends nothing) -> ENGAGING (neutral, so that the Pixhawk's script sees the Jetson
and sets MANUAL) -> ENGAGED (commands pass). Everything that ends it goes to IDLE and stays
there until somebody engages again: the pilot moving channel 6 from low to high, or the engage
service. A task that was running before never resumes by itself: engaging waits until nobody
commands motion.

Time is passed in (monotonic seconds); nothing here reads a clock.
"""
from __future__ import annotations

import dataclasses
import math
from typing import Dict, List, Optional, Sequence, Tuple

from asv_common import vehicle as mapping

from .omnix import to_ardupilot

IDLE, ENGAGING, ENGAGED = range(3)
STATE_NAMES = ('IDLE', 'ENGAGING', 'ENGAGED')

# "SWITCH" from control_switch.lua (+10 in practice mode)
SW_UNKNOWN, SW_LOCKED, SW_PILOT_WAITING, SW_PILOT, SW_SILENT, SW_DRIVING, SW_REFUSED = range(-1, 6)

NOCHANGE = 65535              # OverrideRCIn: leave this channel alone
N_CHANNELS = 18


@dataclasses.dataclass(frozen=True)
class Axis:
    """One RC channel as ArduPilot reads it (RCn_MIN/TRIM/MAX/DZ, RCn_REVERSED)."""
    channel: int
    min: int
    trim: int
    max: int
    dz: int = 0
    reversed: bool = False      # RCn_REVERSED 1: ArduPilot turns overrides round too, so we send -x

    def __post_init__(self):
        if not 1 <= self.channel <= 8:
            raise ValueError(f'RC channel {self.channel}: must be 1..8')
        if not 800 < self.min < self.trim - self.dz or not self.trim + self.dz < self.max < 2200:
            raise ValueError(f'RC{self.channel}: need 800 < min < trim-dz and trim+dz < max < 2200, got '
                             f'{self.min}/{self.trim}/{self.max} dz {self.dz} (a throttle trimmed at its '
                             'bottom makes "stop" drive forward)')

    def pwm(self, x: float) -> int:
        """-1..1 -> microseconds, the exact inverse of ArduPilot's scaling (the dead zone around
        the trim is skipped, so a small command is not swallowed)."""
        if abs(x) < 1e-3:
            return self.trim
        if self.reversed:
            x = -x
        if x > 0:
            lo = self.trim + self.dz
            return int(round(lo + min(x, 1.0) * (self.max - lo)))
        hi = self.trim - self.dz
        return int(round(hi + max(x, -1.0) * (hi - self.min)))


@dataclasses.dataclass(frozen=True)
class Vehicle:
    steering: Axis
    throttle: Axis
    lateral: Axis
    takeover_channel: int = 6

    def __post_init__(self):
        ch = [self.steering.channel, self.throttle.channel, self.lateral.channel, self.takeover_channel]
        if len(set(ch)) != 4:
            raise ValueError(f'steering, throttle, lateral and takeover need four different channels, got {ch}')

    @classmethod
    def from_mapping(cls, cfg: 'mapping.VehicleConfig') -> 'Vehicle':
        """From the vehicle mapping (asv_common.vehicle, T-414): channels and reversal as the
        console's Vehicle view set them, calibration as read back from the Pixhawk."""
        ax = {}
        for k in ('steering', 'throttle', 'lateral'):
            ch = cfg.rc.get(k)
            if ch is None or not ch.channel:
                raise ValueError(f'the vehicle mapping has no {k} channel')
            cal = cfg.rc_calibration.get(ch.channel)
            if cal is None:
                raise ValueError(f'no radio calibration for RC{ch.channel} ({k}) in the vehicle mapping: '
                                 'Read and Apply in the console Vehicle view (it reads RCn_MIN/TRIM/MAX/DZ back)')
            ax[k] = Axis(ch.channel, int(cal.min), int(cal.trim), int(cal.max), int(cal.dz), bool(ch.reversed))
        take = cfg.rc.get('takeover')
        if take is None or not take.channel:
            raise ValueError('the vehicle mapping has no takeover channel (RCn_OPTION 46)')
        return cls(takeover_channel=int(take.channel), **ax)

    @classmethod
    def from_dict(cls, d: dict) -> 'Vehicle':
        """From the text of a vehicle file (config/boat/vehicle.yaml or the applied active.yaml)."""
        cfg, problems = mapping.from_dict(d)
        if cfg is None:
            raise ValueError('vehicle file: ' + '; '.join(problems))
        return cls.from_mapping(cfg)


@dataclasses.dataclass(frozen=True)
class GateConfig:
    command_timeout_s: float = 0.2     # no fresh command for this long: neutral
    state_timeout_s: float = 3.5       # /mavros/state comes at 1 Hz
    rc_timeout_s: float = 2.0
    rc_fresh_s: float = 0.3            # RC data comes at 20 Hz; older: MAVROS may be gone, send neutral
    switch_timeout_s: float = 3.0
    engage_timeout_s: float = 30.0     # e.g. waiting for the pilot to arm
    hold_grace_s: float = 1.5          # the script holds during a short gap and lets us back by itself
    exit_neutral_s: float = 0.3        # neutral before going silent, so the sticks never get a gap
    engage_on_switch: bool = True      # channel 6 moved from low to high = engage
    require_switch_script: bool = True
    limit: float = 1.0                 # clip per axis
    shadow: bool = False               # engage, but always send neutral
    quiet: float = 0.02                # a command below this on every axis is "not moving the boat"


@dataclasses.dataclass
class Command:
    t: float
    axes: Tuple[float, float, float]   # surge, sway, yaw in our convention
    shadow: bool


@dataclasses.dataclass
class Output:
    state: int
    reason: str
    pwm: Optional[Tuple[int, int, int]]           # steering, throttle, lateral; None = send nothing
    axes: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    neutral: bool = True
    source: str = ''
    event: Optional[Tuple[str, str]] = None       # (kind, message) when the state changed

    @property
    def engaged(self) -> bool:
        return self.state == ENGAGED


class ActuatorGate:

    def __init__(self, vehicle: Vehicle, cfg: GateConfig = GateConfig()):
        self.v, self.cfg = vehicle, cfg
        self.state, self.reason = IDLE, 'not engaged yet'
        self.since = 0.0
        self._cmds: Dict[str, Command] = {}
        self._link: Tuple[float, bool, bool, str] = (-math.inf, False, False, '')   # t, connected, armed, mode
        self._rc_t = -math.inf
        self._pos: Optional[str] = None                  # debounced channel 6: low | high
        self._raw: Tuple[Optional[str], int] = (None, 0)
        self._script: Tuple[float, int, bool] = (-math.inf, SW_UNKNOWN, False)
        self._stop: Optional[str] = None                 # supervisor says STOP
        self.rivals = 0                                  # other writers of /mavros/rc/override
        self._hold_since: Optional[float] = None
        self._exit_until = -math.inf
        self._event: Optional[Tuple[str, str]] = None

    # ------------------------------------------------------------------ inputs
    def on_command(self, t: float, surge: float, sway: float, yaw: float, source: str = '',
                   shadow: bool = False, age_s: float = 0.0) -> None:
        self._cmds[source] = Command(t - max(0.0, age_s), (surge, sway, yaw), shadow)

    def on_state(self, t: float, connected: bool, armed: bool, mode: str) -> None:
        self._link = (t, connected, armed, mode)
        self._watch_hold(t)

    def on_switch(self, t: float, value: float) -> None:
        v = int(round(value))
        self._script = (t, v % 10, v >= 10)
        self._watch_hold(t)

    def on_supervisor(self, stop: bool, reason: str = '') -> None:
        self._stop = (reason or 'supervisor STOP') if stop else None

    def on_rc(self, t: float, channels: Sequence[int]) -> None:
        self._rc_t = t
        i = self.v.takeover_channel - 1
        pwm = channels[i] if i < len(channels) else 0
        p = None if not 800 < pwm < 2200 else 'low' if pwm < 1200 else 'high' if pwm > 1800 else 'middle'
        n = self._raw[1] + 1 if p == self._raw[0] else 1
        self._raw = (p, n)
        if p in ('low', 'high') and n >= 2 and p != self._pos:
            was, self._pos = self._pos, p
            if p == 'high' and was == 'low' and self.cfg.engage_on_switch:
                self.engage(t, f'channel {self.v.takeover_channel} set high')

    def set_vehicle(self, t: float, vehicle: Vehicle) -> Tuple[bool, str]:
        """A new mapping (the console's Vehicle view applied one). Only while IDLE: never under a
        boat that is being driven. A new takeover channel forgets the old one's position."""
        if self.state != IDLE:
            return False, 'not while %s: the new mapping waits until the gate is idle' % STATE_NAMES[self.state]
        if vehicle.takeover_channel != self.v.takeover_channel:
            self._pos, self._raw = None, (None, 0)
        self.v = vehicle
        return True, 'mapping in use: steering RC%d, throttle RC%d, sideways RC%d, takeover RC%d' % (
            vehicle.steering.channel, vehicle.throttle.channel, vehicle.lateral.channel, vehicle.takeover_channel)

    def engage(self, t: float, why: str = 'requested') -> Tuple[bool, str]:
        if self.state != IDLE:
            return True, STATE_NAMES[self.state].lower() + ' already'
        hard = self._hard_blocker(t)
        if hard:
            self.reason = f'engage refused: {hard}'
            self._event = ('gate.refused', self.reason)
            return False, self.reason
        self._go(t, ENGAGING, why)
        return True, f'engaging ({why})'

    def disengage(self, t: float, why: str = 'requested') -> None:
        if self.state != IDLE:
            self._leave(t, why)

    # ------------------------------------------------------------------ decisions
    @property
    def practice(self) -> bool:
        return self._script[2]

    def switch_state(self, t: float) -> int:
        return self._script[1] if t - self._script[0] <= self.cfg.switch_timeout_s else SW_UNKNOWN

    def _watch_hold(self, t: float) -> None:
        holding = self._link[3] == 'HOLD' or self._script[1] == SW_SILENT
        self._hold_since = (self._hold_since if self._hold_since is not None else t) if holding else None

    def _hard_blocker(self, t: float) -> Optional[str]:
        """Reasons that end it at once, in any state."""
        lt, connected, _, _ = self._link
        if not connected or t - lt > self.cfg.state_timeout_s:
            return 'no link to the Pixhawk (is MAVROS running?)'
        if self._pos == 'low':
            return f'the pilot has the boat (channel {self.v.takeover_channel} low)'
        if self._stop:
            return self._stop
        if self.rivals:
            return 'another program also writes /mavros/rc/override (a second gate?): stop it'
        if self.cfg.require_switch_script and self.switch_state(t) == SW_UNKNOWN:
            return 'the control switch script on the Pixhawk is silent (ros2 run pixhawk_tools control_switch status)'
        if self.cfg.require_switch_script and self.switch_state(t) == SW_REFUSED:
            return 'the control switch script refuses: PILOT_STEER_TYPE must be 3'
        return None

    def _waiting_for(self, t: float) -> Optional[str]:
        """ENGAGING: what is still missing."""
        _, _, armed, mode = self._link
        if self._commanding(t):
            return f'{self._commanding(t)} is already commanding motion: waiting for it to stop'
        sw = self.switch_state(t)
        if self.cfg.require_switch_script and sw != SW_DRIVING:
            return {SW_LOCKED: 'the transmitter (it is off, and practice mode is off)',
                    SW_PILOT: 'channel 6 to be high', SW_PILOT_WAITING: 'channel 6 to be high'}.get(
                        sw, 'the Pixhawk to accept the Jetson')
        if mode != 'MANUAL':
            return f'mode MANUAL (now {mode or "unknown"})'
        if not armed:
            return 'the boat to be armed'
        return None

    def _lost(self, t: float) -> Optional[str]:
        """ENGAGED: what ends it, besides the hard blockers."""
        _, _, armed, mode = self._link
        if not armed:
            return 'the boat was disarmed'
        if mode not in ('MANUAL', 'HOLD'):
            return f'the mode changed to {mode}'
        if self._hold_since is not None and t - self._hold_since > self.cfg.hold_grace_s:
            return 'the Pixhawk is holding (mode HOLD)'
        if t - self._rc_t > self.cfg.rc_timeout_s:
            return 'no RC data from the Pixhawk: the takeover switch cannot be seen'
        if self.cfg.require_switch_script and self.switch_state(t) in (SW_LOCKED, SW_PILOT, SW_PILOT_WAITING):
            return 'the Pixhawk gave the boat to the pilot'
        return None

    def _fresh(self, t: float) -> List[Tuple[str, Command]]:
        self._cmds = {s: c for s, c in self._cmds.items() if t - c.t < 5.0}
        return [(s, c) for s, c in self._cmds.items()
                if t - c.t <= self.cfg.command_timeout_s and not c.shadow]

    def _commanding(self, t: float) -> str:
        return next((s or 'a program' for s, c in self._fresh(t)
                     if not all(abs(a) <= self.cfg.quiet for a in c.axes)), '')

    def _select(self, t: float) -> Tuple[Tuple[float, float, float], str, str]:
        """(axes, source, why neutral)."""
        zero = (0.0, 0.0, 0.0)
        if self.cfg.shadow:
            return zero, '', 'gate in shadow mode'
        if self._link[3] != 'MANUAL' or self._hold_since is not None:
            return zero, '', 'the Pixhawk is holding'
        if t - self._rc_t > self.cfg.rc_fresh_s:
            # A MAVROS that crashed and restarted was handed commands queued for its predecessor, and
            # the thrusters moved again for 0.5 s (SITL). What is left in a queue must be neutral.
            return zero, '', 'no fresh data from the Pixhawk'
        f = self._fresh(t)
        if len(f) > 1:
            return zero, '', 'two programs command at once: ' + ', '.join(sorted(s or '?' for s, _ in f))
        if not f:
            shadow = any(c.shadow and t - c.t <= self.cfg.command_timeout_s for c in self._cmds.values())
            return zero, '', 'the controller is in shadow mode' if shadow else 'no command'
        src, c = f[0]
        if not all(math.isfinite(a) for a in c.axes):
            return zero, src, f'{src or "a program"} sent a number that is not finite'
        lim = self.cfg.limit
        return tuple(max(-lim, min(lim, a)) for a in c.axes), src, ''

    # ------------------------------------------------------------------ transitions
    def _go(self, t: float, state: int, reason: str) -> None:
        self.state, self.reason, self.since = state, reason, t
        self._event = (('gate.idle', 'gate.engaging', 'gate.engaged')[state], reason)

    def _leave(self, t: float, why: str) -> None:
        self._exit_until = t + self.cfg.exit_neutral_s
        self._go(t, IDLE, why)

    def step(self, t: float) -> Output:
        if self.state != IDLE:
            why = self._hard_blocker(t) or (self._lost(t) if self.state == ENGAGED else None)
            if why:
                self._leave(t, why)
        if self.state == ENGAGING:
            wait = self._waiting_for(t)
            if wait is None:
                self._go(t, ENGAGED, 'the Jetson drives')
            elif t - self.since > self.cfg.engage_timeout_s:
                self._leave(t, f'gave up after {self.cfg.engage_timeout_s:.0f} s waiting for {wait}')
            else:
                self.reason = f'waiting for {wait}'
        axes, src, why_neutral = (0.0, 0.0, 0.0), '', ''
        if self.state == ENGAGED:
            axes, src, why_neutral = self._select(t)
            self.reason = (f'engaged, neutral: {why_neutral}' if why_neutral
                           else f'engaged, following {src or "a program"}')
        ev, self._event = self._event, None
        if self.state == IDLE and t >= self._exit_until:
            return Output(IDLE, self.reason, None, event=ev)
        throttle, steering, lateral = to_ardupilot(*axes)
        pwm = (self.v.steering.pwm(steering), self.v.throttle.pwm(throttle), self.v.lateral.pwm(lateral))
        return Output(self.state, self.reason, pwm, axes, axes == (0.0, 0.0, 0.0), src, ev)

    def channels(self, pwm: Tuple[int, int, int]) -> List[int]:
        """18 OverrideRCIn channels: our three axes, everything else untouched."""
        out = [NOCHANGE] * N_CHANNELS
        for ax, v in zip((self.v.steering, self.v.throttle, self.v.lateral), pwm):
            out[ax.channel - 1] = v
        return out
