"""The vehicle mapping (T-414, D-027): which Pixhawk output drives each thruster and which RC
channel is which control. One file, written only by the console's Vehicle panel.

Why: the motor numbering and channel mixing were mixed up before and the boat navigated
wrongly (Apon, 2026-12-25). Every program that needs the mapping reads it from here (the
actuator gate, the Pixhawk monitor, the probe, the simulators), and only the panel writes it
and the matching ArduPilot parameters.

Three layers, all ROS-free (standard library + PyYAML):

1. Frame facts that wiring cannot change. In ArduPilot's OmniX mixer a motor number IS a corner
   (front right must be Motor 1, or the mixer pushes it the wrong way), so a thruster's number
   follows from where it sits; what the panel sets is which output drives it and its direction.
2. The configuration: thrusters by corner (output, direction, the team's own label, when a spin
   test last confirmed it), the RC functions (channel, stick reversal), the thrusters' PWM range,
   and the RC calibration read from the Pixhawk. Load, save, validate, fingerprint.
3. ArduPilot: the parameters a configuration means (`plan`), the reverse (`from_params`), the
   stick and servo arithmetic of RC_Channel / SRV_Channel, a model of what the Pixhawk outputs
   (`predict_outputs`, used by the simulators and the panel's live check), the spin-test solver
   (`solve`) and the RC channel detector (`Detector`).

ArduPilot facts below are from the Rover-4.7.3 source (file names given) and, where marked
[SITL], checked on ArduPilot SITL.
"""
from __future__ import annotations

import copy
import hashlib
import json
import os
import tempfile
import time
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Tuple

import yaml

# ============================================================================ 1. frame facts
CORNERS = ('front_right', 'rear_right', 'rear_left', 'front_left')
CORNER_TEXT = {'front_right': 'front right', 'rear_right': 'rear right',
               'rear_left': 'rear left', 'front_left': 'front left'}

# corner -> (ArduPilot motor number, throttle factor, steering factor, lateral factor)
# AP_MotorsUGV.cpp setup_omni(), FRAME_TYPE_OMNIX, add_omni_motor(0..3) [SITL, Rover 4.7.3].
# ArduPilot's convention: throttle forward +, steering turn right (clockwise) +, lateral go right +.
# A motor's positive push therefore points: front right and rear left forward-left, rear right
# and front left forward-right (the panel draws these arrows: other mounting angles cannot be
# fixed by wiring).
OMNIX_MOTORS: Dict[str, Tuple[int, int, int, int]] = {
    'front_right': (1, +1, -1, -1),
    'rear_right': (2, +1, -1, +1),
    'rear_left': (3, +1, +1, -1),
    'front_left': (4, +1, +1, +1),
}
MOTOR_OF = {c: m[0] for c, m in OMNIX_MOTORS.items()}
CORNER_OF_MOTOR = {m: c for c, m in MOTOR_OF.items()}
SERVO_FUNCTION_MOTOR1 = 33                    # SRV_Channel k_motor1; Motor N = 32 + N
MOTOR_FUNCTIONS = tuple(range(33, 41))        # Motor1..8: only 1-4 exist in OmniX
DRIVE_FUNCTIONS = {26: 'GroundSteering', 70: 'Throttle', 73: 'ThrottleLeft', 74: 'ThrottleRight'}
# Parameters the mapping fixes whatever the wiring: (value, why). [SITL, Rover 4.7.3]
FIXED: Dict[str, Tuple[float, str]] = {
    'FRAME_CLASS': (2, 'boat'),
    'FRAME_TYPE': (2, 'OmniX mixer (AP_MotorsUGV.h frame_type)'),
    # Mode::get_pilot_input: types 0 and 2 REVERSE steering while the throttle is negative, so a
    # Jetson command "astern while turning right" would turn left. 3 keeps turn = rotation.
    'PILOT_STEER_TYPE': (3, 'turning keeps its direction when going astern (0 reverses it)'),
    'MANUAL_STR_EXPO': (0, 'steering linear: the Jetson\'s turn commands mean what they say'),
}
FRAME = {k: int(FIXED[k][0]) for k in ('FRAME_CLASS', 'FRAME_TYPE')}


def motor_function(corner: str) -> int:
    return SERVO_FUNCTION_MOTOR1 - 1 + MOTOR_OF[corner]


def omni_mix(throttle: float, steering: float, lateral: float) -> Dict[str, float]:
    """AP_MotorsUGV::output_omni: per motor the sum of input x factor; if one exceeds 1 every
    motor is scaled down by the same factor. Inputs and outputs -1..1, per corner."""
    out = {c: t * throttle + s * steering + lt * lateral for c, (_, t, s, lt) in OMNIX_MOTORS.items()}
    peak = max(abs(v) for v in out.values())
    if peak > 1.0:
        out = {c: v / peak for c, v in out.items()}
    return out


# RC functions. Rover's roles (Rover/radio.cpp set_control_channels): steering is the ROLL
# channel, throttle the THROTTLE channel, lateral the YAW channel. "RCMAP_YAW = sideways" is the
# naming trap behind wrong turns, so the panel names functions by what they do.
STICKS = ('steering', 'throttle', 'lateral')
SWITCHES = ('mode', 'takeover', 'arm')
RC_FUNCTIONS = STICKS + SWITCHES
RCMAP = {'steering': 'RCMAP_ROLL', 'throttle': 'RCMAP_THROTTLE', 'lateral': 'RCMAP_YAW'}
RC_OPTION = {'takeover': 46, 'arm': 153}      # RC Override Enable (C-002), ArmDisarm
RC_TITLE = {'steering': 'Turn (yaw)', 'throttle': 'Forward / back', 'lateral': 'Sideways',
            'mode': 'Mode switch', 'takeover': 'Takeover switch', 'arm': 'Arm switch'}
RC_ARDUPILOT = {'steering': 'RCMAP_ROLL', 'throttle': 'RCMAP_THROTTLE', 'lateral': 'RCMAP_YAW',
                'mode': 'MODE_CH', 'takeover': 'RCn_OPTION 46', 'arm': 'RCn_OPTION 153'}
NUM_RC = 16
NUM_OUT = 16
# RC_Channel.h AUX_SWITCH_PWM_TRIGGER_LOW/HIGH; RC_MIN/MAX_LIMIT_PWM
SWITCH_LOW, SWITCH_HIGH = 1200, 1800
RC_VALID = (800, 2200)


def switch_position(pwm: Optional[int]) -> str:
    """RC_Channel::read_3pos_switch, not reversed (control_switch.lua reads raw PWM the same way)."""
    if pwm is None or pwm <= RC_VALID[0] or pwm >= RC_VALID[1]:
        return 'UNKNOWN'
    if pwm < SWITCH_LOW:
        return 'LOW'
    if pwm > SWITCH_HIGH:
        return 'HIGH'
    return 'MIDDLE'


SWITCH_MEANING = {
    'takeover': {'LOW': 'PILOT side (sticks)', 'MIDDLE': 'no change (middle)', 'HIGH': 'JETSON side'},
    'arm': {'LOW': 'DISARM', 'MIDDLE': 'no change (middle)', 'HIGH': 'ARM'},
}


def mode_slot(pwm: Optional[int]) -> Optional[int]:
    """RC_Channel::read_mode_switch bands: 1..6 (MODE1..MODE6)."""
    if pwm is None or pwm <= 900:
        return None
    for i, top in enumerate((1230, 1360, 1490, 1620, 1749), start=1):
        if pwm < top:
            return i
    return 6


# ============================================================================ 2. configuration
SOURCES = ('MEASURED', 'TEAM', 'SPEC', 'GUESS')


@dataclass
class Thruster:
    output: int                 # Pixhawk output (SERVOn), 1..16
    reversed: bool = False      # SERVOn_REVERSED
    label: str = ''             # the team's own name for it, e.g. the number painted on it
    verified: str = ''          # what the last spin test that confirmed it said; '' = not yet


@dataclass
class Channel:
    channel: int                # RC input channel, 1..16; 0 = none (mode and arm only)
    reversed: bool = False      # sticks only (RCn_REVERSED); switches: on the transmitter


@dataclass
class PwmRange:
    min: int = 1100
    trim: int = 1500
    max: int = 1900
    source: str = 'GUESS'
    note: str = ''


@dataclass
class Calibration:
    """One RC channel as calibrated on the Pixhawk (radio calibration). Read, never written."""
    min: int = 1100
    trim: int = 1500
    max: int = 1900
    dz: int = 0


@dataclass
class VehicleConfig:
    thrusters: Dict[str, Thruster]
    rc: Dict[str, Channel]
    pwm: PwmRange = field(default_factory=PwmRange)
    rc_calibration: Dict[int, Calibration] = field(default_factory=dict)
    name: str = ''
    note: str = ''
    saved: str = ''
    applied: Dict[str, Any] = field(default_factory=dict)   # at, fingerprint, firmware, board, changes

    def copy(self) -> 'VehicleConfig':
        return copy.deepcopy(self)


def builtin_default() -> VehicleConfig:
    """The design mapping (the saved Pixhawk parameters of 2026-12-24, PLAN.md 1.4): outputs 3-6
    drive motors 1-4; FS-i6 mode 2 sticks (ch1 turn, ch3 throttle, ch4 sideways), ch5 arm, ch6
    takeover, mode channel 8. Hull wiring NOT verified."""
    return VehicleConfig(
        thrusters={'front_right': Thruster(3), 'rear_right': Thruster(4),
                   'rear_left': Thruster(5), 'front_left': Thruster(6)},
        rc={'steering': Channel(1), 'throttle': Channel(3), 'lateral': Channel(4),
            'mode': Channel(8), 'takeover': Channel(6), 'arm': Channel(5)},
        pwm=PwmRange(1100, 1500, 1900, 'GUESS', 'T200 thrusters (D-003); Blue Robotics Basic ESC range if those are the ESCs'),
        # MEASURED: the Pixhawk's radio calibration in the parameter file of 2026-12-12, throttle trim
        # corrected to 1500 on 2026-12-24 (it was 1064, the bottom of the stick: the Jetson's "stop"
        # drove forward at 46 %). Every Apply replaces these with what the Pixhawk reads back.
        rc_calibration={1: Calibration(1049, 1499, 1951, 30), 3: Calibration(1064, 1500, 1958, 30),
                        4: Calibration(1053, 1500, 1974, 30)},
        name='default',
        note='Design default: the saved Pixhawk parameters of 24 December (PLAN.md 1.4); RC calibration MEASURED '
             '(parameter file of 12 December, throttle trim 1500 since 24 December). Hull wiring NOT verified: '
             'spin-test each thruster in the console Vehicle view.')


def to_dict(cfg: VehicleConfig) -> Dict[str, Any]:
    return {
        'vehicle': {
            'frame': 'omnix',
            'thrusters': {c: {'output': t.output, 'reversed': bool(t.reversed), 'label': t.label,
                              'verified': t.verified} for c, t in cfg.thrusters.items()},
            'thruster_pwm': {'min': int(cfg.pwm.min), 'trim': int(cfg.pwm.trim), 'max': int(cfg.pwm.max),
                             'source': cfg.pwm.source, 'note': cfg.pwm.note},
            'rc': {f: ({'channel': ch.channel, 'reversed': bool(ch.reversed)} if f in STICKS else {'channel': ch.channel})
                   for f, ch in cfg.rc.items()},
            'rc_calibration': {int(n): {'min': c.min, 'trim': c.trim, 'max': c.max, 'dz': c.dz}
                               for n, c in sorted(cfg.rc_calibration.items())},
        },
        'meta': {'name': cfg.name, 'note': cfg.note, 'saved': cfg.saved, 'applied': dict(cfg.applied)},
    }


def _int(v, what: str, problems: List[str], default: int = 0) -> int:
    try:
        if isinstance(v, bool):
            raise ValueError
        f = float(v)
        if f != int(f):
            raise ValueError
        return int(f)
    except (TypeError, ValueError):
        problems.append(f'{what}: {v!r} is not a whole number')
        return default


def from_dict(d: Dict[str, Any]) -> Tuple[Optional[VehicleConfig], List[str]]:
    """(config, problems). Unknown keys are problems (conventions section 6); a config with
    problems is returned as None."""
    problems: List[str] = []
    if not isinstance(d, dict) or not isinstance(d.get('vehicle'), dict):
        return None, ['no "vehicle:" section']
    v = d['vehicle']
    extra = set(v) - {'frame', 'thrusters', 'thruster_pwm', 'rc', 'rc_calibration'}
    if extra:
        problems.append(f'vehicle: unknown keys {sorted(extra)}')
    if v.get('frame', 'omnix') != 'omnix':
        problems.append(f'vehicle.frame: {v.get("frame")!r}; only omnix (FRAME_CLASS 2, FRAME_TYPE 2) is supported')
    thrusters: Dict[str, Thruster] = {}
    tv = v.get('thrusters') or {}
    if not isinstance(tv, dict):
        tv, _ = {}, problems.append('vehicle.thrusters must be a map of corner -> {output, ...}')
    for c, t in tv.items():
        if c not in CORNERS:
            problems.append(f'vehicle.thrusters: unknown corner {c!r} (use {", ".join(CORNERS)})')
            continue
        if not isinstance(t, dict):
            problems.append(f'vehicle.thrusters.{c}: must be a map')
            continue
        bad = set(t) - {'output', 'reversed', 'label', 'verified'}
        if bad:
            problems.append(f'vehicle.thrusters.{c}: unknown keys {sorted(bad)}')
        thrusters[c] = Thruster(_int(t.get('output'), f'vehicle.thrusters.{c}.output', problems),
                                bool(t.get('reversed', False)), str(t.get('label') or ''), str(t.get('verified') or ''))
    pv = v.get('thruster_pwm') or {}
    bad = set(pv) - {'min', 'trim', 'max', 'source', 'note'}
    if bad:
        problems.append(f'vehicle.thruster_pwm: unknown keys {sorted(bad)}')
    src = str(pv.get('source', 'GUESS')).upper()
    if src not in SOURCES:
        problems.append(f'vehicle.thruster_pwm.source: {src!r} not in {SOURCES}')
    pwm = PwmRange(_int(pv.get('min', 1100), 'thruster_pwm.min', problems, 1100),
                   _int(pv.get('trim', 1500), 'thruster_pwm.trim', problems, 1500),
                   _int(pv.get('max', 1900), 'thruster_pwm.max', problems, 1900), src, str(pv.get('note') or ''))
    rc: Dict[str, Channel] = {}
    for f, ch in (v.get('rc') or {}).items():
        if f not in RC_FUNCTIONS:
            problems.append(f'vehicle.rc: unknown function {f!r} (use {", ".join(RC_FUNCTIONS)})')
            continue
        if not isinstance(ch, dict):
            ch = {'channel': ch}
        bad = set(ch) - {'channel', 'reversed'}
        if bad:
            problems.append(f'vehicle.rc.{f}: unknown keys {sorted(bad)}')
        rc[f] = Channel(_int(ch.get('channel'), f'vehicle.rc.{f}.channel', problems), bool(ch.get('reversed', False)))
    cal: Dict[int, Calibration] = {}
    for n, c in (v.get('rc_calibration') or {}).items():
        k = _int(n, 'vehicle.rc_calibration channel', problems)
        if not isinstance(c, dict):
            problems.append(f'vehicle.rc_calibration.{n}: must be a map')
            continue
        cal[k] = Calibration(_int(c.get('min', 1100), f'rc_calibration.{n}.min', problems, 1100),
                             _int(c.get('trim', 1500), f'rc_calibration.{n}.trim', problems, 1500),
                             _int(c.get('max', 1900), f'rc_calibration.{n}.max', problems, 1900),
                             _int(c.get('dz', 0), f'rc_calibration.{n}.dz', problems, 0))
    meta = d.get('meta') or {}
    cfg = VehicleConfig(thrusters, rc, pwm, cal, str(meta.get('name') or ''), str(meta.get('note') or ''),
                        str(meta.get('saved') or ''), dict(meta.get('applied') or {}))
    for c in CORNERS:
        if c not in cfg.thrusters:
            problems.append(f'vehicle.thrusters: {CORNER_TEXT[c]} missing')
    for f in RC_FUNCTIONS:
        if f not in cfg.rc:
            problems.append(f'vehicle.rc: {f} missing (mode and arm may be channel 0 = none)')
    return (None if problems else cfg), problems


HEADER = """\
# Vehicle mapping (T-414, D-027): which Pixhawk output drives each thruster, which RC channel
# is which control. Written ONLY by the console's Vehicle panel (Apply writes the same mapping
# to the Pixhawk's parameters and reads it back); every other program reads it.
# In OmniX the motor number is the corner (front right 1, rear right 2, rear left 3, front left
# 4): set which output drives a corner, never a number. Stick reversal is done on the Pixhawk
# (RCn_REVERSED, the gate reverses its overrides the same way); switches are reversed on the
# transmitter. rc_calibration is read from the Pixhawk (radio calibration), never written.
"""


def dump(cfg: VehicleConfig) -> str:
    return HEADER + yaml.safe_dump(to_dict(cfg), sort_keys=False, default_flow_style=None, width=110)


def load(path: str) -> Tuple[Optional[VehicleConfig], List[str]]:
    try:
        with open(path, encoding='utf-8') as f:
            d = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as e:
        return None, [f'{path}: {e}']
    return from_dict(d or {})


def save(cfg: VehicleConfig, path: str) -> None:
    """Atomic: a reader never sees half a file."""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix='.vehicle-', suffix='.yaml', dir=os.path.dirname(os.path.abspath(path)))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(dump(cfg))
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def fingerprint(cfg: VehicleConfig) -> str:
    """Of what reaches the Pixhawk (outputs, directions, PWM range, RC functions): labels,
    verification notes and the calibration snapshot do not change it."""
    key = {'t': {c: [t.output, bool(t.reversed)] for c, t in sorted(cfg.thrusters.items())},
           'p': [cfg.pwm.min, cfg.pwm.trim, cfg.pwm.max],
           'r': {f: [ch.channel, bool(ch.reversed) and f in STICKS] for f, ch in sorted(cfg.rc.items())}}
    return hashlib.sha1(json.dumps(key, sort_keys=True).encode()).hexdigest()[:10]


def thruster_key(cfg: VehicleConfig, corner: str) -> Tuple[int, bool, int, int, int]:
    """What a spin test of `corner` confirms: when this changes, its verification is void."""
    t = cfg.thrusters[corner]
    return (t.output, bool(t.reversed), cfg.pwm.min, cfg.pwm.trim, cfg.pwm.max)


# ---------------------------------------------------------------------------- validation
@dataclass
class Problem:
    level: str        # 'error' (Apply refuses) | 'warn'
    where: str        # 'thrusters.front_right', 'rc.takeover', 'pwm', ...
    text: str


def validate(cfg: VehicleConfig, receiver_channels: int = 0) -> List[Problem]:
    """Every rule the panel and Apply enforce. `receiver_channels`: how many channels the
    receiver reports (RC_CHANNELS chancount), 0 if not known."""
    out: List[Problem] = []
    outputs: Dict[int, str] = {}
    for c in CORNERS:
        t = cfg.thrusters.get(c)
        if t is None:
            out.append(Problem('error', f'thrusters.{c}', f'{CORNER_TEXT[c]}: no output'))
            continue
        if not 1 <= t.output <= NUM_OUT:
            out.append(Problem('error', f'thrusters.{c}', f'{CORNER_TEXT[c]}: output {t.output} is not 1-{NUM_OUT}'))
            continue
        if t.output in outputs:
            out.append(Problem('error', f'thrusters.{c}',
                               f'output {t.output} drives both {CORNER_TEXT[outputs[t.output]]} and {CORNER_TEXT[c]}'))
        outputs[t.output] = c
    p = cfg.pwm
    if not (800 <= p.min < p.trim < p.max <= 2200):
        out.append(Problem('error', 'pwm', f'thruster PWM must be 800 <= min < trim < max <= 2200 (got {p.min}/{p.trim}/{p.max})'))
    elif abs((p.max - p.trim) - (p.trim - p.min)) > 20:
        out.append(Problem('warn', 'pwm', f'thruster stop {p.trim} is not centred between {p.min} and {p.max}: '
                                          'forward and reverse get different gains'))
    used: Dict[int, str] = {}
    for f in RC_FUNCTIONS:
        ch = cfg.rc.get(f)
        if ch is None:
            out.append(Problem('error', f'rc.{f}', f'{RC_TITLE[f]}: missing'))
            continue
        n = ch.channel
        if n == 0:
            if f == 'mode':
                continue
            if f == 'arm':
                out.append(Problem('warn', 'rc.arm', 'no arm switch: arm and disarm from the transmitter sticks or a GCS'))
                continue
            out.append(Problem('error', f'rc.{f}', f'{RC_TITLE[f]}: needs a channel'
                               + (' (C-002: the transmitter must be able to cut the Jetson off)' if f == 'takeover' else '')))
            continue
        if not 1 <= n <= NUM_RC:
            out.append(Problem('error', f'rc.{f}', f'{RC_TITLE[f]}: channel {n} is not 1-{NUM_RC}'))
            continue
        if f == 'mode' and n >= NUM_RC:
            out.append(Problem('error', 'rc.mode', 'ArduPilot ignores a mode switch on channel 16 (RC_Channels::flight_mode_channel)'))
        if n in used:
            out.append(Problem('error', f'rc.{f}', f'channel {n} is both {RC_TITLE[used[n]]} and {RC_TITLE[f]}'))
        used[n] = f
        if ch.reversed and f in SWITCHES:
            out.append(Problem('error', f'rc.{f}', f'{RC_TITLE[f]}: reverse switches on the transmitter, not on the Pixhawk '
                                                   '(control_switch.lua reads the raw PWM)'))
        if receiver_channels and n > receiver_channels:
            out.append(Problem('warn', f'rc.{f}', f'{RC_TITLE[f]}: channel {n}, but the receiver sends {receiver_channels} channels'))
    for f in STICKS:
        ch = cfg.rc.get(f)
        c = cfg.rc_calibration.get(ch.channel) if ch else None
        if c is None:
            continue
        if not (c.min < c.trim < c.max):
            out.append(Problem('error', f'rc.{f}', f'{RC_TITLE[f]}: channel {ch.channel} calibration {c.min}/{c.trim}/{c.max} '
                                                   'is not min < trim < max: redo the radio calibration'))
        elif f == 'throttle' and abs(c.trim - (c.min + c.max) / 2) > max(c.dz, 30):
            out.append(Problem('warn', 'rc.throttle',
                               f'throttle trim {c.trim} is not the middle of {c.min}-{c.max}: ArduPilot takes the trim as stop, '
                               'so the stick reads forward from there (PLAN.md 1.4: radio calibration put it at the bottom)'))
    return out


def errors(problems: Iterable[Problem]) -> List[Problem]:
    return [p for p in problems if p.level == 'error']


# ============================================================================ 3. ArduPilot
def params_to_read(cfg: Optional[VehicleConfig] = None, values: Optional[Dict[str, float]] = None) -> List[str]:
    """First pass: functions, options, maps. Second pass (pass `values` from the first): the
    ranges of the outputs and channels that matter."""
    if values is None:
        names = list(FIXED) + ['RCMAP_ROLL', 'RCMAP_PITCH', 'RCMAP_THROTTLE', 'RCMAP_YAW', 'MODE_CH', 'RC_OPTIONS']
        names += ['SERVO%d_FUNCTION' % n for n in range(1, NUM_OUT + 1)]
        names += ['RC%d_OPTION' % n for n in range(1, NUM_RC + 1)]
        names += ['RC%d_REVERSED' % n for n in range(1, NUM_RC + 1)]
        return names
    outs = {n for n in range(1, NUM_OUT + 1) if int(values.get('SERVO%d_FUNCTION' % n, 0) or 0) in MOTOR_FUNCTIONS}
    if cfg:
        outs |= {t.output for t in cfg.thrusters.values() if 1 <= t.output <= NUM_OUT}
    chans = {int(values[k]) for k in ('RCMAP_ROLL', 'RCMAP_THROTTLE', 'RCMAP_YAW') if values.get(k)}
    if cfg:
        chans |= {cfg.rc[f].channel for f in STICKS if f in cfg.rc and 1 <= cfg.rc[f].channel <= NUM_RC}
    names = []
    for n in sorted(outs):
        names += ['SERVO%d_%s' % (n, k) for k in ('REVERSED', 'MIN', 'TRIM', 'MAX')]
    for n in sorted(chans):
        names += ['RC%d_%s' % (n, k) for k in ('MIN', 'TRIM', 'MAX', 'DZ')]
    return names


@dataclass
class Write:
    name: str
    old: Optional[float]
    new: float
    why: str


@dataclass
class Plan:
    writes: List[Write]
    missing: List[str]            # needed but not read
    notes: List[str]              # checks that are not writes (calibration, trim, ...)

    @property
    def matches(self) -> bool:
        return not self.writes and not self.missing

    def changed(self) -> List[str]:
        return [w.name for w in self.writes]


def expected_params(cfg: VehicleConfig, values: Dict[str, float]) -> Dict[str, Tuple[float, str]]:
    """Every parameter the configuration decides -> (value, why). Depends on the Pixhawk's
    current values only to clear things elsewhere (a motor function on another output, a
    second takeover channel)."""
    want: Dict[str, Tuple[float, str]] = {k: (float(v), why) for k, (v, why) in FIXED.items()}
    ours = {}
    for c in CORNERS:
        t = cfg.thrusters[c]
        ours[t.output] = c
        n = t.output
        want['SERVO%d_FUNCTION' % n] = (float(motor_function(c)), f'Motor{MOTOR_OF[c]} = {CORNER_TEXT[c]}')
        want['SERVO%d_REVERSED' % n] = (1.0 if t.reversed else 0.0, f'{CORNER_TEXT[c]} direction')
        want['SERVO%d_MIN' % n] = (float(cfg.pwm.min), 'thruster PWM range')
        want['SERVO%d_TRIM' % n] = (float(cfg.pwm.trim), 'thruster stop')
        want['SERVO%d_MAX' % n] = (float(cfg.pwm.max), 'thruster PWM range')
    for n in range(1, NUM_OUT + 1):
        if n in ours:
            continue
        f = values.get('SERVO%d_FUNCTION' % n)
        if f is not None and (int(f) in MOTOR_FUNCTIONS or int(f) in DRIVE_FUNCTIONS):
            name = 'Motor%d' % (int(f) - 32) if int(f) in MOTOR_FUNCTIONS else DRIVE_FUNCTIONS[int(f)]
            want['SERVO%d_FUNCTION' % n] = (0.0, f'output {n} drove {name}: no thruster is wired there now')
    sticks = {f: cfg.rc[f] for f in STICKS}
    for f, ch in sticks.items():
        want[RCMAP[f]] = (float(ch.channel), RC_TITLE[f])
    taken = {ch.channel for ch in sticks.values()}
    pitch = values.get('RCMAP_PITCH')
    if pitch is not None and int(pitch) in taken:      # Rover drives nothing with it; keep it off our sticks
        free = [n for n in (2, 1, 3, 4) + tuple(range(5, NUM_RC + 1))
                if n not in taken and n not in {cfg.rc[s].channel for s in SWITCHES}]
        if free:
            want['RCMAP_PITCH'] = (float(free[0]), 'unused by Rover; moved off a stick channel')
    want['MODE_CH'] = (float(cfg.rc['mode'].channel), 'mode switch' if cfg.rc['mode'].channel else 'no mode switch')
    sw = {}
    for f in ('takeover', 'arm'):
        n = cfg.rc[f].channel
        if n:
            want['RC%d_OPTION' % n] = (float(RC_OPTION[f]), RC_TITLE[f])
            sw[n] = f
    for n in range(1, NUM_RC + 1):
        if n in sw:
            continue
        key = 'RC%d_OPTION' % n
        opt = values.get(key)
        if n in taken or n == cfg.rc['mode'].channel:
            if opt is not None and int(opt) != 0:
                want[key] = (0.0, f'channel {n} is a control channel: no aux function on it')
        elif opt is not None and int(opt) in RC_OPTION.values():
            want[key] = (0.0, 'a second %s channel' % ('takeover' if int(opt) == 46 else 'arm'))
    for f in RC_FUNCTIONS:
        n = cfg.rc[f].channel
        if n:
            rev = bool(cfg.rc[f].reversed) if f in STICKS else False
            want['RC%d_REVERSED' % n] = (1.0 if rev else 0.0, f'{RC_TITLE[f]} direction' if f in STICKS
                                         else 'switches are reversed on the transmitter')
    return want


def _same(a: float, b: float) -> bool:
    return abs(float(a) - float(b)) <= 1e-4 * max(1.0, abs(float(b)))


def plan(cfg: VehicleConfig, values: Dict[str, float]) -> Plan:
    """What Apply must write so the Pixhawk does what `cfg` says."""
    writes, missing, notes = [], [], []
    for name, (v, why) in expected_params(cfg, values).items():
        cur = values.get(name)
        if cur is None:
            missing.append(name)
        elif not _same(cur, v):
            writes.append(Write(name, float(cur), float(v), why))
    opts = values.get('RC_OPTIONS')
    if opts is not None and int(opts) & (1 << 7):
        notes.append('RC_OPTIONS bit 7 (honour reversed switches) is set: switch positions would differ '
                     'from what control_switch.lua reads')
    for f in STICKS:
        n = cfg.rc[f].channel
        live = calibration_from(values, n)
        snap = cfg.rc_calibration.get(n)
        if live and snap and (live.min, live.trim, live.max, live.dz) != (snap.min, snap.trim, snap.max, snap.dz):
            notes.append(f'channel {n} calibration on the Pixhawk ({live.min}/{live.trim}/{live.max} dz {live.dz}) '
                         f'differs from the saved one ({snap.min}/{snap.trim}/{snap.max} dz {snap.dz}): '
                         'Apply records the Pixhawk\'s')
    return Plan(writes, missing, notes)


def calibration_from(values: Dict[str, float], n: int) -> Optional[Calibration]:
    try:
        return Calibration(int(values['RC%d_MIN' % n]), int(values['RC%d_TRIM' % n]),
                           int(values['RC%d_MAX' % n]), int(values.get('RC%d_DZ' % n, 0) or 0))
    except (KeyError, TypeError, ValueError):
        return None


def with_calibration(cfg: VehicleConfig, values: Dict[str, float]) -> VehicleConfig:
    """A copy with the stick channels' calibration as the Pixhawk has it."""
    out = cfg.copy()
    out.rc_calibration = {}
    for f in STICKS:
        n = cfg.rc[f].channel
        c = calibration_from(values, n)
        if c:
            out.rc_calibration[n] = c
    return out


def from_params(values: Dict[str, float], base: Optional[VehicleConfig] = None) -> Tuple[VehicleConfig, List[str]]:
    """The mapping the Pixhawk has now, as a configuration (the panel's "Take the Pixhawk's").
    Labels come from `base` for corners whose output is unchanged; problems say what does not
    fit a configuration (a motor on two outputs, no takeover channel, ...)."""
    base = base or builtin_default()
    problems: List[str] = []
    found: Dict[str, List[int]] = {c: [] for c in CORNERS}
    for n in range(1, NUM_OUT + 1):
        f = values.get('SERVO%d_FUNCTION' % n)
        if f is None:
            continue
        m = int(f) - 32
        if m in CORNER_OF_MOTOR:
            found[CORNER_OF_MOTOR[m]].append(n)
        elif int(f) in MOTOR_FUNCTIONS:
            problems.append(f'output {n} is Motor{m}: OmniX has motors 1-4 only')
    thrusters = {}
    for c in CORNERS:
        outs = found[c]
        if not outs:
            problems.append(f'no output drives Motor{MOTOR_OF[c]} ({CORNER_TEXT[c]})')
            thrusters[c] = base.thrusters[c] if c in base.thrusters else Thruster(0)
            continue
        if len(outs) > 1:
            problems.append(f'Motor{MOTOR_OF[c]} ({CORNER_TEXT[c]}) is on outputs {", ".join(map(str, outs))}')
        n = outs[0]
        old = base.thrusters.get(c)
        rev = bool(int(values.get('SERVO%d_REVERSED' % n, 0) or 0))
        keep = old is not None and old.output == n and bool(old.reversed) == rev
        thrusters[c] = Thruster(n, rev, old.label if old else '', old.verified if keep else '')
    rc: Dict[str, Channel] = {}
    for f in STICKS:
        n = int(values.get(RCMAP[f], 0) or 0)
        rc[f] = Channel(n, bool(int(values.get('RC%d_REVERSED' % n, 0) or 0)) if n else False)
    rc['mode'] = Channel(int(values.get('MODE_CH', 0) or 0))
    for f in ('takeover', 'arm'):
        chans = [n for n in range(1, NUM_RC + 1) if int(values.get('RC%d_OPTION' % n, 0) or 0) == RC_OPTION[f]]
        if len(chans) > 1:
            problems.append(f'{RC_TITLE[f]} on channels {", ".join(map(str, chans))}')
        if not chans and f == 'takeover':
            problems.append('no takeover channel (RCn_OPTION 46)')
        rc[f] = Channel(chans[0] if chans else 0)
    pwm = base.pwm
    ranges = set()
    for c in CORNERS:
        n = thrusters[c].output
        try:
            ranges.add((int(values['SERVO%d_MIN' % n]), int(values['SERVO%d_TRIM' % n]), int(values['SERVO%d_MAX' % n])))
        except (KeyError, TypeError, ValueError):
            pass
    if len(ranges) > 1:
        problems.append('the four thruster outputs have different PWM ranges: ' + ', '.join('%d/%d/%d' % r for r in sorted(ranges)))
    if ranges:
        lo, tr, hi = sorted(ranges)[0]
        pwm = PwmRange(lo, tr, hi, 'TEAM' if (lo, tr, hi) != (base.pwm.min, base.pwm.trim, base.pwm.max) else base.pwm.source,
                       'read from the Pixhawk' if (lo, tr, hi) != (base.pwm.min, base.pwm.trim, base.pwm.max) else base.pwm.note)
    cfg = VehicleConfig(thrusters, rc, pwm, {}, base.name, base.note)
    if all(rc[f].channel for f in STICKS):
        cfg = with_calibration(cfg, values)
    for k, (v, why) in FIXED.items():
        if k in values and not _same(values[k], v):
            problems.append(f'{k} is {values[k]:g}, needs {v:g} ({why})')
    return cfg, problems


# ---------------------------------------------------------------------------- RC and servo arithmetic
def stick_norm(pwm: Optional[int], cal: Calibration, reversed_: bool = False) -> float:
    """RC_Channel::pwm_to_angle_dz_trim / high_in: -1..1 with the dead zone around trim."""
    if pwm is None or pwm <= 0:
        return 0.0
    hi_t, lo_t = cal.trim + cal.dz, cal.trim - cal.dz
    r = min(max(int(pwm), cal.min), cal.max)
    sign = -1.0 if reversed_ else 1.0
    if r > hi_t and cal.max != hi_t:
        return sign * (r - hi_t) / (cal.max - hi_t)
    if r < lo_t and lo_t != cal.min:
        return sign * (r - lo_t) / (lo_t - cal.min)
    return 0.0


def stick_pwm(norm: float, cal: Calibration, reversed_: bool = False) -> int:
    """The PWM an RC override must carry for ArduPilot to read `norm` (-1..1) on this channel:
    the inverse of stick_norm, reversal included. The actuator gate uses this (T-203)."""
    v = max(-1.0, min(1.0, float(norm)))
    if reversed_:
        v = -v
    if v > 0:
        lo = cal.trim + cal.dz
        return int(round(lo + v * (cal.max - lo)))
    if v < 0:
        hi = cal.trim - cal.dz
        return int(round(hi + v * (hi - cal.min)))
    return int(cal.trim)


def servo_pwm(scaled: float, lo: int, trim: int, hi: int, reversed_: bool = False) -> int:
    """SRV_Channel::pwm_from_angle for an angle-type output of range 1 (Rover sets omni motors
    to angle 100, AP_MotorsUGV::setup_servo_output). `scaled` -1..1."""
    s = -scaled if reversed_ else scaled
    s = max(-1.0, min(1.0, s))
    if s > 0:
        return trim + int(s * (hi - trim))
    return trim - int(-s * (trim - lo))


def _p(values: Dict[str, float], name: str, default: float) -> float:
    v = values.get(name)
    return float(default if v is None else v)


def input_expo(x: float, expo: float) -> float:
    """AP_Math input_expo (MANUAL_STR_EXPO)."""
    x = max(-1.0, min(1.0, x))
    if expo < 0.95:
        return (1 - expo) * x / (1 - expo * abs(x))
    return x


def _trunc(v: float) -> int:
    return int(v)                 # C float -> int16: toward zero


def predict_outputs(values: Dict[str, float], radio_in: List[int], armed: bool,
                    motor_test: Optional[Tuple[int, float]] = None) -> List[int]:
    """What a Rover OmniX Pixhawk in MANUAL puts on outputs 1-16 for these parameters and RC
    inputs (overrides included): each stick through RC_Channel (calibration, dead zone,
    RCn_REVERSED; throttle and lateral in whole percent, steering in 1/4500), Mode::get_pilot_input
    (PILOT_STEER_TYPE 0 or 2 REVERSES steering while the throttle is negative), throttle and
    steering scaled down together when |steering| + |throttle| > 1 (OmniX counts as skid
    steering: lateral is not part of it), MANUAL_STR_EXPO, the OmniX mix, each motor function's outputs through SRV_Channel (range, SERVOn_REVERSED).
    Steady state (no MOT_SLEWRATE). Disarmed: motor outputs at trim. `motor_test` = (motor 1-4,
    percent): that motor alone (Rover/motor_test.cpp). Outputs with no motor function: 0.
    Checked against SITL (test/sitl_vehicle.py)."""
    motors: Dict[int, float] = {}
    if motor_test is not None:
        motors[int(motor_test[0])] = max(-1.0, min(1.0, float(motor_test[1]) / 100.0))
    elif armed:
        def control_in(param, scale):
            n = int(_p(values, param, 0))
            if not 1 <= n <= len(radio_in):
                return 0
            cal = Calibration(int(_p(values, 'RC%d_MIN' % n, 1100)), int(_p(values, 'RC%d_TRIM' % n, 1500)),
                              int(_p(values, 'RC%d_MAX' % n, 1900)), int(_p(values, 'RC%d_DZ' % n, 30)))
            return _trunc(scale * stick_norm(radio_in[n - 1], cal, bool(int(_p(values, 'RC%d_REVERSED' % n, 0)))))
        thr = control_in('RCMAP_THROTTLE', 100)
        steer = control_in('RCMAP_ROLL', 4500)
        lat = control_in('RCMAP_YAW', 100)
        if int(_p(values, 'PILOT_STEER_TYPE', 0)) in (0, 2) and thr < 0:
            steer = -steer
        steer_n, thr_n = max(-1.0, min(1.0, steer / 4500.0)), max(-1.0, min(1.0, thr / 100.0))
        sat = abs(steer_n) + abs(thr_n)          # get_pilot_desired_steering_and_throttle: omni counts as skid steering
        if sat > 1.0:
            steer_n, thr_n = steer_n / sat, thr_n / sat
        steer_n = input_expo(steer_n, _p(values, 'MANUAL_STR_EXPO', 0.0))
        mix = omni_mix(thr_n, steer_n, lat / 100.0)
        motors = {MOTOR_OF[c]: v for c, v in mix.items()}
    omni = int(_p(values, 'FRAME_CLASS', 2)) == 2 and int(_p(values, 'FRAME_TYPE', 2)) == 2
    out = []
    for n in range(1, NUM_OUT + 1):
        f = int(_p(values, 'SERVO%d_FUNCTION' % n, 0))
        m = f - 32
        if not (1 <= m <= 4) or not omni:
            out.append(0)
            continue
        lo, tr, hi = (int(_p(values, 'SERVO%d_%s' % (n, k), d)) for k, d in (('MIN', 1100), ('TRIM', 1500), ('MAX', 1900)))
        out.append(servo_pwm(motors.get(m, 0.0), lo, tr, hi, bool(int(_p(values, 'SERVO%d_REVERSED' % n, 0)))))
    return out


# ---------------------------------------------------------------------------- spin-test solver
@dataclass
class Observation:
    """One spin test: the panel spun Motor{motor} (the corner `tested` in the mapping under test,
    on `output` with `was_reversed`); the operator saw `seen` move (None = nothing moved) and
    the water or air go `push` (+1 toward the stern = the boat pushed forward, -1 toward the
    bow, 0 could not tell)."""
    tested: str
    output: int
    was_reversed: bool
    seen: Optional[str]
    push: int
    pwm: Optional[int] = None     # what the output carried (SERVO_OUTPUT_RAW), for the record
    t: float = 0.0


@dataclass
class Solution:
    thrusters: Dict[str, Thruster]          # corners placed so far: output, reversed
    direction_known: Dict[str, bool]
    complete: bool                          # all four placed with a known direction
    all_match: bool                         # every test showed the right corner pushing forward
    lines: List[str]                        # one plain sentence per test
    problems: List[str]


def observation_text(o: Observation) -> str:
    t = CORNER_TEXT[o.tested]
    if o.seen is None:
        return f'Motor{MOTOR_OF[o.tested]} (output {o.output}, should be {t}): nothing moved: no thruster on output {o.output}?'
    where = f'{t} moved, as it should' if o.seen == o.tested else f'the {CORNER_TEXT[o.seen]} thruster moved, not {t}'
    way = {1: 'pushed forward', -1: 'pushed BACKWARD', 0: 'direction not seen'}[int(o.push)]
    return f'output {o.output} (Motor{MOTOR_OF[o.tested]}, {t}): {where}; {way}'


def solve(observations: Iterable[Observation], outputs: Iterable[int] = ()) -> Solution:
    """Where each output really goes, from spin tests. Output o (tested as corner X, reversed
    r) moved corner Y and pushed p: so corner Y is driven by output o, reversed r XOR (p < 0).
    With four tests every wiring and direction set is solved (test_vehicle.py: all 24 x 16);
    three placed corners imply the fourth's output (the one of `outputs`, the four under test,
    not yet seen), not its direction."""
    obs = list(observations)
    thr: Dict[str, Thruster] = {}
    known: Dict[str, bool] = {}
    lines, problems = [], []
    by_output: Dict[int, Observation] = {}
    for o in obs:
        lines.append(observation_text(o))
        if o.output in by_output and by_output[o.output].seen != o.seen:
            problems.append(f'output {o.output} was seen moving {CORNER_TEXT.get(by_output[o.output].seen, "nothing")} '
                            f'and {CORNER_TEXT.get(o.seen, "nothing")}: test it again')
        by_output[o.output] = o
    for o in by_output.values():
        if o.seen is None:
            continue
        if o.seen in thr and thr[o.seen].output != o.output:
            problems.append(f'{CORNER_TEXT[o.seen]} was seen moving for outputs {thr[o.seen].output} and {o.output}: '
                            'two ESCs on one thruster? Test both again')
            continue
        rev = bool(o.was_reversed) ^ (o.push < 0)
        thr[o.seen] = Thruster(o.output, rev)
        known[o.seen] = o.push != 0
    placed_outputs = {t.output for t in thr.values()}
    candidates = set(outputs) | {o.output for o in by_output.values()}
    missing = [c for c in CORNERS if c not in thr]
    if len(missing) == 1 and len(thr) == 3 and not problems:
        spare = sorted(o for o in candidates if o not in placed_outputs and
                       not (o in by_output and by_output[o].seen is None))
        if len(spare) == 1:
            thr[missing[0]] = Thruster(spare[0], False)
            known[missing[0]] = False
    complete = all(c in thr and known.get(c) for c in CORNERS)
    all_match = (len(by_output) == 4 and not problems and
                 all(o.seen == o.tested and o.push > 0 for o in by_output.values()))
    return Solution(thr, known, complete, all_match, lines, problems)


def apply_solution(cfg: VehicleConfig, sol: Solution) -> VehicleConfig:
    """`cfg` with the solved corners' outputs and directions (labels follow the output: the
    label belongs to the physical thruster the team named)."""
    out = cfg.copy()
    label_of_output = {t.output: t.label for t in cfg.thrusters.values()}
    for c, t in sol.thrusters.items():
        old = cfg.thrusters.get(c)
        same = old is not None and old.output == t.output and bool(old.reversed) == bool(t.reversed)
        out.thrusters[c] = Thruster(t.output, t.reversed, label_of_output.get(t.output, ''), old.verified if same else '')
    return out


# ---------------------------------------------------------------------------- RC channel detector
@dataclass
class Detected:
    function: str
    channel: int
    pwm_from: int
    pwm_to: int
    reversed: Optional[bool]       # sticks: True when the stick went the "wrong" way
    note: str


class Detector:
    """Learn a function's channel by moving it: "move the turn stick fully RIGHT and hold" /
    "flip the takeover switch to the JETSON side". The channel whose PWM moved most (at least
    MIN_US, and twice as far as any other) and stayed there for HOLD_S is the answer.
    Expected direction of the move: sticks right / up / right = higher PWM unless reversed;
    switches to the side that means "on" (JETSON, ARM, highest mode) = HIGH."""
    MIN_US = 200
    HOLD_S = 0.8
    TIMEOUT_S = 20.0
    PROMPT = {'steering': 'Move the TURN stick fully RIGHT and hold it',
              'throttle': 'Push the THROTTLE stick fully UP (forward) and hold it',
              'lateral': 'Move the SIDEWAYS stick fully RIGHT and hold it',
              'mode': 'Flip the MODE switch from one end to the other',
              'takeover': 'Flip the TAKEOVER switch to the JETSON side',
              'arm': 'Flip the ARM switch to ARM (thrusters must be unpowered or the boat disarmed by the safety switch)'}

    def __init__(self, function: str, baseline: List[int], t0: float, ignore: Iterable[int] = ()):
        if function not in RC_FUNCTIONS:
            raise ValueError(function)
        self.function = function
        self.base = [int(v or 0) for v in baseline]
        self.t0 = t0
        self.ignore = set(ignore)
        self._cand: Optional[int] = None
        self._since = 0.0
        self.result: Optional[Detected] = None
        self.failed = ''

    def feed(self, values: List[int], t: float) -> Optional[Detected]:
        if self.result or self.failed:
            return self.result
        if t - self.t0 > self.TIMEOUT_S:
            self.failed = 'no channel moved far enough: is the transmitter on and bound?'
            return None
        deltas = []
        for i, v in enumerate(values[:len(self.base)]):
            n = i + 1
            if n in self.ignore or not v or not self.base[i]:
                continue
            deltas.append((abs(int(v) - self.base[i]), n, int(v)))
        deltas.sort(reverse=True)
        if not deltas or deltas[0][0] < self.MIN_US or (len(deltas) > 1 and deltas[1][0] * 2 > deltas[0][0]):
            self._cand = None
            return None
        _, n, v = deltas[0]
        if self._cand != n:
            self._cand, self._since = n, t
            return None
        if t - self._since < self.HOLD_S:
            return None
        frm = self.base[n - 1]
        up = v > frm
        if self.function in STICKS:
            rev = not up
            note = (f'channel {n}: {frm} -> {v} us' + ('; it went DOWN for the push, so it will be reversed' if rev else ''))
            self.result = Detected(self.function, n, frm, v, rev, note)
        else:
            pos = switch_position(v)
            if self.function == 'mode':
                note = f'channel {n}: {frm} -> {v} us'
                self.result = Detected(self.function, n, frm, v, None, note)
            else:
                ok = pos == 'HIGH'
                meaning = SWITCH_MEANING[self.function]
                note = (f'channel {n}: {frm} -> {v} us ({pos})' +
                        ('' if ok else f'; that end reads {meaning.get(pos, pos)}: reverse channel {n} ON THE TRANSMITTER'))
                self.result = Detected(self.function, n, frm, v, not ok, note)
        return self.result


def stamp(now: Optional[float] = None) -> str:
    return time.strftime('%Y-%m-%d %H:%M', time.localtime(now or time.time()))


# ---------------------------------------------------------------------------- where the files are
def vehicle_dir() -> str:
    """The boat's vehicle configurations: ASV_VEHICLE_DIR, else ~/asv_data/vehicle."""
    return os.path.abspath(os.path.expanduser(os.environ.get('ASV_VEHICLE_DIR') or '~/asv_data/vehicle'))


def active_path(directory: Optional[str] = None) -> str:
    return os.path.join(directory or vehicle_dir(), 'active.yaml')


def repo_default_path() -> Optional[str]:
    """asv_bringup/config/boat/vehicle.yaml, from the install space or the source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('asv_bringup'), 'config', 'boat', 'vehicle.yaml')
        if os.path.exists(p):
            return p
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    for up in range(1, 6):
        p = os.path.join(here, *(['..'] * up), 'asv_bringup', 'config', 'boat', 'vehicle.yaml')
        if os.path.exists(p):
            return os.path.normpath(p)
        p = os.path.join(here, *(['..'] * up), 'src', 'asv_bringup', 'config', 'boat', 'vehicle.yaml')
        if os.path.exists(p):
            return os.path.normpath(p)
    return None


def default_config() -> Tuple[VehicleConfig, str]:
    """(the design default, where it came from): the repo file, else the built-in copy."""
    p = repo_default_path()
    if p:
        cfg, problems = load(p)
        if cfg is not None:
            return cfg, p
    return builtin_default(), 'built-in default (asv_common.vehicle)'


def load_active(directory: Optional[str] = None) -> Tuple[VehicleConfig, str, List[str]]:
    """The mapping the boat uses: (config, source, problems). The active file the panel wrote
    after its last successful Apply; without one, the design default and a problem saying so
    (the Pixhawk may not match it: check in the console's Vehicle view)."""
    path = active_path(directory)
    if os.path.exists(path):
        cfg, problems = load(path)
        if cfg is not None:
            return cfg, path, []
        d, src = default_config()
        return d, src, [f'{path} unreadable ({"; ".join(problems)}): using {src}']
    d, src = default_config()
    return d, src, [f'no {path} yet: nothing has been applied from the console Vehicle view; using {src}']
