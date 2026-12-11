"""Override handshake: prove ArduPilot accepts the Jetson's RC overrides without moving anything.

The test overrides ONE RC channel that nothing uses (no RCx_OPTION, not a control or mode
channel, not passed through to any servo output) to a test value, watches RC_CHANNELS
report it, then releases it. ArduPilot drops refused overrides silently
(GCS_Common.cpp handle_rc_channels_override, RC_Channel::set_override), so the reason for a
refusal has to be worked out from the parameters: that is `explain_refusal`.

Caveat found in the ArduPilot source (RC_Channel::update): with NO RC receiver ever seen,
a channel keeps its last override value after the override times out (nothing else writes
radio_in). So "released" can only be confirmed when a receiver is present; without one the
probe reports it as not verifiable, and the boat must never run without a bound receiver
and the throttle failsafe (docs/sensors/pixhawk.md, "No receiver").
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from . import ids

TEST_PWM = (1234, 1765)       # two odd values: unlikely to be a receiver's resting value
MATCH_TOL_US = 2


@dataclass
class ChannelChoice:
    channel: Optional[int]      # 1-based, None if no safe channel
    reasons: Dict[int, str]     # why each excluded channel was excluded


def choose_channel(values: Dict[str, float], max_channel: int = 16) -> ChannelChoice:
    """Highest channel in 9..max_channel that drives nothing.

    Channels 1-8 are never used: the control channels and MODE_CH (default 8) live there,
    and on channels 9+ a value of 0 means "ignore", so a half-built packet cannot release
    or zero anything."""
    excluded: Dict[int, str] = {}
    used = {}
    for key in ('RCMAP_ROLL', 'RCMAP_PITCH', 'RCMAP_THROTTLE', 'RCMAP_YAW', 'MODE_CH'):
        v = values.get(key)
        if v:
            used[int(v)] = key
    for ch in range(max_channel, 8, -1):
        if ch in used:
            excluded[ch] = 'is %s' % used[ch]
            continue
        opt = values.get('RC%d_OPTION' % ch)
        if opt is None:
            excluded[ch] = 'RC%d_OPTION not read' % ch
            continue
        if int(opt) != ids.RC_OPTION_NONE:
            excluded[ch] = 'RC%d_OPTION = %d' % (ch, int(opt))
            continue
        passthrough = [n for n, f in values.items()
                       if n.startswith('SERVO') and n.endswith('_FUNCTION') and int(f) == ids.SERVO_FUNCTION_RCIN1 + ch - 1]
        if passthrough:
            excluded[ch] = 'passed through to %s' % passthrough[0].replace('_FUNCTION', '')
            continue
        return ChannelChoice(ch, excluded)
    return ChannelChoice(None, excluded)


def params_needed(max_channel: int = 16) -> List[str]:
    names = ['RCMAP_ROLL', 'RCMAP_PITCH', 'RCMAP_THROTTLE', 'RCMAP_YAW', 'MODE_CH', 'RC_OPTIONS',
             'RC_OVERRIDE_TIME']
    names += ['RC%d_OPTION' % ch for ch in range(1, max_channel + 1)]
    names += ['SERVO%d_FUNCTION' % n for n in range(1, 17)]
    return names


def override_switch_channel(values: Dict[str, float], max_channel: int = 16) -> Optional[int]:
    """Channel with RCx_OPTION = 46 (RC Override Enable), if any (C-002)."""
    for ch in range(1, max_channel + 1):
        v = values.get('RC%d_OPTION' % ch)
        if v is not None and int(v) == ids.RC_OPTION_RC_OVERRIDE_ENABLE:
            return ch
    return None


def switch_position(pwm: Optional[int]) -> str:
    """ArduPilot's 3-position reading (RC_Channel::read_3pos_switch, not reversed).

    For RC Override Enable: HIGH enables Jetson overrides, LOW disables them AND clears every
    active override at once (RC_Channels::set_gcs_overrides_enabled), MIDDLE changes nothing."""
    if pwm is None or pwm <= 800 or pwm >= 2200:   # RC_MIN/MAX_LIMIT_PWM: no valid reading
        return 'UNKNOWN'
    if pwm < 1200:
        return 'LOW'
    if pwm > 1800:
        return 'HIGH'
    return 'MIDDLE'


def packet(channel: int, pwm: int) -> List[int]:
    """18 channel values for RC_CHANNELS_OVERRIDE touching only `channel` (1-based)."""
    vals = [ids.OVR_IGNORE] * 8 + [0] * 10       # 1-8: UINT16_MAX = ignore; 9-18: 0 = ignore
    vals[channel - 1] = pwm
    return vals


def release_packet(channel: int) -> List[int]:
    vals = [ids.OVR_IGNORE] * 8 + [0] * 10
    vals[channel - 1] = ids.OVR_RELEASE_HIGH if channel > 8 else ids.OVR_RELEASE_LOW
    return vals


def matches(reported: Optional[int], pwm: int) -> bool:
    return reported is not None and abs(int(reported) - pwm) <= MATCH_TOL_US


def explain_refusal(values: Dict[str, float], our_sysid: int, switch_pwm: Optional[int],
                    version: Optional[Tuple[int, int]]) -> List[str]:
    """Every reason ArduPilot could have had to drop our override, most likely first."""
    from .params import name_for
    out = []
    gcs_name = name_for('MAV_GCS_SYSID', version)
    gcs = values.get(gcs_name)
    hi = values.get('MAV_GCS_SYSID_HI', 0) or 0
    if gcs is not None:
        accepted = (our_sysid == int(gcs)) or (hi >= gcs and int(gcs) <= our_sysid <= int(hi))
        if not accepted:
            out.append('%s = %d but we send as system %d: ArduPilot only takes overrides from its GCS id'
                       % (gcs_name, int(gcs), our_sysid))
    t = values.get('RC_OVERRIDE_TIME')
    if t is not None and t == 0:
        out.append('RC_OVERRIDE_TIME = 0 disables every override')
    opts = values.get('RC_OPTIONS')
    if opts is not None and int(opts) & ids.RC_OPTIONS_IGNORE_OVERRIDES:
        out.append('RC_OPTIONS bit 1 (Ignore MAVLink Overrides) is set')
    sw = override_switch_channel(values)
    if sw is not None:
        pos = switch_position(switch_pwm)
        if pos == 'UNKNOWN':
            out.append('override switch on RC%d (RC%d_OPTION 46): position unknown' % (sw, sw))
        elif pos != 'HIGH':
            out.append('override switch on RC%d is %s (%d us): Jetson overrides %s' % (
                sw, pos, switch_pwm, 'disabled by the pilot' if pos == 'LOW' else
                'keep their last state (middle = no change; LOW disables, HIGH enables)'))
    if not out:
        out.append('no parameter explains it: check that the probe talks to the vehicle (target system) '
                   'and that nothing else releases the channel')
    return out
