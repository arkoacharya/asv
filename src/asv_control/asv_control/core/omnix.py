"""OmniX thrusters: the one table of corners, ArduPilot motor numbers and sign conventions.

PLAN.md section 3, conflicts 2 and 3: the control study, our boat model and the Pixhawk
simulator used three different motor orders, and our commands use different signs from
ArduPilot's. Everything that needs either now imports this module (the boat simulator today,
the actuator gate T-203 next, the vehicle setup panel later via config/boat/vehicle.yaml).

Firmware motor table **[SITL]** (ArduPilot Rover 4.7.3, AP_MotorsUGV OmniX), in ArduPilot's own
convention: throttle forward +, steering turn-right (clockwise) +, lateral go-right +.

| Corner (top view, bow up) | Motor | SERVOn_FUNCTION | Forward | Turn right | Go right |
| --- | --- | --- | --- | --- | --- |
| front right | 1 | 33 | + | - | - |
| rear right  | 2 | 34 | + | - | + |
| rear left   | 3 | 35 | + | + | - |
| front left  | 4 | 36 | + | + | + |

Our commands (asv_interfaces/ControlCommand, REP-103): sway left +, yaw counter-clockwise +.
`to_ardupilot` is the only conversion between the two; the gate must use it and nothing else.
"""
from __future__ import annotations

from typing import Dict, Tuple

CORNERS = ('front_right', 'rear_right', 'rear_left', 'front_left')

# corner -> (ArduPilot motor number, throttle factor, steering factor, lateral factor)
OMNIX_MOTORS: Dict[str, Tuple[int, int, int, int]] = {
    'front_right': (1, +1, -1, -1),
    'rear_right': (2, +1, -1, +1),
    'rear_left': (3, +1, +1, -1),
    'front_left': (4, +1, +1, +1),
}

SERVO_FUNCTION = {corner: 32 + m[0] for corner, m in OMNIX_MOTORS.items()}   # 33..36


def to_ardupilot(surge: float, sway: float, yaw: float) -> Tuple[float, float, float]:
    """Our (surge fwd +, sway left +, yaw CCW +) -> ArduPilot (throttle, steering, lateral)
    with steering right + and lateral right +."""
    return surge, -yaw, -sway


def ardupilot_mix(throttle: float, steering: float, lateral: float) -> Dict[str, float]:
    """What AP_MotorsUGV::output_omni does with the three inputs: per motor the sum of input x
    factor; if any motor exceeds 1, every motor is scaled down by the same factor. Returns the
    output per corner, -1..1."""
    out = {c: t * throttle + s * steering + lt * lateral for c, (_, t, s, lt) in OMNIX_MOTORS.items()}
    peak = max(abs(v) for v in out.values())
    if peak > 1.0:
        out = {c: v / peak for c, v in out.items()}
    return out
