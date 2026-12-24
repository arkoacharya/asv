"""OmniX thrusters: the one table of corners, ArduPilot motor numbers and sign conventions.

PLAN.md section 3, conflicts 2 and 3: the control study, our boat model and the Pixhawk
simulator used three different motor orders, and our commands use different signs from
ArduPilot's. Everything that needs either now imports this module (the boat simulator today,
the actuator gate T-203 next). The table is defined in asv_common.vehicle (T-414), which the
console's Vehicle panel and the vehicle mapping (config/boat/vehicle.yaml) use.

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

# The table itself lives in asv_common.vehicle (T-414, D-027) next to the wiring it explains,
# because the vehicle panel, the Pixhawk simulator and the gate read it there; these names stay
# so existing imports keep working. One table, as C-021 decided.
from asv_common.vehicle import CORNERS, OMNIX_MOTORS, motor_function, omni_mix

__all__ = ['CORNERS', 'OMNIX_MOTORS', 'SERVO_FUNCTION', 'to_ardupilot', 'ardupilot_mix']

SERVO_FUNCTION = {corner: motor_function(corner) for corner in CORNERS}   # 33..36


def to_ardupilot(surge: float, sway: float, yaw: float) -> Tuple[float, float, float]:
    """Our (surge fwd +, sway left +, yaw CCW +) -> ArduPilot (throttle, steering, lateral)
    with steering right + and lateral right +."""
    return surge, -yaw, -sway


def ardupilot_mix(throttle: float, steering: float, lateral: float) -> Dict[str, float]:
    """What AP_MotorsUGV::output_omni does with the three inputs: per motor the sum of input x
    factor; if any motor exceeds 1, every motor is scaled down by the same factor. Returns the
    output per corner, -1..1. (In MANUAL, Rover first scales throttle and steering down together
    when |throttle| + |steering| > 1: asv_common.vehicle.predict_outputs models that too.)"""
    return omni_mix(throttle, steering, lateral)
