"""Angle helpers; same behaviour as include/asv_common/angles.hpp.

Radians everywhere; yaw is ENU (0 = east, counter-clockwise). "Compass heading" is what
receivers report: degrees from true north, clockwise.
"""
import math

TWO_PI = 2.0 * math.pi


def wrap_2pi(a: float) -> float:
    """Wrap to [0, 2*pi)."""
    a = math.fmod(a, TWO_PI)
    if a < 0.0:
        a += TWO_PI
    if a >= TWO_PI:
        a = 0.0
    return a


def wrap_pi(a: float) -> float:
    """Wrap to [-pi, pi)."""
    return wrap_2pi(a + math.pi) - math.pi


def angle_diff(a: float, b: float) -> float:
    """Shortest signed rotation from b to a, in [-pi, pi)."""
    return wrap_pi(a - b)


def compass_deg_to_enu_yaw(heading_deg: float) -> float:
    """Compass heading (deg from true north, clockwise) -> ENU yaw (rad) in [-pi, pi)."""
    return wrap_pi(math.radians(90.0 - heading_deg))


def enu_yaw_to_compass_deg(yaw: float) -> float:
    """ENU yaw (rad) -> compass heading (deg from true north, clockwise) in [0, 360)."""
    return math.degrees(wrap_2pi(math.radians(90.0) - yaw))
