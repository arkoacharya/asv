"""When is a source usable? One function per sensor and quantity, plain values in. ROS-free.

Thresholds are GUESS until logged on the water (T-111). The VN-200's heading has two levels:

- GOOD: its INS is TRACKING and reports a small yaw sigma. A single-antenna INS gets there only by
  moving; VectorNav's quick-start guide asks for more than 5 m/s, which this boat never does.
- WEAK: before that the heading comes from its magnetometer. Usable to hold and to follow a path,
  but it is off by whatever steel and motor current do to the compass (D-004), so it is used only
  while no GOOD heading exists, and always reported.
"""
import math
from dataclasses import dataclass
from typing import Optional

from .selector import GOOD, NONE, WEAK, Reading

INS_NAMES = {0: 'NOT TRACKING', 1: 'ALIGNING', 2: 'TRACKING', 3: 'GNSS LOST'}
LINK_NAMES = {0: 'DISCONNECTED', 1: 'CONFIGURING', 2: 'STREAMING', 3: 'STALE'}


@dataclass
class Limits:
    timeout_s: float = 1.0                  # a source that sends nothing for this long is lost
    max_position_stddev_m: float = 5.0
    max_heading_stddev_deg: float = 3.0
    allow_compass_heading: bool = True      # the WEAK level above
    max_gyro_disagreement_deg: float = 10.0


def silent(age_s: Optional[float], lag_s: float, lim: Limits, what: str) -> Optional[Reading]:
    """NONE when nothing arrived in time. `age_s` since the last message arrived (None = never),
    `lag_s` how old its content was then: late data is as useless as no data."""
    if age_s is None:
        return Reading(NONE, f'no {what} received yet')
    if age_s > lim.timeout_s:
        return Reading(NONE, f'no {what} for {age_s:.1f} s')
    if abs(lag_s) > lim.timeout_s:
        return Reading(NONE, f'{what} stamped {lag_s:.1f} s away from now (clocks?)')
    return None


def position(age_s: Optional[float], lag_s: float, has_fix: bool, lat: float, lon: float, stddev_m: float,
             lim: Limits) -> Reading:
    """Both receivers: a fix, a sane position and a reported accuracy."""
    r = silent(age_s, lag_s, lim, 'position')
    if r:
        return r
    if not has_fix:
        return Reading(NONE, 'no GNSS fix')
    if not (math.isfinite(lat) and math.isfinite(lon)) or abs(lat) > 90 or abs(lon) > 180 or (lat == 0 and lon == 0):
        return Reading(NONE, 'fix without a valid position')
    if not math.isfinite(stddev_m) or stddev_m <= 0:
        return Reading(NONE, 'fix without a reported accuracy')
    if stddev_m > lim.max_position_stddev_m:
        return Reading(NONE, f'position sigma {stddev_m:.1f} m (> {lim.max_position_stddev_m:.1f} m)')
    return Reading(GOOD, f'fix, sigma {stddev_m:.1f} m')


@dataclass
class Vn200Health:
    """What /vn200/status says that matters for heading."""
    link: int = 2
    ins_mode: int = 0
    yaw_stddev_deg: float = float('nan')
    imu_error: bool = False
    mag_error: bool = False


def vn200_heading(age_s: Optional[float], lag_s: float, has_orientation: bool, health: Optional[Vn200Health],
                  gyro_disagreement_deg: float, lim: Limits) -> Reading:
    r = silent(age_s, lag_s, lim, 'attitude')
    if r:
        return r
    if health is None:
        return Reading(NONE, 'attitude but no status from the VN-200')
    if health.link != 2:
        return Reading(NONE, f'link {LINK_NAMES.get(health.link, health.link)}')
    if not has_orientation or health.imu_error:
        return Reading(NONE, 'IMU error' if health.imu_error else 'no attitude solution')
    sd, mode = health.yaw_stddev_deg, INS_NAMES.get(health.ins_mode, str(health.ins_mode))
    if gyro_disagreement_deg > lim.max_gyro_disagreement_deg:
        weak = f'heading moved {gyro_disagreement_deg:.0f} deg against its own gyro'
    elif health.ins_mode != 2:
        weak = f'compass heading only, INS {mode}'
    elif not math.isfinite(sd) or sd > lim.max_heading_stddev_deg:
        weak = f'INS tracking but yaw sigma {sd:.1f} deg (> {lim.max_heading_stddev_deg:.1f})'
    else:
        return Reading(GOOD, f'INS tracking, yaw sigma {sd:.1f} deg')
    if not lim.allow_compass_heading:
        return Reading(NONE, weak)
    if health.mag_error:
        return Reading(NONE, weak + ', and the magnetometer reports an error')
    return Reading(WEAK, weak)


def um982_heading(age_s: Optional[float], lag_s: float, valid: bool, invalid_reason: str,
                  gyro_disagreement_deg: float, lim: Limits) -> Reading:
    """The driver already applies C-005 (NARROW_INT, baseline length) and says why not."""
    r = silent(age_s, lag_s, lim, 'heading')
    if r:
        return r
    if not valid:
        return Reading(NONE, invalid_reason or 'heading not valid')
    if gyro_disagreement_deg > lim.max_gyro_disagreement_deg:
        return Reading(NONE, f'heading moved {gyro_disagreement_deg:.0f} deg against the gyro')
    return Reading(GOOD, 'dual-antenna heading')
