"""Where the sensors sit on the hull (config/boat/extrinsics.yaml), and what that does to their data.

Rotations always apply. Antenna positions apply only once measured (`measured: true`): a wrong
lever arm is worse than none (the same rule the VN-200 launch file uses).
"""
import math
from dataclasses import dataclass
from typing import Dict, Tuple

Vec = Tuple[float, float, float]
Mat = Tuple[Vec, Vec, Vec]


def rpy_matrix(r: float, p: float, y: float) -> Mat:
    """Rz(y) Ry(p) Rx(r): columns are the child axes in the parent."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def quat_matrix(x: float, y: float, z: float, w: float) -> Mat:
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def mul(a: Mat, b: Mat) -> Mat:
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def transpose(a: Mat) -> Mat:
    return tuple(tuple(a[j][i] for j in range(3)) for i in range(3))


def apply(a: Mat, v) -> Vec:
    return tuple(a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2] for i in range(3))


def cross(a, b) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


@dataclass
class Mounting:
    base_in_vn200: Mat                    # columns: base_link axes in vn200_link
    antenna: Dict[str, Vec]               # per position source, base_link [m]; zero until measured
    antenna_measured: Dict[str, bool]
    baseline_yaw: float                   # direction gnss_main -> gnss_aux in base_link [rad]

    @classmethod
    def from_dict(cls, ext: dict) -> 'Mounting':
        def measured(k):
            return bool(ext[k].get('measured', ext.get('measured', False)))
        ant, ok = {}, {}
        for src, key in (('vn200', 'vn200_gnss'), ('um982', 'gnss_main')):
            ok[src] = measured(key)
            ant[src] = tuple(float(v) for v in ext[key]['xyz']) if ok[src] else (0.0, 0.0, 0.0)
        a, b = ext['gnss_main']['xyz'], ext['gnss_aux']['xyz']
        if math.hypot(b[0] - a[0], b[1] - a[1]) < 0.05:
            raise ValueError('extrinsics: gnss_main and gnss_aux are at the same place')
        return cls(transpose(rpy_matrix(*(float(v) for v in ext['vn200_link']['rpy']))), ant, ok,
                   math.atan2(b[1] - a[1], b[0] - a[0]))

    @classmethod
    def none(cls) -> 'Mounting':
        eye = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        z = (0.0, 0.0, 0.0)
        return cls(eye, {'vn200': z, 'um982': z}, {'vn200': False, 'um982': False}, 0.0)


@dataclass
class HullMotion:
    """One VN-200 IMU sample turned into what the estimator needs, all for base_link."""
    yaw: float                # ENU, the VN-200's own
    roll: float
    pitch: float
    yaw_rate: float           # about the vertical
    accel: Tuple[float, float]        # levelled: forward, left [m/s^2]
    level: Mat                # base_link axes in the levelled heading frame (roll and pitch only)
    rates: Vec                # base_link body rates [rad/s]


def hull_motion(q, w, f, mount: Mounting) -> HullMotion:
    """q (x, y, z, w) vn200_link in ENU, w body rates, f specific force, both in vn200_link."""
    r_vb = mount.base_in_vn200                         # base axes in the VN-200's axes
    r_wb = mul(quat_matrix(*q), r_vb)
    yaw = math.atan2(r_wb[1][0], r_wb[0][0])
    c, s = math.cos(yaw), math.sin(yaw)
    level = mul(((c, s, 0.0), (-s, c, 0.0), (0.0, 0.0, 1.0)), r_wb)
    r_bv = transpose(r_vb)
    wb, fb = apply(r_bv, w), apply(r_bv, f)
    a = apply(level, fb)                               # gravity is vertical: gone from x and y
    cp = max(0.2, math.hypot(r_wb[2][1], r_wb[2][2]))
    roll, pitch = math.atan2(r_wb[2][1], r_wb[2][2]), math.atan2(-r_wb[2][0], cp)
    rate = (wb[1] * math.sin(roll) + wb[2] * math.cos(roll)) / cp
    return HullMotion(yaw, roll, pitch, rate, (a[0], a[1]), level, wb)


def lever(motion, yaw: float, antenna: Vec) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    """(position, velocity) of the antenna relative to base_link in ENU, horizontal part."""
    if antenna == (0.0, 0.0, 0.0):
        return (0.0, 0.0), (0.0, 0.0)
    level = motion.level if motion else ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    p = apply(level, antenna)
    v = apply(level, cross(motion.rates, antenna)) if motion else (0.0, 0.0, 0.0)
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * p[0] - s * p[1], s * p[0] + c * p[1]), (c * v[0] - s * v[1], s * v[0] + c * v[1])
