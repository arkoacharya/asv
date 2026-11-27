"""WGS-84 geodesy and the local tangent plane; same behaviour as include/asv_common/geo.hpp.

The map frame is an east-north-up plane tangent to the ellipsoid at the datum. Use this one
class everywhere (reports, course files, simulators) so there is one datum and one projection.
"""
import math
from dataclasses import dataclass
from typing import Tuple

A = 6378137.0
F = 1.0 / 298.257223563
E2 = F * (2.0 - F)


@dataclass(frozen=True)
class Geodetic:
    lat_deg: float
    lon_deg: float
    alt_m: float = 0.0


def geodetic_to_ecef(g: Geodetic) -> Tuple[float, float, float]:
    lat, lon = math.radians(g.lat_deg), math.radians(g.lon_deg)
    s, c = math.sin(lat), math.cos(lat)
    n = A / math.sqrt(1.0 - E2 * s * s)
    return ((n + g.alt_m) * c * math.cos(lon),
            (n + g.alt_m) * c * math.sin(lon),
            (n * (1.0 - E2) + g.alt_m) * s)


def ecef_to_geodetic(x: float, y: float, z: float) -> Geodetic:
    lon = math.atan2(y, x)
    r = math.hypot(x, y)
    lat = math.atan2(z, r * (1.0 - E2))
    h = 0.0
    for _ in range(8):
        s, c = math.sin(lat), math.cos(lat)
        n = A / math.sqrt(1.0 - E2 * s * s)
        h = r * c + z * s - A * math.sqrt(1.0 - E2 * s * s)
        nxt = math.atan2(z, r * (1.0 - E2 * n / (n + h)))
        done = abs(nxt - lat) < 1e-14
        lat = nxt
        if done:
            break
    return Geodetic(math.degrees(lat), math.degrees(lon), h)


class LocalTangentPlane:
    """East-north-up plane tangent to the ellipsoid at the datum."""

    def __init__(self, datum: Geodetic):
        vals = (datum.lat_deg, datum.lon_deg, datum.alt_m)
        if (not all(math.isfinite(v) for v in vals) or abs(datum.lat_deg) > 90.0
                or abs(datum.lon_deg) > 180.0):
            raise ValueError('LocalTangentPlane: datum is not a valid position')
        self.datum = datum
        self._origin = geodetic_to_ecef(datum)
        lat, lon = math.radians(datum.lat_deg), math.radians(datum.lon_deg)
        sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
        self._r = ((-so, co, 0.0),
                   (-sl * co, -sl * so, cl),
                   (cl * co, cl * so, sl))

    def to_enu(self, g: Geodetic) -> Tuple[float, float, float]:
        p = geodetic_to_ecef(g)
        d = (p[0] - self._origin[0], p[1] - self._origin[1], p[2] - self._origin[2])
        return tuple(sum(row[k] * d[k] for k in range(3)) for row in self._r)

    def to_geodetic(self, east: float, north: float, up: float = 0.0) -> Geodetic:
        v = (east, north, up)
        p = [self._origin[k] + sum(self._r[i][k] * v[i] for i in range(3)) for k in range(3)]
        return ecef_to_geodetic(*p)
