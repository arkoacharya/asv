import math

import pytest
from asv_localization.core.mounting import Mounting, hull_motion, lever, mul, rpy_matrix

EXT = {'measured': False, 'vn200_link': {'xyz': [0, 0, 0.1], 'rpy': [0, 0, 0]}, 'vn200_gnss': {'xyz': [0.1, 0, 0.6]},
       'gnss_main': {'xyz': [-0.5, 0, 0.7], 'measured': False}, 'gnss_aux': {'xyz': [0.5, 0, 0.7], 'measured': False}}


def quat(m):
    w = math.sqrt(max(0, 1 + m[0][0] + m[1][1] + m[2][2])) / 2
    return ((m[2][1] - m[1][2]) / (4 * w), (m[0][2] - m[2][0]) / (4 * w), (m[1][0] - m[0][1]) / (4 * w), w)


def test_antenna_offsets_only_once_measured():
    m = Mounting.from_dict(EXT)
    assert m.antenna['vn200'] == (0, 0, 0) and m.baseline_yaw == 0
    m = Mounting.from_dict(dict(EXT, measured=True))
    assert m.antenna['vn200'] == (0.1, 0, 0.6) and m.antenna['um982'] == (0, 0, 0)      # its own flag wins


def test_antennas_mounted_across_the_boat():
    ext = dict(EXT, gnss_main={'xyz': [0, -0.4, 0.7]}, gnss_aux={'xyz': [0, 0.4, 0.7]})
    assert math.degrees(Mounting.from_dict(ext).baseline_yaw) == pytest.approx(90)
    with pytest.raises(ValueError):
        Mounting.from_dict(dict(EXT, gnss_aux=EXT['gnss_main']))


@pytest.mark.parametrize('mount_yaw', [0.0, 90.0, 180.0])
def test_hull_motion_undoes_the_mounting_and_levels_the_acceleration(mount_yaw):
    ext = dict(EXT, vn200_link={'xyz': [0, 0, 0], 'rpy': [0, 0, math.radians(mount_yaw)]})
    roll, pitch, yaw = math.radians(8), math.radians(-5), math.radians(70)
    r_bv = rpy_matrix(0, 0, math.radians(mount_yaw))
    r_wb = rpy_matrix(roll, pitch, yaw)
    r_wv = mul(r_wb, r_bv)
    world = (0.3, -0.2, 9.81)                                  # acceleration east, north + gravity reaction
    f = tuple(sum(r_wv[i][j] * world[i] for i in range(3)) for j in range(3))
    # turning at 0.4 rad/s about the vertical
    w = tuple(r_wv[2][j] * 0.4 for j in range(3))
    h = hull_motion(quat(r_wv), w, f, Mounting.from_dict(ext))
    assert (math.degrees(h.yaw), math.degrees(h.roll), math.degrees(h.pitch)) == pytest.approx((70, 8, -5), abs=1e-6)
    assert h.yaw_rate == pytest.approx(0.4)
    c, s = math.cos(yaw), math.sin(yaw)
    assert h.accel == pytest.approx((c * 0.3 + s * -0.2, -s * 0.3 + c * -0.2))


def test_a_rolling_mast_moves_the_antenna():
    r = rpy_matrix(math.radians(10), 0, 0)
    h = hull_motion(quat(r), (0.5, 0, 0), (0, 0, 9.81), Mounting.none())
    (dx, dy), (vx, vy) = lever(h, 0.0, (0.0, 0.0, 0.6))
    assert (dx, dy) == pytest.approx((0, -0.6 * math.sin(math.radians(10))))     # port up: the mast leans to starboard
    assert (vx, vy) == pytest.approx((0, -0.5 * 0.6 * math.cos(math.radians(10))))
