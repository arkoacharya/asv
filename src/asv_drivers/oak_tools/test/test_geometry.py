import math

import numpy as np
import pytest

from oak_tools.geometry import (BandSmoother, camera_rotation, clip_band, elevation, horizon_line,
                                horizon_row, intrinsics_from_hfov, k_matrix, quat_to_matrix,
                                row_at_elevation, rpy_to_matrix, water_band_rows, water_distance)
from oak_tools.render import project

W, H = 1920, 1200
FX, FY, CX, CY = intrinsics_from_hfov(W, H, 82.0)
K = k_matrix(FX, FY, CX, CY)


def far_point_row(r, azimuth_deg, u_target=None):
    """Row where a point on the water 100 km away at `azimuth` projects (brute force)."""
    a = math.radians(azimuth_deg)
    p = project(K, r, [0, 0, 0.8], [1e5 * math.cos(a), 1e5 * math.sin(a), 0.0])
    return p


def test_focal_from_hfov():
    assert FX == pytest.approx(960 / math.tan(math.radians(41)))
    assert FX == FY


def test_level_camera_horizon_is_principal_row():
    r = camera_rotation(0, 0)
    line = horizon_line(K, r)
    for u in (0, 500, CX, 1919):
        assert horizon_row(line, u) == pytest.approx(CY, abs=1e-6)


@pytest.mark.parametrize("mount_pitch_deg", [3.0, 8.0, -5.0])
def test_pitched_mount_moves_horizon(mount_pitch_deg):
    # REP-103: positive pitch about y points the camera down, so the horizon moves up.
    r = camera_rotation(0, 0, mount_rpy=(0, math.radians(mount_pitch_deg), 0))
    row = horizon_row(horizon_line(K, r), CX)
    assert row == pytest.approx(CY - FY * math.tan(math.radians(mount_pitch_deg)), abs=1e-6)


@pytest.mark.parametrize("roll,pitch,yaw", [(0.1, 0.05, 0.0), (-0.2, 0.1, 0.3), (0.35, -0.15, -1.0)])
def test_horizon_matches_brute_force_projection(roll, pitch, yaw):
    r = camera_rotation(roll, pitch, yaw, mount_rpy=(0, math.radians(8), 0))
    line = horizon_line(K, r)
    for az in np.linspace(-35, 35, 8):
        p = far_point_row(r, math.degrees(yaw) + az)
        if p is None or not (0 <= p[0] < W):
            continue
        # 100 km at 0.8 m height is 0.0005 deg below the true horizon: < 0.01 px
        assert horizon_row(line, p[0]) == pytest.approx(p[1], abs=0.05)


def test_roll_tilts_horizon_with_the_right_sign():
    # Starboard side down (positive roll): the horizon rises on the right of the image.
    r = camera_rotation(math.radians(5), 0)
    line = horizon_row(horizon_line(K, r), 1800) - horizon_row(horizon_line(K, r), 100)
    assert line < 0
    assert abs(line) == pytest.approx(1700 * math.tan(math.radians(5)), rel=1e-3)


def test_elevation_and_inverse():
    r = camera_rotation(0.1, -0.05, 0.0)
    for e in (-14.0, -3.0, 0.0, 3.0):
        v = row_at_elevation(K, r, 700.0, math.radians(e), H)
        assert v is not None
        assert math.degrees(elevation(K, r, 700.0, v)) == pytest.approx(e, abs=1e-6)


def test_upside_down_camera_still_finds_band():
    r = camera_rotation(math.pi, 0.0)
    band = water_band_rows(K, r, W, H, 3.0, -14.0)
    assert band is not None and band[0] < band[1]


def test_water_distance_matches_pinhole():
    r = camera_rotation(0, 0)
    for d in (2.0, 5.0, 10.0, 20.0):
        v = CY + FY * 0.8 / d
        assert water_distance(K, r, 0.8, CX, v) == pytest.approx(d, rel=1e-9)
    assert water_distance(K, r, 0.8, CX, CY - 10) is None


def test_band_rows_level_camera():
    r = camera_rotation(0, 0)
    top, bottom = water_band_rows(K, r, W, H, 3.0, -14.0)
    # The band edges are cones, so the edge columns sit slightly further out than the centre.
    assert top == pytest.approx(CY - FY * math.tan(math.radians(3.0)) / math.cos(math.radians(41)), rel=0.02)
    assert bottom >= CY + FY * math.tan(math.radians(14.0)) - 1e-6


def test_clip_band():
    assert clip_band(-100, 300, 1200, 100) == (0, 300)
    assert clip_band(1100, 1500, 1200, 200) == (1000, 200)
    assert clip_band(1300, 1500, 1200, 100) is None
    y, h = clip_band(500, 520, 1200, 180)
    assert h == 180 and y <= 500 and y + h >= 520


def test_smoother_union_and_deadband():
    s = BandSmoother(window_s=3.0, deadband_px=20)
    s.add(0.0, 400, 700)
    s.add(1.0, 380, 650)
    s.add(2.0, 420, 720)
    assert s.union() == (380, 720)
    s.add(4.5, 430, 690)  # the first two have left the window
    assert s.union() == (420, 720)
    assert s.update_due((420, 300))
    s.mark_sent((420, 300))
    assert not s.update_due((430, 295))
    assert s.update_due((380, 300))


def test_quaternion_and_rpy_agree():
    r = rpy_to_matrix(0.2, -0.1, 0.7)
    # quaternion of the same rotation
    cy, sy = math.cos(0.35), math.sin(0.35)
    cp, sp = math.cos(-0.05), math.sin(-0.05)
    cr, sr = math.cos(0.1), math.sin(0.1)
    q = (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)
    assert np.allclose(quat_to_matrix(*q), r, atol=1e-12)


def _apply(old, steps, sensor_h):
    """Windows the camera would receive, one per step (the driver combines new + stored)."""
    y, h = old if old is not None else (380, 500)       # unknown: whatever the driver holds
    seen = []
    for key, v in steps:
        if key == "y":
            y = v
        else:
            h = v
        seen.append((y, h))
    return (y, h), seen


def test_region_update_never_leaves_the_sensor():
    from oak_tools.geometry import plan_region_update
    H = 1200
    windows = [(y, h) for y in range(0, H, 50) for h in range(50, H + 1, 50) if y + h <= H]
    for old in windows + [None]:
        unknown_holds = [(380, 500), (0, 1200), (1100, 100), (0, 50)] if old is None else [old]
        for new in windows:
            steps = plan_region_update(old, new, H)
            for held in unknown_holds:
                final, seen = _apply(held if old is None else old, steps, H)
                assert final == new, (old, held, new, steps)
                assert all(0 <= y and h >= 1 and y + h <= H for y, h in seen), (old, held, new, steps, seen)


def test_region_update_examples():
    from oak_tools.geometry import plan_region_update
    # moving down: start row first would give rows 700-1300 (E-039) -> height first
    _, old_order = _apply((400, 600), [("y", 700), ("h", 400)], 1200)   # what horizon_ae used to send
    assert old_order[0] == (700, 600)                                      # rows 700-1300: past the edge
    assert plan_region_update((400, 600), (700, 400), 1200) == [("h", 400), ("y", 700)]
    # moving up: start row first is safe
    assert plan_region_update((700, 400), (300, 800), 1200) == [("y", 300), ("h", 800)]
    assert plan_region_update((300, 500), (300, 500), 1200) == []
    assert plan_region_update(None, (380, 500), 1200) == [("y", 0), ("h", 500), ("y", 380)]
    with pytest.raises(ValueError):
        plan_region_update((0, 100), (900, 400), 1200)
