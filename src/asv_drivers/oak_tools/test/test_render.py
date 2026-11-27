import math

import numpy as np
import pytest

from oak_tools import lr_specs
from oak_tools.geometry import camera_rotation, intrinsics_from_hfov
from oak_tools.render import AutoExposure, Buoy, RayGrid, cast, depth_mm, project, radiance, to_bgr8

W, H = 480, 300
K4 = intrinsics_from_hfov(W, H, 82.0)
GRID = RayGrid(*K4, W, H)
CAM = np.array([0.4, 0.0, 0.8])


def test_buoy_appears_where_the_pinhole_model_says():
    r = camera_rotation(0.05, -0.03, 0.0, mount_rpy=(0, math.radians(8), 0))
    b = Buoy(10.0, 1.0, 0.23, 1.0, "red")
    t, kind, _, idx = cast(GRID, r, CAM, [b])
    # a point on the buoy surface facing the camera, half way up
    u, v, z = project(GRID.k, r, CAM, [b.x - b.radius, b.y, 0.5])
    i = int(round(v)) * W + int(round(u))
    assert kind[i] == 2 and idx[i] == 0
    assert t[i] == pytest.approx(z, rel=0.03)


def test_water_depth_is_camera_z_of_the_plane():
    r = camera_rotation(0, 0)
    t, kind, _, _ = cast(GRID, r, CAM, [])
    v = int(H * 0.8)
    i = v * W + W // 2
    assert kind[i] == 1
    # level camera: Z = h * f / (v - cy)
    assert t[i] == pytest.approx(0.8 * K4[1] / (v - K4[3]), rel=1e-4)
    assert kind[(H // 4) * W + W // 2] == 0  # sky


def test_depth_validity_and_noise_model():
    r = camera_rotation(0, 0)
    hit = cast(GRID, r, CAM, [])
    d0 = depth_mm(GRID, hit, 736.0, 0.15, 0.3, max_range_m=30.0)
    assert d0[: H // 4].max() == 0                        # sky invalid
    assert d0[-1, W // 2] > 0                              # near water valid
    rng = np.random.default_rng(1)
    d = depth_mm(GRID, hit, 736.0, 0.15, 0.3, rng=rng, dropout=0.0).astype(float)
    v = int(K4[3] + 0.8 * K4[1] / 10.0)                    # row of water 10 m away
    row = d[v][d[v] > 0] / 1000.0
    sigma = lr_specs.depth_sigma_m(10.0, 736.0, 0.15, 0.3)
    assert np.std(row) == pytest.approx(sigma, rel=0.25)


def test_metering_the_water_band_brightens_the_water():
    r = camera_rotation(0, 0)
    hit = cast(GRID, r, CAM, [])
    rad = radiance(GRID, r, hit, [])
    whole, band = AutoExposure(), AutoExposure()
    region = (0, H // 2, W, H // 4)
    for _ in range(40):
        g_whole = whole.step(rad)
        g_band = band.step(rad, region)
    water = (slice(H // 2, H // 2 + H // 4), slice(0, W))
    lw = to_bgr8(rad, g_whole)[water].mean()
    lb = to_bgr8(rad, g_band)[water].mean()
    assert lb > 1.3 * lw
