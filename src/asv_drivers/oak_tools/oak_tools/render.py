"""Synthetic camera for simulation: sky, water and buoys seen from a rocking boat.

Ray casting on a pixel grid with numpy (no OpenGL), so it runs anywhere CI runs. The
point is not realism but *geometric truth*: every buoy lands on the pixel the pinhole
model predicts for the boat's attitude, and the depth image is the camera-frame Z of the
surface hit. That makes it a test fixture for anything that turns pixels into metres
(horizon tiling, water-plane ranging, stereo ranging) and for the exposure-region logic.

Buoys are vertical cylinders standing on the water (z = 0 in the level frame); a 39 in
Sur-Mark is ~ (r 0.23, h 1.0), an A-0 buoy ~ (r 0.10, h 0.15).
"""

from dataclasses import dataclass

import numpy as np

from .geometry import k_matrix

COLORS = {
    "red": (0.80, 0.08, 0.06),
    "green": (0.05, 0.55, 0.15),
    "black": (0.04, 0.04, 0.04),
    "yellow": (0.95, 0.80, 0.05),
    "white": (0.92, 0.92, 0.92),
    "beige": (0.80, 0.72, 0.55),
}


@dataclass
class Buoy:
    x: float
    y: float
    radius: float
    height: float
    color: str = "red"


@dataclass
class View:
    """What a frame needs: intrinsics, image size, camera rotation and position (level frame)."""
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    r_level_cam: np.ndarray
    cam_pos: np.ndarray


class RayGrid:
    """Camera-frame rays (z = 1) for every pixel centre, cached per image size."""

    def __init__(self, fx, fy, cx, cy, width, height):
        u, v = np.meshgrid(np.arange(width, dtype=np.float32), np.arange(height, dtype=np.float32))
        self.shape = (height, width)
        self.rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], axis=-1).reshape(-1, 3)
        self.k = k_matrix(fx, fy, cx, cy)


class Hit(tuple):
    """(t, kind, shade, idx) plus the level-frame ray directions `d`, reused by radiance()."""

    def __new__(cls, t, kind, shade, idx, d):
        obj = super().__new__(cls, (t, kind, shade, idx))
        obj.d = d
        return obj


def _buoy_pixels(grid, r_level_cam, cam_pos, b, margin=2):
    """Flat pixel indices that can see buoy `b` (projected bounding box), None for "all",
    or an empty array when it is out of view. Keeps ray casting proportional to what the
    buoys cover instead of buoys x pixels."""
    h, w = grid.shape
    corners = np.array([[b.x + dx, b.y + dy, z] for dx in (-b.radius, b.radius)
                        for dy in (-b.radius, b.radius) for z in (0.0, b.height)])
    pc = (corners - np.asarray(cam_pos)) @ np.asarray(r_level_cam)   # R^T (p - c), row-wise
    if np.any(pc[:, 2] <= 0.05):
        return None
    k = grid.k
    u = k[0, 0] * pc[:, 0] / pc[:, 2] + k[0, 2]
    v = k[1, 1] * pc[:, 1] / pc[:, 2] + k[1, 2]
    u0, u1 = int(max(0, np.floor(u.min()) - margin)), int(min(w, np.ceil(u.max()) + margin + 1))
    v0, v1 = int(max(0, np.floor(v.min()) - margin)), int(min(h, np.ceil(v.max()) + margin + 1))
    if u0 >= u1 or v0 >= v1:
        return np.empty(0, dtype=np.int64)
    return np.add.outer(np.arange(v0, v1) * w, np.arange(u0, u1)).ravel()


def cast(grid, r_level_cam, cam_pos, buoys, max_water_range=200.0):
    """Intersect every ray with water and buoys.

    Returns Hit (t, kind, shade, buoy_index): t is the hit parameter along the z = 1 ray,
    i.e. exactly the camera-frame depth Z; kind 0 sky, 1 water, 2 buoy.
    """
    d = grid.rays @ np.asarray(r_level_cam, dtype=np.float32).T   # level-frame directions
    c = np.asarray(cam_pos, dtype=np.float32)
    n = d.shape[0]
    t = np.full(n, np.inf, dtype=np.float32)
    kind = np.zeros(n, dtype=np.uint8)
    idx = np.full(n, -1, dtype=np.int16)
    shade = np.ones(n, dtype=np.float32)

    dz = d[:, 2]
    down = np.flatnonzero(dz < -1e-6)
    tw = -c[2] / dz[down]
    near = np.hypot(d[down, 0] * tw, d[down, 1] * tw) < max_water_range
    t[down[near]] = tw[near]
    kind[down[near]] = 1

    for i, b in enumerate(buoys):
        sel = _buoy_pixels(grid, r_level_cam, c, b)
        if sel is None:
            sel = np.arange(n)
        if sel.size == 0:
            continue
        ds = d[sel]
        dxy = ds[:, :2]
        a = np.einsum("ij,ij->i", dxy, dxy)
        oc = c[:2] - np.array([b.x, b.y], dtype=np.float32)
        bb = 2.0 * (dxy @ oc)
        cc = float(oc @ oc) - b.radius * b.radius
        disc = bb * bb - 4.0 * a * cc
        ok = (disc >= 0) & (a > 1e-12)
        t1 = np.full(sel.size, np.inf, dtype=np.float32)
        t1[ok] = (-bb[ok] - np.sqrt(disc[ok])) / (2.0 * a[ok])
        with np.errstate(invalid="ignore"):
            z1 = c[2] + t1 * ds[:, 2]
            side = ok & (t1 > 0) & (z1 >= 0.0) & (z1 <= b.height) & (t1 < t[sel])
        if np.any(side):
            s_idx = sel[side]
            px = c[0] + t1[side] * ds[side, 0] - b.x
            py = c[1] + t1[side] * ds[side, 1] - b.y
            # Lambert-ish shading from a light behind the camera, to give the buoy shape.
            ndotl = np.clip(-(px * ds[side, 0] + py * ds[side, 1]) / (b.radius * np.sqrt(a[side]) + 1e-9), 0.0, 1.0)
            t[s_idx] = t1[side]
            kind[s_idx] = 2
            idx[s_idx] = i
            shade[s_idx] = 0.55 + 0.45 * ndotl
        # flat top
        with np.errstate(divide="ignore", invalid="ignore"):
            tc = (b.height - c[2]) / ds[:, 2]
            cx_ = c[0] + tc * ds[:, 0] - b.x
            cy_ = c[1] + tc * ds[:, 1] - b.y
            top = np.isfinite(tc) & (tc > 0) & (cx_ * cx_ + cy_ * cy_ <= b.radius * b.radius) & (tc < t[sel])
        if np.any(top):
            s_idx = sel[top]
            t[s_idx] = tc[top]
            kind[s_idx] = 2
            idx[s_idx] = i
            shade[s_idx] = 1.0
    return Hit(t, kind, shade, idx, d)


_NOISE = np.random.default_rng(12345).standard_normal(1 << 20).astype(np.float32)


def _noise(rng, n):
    """n standard-normal samples from a fixed table at a random offset: cheap per frame."""
    off = int(rng.integers(0, _NOISE.size))
    reps = -(-(off + n) // _NOISE.size)
    return np.tile(_NOISE, reps)[off:off + n] if reps > 1 else _NOISE[off:off + n]


def radiance(grid, r_level_cam, hit, buoys, rng=None):
    """Scene radiance (linear, float32 HxWx3, ~0..2) for a cast result.

    The sky is ~2-4x brighter than the water, as on a sunny day, which is exactly why
    whole-frame auto-exposure under-exposes buoys.
    """
    t, kind, shade, idx = hit
    d = getattr(hit, "d", None)
    if d is None:
        d = grid.rays @ np.asarray(r_level_cam, dtype=np.float32).T
    out = np.empty((t.shape[0], 3), dtype=np.float32)

    sky = np.flatnonzero(kind == 0)
    if sky.size:
        ds = d[sky]
        e = np.clip(ds[:, 2] / np.sqrt(np.einsum("ij,ij->i", ds, ds)), 0.0, 1.0)[:, None]
        out[sky] = (1.0 - e) * np.array([1.55, 1.60, 1.65], np.float32) + e * np.array([0.75, 1.0, 1.55], np.float32)

    water = np.flatnonzero(kind == 1)
    if water.size:
        haze = np.clip(t[water] / 60.0, 0.0, 1.0)[:, None]
        w = (1.0 - haze) * np.array([0.10, 0.22, 0.26], np.float32) + haze * np.array([0.55, 0.62, 0.66], np.float32)
        if rng is not None:
            w *= (1.0 + 0.12 * _noise(rng, water.size))[:, None]
        out[water] = w

    bu = np.flatnonzero(kind == 2)
    if bu.size:
        cols = np.array([COLORS.get(b.color, COLORS["white"]) for b in buoys], dtype=np.float32)
        out[bu] = cols[idx[bu]] * shade[bu, None] * 1.1
    return out.reshape(grid.shape + (3,))


def depth_mm(grid, hit, f_stereo_px, baseline_m, sigma_d_px, max_range_m=30.0, min_range_m=0.5,
             dropout=0.02, rng=None):
    """Stereo-like depth (uint16 mm, 0 = invalid) for a cast result.

    Sky is invalid, water beyond `max_range_m` is invalid (no texture to match), and noise
    follows the stereo error model dZ = Z^2 sigma_d / (f B).
    """
    t, kind, _, _ = hit
    z = t.copy()
    valid = (kind > 0) & np.isfinite(z) & (z <= max_range_m) & (z >= min_range_m)
    if rng is not None:
        with np.errstate(invalid="ignore"):
            sigma = z * z * sigma_d_px / (f_stereo_px * baseline_m)
        z = z + np.where(valid, sigma, 0.0) * _noise(rng, z.shape[0])
        valid &= rng.random(z.shape[0], dtype=np.float32) > dropout
    with np.errstate(invalid="ignore"):
        out = np.where(valid, np.clip(z * 1000.0, 0, 65535), 0).astype(np.uint16)
    return out.reshape(grid.shape)


class AutoExposure:
    """First-order model of the camera's AE loop metering a region of interest.

    gain converges so that the mean luminance inside the region approaches `target`.
    Exists so simulation shows what horizon_ae is for: meter the sky and the water goes
    dark; meter the water band and buoys are well exposed.
    """

    def __init__(self, target=0.45, speed=0.35, gain=1.0):
        self.target = target
        self.speed = speed
        self.gain = gain

    def step(self, radiance_img, region=None):
        """region = (x, y, w, h) in pixels of this image, or None for the whole frame."""
        lum = radiance_img @ np.array([0.299, 0.587, 0.114], dtype=np.float32)
        if region is not None:
            x, y, w, h = region
            sub = lum[max(0, y):y + h, max(0, x):x + w]
            if sub.size:
                lum = sub
        mean = float(np.mean(lum)) * self.gain
        if mean > 1e-6:
            self.gain *= (self.target / mean) ** self.speed
        return self.gain


_GAMMA_LUT = (np.linspace(0.0, 1.0, 4096) ** (1.0 / 2.2) * 255.0 + 0.5).astype(np.uint8)


def to_bgr8(radiance_img, gain, rng=None):
    """Expose, apply a display gamma (lookup table) and quantise to 8-bit BGR ('bgr8')."""
    q = np.clip(radiance_img * (gain * 4095.0), 0, 4095).astype(np.int16)
    img = _GAMMA_LUT[q]
    if rng is not None:  # a little sensor noise (+/-2 levels)
        n = (_noise(rng, img.size) * 2.0).astype(np.int16).reshape(img.shape)
        img = np.clip(img.astype(np.int16) + n, 0, 255).astype(np.uint8)
    return np.ascontiguousarray(img[..., ::-1])


def project(k, r_level_cam, cam_pos, point):
    """Pixel (u, v) and camera Z of a level-frame point, or None if behind the camera."""
    pc = np.asarray(r_level_cam).T @ (np.asarray(point, dtype=float) - np.asarray(cam_pos, dtype=float))
    if pc[2] <= 0:
        return None
    uvw = np.asarray(k) @ pc
    return uvw[0] / uvw[2], uvw[1] / uvw[2], pc[2]
