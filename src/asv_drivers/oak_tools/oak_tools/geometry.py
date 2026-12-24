"""Camera geometry relative to the water plane.

Conventions
-----------
* Level frame: `base_footprint` (REP-103 x forward, y left, z up, origin on the water
  surface under the boat). Gravity is -z. The 200 Hz attitude lives in
  base_footprint -> base_link, so TF base_footprint -> camera gives the camera's true
  orientation relative to the water.
* Camera frame: ROS optical frame (x right, y down, z forward), pinhole intrinsics K.
  The OAK-D LR colour stream is undistorted on the device, so K is the whole model.
* `R_level_cam` rotates camera-frame vectors into the level frame (columns = camera axes
  expressed in the level frame); this is what tf2 lookup_transform(level, camera) returns.

Used by horizon_ae (exposure band), fake_oak (rendering) and, later, the detector's
horizon-band tiling and camera ranging. The functions are pure and unit-tested.
"""

import math

import numpy as np


def intrinsics_from_hfov(width, height, hfov_deg):
    """Square-pixel pinhole intrinsics (fx, fy, cx, cy) for a centred principal point."""
    f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return f, f, (width - 1) / 2.0, (height - 1) / 2.0


def k_matrix(fx, fy, cx, cy):
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])


def k_from_camera_info(k_row_major):
    """3x3 K from sensor_msgs/CameraInfo.k (row-major 9 values)."""
    return np.asarray(k_row_major, dtype=float).reshape(3, 3)


def scale_k(k, sx, sy):
    """Intrinsics of the same camera after resizing the image by (sx, sy)."""
    out = np.array(k, dtype=float)
    out[0, :] *= sx
    out[1, :] *= sy
    return out


def quat_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rpy_to_matrix(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll), the URDF/tf convention."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


# Rotation from a FLU body frame (x forward, y left, z up) to the optical frame
# convention, i.e. R_body_optical: columns are optical x (right), y (down), z (forward)
# expressed in the body frame. Same as the URDF optical joint rpy = (-pi/2, 0, -pi/2).
R_BODY_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def camera_rotation(roll, pitch, yaw=0.0, mount_rpy=(0.0, 0.0, 0.0)):
    """R_level_cam for a hull attitude (roll, pitch, yaw) and a camera mount (URDF rpy)."""
    return rpy_to_matrix(roll, pitch, yaw) @ rpy_to_matrix(*mount_rpy) @ R_BODY_OPTICAL


def up_in_camera(r_level_cam):
    """The level frame's up vector expressed in camera coordinates."""
    return np.asarray(r_level_cam).T @ np.array([0.0, 0.0, 1.0])


def horizon_line(k, r_level_cam):
    """Image line (a, b, c), a*u + b*v + c = 0, where rays are parallel to the water.

    The vanishing line of a plane with normal n_c (in camera coordinates) is K^-T n_c.
    Pixels with a*u + b*v + c > 0 look above the horizon.
    """
    n_c = up_in_camera(r_level_cam)
    line = np.linalg.inv(np.asarray(k, dtype=float)).T @ n_c
    return line / np.linalg.norm(line[:2]) if np.linalg.norm(line[:2]) > 0 else line


def horizon_row(line, u):
    """Row of the horizon at column u, or None when the horizon is vertical in the image."""
    a, b, c = line
    if abs(b) < 1e-12:
        return None
    return -(a * u + c) / b


def pixel_ray(k, u, v):
    """Un-normalised camera-frame ray through pixel (u, v), with z = 1."""
    kinv = np.linalg.inv(np.asarray(k, dtype=float))
    return kinv @ np.array([u, v, 1.0])


def elevation(k, r_level_cam, u, v):
    """Angle of the ray through (u, v) above the horizontal plane, radians."""
    r = pixel_ray(k, u, v)
    up = up_in_camera(r_level_cam)
    return math.asin(float(np.clip(up @ r / np.linalg.norm(r), -1.0, 1.0)))


def row_at_elevation(k, r_level_cam, u, elev_rad, height, search=(-2.0, 3.0), samples=64):
    """Row v at column u whose ray has elevation `elev_rad`, or None.

    Searches v in [search[0] * height, search[1] * height] so that rows just outside the
    image are found too (the caller clips). Works for any camera roll, including upside
    down, by locating a sign change first and refining it by bisection.
    """
    v_lo, v_hi = search[0] * height, search[1] * height
    vs = np.linspace(v_lo, v_hi, samples)
    f = [elevation(k, r_level_cam, u, v) - elev_rad for v in vs]
    for i in range(samples - 1):
        if f[i] == 0.0:
            return float(vs[i])
        if f[i] * f[i + 1] < 0.0:
            a, b, fa = vs[i], vs[i + 1], f[i]
            for _ in range(50):
                m = 0.5 * (a + b)
                fm = elevation(k, r_level_cam, u, m) - elev_rad
                if fa * fm <= 0.0:
                    b = m
                else:
                    a, fa = m, fm
            return float(0.5 * (a + b))
    return None


def water_band_rows(k, r_level_cam, width, height, elev_top_deg, elev_bottom_deg, columns=9):
    """Rows (top, bottom) bounding the band between two elevations across the image width.

    elev_top_deg is the upper edge (e.g. +2 deg, just above the horizon so tall marker tops
    are included); elev_bottom_deg the lower edge (e.g. -15 deg, water about 3 m away for a
    camera 0.8 m above it). With roll the band is tilted, so the axis-aligned rectangle is
    the hull of the band edges over `columns` sample columns. Returns None if neither edge
    crosses any sampled column (camera looking at the sky or straight down).
    """
    tops, bottoms = [], []
    for u in np.linspace(0.0, width - 1.0, columns):
        vt = row_at_elevation(k, r_level_cam, u, math.radians(elev_top_deg), height)
        vb = row_at_elevation(k, r_level_cam, u, math.radians(elev_bottom_deg), height)
        if vt is not None:
            tops.append(vt)
        if vb is not None:
            bottoms.append(vb)
    if not tops and not bottoms:
        return None
    top = min(tops) if tops else -float("inf")
    bottom = max(bottoms) if bottoms else float("inf")
    if top > bottom:  # camera upside down: the band runs the other way
        top, bottom = bottom, top
    return top, bottom


def clip_band(top, bottom, height, min_height_px):
    """Clip a row band to the image; enforce a minimum height. Returns (y, h) or None."""
    y0 = max(0.0, top)
    y1 = min(float(height), bottom)
    if y1 - y0 < 1.0:
        return None
    if y1 - y0 < min_height_px:
        c = 0.5 * (y0 + y1)
        y0 = max(0.0, c - min_height_px / 2.0)
        y1 = min(float(height), y0 + min_height_px)
        y0 = max(0.0, y1 - min_height_px)
    return int(math.floor(y0)), int(math.ceil(y1 - math.floor(y0)))


def water_distance(k, r_level_cam, cam_height_m, u, v):
    """Horizontal distance to where the ray through (u, v) meets the water, or None.

    This is the water-plane range cue of the architecture (cue 2), exposed here so the
    fake camera and its tests share one implementation with the future ranging node.
    """
    r = np.asarray(r_level_cam) @ pixel_ray(k, u, v)
    if r[2] >= -1e-9:
        return None
    t = cam_height_m / -r[2]
    return float(math.hypot(r[0] * t, r[1] * t))


def plan_region_update(old, new, sensor_h):
    """Parameter steps that move the AE window from `old` (y, h) to `new` (y, h) so that the
    window the camera receives after EVERY step lies inside the sensor (E-039).

    The driver sends a full window to the camera after each single parameter change, built
    from the new value and the stored other one. Start row first is safe iff new_y + old_h
    <= sensor_h; height first iff old_y + new_h <= sensor_h. Both can't fail together: their
    sum would exceed 2 * sensor_h while each valid window is <= sensor_h. With `old` unknown
    (first update, or the driver may have restarted with its file values), start row 0 first:
    any valid height fits at row 0. Returns [('y'|'h', value), ...].
    """
    ny, nh = int(new[0]), int(new[1])
    if ny < 0 or nh < 1 or ny + nh > sensor_h:
        raise ValueError("AE window %r does not fit a %d-row sensor" % ((ny, nh), sensor_h))
    if old is None:
        return [("y", 0), ("h", nh), ("y", ny)] if ny else [("y", 0), ("h", nh)]
    oy, oh = int(old[0]), int(old[1])
    steps = []
    if ny + oh <= sensor_h:
        if ny != oy:
            steps.append(("y", ny))
        if nh != oh:
            steps.append(("h", nh))
    else:
        if nh != oh:
            steps.append(("h", nh))
        if ny != oy:
            steps.append(("y", ny))
    return steps


class BandSmoother:
    """Union of recent bands with a deadband, so the exposure region is stable in waves.

    The boat pitches at the wave period (1-3 s). Taking the union over `window_s` gives a
    region that covers the water band through the whole wave cycle instead of chasing it;
    the camera's own auto-exposure loop needs several frames to settle, so chasing would
    only make exposure pump. A new region is emitted only when an edge moves by more than
    `deadband_px`.
    """

    def __init__(self, window_s=3.0, deadband_px=24):
        self.window_s = window_s
        self.deadband_px = deadband_px
        self._hist = []
        self._sent = None

    def add(self, t, top, bottom):
        self._hist.append((t, top, bottom))
        self._hist = [h for h in self._hist if t - h[0] <= self.window_s]

    def union(self):
        if not self._hist:
            return None
        return min(h[1] for h in self._hist), max(h[2] for h in self._hist)

    def update_due(self, region):
        """True if `region` (y, h) differs enough from the last one sent."""
        if region is None:
            return False
        if self._sent is None:
            return True
        y, h = region
        sy, sh = self._sent
        return abs(y - sy) > self.deadband_px or abs((y + h) - (sy + sh)) > self.deadband_px

    def mark_sent(self, region):
        self._sent = region

    @property
    def sent(self):
        return self._sent
