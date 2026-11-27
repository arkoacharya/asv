"""OAK-D LR facts and the stereo error model, in one place.

Everything else (probe verdicts, the fake camera, the docs' range table) takes its numbers
from here, so a different lens or a different camera is a one-file change.

Geometry is Luxonis's (depthai_descriptions, OAK-D-LR): three AR0234 sensors in a row,
CAM_A (centre, used as "rgb") at the origin, CAM_B (left) 10 cm to its left and CAM_C
(right) 5 cm to its right, so the stereo pair B-C has a 15 cm baseline.
"""

import math

SENSOR_WIDTH = 1920
SENSOR_HEIGHT = 1200

# Board sockets as depthai names them.
SOCKET_RGB = "CAM_A"
SOCKET_LEFT = "CAM_B"
SOCKET_RIGHT = "CAM_C"

# Camera positions along the body y axis (left positive), metres, relative to CAM_A.
CAMERA_Y_M = {SOCKET_RGB: 0.0, SOCKET_LEFT: 0.10, SOCKET_RIGHT: -0.05}

# Nominal baselines (cm) the factory calibration should reproduce to a few mm.
BASELINE_CM = {
    (SOCKET_LEFT, SOCKET_RIGHT): 15.0,
    (SOCKET_RGB, SOCKET_LEFT): 10.0,
    (SOCKET_RGB, SOCKET_RIGHT): 5.0,
}

# Horizontal field of view of the standard lens (Luxonis spec table lists 82 deg).
# The probe reports the calibrated value; this is only used when there is no calibration
# (simulation, docs).
NOMINAL_HFOV_DEG = 82.0

# Stereo configuration used on the boat (see asv_bringup/config/boat/oak.yaml).
STEREO_WIDTH = 1280
STEREO_HEIGHT = 800
MAX_DISPARITY = 95          # DISPARITY_96 cost volume: 0..95 px, no extended disparity
# Realistic 1-sigma disparity noise on outdoor texture with subpixel on. Luxonis's own
# "<2 % error to 5.5 m at 82 deg HFOV" figure implies ~0.4 px; good texture gives ~0.2 px.
DISPARITY_SIGMA_PX = 0.3


def focal_px(width_px, hfov_deg):
    """Pinhole focal length in pixels for an image `width_px` wide spanning `hfov_deg`."""
    return (width_px / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)


def depth_sigma_m(z_m, f_px, baseline_m, sigma_d_px=DISPARITY_SIGMA_PX):
    """1-sigma stereo depth error: dZ = Z^2 * sigma_d / (f * B). Grows with distance squared."""
    return z_m * z_m * sigma_d_px / (f_px * baseline_m)


def min_depth_m(f_px, baseline_m, max_disparity_px=MAX_DISPARITY):
    """Closest depth the stereo engine can measure: Z_min = f * B / d_max."""
    return f_px * baseline_m / max_disparity_px


def pixels_on_target(size_m, z_m, f_px):
    """How many pixels an object `size_m` wide covers at distance `z_m`."""
    return f_px * size_m / z_m


def range_table(distances_m=(2, 5, 10, 15, 20, 25), hfov_deg=NOMINAL_HFOV_DEG,
                sigma_d_px=DISPARITY_SIGMA_PX):
    """Rows of (Z, stereo sigma, A-0 buoy width in px at full colour resolution)."""
    f_stereo = focal_px(STEREO_WIDTH, hfov_deg)
    f_rgb = focal_px(SENSOR_WIDTH, hfov_deg)
    b = BASELINE_CM[(SOCKET_LEFT, SOCKET_RIGHT)] / 100.0
    return [(z, depth_sigma_m(z, f_stereo, b, sigma_d_px), pixels_on_target(0.203, z, f_rgb))
            for z in distances_m]
