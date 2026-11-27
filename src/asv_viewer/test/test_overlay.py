import numpy as np
import pytest

from asv_viewer.core import overlay


def test_to_bgr_encodings():
    rgb = np.zeros((2, 3, 3), np.uint8)
    rgb[..., 0] = 255  # red in RGB
    out = overlay.to_bgr(rgb.tobytes(), 3, 2, 'rgb8')
    assert out.shape == (2, 3, 3) and out[0, 0, 2] == 255 and out[0, 0, 0] == 0
    bgr = overlay.to_bgr(rgb.tobytes(), 3, 2, 'bgr8')
    assert bgr[0, 0, 0] == 255
    with pytest.raises(ValueError):
        overlay.to_bgr(b'', 3, 2, 'nv12')


def test_to_bgr_respects_row_padding():
    rows = np.zeros((2, 12), np.uint8)   # 3 px * 3 ch = 9 bytes + 3 padding per row
    rows[:, :9] = 7
    out = overlay.to_bgr(rows.tobytes(), 3, 2, 'bgr8', step=12)
    assert out.shape == (2, 3, 3) and (out == 7).all()


def test_depth_formats():
    d = np.array([[1000, 0], [2500, 30000]], '<u2')
    assert (overlay.to_depth_mm(d.tobytes(), 2, 2, '16UC1') == d).all()
    f = np.array([[1.0, np.nan], [2.5, 30.0]], '<f4')
    assert (overlay.to_depth_mm(f.tobytes(), 2, 2, '32FC1') == d).all()


def test_depth_at_median_ignores_invalid():
    d = np.zeros((100, 160), np.uint16)
    d[40:60, 70:90] = 3000
    d[50, 80] = 0
    r = overlay.depth_at(d, 80 / 159, 50 / 99, window=7)
    assert r.metres == pytest.approx(3.0) and 0.9 < r.valid_fraction < 1.0
    assert overlay.depth_at(d, 0.0, 0.0).metres is None


def test_centre_median_matches_probe_box():
    from math import isclose
    d = np.zeros((800, 1280), np.uint16)
    x0, y0, x1, y1 = overlay.centre_roi(d.shape)
    assert (x1 - x0, y1 - y0) == (128, 80)
    d[y0:y1, x0:x1] = 3700
    r = overlay.centre_median(d)
    assert isclose(r.metres, 3.7) and r.valid_fraction == 1.0


def test_compose_modes_and_sizes():
    colour = np.full((400, 640, 3), 100, np.uint8)
    depth = np.full((200, 320), 2000, np.uint16)
    for mode in ('colour', 'blend', 'depth'):
        img = overlay.compose(colour, depth, mode, 960)
        assert img.shape == (600, 960, 3)
    assert (overlay.compose(colour, None, 'blend', 960) == 100).all()
    waiting = overlay.compose(None, None, 'blend', 640)
    assert waiting.shape == (400, 640, 3)
    assert overlay.encode_jpeg(waiting)[:2] == b'\xff\xd8'


def test_colorize_invalid_is_black():
    d = np.array([[0, 1000, 20000]], np.uint16)
    c = overlay.colorize_depth(d)
    assert (c[0, 0] == 0).all() and c[0, 1].any() and c[0, 2].any()
