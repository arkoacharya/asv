"""Image composition for the live viewer. ROS-free: numpy + OpenCV only.

Depth is aligned to the colour camera (same field of view, possibly a different size), so a
point anywhere in the picture is addressed by normalized coordinates (u, v) in [0, 1] and
mapped into whichever image is needed.
"""
from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np

# Same centre box as oak_probe's target-depth check (probe_checks.depth_frame_stats).
CENTRE_ROI_FRACTION = 0.1


@dataclass
class DepthReading:
    metres: Optional[float]   # None when no valid pixel in the window
    valid_fraction: float     # share of valid pixels in the window
    pixel: Tuple[int, int]    # (x, y) in the depth image


def to_bgr(data: bytes, width: int, height: int, encoding: str, step: int = 0) -> np.ndarray:
    """sensor_msgs/Image payload -> BGR uint8 array. Raises ValueError on unknown encodings."""
    enc = encoding.lower()
    channels = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4, 'mono8': 1}.get(enc)
    if channels is None:
        raise ValueError(f'unsupported colour encoding {encoding!r}')
    row = step or width * channels
    a = np.frombuffer(data, np.uint8)
    if a.size < row * height:
        raise ValueError('image payload shorter than height x step')
    a = a[:row * height].reshape(height, row)[:, :width * channels].reshape(height, width, channels)
    if enc == 'bgr8':
        return a
    if enc == 'rgb8':
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(a, cv2.COLOR_BGRA2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR)
    return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)


def to_depth_mm(data: bytes, width: int, height: int, encoding: str, step: int = 0,
                big_endian: bool = False) -> np.ndarray:
    """sensor_msgs/Image 16UC1 (mm) or 32FC1 (m) payload -> uint16 mm array, 0 = invalid."""
    enc = encoding.upper()
    if enc in ('16UC1', 'MONO16'):
        dt = np.dtype('>u2' if big_endian else '<u2')
        row = (step or width * 2) // 2
        a = np.frombuffer(data, dt)[:row * height].reshape(height, row)[:, :width]
        return a.astype(np.uint16)
    if enc == '32FC1':
        dt = np.dtype('>f4' if big_endian else '<f4')
        row = (step or width * 4) // 4
        a = np.frombuffer(data, dt)[:row * height].reshape(height, row)[:, :width]
        a = np.nan_to_num(a, nan=0.0, posinf=0.0, neginf=0.0)
        return np.clip(a * 1000.0, 0, 65535).astype(np.uint16)
    raise ValueError(f'unsupported depth encoding {encoding!r}')


def depth_at(depth_mm: np.ndarray, u: float, v: float, window: int = 7) -> DepthReading:
    """Median depth of the valid pixels in a window x window box around (u, v)."""
    h, w = depth_mm.shape
    x = int(np.clip(round(u * (w - 1)), 0, w - 1))
    y = int(np.clip(round(v * (h - 1)), 0, h - 1))
    r = max(0, window // 2)
    box = depth_mm[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1]
    valid = box[box > 0]
    frac = float(valid.size) / float(box.size) if box.size else 0.0
    return DepthReading(float(np.median(valid)) / 1000.0 if valid.size else None, frac, (x, y))


def centre_roi(shape: Tuple[int, int], fraction: float = CENTRE_ROI_FRACTION) -> Tuple[int, int, int, int]:
    """(x0, y0, x1, y1) of the centred box used by the probe, in an image of `shape` (h, w)."""
    h, w = shape[:2]
    rh, rw = max(1, int(h * fraction)), max(1, int(w * fraction))
    y0, x0 = h // 2 - rh // 2, w // 2 - rw // 2
    return x0, y0, x0 + rw, y0 + rh


def centre_median(depth_mm: np.ndarray, fraction: float = CENTRE_ROI_FRACTION) -> DepthReading:
    """Exactly the probe's measurement: median of valid pixels in the centre box."""
    x0, y0, x1, y1 = centre_roi(depth_mm.shape, fraction)
    box = depth_mm[y0:y1, x0:x1]
    valid = box[box > 0]
    frac = float(valid.size) / float(box.size) if box.size else 0.0
    return DepthReading(float(np.median(valid)) / 1000.0 if valid.size else None, frac,
                        ((x0 + x1) // 2, (y0 + y1) // 2))


def colorize_depth(depth_mm: np.ndarray, min_m: float = 0.5, max_m: float = 20.0) -> np.ndarray:
    """Depth -> BGR: near = red, far = blue (TURBO), invalid = black. Log scale, so 1-20 m
    all get visible contrast."""
    d = depth_mm.astype(np.float32) / 1000.0
    valid = d > 0
    lo, hi = np.log(min_m), np.log(max_m)
    t = np.zeros_like(d)
    t[valid] = (np.log(np.clip(d[valid], min_m, max_m)) - lo) / (hi - lo)
    img = cv2.applyColorMap((255 - t * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    img[~valid] = 0
    return img


def compose(colour: Optional[np.ndarray], depth_mm: Optional[np.ndarray], mode: str,
            out_width: int, min_m: float = 0.5, max_m: float = 20.0, alpha: float = 0.45) -> np.ndarray:
    """Frame shown in the browser. mode: 'colour', 'blend' or 'depth'."""
    base = colour
    if base is None and depth_mm is not None:
        base = np.zeros((depth_mm.shape[0], depth_mm.shape[1], 3), np.uint8)
    if base is None:
        img = np.zeros((int(out_width * 10 / 16), out_width, 3), np.uint8)
        cv2.putText(img, 'waiting for images', (20, img.shape[0] // 2), cv2.FONT_HERSHEY_SIMPLEX,
                    1.0, (200, 200, 200), 2, cv2.LINE_AA)
        return img
    scale = out_width / float(base.shape[1])
    size = (out_width, max(1, int(round(base.shape[0] * scale))))
    img = cv2.resize(base, size, interpolation=cv2.INTER_AREA)
    if depth_mm is not None and mode in ('blend', 'depth'):
        dcol = cv2.resize(colorize_depth(depth_mm, min_m, max_m), size, interpolation=cv2.INTER_NEAREST)
        if mode == 'depth':
            img = dcol
        else:
            has = dcol.any(axis=2)
            img[has] = cv2.addWeighted(img, 1.0 - alpha, dcol, alpha, 0)[has]
    return img


def draw_centre_box(img: np.ndarray, reading: Optional[DepthReading]) -> None:
    x0, y0, x1, y1 = centre_roi(img.shape)
    cv2.rectangle(img, (x0, y0), (x1, y1), (0, 255, 255), 2)
    if reading is not None:
        txt = 'no depth' if reading.metres is None else '%.2f m (%d%% valid)' % (
            reading.metres, round(100 * reading.valid_fraction))
        _label(img, txt, (x0, max(18, y0 - 8)))


def draw_hud(img: np.ndarray, lines: List[Tuple[str, Tuple[int, int, int]]]) -> None:
    """Status lines top-left, each with its own colour (BGR)."""
    y = 22
    for text, colour in lines:
        _label(img, text, (8, y), colour)
        y += 22


def encode_jpeg(img: np.ndarray, quality: int = 75) -> bytes:
    ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError('JPEG encoding failed')
    return buf.tobytes()


def _label(img, text, org, colour=(255, 255, 255)):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 1, cv2.LINE_AA)
