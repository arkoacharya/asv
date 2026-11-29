"""Camera views for the console: colour, annotated (detections drawn on the frame they came
from), depth, and colour + depth blend. ROS-free: numpy + OpenCV.

Detections are drawn here, on the boat, rather than in the browser: the boxes then belong to
the frame they were computed from, whatever the Wi-Fi latency (a browser overlay on an MJPEG
stream drifts by the stream's delay). The browser draws only what does not depend on one
frame: the heading tape, the horizon and the detection list.

Each view is rendered at most once per period and shared by every browser (FrameCache), so a
second laptop costs bandwidth, not CPU.
"""
import math
import threading
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

# BGR colours by class name fragment (first match wins). Port red / starboard green as on a chart.
CLASS_COLOURS = (
    ('red', (40, 40, 230)), ('green', (60, 200, 60)), ('black', (40, 40, 40)), ('yellow', (0, 215, 255)),
    ('white', (235, 235, 235)), ('blue', (230, 120, 30)), ('orange', (0, 140, 255)), ('dock', (120, 200, 230)),
    ('banner', (200, 170, 60)), ('boat', (200, 80, 200)), ('vessel', (200, 80, 200)),
)
DEFAULT_COLOUR = (0, 220, 255)


def class_colour(name: str) -> Tuple[int, int, int]:
    n = (name or '').lower()
    for frag, c in CLASS_COLOURS:
        if frag in n:
            return c
    return DEFAULT_COLOUR


def resize_to_width(img: np.ndarray, width: int) -> np.ndarray:
    h, w = img.shape[:2]
    if w == width:
        return img
    return cv2.resize(img, (width, max(1, int(round(h * width / w)))),
                      interpolation=cv2.INTER_AREA if width < w else cv2.INTER_LINEAR)


def colorize_depth(depth_mm: np.ndarray, min_m: float = 0.5, max_m: float = 30.0) -> np.ndarray:
    """Red = near, blue = far on a log scale; black = no depth (as asv_viewer)."""
    d = depth_mm.astype(np.float32) / 1000.0
    valid = d > 0
    t = np.zeros_like(d)
    lo, hi = math.log(min_m), math.log(max_m)
    t[valid] = (np.log(np.clip(d[valid], min_m, max_m)) - lo) / (hi - lo)
    img = cv2.applyColorMap((255 * (1.0 - t)).astype(np.uint8), cv2.COLORMAP_TURBO)
    img[~valid] = 0
    return img


def depth_at(depth_mm: np.ndarray, u: float, v: float, window: int = 7) -> Dict[str, object]:
    h, w = depth_mm.shape[:2]
    x, y = min(w - 1, max(0, int(u * w))), min(h - 1, max(0, int(v * h)))
    r = window // 2
    patch = depth_mm[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1]
    vals = patch[patch > 0]
    return {'metres': round(float(np.median(vals)) / 1000.0, 3) if vals.size else None,
            'valid_fraction': round(vals.size / max(1, patch.size), 3), 'pixel': [x, y]}


def _label(img, text, org, colour, scale=0.5, thick=1):
    x, y = org
    (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thick)
    y = max(th + 4, y)
    cv2.rectangle(img, (x, y - th - 4), (x + tw + 6, y + base - 1), (16, 20, 24), -1)
    cv2.putText(img, text, (x + 3, y - 2), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, thick, cv2.LINE_AA)


def draw_detections(img: np.ndarray, items: Sequence[Dict[str, object]]) -> None:
    """Boxes in normalized coordinates (x, y = top-left, w, h in [0, 1])."""
    h, w = img.shape[:2]
    scale = max(0.4, min(0.8, w / 1600.0))
    for d in items:
        try:
            x0, y0 = int(float(d['x']) * w), int(float(d['y']) * h)
            x1, y1 = int((float(d['x']) + float(d['w'])) * w), int((float(d['y']) + float(d['h'])) * h)
        except (KeyError, TypeError, ValueError):
            continue
        c = class_colour(str(d.get('cls', '')))
        thick = 2 if (d.get('conf') or 0) >= 0.5 else 1
        cv2.rectangle(img, (x0, y0), (x1, y1), (16, 20, 24), thick + 2)
        cv2.rectangle(img, (x0, y0), (x1, y1), c, thick)
        parts = [str(d.get('cls', '?'))]
        if d.get('conf') is not None:
            parts.append(f'{float(d["conf"]):.2f}')
        if d.get('range_m') is not None:
            parts.append(f'{float(d["range_m"]):.1f} m')
        if d.get('track') is not None:
            parts.append(f'#{d["track"]}')
        _label(img, ' '.join(parts), (x0, y0 - 3), (240, 240, 240), scale)


def draw_banner(img: np.ndarray, text: str, colour=(60, 60, 230)) -> None:
    h, w = img.shape[:2]
    scale = max(0.6, w / 1200.0)
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
    x, y = (w - tw) // 2, h // 2
    cv2.rectangle(img, (x - 14, y - th - 14), (x + tw + 14, y + 14), (16, 20, 24), -1)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 2, cv2.LINE_AA)


def placeholder(width: int, text: str, sub: str = '') -> np.ndarray:
    img = np.full((int(width * 0.625), width, 3), (36, 30, 24), np.uint8)
    draw_banner(img, text, (200, 200, 200))
    if sub:
        _label(img, sub, (12, img.shape[0] - 14), (180, 180, 180), 0.45)
    return img


def compose(view: str, colour: Optional[np.ndarray], depth_mm: Optional[np.ndarray],
            detections: Sequence[Dict[str, object]], width: int, depth_range=(0.5, 30.0),
            stale_text: str = '') -> np.ndarray:
    if view == 'depth':
        if depth_mm is None:
            return placeholder(width, 'NO DEPTH', stale_text)
        return resize_to_width(colorize_depth(depth_mm, *depth_range), width)
    if colour is None:
        return placeholder(width, 'NO CAMERA', stale_text)
    img = resize_to_width(colour, width).copy()
    if view == 'blend' and depth_mm is not None:
        d = cv2.resize(colorize_depth(depth_mm, *depth_range), (img.shape[1], img.shape[0]),
                       interpolation=cv2.INTER_NEAREST)
        mask = d.any(axis=2)
        img[mask] = (0.45 * img[mask] + 0.55 * d[mask]).astype(np.uint8)
    if view == 'annotated' and detections:
        draw_detections(img, detections)
    return img


def encode_jpeg(img: np.ndarray, quality: int = 75) -> bytes:
    ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError('JPEG encoding failed')
    return buf.tobytes()


class FrameCache:
    """Render each (view, width) at most once per period, whoever asks."""

    def __init__(self, render: Callable[[str, int], bytes], period_s: float):
        self._render = render
        self.period = period_s
        self._lock = threading.Lock()
        self._frames: Dict[Tuple[str, int], Tuple[float, int, bytes]] = {}

    def get(self, view: str, width: int) -> Tuple[int, bytes]:
        key = (view, width)
        with self._lock:
            t, seq, data = self._frames.get(key, (-1e9, 0, b''))
            now = time.monotonic()
            if now - t >= self.period or not data:
                data = self._render(view, width)
                seq += 1
                self._frames[key] = (now, seq, data)
                if len(self._frames) > 12:          # widths a stale page asked for once
                    oldest = min(self._frames, key=lambda k: self._frames[k][0])
                    self._frames.pop(oldest, None)
            return seq, data


def snapshot_name(prefix: str = 'frame') -> str:
    return f'{prefix}_{time.strftime("%Y%m%d-%H%M%S")}_{int(time.time() * 1000) % 1000:03d}'


def as_list(v) -> List:
    return list(v) if isinstance(v, (list, tuple)) else []
