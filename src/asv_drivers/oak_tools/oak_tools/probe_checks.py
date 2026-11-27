"""The probe's judgement, separated from the device code so it can be unit-tested.

Each check returns Check(level, name, message). The verdict is FAIL if any check FAILs;
WARNs are printed but do not fail the bench test.
"""

import math
from collections import Counter
from dataclasses import dataclass

from . import lr_specs
from .stats import percentile

PASS, WARN, FAIL, INFO = "PASS", "WARN", "FAIL", "INFO"


@dataclass
class Check:
    level: str
    name: str
    message: str


def verdict(checks):
    return FAIL if any(c.level == FAIL for c in checks) else PASS


# --------------------------------------------------------------------------- device

def check_device(dev):
    """dev: dict with name, product, platform, protocol ('usb'|'tcp'), usb_speed (str),
    sensors {socket: sensor name}."""
    out = []
    name = dev.get("name", "")
    if "LR" in name.upper():
        out.append(Check(PASS, "model", "%s (%s)" % (name, dev.get("product", ""))))
    else:
        out.append(Check(WARN, "model", "%s is not an OAK-D LR; the boat config assumes one" % name))
    if dev.get("platform") not in (None, "RVC2"):
        out.append(Check(WARN, "platform", "platform %s, the config is written for RVC2" % dev.get("platform")))

    if dev.get("protocol") == "tcp":
        out.append(Check(PASS, "link", "Ethernet/PoE (1 Gbit/s): fine for H.265 colour + depth"))
    else:
        speed = dev.get("usb_speed", "UNKNOWN")
        if speed in ("SUPER", "SUPER_PLUS"):
            out.append(Check(PASS, "link", "USB %s" % speed))
        elif speed == "HIGH":
            out.append(Check(FAIL, "link",
                             "USB 2 (HIGH): cable, port or hub is not USB 3. Depth plus colour "
                             "needs USB 3; use a short USB 3 cable straight into the Jetson"))
        else:
            out.append(Check(FAIL, "link", "USB speed %s" % speed))

    sensors = dev.get("sensors", {})
    expected = (lr_specs.SOCKET_RGB, lr_specs.SOCKET_LEFT, lr_specs.SOCKET_RIGHT)
    missing = [s for s in expected if s not in sensors]
    if missing:
        out.append(Check(FAIL, "sensors", "missing %s (found %s)" % (", ".join(missing), sensors)))
    else:
        names = {sensors[s] for s in expected}
        lvl = PASS if names == {"AR0234"} else WARN
        out.append(Check(lvl, "sensors", ", ".join("%s=%s" % (s, sensors[s]) for s in expected)))
    return out


# ---------------------------------------------------------------------- calibration

def rotation_angle_deg(r):
    """Angle of a 3x3 rotation matrix (nested lists)."""
    tr = r[0][0] + r[1][1] + r[2][2]
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0))))


def check_calibration(cal):
    """cal: dict with
        intrinsics {socket: [[fx,0,cx],[0,fy,cy],[0,0,1]]} at SENSOR_WIDTH x SENSOR_HEIGHT,
        baselines_cm {(a, b): value} from calibration (not spec),
        stereo_left, stereo_right (socket names),
        rotation_left_right (3x3) between the stereo cameras.
    """
    out = []
    w, h = lr_specs.SENSOR_WIDTH, lr_specs.SENSOR_HEIGHT
    intr = cal.get("intrinsics", {})
    if not intr:
        return [Check(FAIL, "calibration", "no calibration on the device EEPROM")]
    for sock in (lr_specs.SOCKET_RGB, lr_specs.SOCKET_LEFT, lr_specs.SOCKET_RIGHT):
        k = intr.get(sock)
        if k is None:
            out.append(Check(FAIL, "intrinsics %s" % sock, "missing"))
            continue
        fx, fy, cx, cy = k[0][0], k[1][1], k[0][2], k[1][2]
        hfov = math.degrees(2 * math.atan(w / 2.0 / fx)) if fx > 0 else float("nan")
        msg = "fx %.1f fy %.1f cx %.1f cy %.1f (HFOV %.1f deg)" % (fx, fy, cx, cy, hfov)
        lvl = PASS
        if not (fx > 0 and fy > 0) or abs(fx - fy) / fx > 0.02:
            lvl, msg = FAIL, msg + ": fx and fy disagree by more than 2 %"
        elif abs(cx - w / 2.0) > 0.1 * w or abs(cy - h / 2.0) > 0.1 * h:
            lvl, msg = WARN, msg + ": principal point far from the centre"
        elif not (50.0 <= hfov <= 120.0):
            lvl, msg = WARN, msg + ": unusual field of view for this camera"
        out.append(Check(lvl, "intrinsics %s" % sock, msg))

    for pair, nominal in lr_specs.BASELINE_CM.items():
        got = cal.get("baselines_cm", {}).get(pair)
        name = "baseline %s-%s" % pair
        if got is None:
            out.append(Check(FAIL if pair == (lr_specs.SOCKET_LEFT, lr_specs.SOCKET_RIGHT) else WARN,
                             name, "not in calibration"))
            continue
        err = abs(abs(got) - nominal)
        lvl = PASS if err <= 0.5 else (WARN if err <= 1.0 else FAIL)
        out.append(Check(lvl, name, "%.2f cm (nominal %.0f)" % (abs(got), nominal)))

    sl, sr = cal.get("stereo_left"), cal.get("stereo_right")
    if sl is not None and sr is not None:
        ok = (sl, sr) == (lr_specs.SOCKET_LEFT, lr_specs.SOCKET_RIGHT)
        out.append(Check(PASS if ok else WARN, "stereo pair",
                         "%s / %s%s" % (sl, sr, "" if ok else " (expected CAM_B / CAM_C: the 15 cm pair)")))
    rot = cal.get("rotation_left_right")
    if rot is not None:
        ang = rotation_angle_deg(rot)
        lvl = PASS if ang < 2.0 else WARN
        out.append(Check(lvl, "stereo rotation", "%.2f deg between left and right cameras" % ang))
    return out


# ---------------------------------------------------------------------------- streams

@dataclass
class StreamSummary:
    name: str
    frames: int
    fps: float
    drops: int
    drop_fraction: float
    latency_p50_ms: float
    latency_p95_ms: float
    latency_max_ms: float


def summarize_stream(name, samples, duration_s):
    """samples: list of (seq, latency_ms). Drops are counted against the most common
    sequence step, so a stream deliberately decimated on the device (step 2) is not
    reported as losing half its frames."""
    n = len(samples)
    if n == 0:
        return StreamSummary(name, 0, 0.0, 0, 1.0, float("nan"), float("nan"), float("nan"))
    seqs = [s for s, _ in samples]
    steps = [b - a for a, b in zip(seqs, seqs[1:]) if b > a]
    mode = Counter(steps).most_common(1)[0][0] if steps else 1
    drops = sum(max(0, round(st / mode) - 1) for st in steps)
    lat = [l for _, l in samples]
    return StreamSummary(name, n, n / duration_s if duration_s > 0 else 0.0, drops,
                         drops / float(n + drops), percentile(lat, 50), percentile(lat, 95), max(lat))


def check_stream(s, target_fps, max_latency_ms, fail_latency_ms=None):
    """Rate, drops and latency of one stream. Latency above max_latency_ms warns, above
    fail_latency_ms (default 2 x max) fails."""
    fail_latency_ms = 2 * max_latency_ms if fail_latency_ms is None else fail_latency_ms
    out = []
    if s.frames == 0:
        return [Check(FAIL, s.name, "no frames")]
    lvl = PASS if s.fps >= 0.9 * target_fps else (WARN if s.fps >= 0.7 * target_fps else FAIL)
    out.append(Check(lvl, "%s rate" % s.name, "%.1f fps (target %.0f)" % (s.fps, target_fps)))
    lvl = PASS if s.drop_fraction <= 0.01 else (WARN if s.drop_fraction <= 0.05 else FAIL)
    out.append(Check(lvl, "%s drops" % s.name, "%d dropped (%.1f %%)" % (s.drops, 100 * s.drop_fraction)))
    lvl = PASS if s.latency_p95_ms <= max_latency_ms else (WARN if s.latency_p95_ms <= fail_latency_ms else FAIL)
    out.append(Check(lvl, "%s latency" % s.name, "p50 %.0f ms, p95 %.0f ms, max %.0f ms" % (
        s.latency_p50_ms, s.latency_p95_ms, s.latency_max_ms)))
    if s.latency_p50_ms < 0:
        out.append(Check(FAIL, "%s clock" % s.name, "frames are stamped in the future: clock sync broken"))
    return out


def check_bitrate(kbps, target_kbps):
    if kbps <= 0:
        return Check(FAIL, "H.265 bitrate", "no encoded data")
    # A still bench scene encodes far below the target; only an overshoot matters (log size).
    lvl = PASS if kbps <= 1.5 * target_kbps else WARN
    return Check(lvl, "H.265 bitrate", "%.1f Mbit/s (target %.1f; %.1f MB per minute of log)" % (
        kbps / 1000.0, target_kbps / 1000.0, kbps * 60 / 8 / 1000.0))


def check_device_load(temps_c, css_cpu, mss_cpu):
    out = []
    if temps_c:
        t = max(temps_c)
        lvl = PASS if t < 85 else (WARN if t < 100 else FAIL)
        out.append(Check(lvl, "chip temperature", "max %.1f C (device shuts down near 105 C)" % t))
    if css_cpu:
        c = max(max(css_cpu), max(mss_cpu) if mss_cpu else 0.0)
        lvl = PASS if c < 85 else WARN
        out.append(Check(lvl, "device CPU", "LEON CSS max %.0f %%, MSS max %.0f %%" % (
            max(css_cpu), max(mss_cpu) if mss_cpu else float("nan"))))
    return out


# ------------------------------------------------------------------------------ depth

def depth_frame_stats(depth, roi_fraction=0.1):
    """depth: 2-D array of uint16 mm (numpy). Returns dict with valid fractions and the
    median of valid pixels in a centred ROI (metres, NaN if none)."""
    import numpy as np
    h, w = depth.shape
    valid = depth > 0
    rh, rw = max(1, int(h * roi_fraction)), max(1, int(w * roi_fraction))
    roi = depth[h // 2 - rh // 2:h // 2 - rh // 2 + rh, w // 2 - rw // 2:w // 2 - rw // 2 + rw]
    rv = roi[roi > 0]
    return {
        "valid": float(valid.mean()),
        "valid_lower_half": float(valid[h // 2:].mean()),
        "roi_valid": float((roi > 0).mean()),
        "roi_median_m": float(np.median(rv)) / 1000.0 if rv.size else float("nan"),
    }


def check_depth(frame_stats, target_distance_m=None, f_stereo_px=None,
                baseline_m=lr_specs.BASELINE_CM[(lr_specs.SOCKET_LEFT, lr_specs.SOCKET_RIGHT)] / 100.0):
    out = []
    if not frame_stats:
        return [Check(FAIL, "depth", "no depth frames")]
    valid = percentile([s["valid"] for s in frame_stats], 50)
    lower = percentile([s["valid_lower_half"] for s in frame_stats], 50)
    out.append(Check(INFO, "depth fill", "%.0f %% of pixels valid (lower half %.0f %%)" % (100 * valid, 100 * lower)))
    if target_distance_m is None:
        return out
    meds = [s["roi_median_m"] for s in frame_stats if not math.isnan(s["roi_median_m"])]
    if not meds:
        return out + [Check(FAIL, "target depth", "no valid depth on the centre of the target")]
    z = percentile(meds, 50)
    sigma = lr_specs.depth_sigma_m(target_distance_m, f_stereo_px, baseline_m) if f_stereo_px else 0.0
    tol = max(3.0 * sigma, 0.02 * target_distance_m) + 0.03
    err = z - target_distance_m
    lvl = PASS if abs(err) <= tol else FAIL
    out.append(Check(lvl, "target depth", "measured %.3f m at %.2f m: error %+.3f m (allowed +/-%.3f, model sigma %.3f)" % (
        z, target_distance_m, err, tol, sigma)))
    spread = percentile(meds, 95) - percentile(meds, 5)
    out.append(Check(INFO, "target depth noise", "5-95 %% spread of per-frame medians %.3f m" % spread))
    return out
