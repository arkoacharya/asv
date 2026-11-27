import numpy as np
import pytest

from oak_tools import lr_specs
from oak_tools.probe_checks import (FAIL, PASS, WARN, check_calibration, check_depth, check_device,
                                    check_stream, depth_frame_stats, summarize_stream, verdict)

GOOD_DEV = {"name": "OAK-D-LR", "product": "OAK-D-LR", "platform": "RVC2", "protocol": "usb",
            "usb_speed": "SUPER", "sensors": {"CAM_A": "AR0234", "CAM_B": "AR0234", "CAM_C": "AR0234"}}


def good_cal():
    f = lr_specs.focal_px(1920, 82.0)
    k = [[f, 0, 958.0], [0, f, 601.0], [0, 0, 1]]
    return {"intrinsics": {"CAM_A": k, "CAM_B": k, "CAM_C": k},
            "baselines_cm": {("CAM_B", "CAM_C"): -15.02, ("CAM_A", "CAM_B"): 10.01, ("CAM_A", "CAM_C"): 4.98},
            "stereo_left": "CAM_B", "stereo_right": "CAM_C",
            "rotation_left_right": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}


def levels(checks):
    return {c.name: c.level for c in checks}


def test_device_usb2_fails_usb3_passes_poe_passes():
    assert verdict(check_device(GOOD_DEV)) == PASS
    assert levels(check_device(dict(GOOD_DEV, usb_speed="HIGH")))["link"] == FAIL
    assert levels(check_device(dict(GOOD_DEV, protocol="tcp", usb_speed="UNKNOWN")))["link"] == PASS
    assert levels(check_device(dict(GOOD_DEV, name="OAK-D")))["model"] == WARN
    assert verdict(check_device(dict(GOOD_DEV, sensors={"CAM_A": "AR0234"}))) == FAIL


def test_calibration_good_and_bad():
    assert verdict(check_calibration(good_cal())) == PASS
    bad = good_cal()
    bad["baselines_cm"][("CAM_B", "CAM_C")] = 7.5
    assert levels(check_calibration(bad))["baseline CAM_B-CAM_C"] == FAIL
    assert verdict(check_calibration({"intrinsics": {}})) == FAIL
    skew = good_cal()
    skew["intrinsics"]["CAM_A"] = [[1100, 0, 960], [0, 1000, 600], [0, 0, 1]]
    assert levels(check_calibration(skew))["intrinsics CAM_A"] == FAIL


def test_drops_counted_against_the_usual_step():
    every_frame = [(i, 40.0) for i in range(300)]
    assert summarize_stream("rgb", every_frame, 10.0).drops == 0
    decimated = [(2 * i, 40.0) for i in range(150)]            # device sends every 2nd frame
    assert summarize_stream("depth", decimated, 10.0).drops == 0
    lossy = [(i, 40.0) for i in range(300) if i % 50 != 7]     # 6 frames lost
    s = summarize_stream("rgb", lossy, 10.0)
    assert s.drops == 6
    assert verdict(check_stream(s, 30.0, 150.0)) == PASS        # 2 % warns, does not fail
    assert {c.level for c in check_stream(s, 30.0, 150.0)} == {PASS, WARN}


def test_stream_rate_latency_clock():
    s = summarize_stream("rgb", [(i, 60.0) for i in range(150)], 10.0)  # 15 fps
    assert verdict(check_stream(s, 30.0, 150.0)) == FAIL
    s = summarize_stream("rgb", [(i, -20.0) for i in range(300)], 10.0)
    assert verdict(check_stream(s, 30.0, 150.0)) == FAIL


def test_depth_target_check():
    f = lr_specs.focal_px(1280, 82.0)
    rng = np.random.default_rng(0)
    stats = []
    for _ in range(30):
        d = np.zeros((800, 1280), np.uint16)
        d[300:500, 500:780] = (5000 + rng.normal(0, 60, (200, 280))).astype(np.uint16)
        stats.append(depth_frame_stats(d))
    assert verdict(check_depth(stats, 5.0, f)) == PASS
    assert verdict(check_depth(stats, 4.0, f)) == FAIL
    assert stats[0]["roi_median_m"] == pytest.approx(5.0, abs=0.02)
