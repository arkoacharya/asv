"""oak_probe end to end against fake_depthai, then every depthai name it used is checked
against the real depthai package (when installed)."""

import os

import pytest

import fake_depthai as fd
from oak_tools import probe


def run_probe(tmp_path, *extra):
    fd.ACCESSES.clear()
    fd.KWARGS.clear()
    args = probe.parse_args(["--seconds", "1.5", "--warmup", "0.1", "--save", str(tmp_path)] + list(extra))
    return probe.run(fd.MODULE, args)


def test_probe_passes_on_a_healthy_fake_lr(tmp_path, capsys):
    assert run_probe(tmp_path, "--target-distance", "5.0") == 0
    out = capsys.readouterr().out
    assert "RESULT: PASS" in out
    assert "[PASS] link" in out and "USB SUPER" in out
    assert "baseline CAM_B-CAM_C" in out and "15.00 cm" in out
    for f in ("calibration.json", "rgb.h265", "depth_mm.pgm", "preview.ppm", "depth_overlay.ppm", "probe.json"):
        assert os.path.getsize(tmp_path / f) > 0, f


def test_every_preset_the_driver_accepts_exists(tmp_path):
    for preset in ("DEFAULT", "ROBOTICS", "HIGH_DETAIL", "FAST_ACCURACY", "FACE"):
        assert run_probe(tmp_path, "--depth-preset", preset, "--seconds", "0.3") in (0, 1)
        assert ("node.StereoDepth.PresetMode", preset) in fd.ACCESSES


def test_probe_fails_on_wrong_target_distance(tmp_path, capsys):
    assert run_probe(tmp_path, "--target-distance", "3.0") == 1
    assert "RESULT: FAIL" in capsys.readouterr().out


def test_list(capsys):
    assert probe.run(fd.MODULE, probe.parse_args(["--list"])) == 0
    assert "19443010A1B2C3D400" in capsys.readouterr().out


def _resolve(mod, path):
    obj = mod
    for part in [p for p in path.split(".") if p]:
        obj = getattr(obj, part)
    return obj


def test_every_depthai_name_the_probe_uses_exists(tmp_path):
    dai = pytest.importorskip("depthai")
    run_probe(tmp_path, "--target-distance", "5.0")
    missing = []
    for path, attr in sorted(fd.ACCESSES):
        try:
            owner = _resolve(dai, path)
        except AttributeError:
            missing.append("%s (class path)" % path)
            continue
        if not hasattr(owner, attr):
            missing.append("%s.%s" % (path, attr))
    assert not missing, "probe uses names depthai %s does not have: %s" % (dai.__version__, missing)
    bad_kw = [(p, m, k) for p, m, k in sorted(fd.KWARGS)
              if ("%s:" % k) not in (getattr(_resolve(dai, p), m).__doc__ or "")]
    assert not bad_kw, "keyword arguments not in depthai signatures: %s" % bad_kw
    assert len(fd.ACCESSES) > 60  # the recorder really saw the run
