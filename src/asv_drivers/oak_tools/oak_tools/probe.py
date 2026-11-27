"""oak_probe: bench test for the OAK-D LR. No ROS needed (depthai v3 Python only).

    oak_probe --list                       # every OAK the host can see
    oak_probe                              # identity, calibration, 20 s stream test, verdict
    oak_probe --target-distance 5.0        # also check depth on a flat target 5 m away
    oak_probe --save /tmp/oak              # keep calibration JSON, the H.265 clip, depth and an overlay

It runs the same pipeline the boat uses (colour 1920x1200 NV12 -> on-device H.265, stereo
1280x800 aligned to the colour camera, system logger), measures what actually arrives on
this host, and prints PASS or FAIL with the reason. Exit status: 0 pass, 1 fail, 2 no
device or error. Do not run it while the ROS driver is running: one process owns the camera.
"""

import argparse
import json
import os
import sys
import time

from . import lr_specs
from .probe_checks import (FAIL, INFO, PASS, WARN, Check, check_bitrate, check_calibration,
                           check_depth, check_device, check_device_load, check_stream,
                           depth_frame_stats, summarize_stream, verdict)

VENV_PYTHON = "/opt/asv/oak-venv/bin/python3"


class ProbeError(RuntimeError):
    pass


def _size(text):
    w, h = text.lower().split("x")
    return int(w), int(h)


def _ms(td):
    return td.total_seconds() * 1000.0


def _sock(dai, name):
    return getattr(dai.CameraBoardSocket, name)


# ---------------------------------------------------------------------- device access

def list_devices(dai):
    infos = dai.Device.getAllAvailableDevices()
    if not infos:
        print("No OAK device found. Check `lsusb | grep 03e7` (USB) or the PoE link, and that "
              "scripts/setup_oak_host.sh installed the udev rule.")
        return 2
    print("%-24s %-18s %-22s %-14s" % ("device id", "name / address", "state", "protocol"))
    for i in infos:
        print("%-24s %-18s %-22s %-14s" % (i.getDeviceId(), i.name, getattr(i.state, "name", i.state),
                                           getattr(i.protocol, "name", i.protocol)))
    return 0


def open_device(dai, device_id, usb_speed):
    infos = dai.Device.getAllAvailableDevices()
    if not infos:
        raise ProbeError("no OAK device found (lsusb | grep 03e7; is the ROS driver running? "
                         "Is the udev rule installed?)")
    if device_id:
        infos = [i for i in infos if device_id in (i.getDeviceId(), i.name)]
        if not infos:
            raise ProbeError("no device with id or address %s (try --list)" % device_id)
    info = infos[0]
    print("Connecting to %s (%s) ..." % (info.getDeviceId(), info.name))
    return dai.Device(info, getattr(dai.UsbSpeed, usb_speed))


def device_facts(dai, dev):
    proto = dev.getDeviceInfo().protocol
    bl = dev.getBootloaderVersion()
    return {
        "device_id": dev.getDeviceId(),
        "name": dev.getDeviceName(),
        "product": dev.getProductName(),
        "platform": dev.getPlatformAsString(),
        "protocol": "tcp" if proto == dai.XLinkProtocol.X_LINK_TCP_IP else "usb",
        "usb_speed": dev.getUsbSpeed().name,
        "sensors": {s.name: n for s, n in dev.getCameraSensorNames().items()},
        "bootloader": str(bl) if bl is not None else "none",
        "imu": dev.getConnectedIMU(),
    }


def calibration_facts(dai, dev):
    calib = dev.readCalibration()
    w, h = lr_specs.SENSOR_WIDTH, lr_specs.SENSOR_HEIGHT
    cal = {"intrinsics": {}, "baselines_cm": {}, "distortion": {}}
    for s in (lr_specs.SOCKET_RGB, lr_specs.SOCKET_LEFT, lr_specs.SOCKET_RIGHT):
        try:
            cal["intrinsics"][s] = calib.getCameraIntrinsics(_sock(dai, s), w, h)
            cal["distortion"][s] = (calib.getDistortionModel(_sock(dai, s)).name,
                                    [round(c, 5) for c in calib.getDistortionCoefficients(_sock(dai, s))[:5]])
        except RuntimeError:
            pass
    for a, b in lr_specs.BASELINE_CM:
        try:
            cal["baselines_cm"][(a, b)] = calib.getBaselineDistance(_sock(dai, a), _sock(dai, b), False)
        except RuntimeError:
            pass
    try:
        cal["stereo_left"] = calib.getStereoLeftCameraId().name
        cal["stereo_right"] = calib.getStereoRightCameraId().name
        ext = calib.getCameraExtrinsics(_sock(dai, lr_specs.SOCKET_LEFT), _sock(dai, lr_specs.SOCKET_RIGHT), False)
        cal["rotation_left_right"] = [row[:3] for row in ext[:3]]
    except RuntimeError:
        pass
    return cal, calib


# ------------------------------------------------------------------------- pipeline

def build_pipeline(dai, dev, a):
    """The boat's pipeline, written directly against depthai so the probe needs no ROS."""
    p = dai.Pipeline(dev)
    (w, h), (dw, dh) = a.rgb_size, a.depth_size

    cam = p.create(dai.node.Camera).build(_sock(dai, lr_specs.SOCKET_RGB))
    rgb = cam.requestOutput((w, h), type=dai.ImgFrame.Type.NV12, resizeMode=dai.ImgResizeMode.CROP,
                            fps=a.rgb_fps, enableUndistortion=True)
    preview = cam.requestOutput((640, 400), type=dai.ImgFrame.Type.NV12, resizeMode=dai.ImgResizeMode.CROP,
                                fps=min(5.0, a.rgb_fps), enableUndistortion=True)
    enc = p.create(dai.node.VideoEncoder).build(
        rgb, frameRate=a.rgb_fps, profile=dai.VideoEncoderProperties.Profile.H265_MAIN,
        keyframeFrequency=int(round(a.rgb_fps)))
    enc.setBitrateKbps(int(a.bitrate_kbps))

    left = p.create(dai.node.Camera).build(_sock(dai, lr_specs.SOCKET_LEFT))
    right = p.create(dai.node.Camera).build(_sock(dai, lr_specs.SOCKET_RIGHT))
    lo = left.requestOutput((dw, dh), resizeMode=dai.ImgResizeMode.CROP, fps=a.depth_fps)
    ro = right.requestOutput((dw, dh), resizeMode=dai.ImgResizeMode.CROP, fps=a.depth_fps)
    stereo = p.create(dai.node.StereoDepth).build(lo, ro, getattr(dai.node.StereoDepth.PresetMode, a.depth_preset))
    notes = configure_stereo(dai, stereo, dw, dh)
    rgb.link(stereo.inputAlignTo)

    sysl = p.create(dai.node.SystemLogger)
    sysl.setRate(1.0)

    queues = {
        "rgb": enc.out.createOutputQueue(30, False),
        "depth": stereo.depth.createOutputQueue(8, False),
        "preview": preview.createOutputQueue(4, False),
        "sys": sysl.out.createOutputQueue(4, False),
    }
    return p, queues, notes


def configure_stereo(dai, stereo, dw, dh):
    """Same settings as config/boat/oak.yaml. Returns notes for anything that failed."""
    notes = []
    stereo.setLeftRightCheck(True)
    stereo.setSubpixel(True)
    stereo.setExtendedDisparity(False)
    stereo.setOutputSize(dw, dh)
    try:
        cfg = stereo.initialConfig
        pp = cfg.postProcessing
        pp.speckleFilter.enable = True
        pp.speckleFilter.speckleRange = 50
        pp.thresholdFilter.minRange = 500
        pp.thresholdFilter.maxRange = 30000
        pp.brightnessFilter.minBrightness = 2
        pp.brightnessFilter.maxBrightness = 250
        cfg.postProcessing = pp
    except (AttributeError, TypeError) as e:
        notes.append("could not set stereo post-processing (%s); depth is unfiltered" % e)
    return notes


def collect(dai, queues, seconds, save_dir=None, show=True):
    """Pull every queue for `seconds`; return raw measurements."""
    m = {"rgb": [], "depth": [], "bytes": 0, "keyframes": 0, "exposure_us": [], "iso": [],
         "depth_stats": [], "temps": [], "css": [], "mss": [], "ddr_mb": [], "preview": None,
         "depth_last": None}
    h265 = open(os.path.join(save_dir, "rgb.h265"), "wb") if save_dir else None
    t0 = time.monotonic()
    last_print = t0
    try:
        while time.monotonic() - t0 < seconds:
            got = False
            f = queues["rgb"].tryGet()
            while f is not None:
                got = True
                m["rgb"].append((f.getSequenceNum(), _ms(dai.Clock.now() - f.getTimestamp())))
                data = f.getData()
                m["bytes"] += len(data)
                if f.getFrameType() == dai.EncodedFrame.FrameType.I:
                    m["keyframes"] += 1
                m["exposure_us"].append(_ms(f.getExposureTime()) * 1000.0)
                m["iso"].append(f.getSensitivity())
                if h265:
                    h265.write(bytes(data))
                f = queues["rgb"].tryGet()
            d = queues["depth"].tryGet()
            while d is not None:
                got = True
                m["depth"].append((d.getSequenceNum(), _ms(dai.Clock.now() - d.getTimestamp())))
                arr = d.getFrame()
                m["depth_stats"].append(depth_frame_stats(arr))
                m["depth_last"] = arr
                d = queues["depth"].tryGet()
            pv = queues["preview"].tryGet()
            if pv is not None:
                m["preview"] = pv
            s = queues["sys"].tryGet()
            if s is not None:
                m["temps"].append(s.chipTemperature.average)
                m["css"].append(100.0 * s.leonCssCpuUsage.average)
                m["mss"].append(100.0 * s.leonMssCpuUsage.average)
                m["ddr_mb"].append(s.ddrMemoryUsage.used / 1048576.0)
            now = time.monotonic()
            if show and now - last_print >= 1.0:
                last_print = now
                el = now - t0
                print("  %4.0f s  rgb %5.1f fps  depth %5.1f fps  %5.1f Mbit/s  exp %5.0f us  ISO %4.0f  %s" % (
                    el, len(m["rgb"]) / el, len(m["depth"]) / el, m["bytes"] * 8 / el / 1e6,
                    m["exposure_us"][-1] if m["exposure_us"] else float("nan"),
                    m["iso"][-1] if m["iso"] else float("nan"),
                    ("%.1f C" % m["temps"][-1]) if m["temps"] else ""))
            if not got:
                time.sleep(0.003)
    finally:
        if h265:
            h265.close()
    m["duration"] = time.monotonic() - t0
    return m


# ---------------------------------------------------------------------- image saving

def nv12_to_rgb(frame):
    """ImgFrame (NV12) -> HxWx3 uint8 RGB with numpy only (BT.601 full range)."""
    import numpy as np
    w, h = frame.getWidth(), frame.getHeight()
    data = np.asarray(frame.getData(), dtype=np.uint8)
    stride = frame.getStride() or w
    plane_h = frame.getPlaneHeight() or h
    y = data[:stride * h].reshape(h, stride)[:, :w].astype(np.float32)
    uv = data[stride * plane_h:stride * plane_h + stride * (h // 2)].reshape(h // 2, stride)[:, :w]
    u = np.repeat(np.repeat(uv[:, 0::2], 2, axis=0), 2, axis=1)[:h, :w].astype(np.float32) - 128.0
    v = np.repeat(np.repeat(uv[:, 1::2], 2, axis=0), 2, axis=1)[:h, :w].astype(np.float32) - 128.0
    rgb = np.stack([y + 1.402 * v, y - 0.344136 * u - 0.714136 * v, y + 1.772 * u], axis=-1)
    return np.clip(rgb, 0, 255).astype(np.uint8)


def write_ppm(path, rgb):
    h, w, _ = rgb.shape
    with open(path, "wb") as f:
        f.write(b"P6\n%d %d\n255\n" % (w, h))
        f.write(rgb.tobytes())


def write_pgm16(path, img):
    import numpy as np
    h, w = img.shape
    with open(path, "wb") as f:
        f.write(b"P5\n%d %d\n65535\n" % (w, h))
        f.write(np.asarray(img, dtype=">u2").tobytes())


def depth_overlay(rgb, depth, max_m=20.0):
    """Blend a colour-coded depth map (red near, blue far) over the colour preview. Edges
    of objects in both layers should coincide if depth is aligned to the colour camera."""
    import numpy as np
    h, w, _ = rgb.shape
    ys = (np.arange(h) * depth.shape[0] / h).astype(int)
    xs = (np.arange(w) * depth.shape[1] / w).astype(int)
    d = depth[ys][:, xs].astype(np.float32) / 1000.0
    valid = d > 0
    t = np.clip(d / max_m, 0, 1)
    col = np.stack([255 * (1 - t), 255 * (1 - np.abs(2 * t - 1)), 255 * t], axis=-1)
    out = rgb.astype(np.float32)
    out[valid] = 0.45 * out[valid] + 0.55 * col[valid]
    return out.astype(np.uint8)


def save_outputs(save_dir, calib, m):
    calib.eepromToJsonFile(os.path.join(save_dir, "calibration.json"))
    if m["preview"] is not None:
        rgb = nv12_to_rgb(m["preview"])
        write_ppm(os.path.join(save_dir, "preview.ppm"), rgb)
        if m["depth_last"] is not None:
            write_ppm(os.path.join(save_dir, "depth_overlay.ppm"), depth_overlay(rgb, m["depth_last"]))
    if m["depth_last"] is not None:
        write_pgm16(os.path.join(save_dir, "depth_mm.pgm"), m["depth_last"])


# ----------------------------------------------------------------------------- report

def print_checks(title, checks):
    print("\n== %s" % title)
    for c in checks:
        print("  [%s] %-22s %s" % (c.level, c.name, c.message))


def print_range_table(f_stereo, f_rgb):
    b = lr_specs.BASELINE_CM[(lr_specs.SOCKET_LEFT, lr_specs.SOCKET_RIGHT)] / 100.0
    print("\n== What this calibration means on the water (stereo %dx%d, sigma_d %.2f px)" % (
        lr_specs.STEREO_WIDTH, lr_specs.STEREO_HEIGHT, lr_specs.DISPARITY_SIGMA_PX))
    print("  min stereo depth %.2f m" % lr_specs.min_depth_m(f_stereo, b))
    print("  %6s  %14s  %22s" % ("range", "stereo 1-sigma", "A-0 buoy width (px)"))
    for z in (2, 5, 10, 15, 20, 25):
        print("  %5.0f m  %11.2f m  %18.1f" % (z, lr_specs.depth_sigma_m(z, f_stereo, b),
                                               lr_specs.pixels_on_target(0.203, z, f_rgb)))


def run(dai, a):
    if a.list:
        return list_devices(dai)
    if a.save:
        os.makedirs(a.save, exist_ok=True)
    dev = open_device(dai, a.device_id, a.usb_speed)
    checks = []
    try:
        facts = device_facts(dai, dev)
        print("Device %s  %s  bootloader %s  IMU %s" % (facts["device_id"], facts["name"],
                                                        facts["bootloader"], facts["imu"]))
        dchecks = check_device(facts)
        print_checks("Device", dchecks)
        checks += dchecks

        cal, calib = calibration_facts(dai, dev)
        cchecks = check_calibration(cal)
        for s, (model, coeffs) in cal["distortion"].items():
            cchecks.append(Check(INFO, "distortion %s" % s, "%s %s" % (model, coeffs)))
        print_checks("Calibration (factory EEPROM)", cchecks)
        checks += cchecks
        k = cal["intrinsics"].get(lr_specs.SOCKET_RGB)
        f_rgb = k[0][0] if k else lr_specs.focal_px(lr_specs.SENSOR_WIDTH, lr_specs.NOMINAL_HFOV_DEG)
        f_stereo = f_rgb * lr_specs.STEREO_WIDTH / lr_specs.SENSOR_WIDTH
        print_range_table(f_stereo, f_rgb)

        if a.no_stream:
            if a.save:
                calib.eepromToJsonFile(os.path.join(a.save, "calibration.json"))
        else:
            print("\n== Streaming %.0f s: colour %dx%d @ %.0f fps -> H.265 %d kbit/s, depth %dx%d @ %.0f fps (%s)" % (
                a.seconds, a.rgb_size[0], a.rgb_size[1], a.rgb_fps, a.bitrate_kbps,
                a.depth_size[0], a.depth_size[1], a.depth_fps, a.depth_preset))
            pipeline, queues, notes = build_pipeline(dai, dev, a)
            for n in notes:
                checks.append(Check(WARN, "stereo config", n))
            pipeline.start()
            try:
                time.sleep(a.warmup)  # first frames carry pipeline start-up latency
                for q in queues.values():
                    while q.tryGet() is not None:
                        pass
                m = collect(dai, queues, a.seconds, a.save)
            finally:
                pipeline.stop()
            rgb_s = summarize_stream("colour", m["rgb"], m["duration"])
            dep_s = summarize_stream("depth", m["depth"], m["duration"])
            schecks = check_stream(rgb_s, a.rgb_fps, a.max_latency_ms) + check_stream(dep_s, a.depth_fps, a.max_depth_latency_ms,
                                                                                  a.fail_depth_latency_ms)
            schecks.append(check_bitrate(m["bytes"] * 8 / 1000.0 / max(m["duration"], 1e-6), a.bitrate_kbps))
            if m["exposure_us"]:
                schecks.append(Check(INFO, "exposure", "%.0f-%.0f us, ISO %d-%d (auto)" % (
                    min(m["exposure_us"]), max(m["exposure_us"]), min(m["iso"]), max(m["iso"]))))
            schecks += check_device_load(m["temps"], m["css"], m["mss"])
            schecks += check_depth(m["depth_stats"], a.target_distance, f_stereo)
            print_checks("Streams", schecks)
            checks += schecks
            if a.save:
                save_outputs(a.save, calib, m)
        if a.save:
            with open(os.path.join(a.save, "probe.json"), "w") as f:
                json.dump({"device": facts, "checks": [c.__dict__ for c in checks]}, f, indent=2, default=str)
            print("\nSaved to %s (rgb.h265 plays with `ffplay`; depth_overlay.ppm shows alignment)" % a.save)
    finally:
        dev.close()

    result = verdict(checks)
    fails = [c for c in checks if c.level == FAIL]
    print("\nRESULT: %s%s" % (result, "" if not fails else "  (" + "; ".join("%s: %s" % (c.name, c.message) for c in fails) + ")"))
    return 0 if result == PASS else 1


def parse_args(argv=None):
    ap = argparse.ArgumentParser(prog="oak_probe", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--list", action="store_true", help="list visible devices and exit")
    ap.add_argument("--device-id", default="", help="device id or IP address (default: first found)")
    ap.add_argument("--usb-speed", default="SUPER_PLUS", choices=["HIGH", "SUPER", "SUPER_PLUS"])
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--warmup", type=float, default=2.0)
    ap.add_argument("--rgb-size", type=_size, default=(lr_specs.SENSOR_WIDTH, lr_specs.SENSOR_HEIGHT))
    ap.add_argument("--rgb-fps", type=float, default=30.0)
    ap.add_argument("--bitrate-kbps", type=int, default=20000)
    ap.add_argument("--depth-size", type=_size, default=(lr_specs.STEREO_WIDTH, lr_specs.STEREO_HEIGHT))
    # 10 fps: at 1280x800 + subpixel + LR check + alignment the stereo engine tops out between
    # 12 and 15 fps; at 15 it is saturated and depth queues up 400-450 ms late (E-007).
    ap.add_argument("--depth-fps", type=float, default=10.0)
    ap.add_argument("--depth-preset", default="DEFAULT",
                    choices=["DEFAULT", "ROBOTICS", "HIGH_DETAIL", "FAST_ACCURACY", "FACE"],
                    help="stereo preset (the presets the ROS driver accepts as stereo.i_depth_preset)")
    ap.add_argument("--max-latency-ms", type=float, default=150.0, help="colour latency limit")
    # Depth has ~155 ms of fixed processing at 1280x800 (measured 2026-11-28); a saturated
    # stereo engine adds a queue of ~6 frames (390+ ms), which must fail, not warn.
    ap.add_argument("--max-depth-latency-ms", type=float, default=220.0)
    ap.add_argument("--fail-depth-latency-ms", type=float, default=300.0)
    ap.add_argument("--target-distance", type=float, default=None,
                    help="metres to a flat textured target centred in view (front of the camera)")
    ap.add_argument("--no-stream", action="store_true", help="identity and calibration only")
    ap.add_argument("--save", default="", help="directory for calibration, clip and images")
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    os.environ.setdefault("DEPTHAI_TELEMETRY", "0")  # read at import; the boat has no internet
    try:
        import depthai as dai
    except ImportError:
        # The probe lives in a venv (scripts/setup_oak_host.sh) so the system Python stays
        # untouched; re-run there if we were started from the ROS environment.
        if os.path.exists(VENV_PYTHON) and os.path.realpath(sys.executable) != os.path.realpath(VENV_PYTHON):
            pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            env = dict(os.environ, PYTHONPATH=pkg_root + os.pathsep + os.environ.get("PYTHONPATH", ""))
            os.execve(VENV_PYTHON, [VENV_PYTHON, "-m", "oak_tools.probe"] + sys.argv[1:], env)
        print("depthai is not installed. Run: sudo ./scripts/setup_oak_host.sh", file=sys.stderr)
        return 2
    try:
        return run(dai, args)
    except ProbeError as e:
        print("ERROR: %s" % e, file=sys.stderr)
        return 2
    except RuntimeError as e:
        print("ERROR from depthai: %s" % e, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
