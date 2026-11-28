#!/usr/bin/env python3
"""End-to-end check of the VN-200 driver core against the fake VN-200, no ROS needed.

Starts vn200_sim.py on a pty, runs vn200_probe against it (autobaud from 115200, switch to
921600, INS configuration, flash save + reset, streaming), then compares every published
attitude, and every magnetometer sample and its tilt-compensated heading, with the
simulator's ground truth.

    test/sim_integration.py --probe build/vn200_probe
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "tools", "vn200_sim.py")


def run(probe, workdir, seconds, sim_args, probe_args=()):
    link = os.path.join(workdir, "vn200_sim")
    truth = os.path.join(workdir, "truth.csv")
    out = os.path.join(workdir, "probe.csv")
    mag = os.path.join(workdir, "mag.csv")
    sim = subprocess.Popen([sys.executable, SIM, "--link", link, "--truth", truth, "--quiet"] + sim_args)
    try:
        for _ in range(50):
            if os.path.exists(link):
                break
            time.sleep(0.1)
        res = subprocess.run([probe, "--port", link, "--seconds", str(seconds), "--csv", out,
                              "--mag-csv", mag, "--apply-ins", "--quiet"] + list(probe_args),
                             capture_output=True, text=True, timeout=seconds + 60)
    finally:
        sim.terminate()
        sim.wait()
    return res, truth, out, mag


def compare(truth_path, probe_path):
    truth = {int(r["time_startup_ns"]): r for r in csv.DictReader(open(truth_path))}
    worst = 0.0
    n = 0
    stamps = []
    for r in csv.DictReader(open(probe_path)):
        t = truth.get(int(r["time_startup_ns"]))
        stamps.append(int(r["stamp_ns"]))
        if not t:
            continue
        roll = math.degrees(float(r["roll_rad"]))
        pitch = math.degrees(float(r["pitch_rad"]))
        yaw = math.degrees(float(r["yaw_enu_rad"]))
        d_roll = roll - float(t["roll_deg"])            # ROS roll == VectorNav roll
        d_pitch = pitch + float(t["pitch_deg"])         # ROS pitch == -VectorNav pitch
        d_yaw = (yaw - (90.0 - float(t["yaw_deg"])) + 180.0) % 360.0 - 180.0  # ENU vs NED
        worst = max(worst, abs(d_roll), abs(d_pitch), abs(d_yaw))
        n += 1
    monotonic = all(b > a for a, b in zip(stamps, stamps[1:]))
    return n, worst, monotonic


def compare_mag(truth_path, mag_path):
    """Magnetometer end to end: FRD->FLU conversion, gauss, and the tilt-compensated heading.

    The simulated Earth field has no declination, so magnetic heading must equal the true
    yaw at every sample, whatever the roll and pitch. |B| must be 0.5 gauss; the
    uncompensated field must differ from it by the simulator's hard-iron offset.
    """
    truth = {int(r["time_startup_ns"]): r for r in csv.DictReader(open(truth_path))}
    n, worst_hdg, worst_norm, worst_hi = 0, 0.0, 0.0, 0.0
    hard_iron_flu = (0.02, 0.01, -0.015)  # simulator's FRD offset, converted to FLU
    for r in csv.DictReader(open(mag_path)):
        t = truth.get(int(r["time_startup_ns"]))
        if not t or r["mag_heading_deg"] in ("nan", "-nan"):
            continue
        d = (float(r["mag_heading_deg"]) - float(t["yaw_deg"]) + 180.0) % 360.0 - 180.0
        b = [float(r[k]) for k in ("bx_gauss", "by_gauss", "bz_gauss")]
        u = [float(r[k]) for k in ("ux_gauss", "uy_gauss", "uz_gauss")]
        worst_hdg = max(worst_hdg, abs(d))
        worst_norm = max(worst_norm, abs(math.sqrt(sum(x * x for x in b)) - 0.5))
        worst_hi = max(worst_hi, max(abs(u[i] - b[i] - hard_iron_flu[i]) for i in range(3)))
        n += 1
    return n, worst_hdg, worst_norm, worst_hi


def probe_failed(res, *paths):
    """True (and the probe's own words printed) if it exited before writing its CSV files.

    Usually a stale build: an old vn200_probe rejects options this test now passes.
    """
    missing = [x for x in paths if not os.path.exists(x)]
    if not missing:
        return False
    print("FAIL: vn200_probe exited with rc=%d and did not write %s" % (
        res.returncode, ", ".join(os.path.basename(x) for x in missing)))
    tail = (res.stdout[-2000:] + res.stderr[-2000:]).strip()
    if tail:
        print("---- probe output ----\n" + tail)
    if "unknown argument" in res.stdout + res.stderr:
        print("Hint: the probe binary is older than this test. Rebuild it: colcon build "
              "--packages-select vn200_driver, then source install/setup.bash.")
    return True


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--probe", required=True)
    p.add_argument("--seconds", type=float, default=8.0)
    args = p.parse_args()
    failures = 0
    with tempfile.TemporaryDirectory() as d:
        res, truth, out, mag = run(args.probe, d, args.seconds, [])
        if probe_failed(res, out, mag):
            return 1
        n, worst, mono = compare(truth, out)
        ok = res.returncode == 0 and n > 150 * args.seconds and worst < 1e-3 and mono
        print("clean link:     probe rc=%d, %d samples matched, worst attitude error %.1e deg, "
              "monotonic stamps %s -> %s" % (res.returncode, n, worst, mono, "PASS" if ok else "FAIL"))
        if not ok:
            print(res.stdout[-3000:], res.stderr[-3000:])
            failures += 1
        mn, hdg, norm, hi = compare_mag(truth, mag)
        # Floats on the wire limit the heading to ~1e-4 deg; 0.01 deg leaves margin.
        ok = mn > 35 * args.seconds and hdg < 0.01 and norm < 1e-5 and hi < 1e-5
        print("magnetometer:   %d samples matched, worst heading error %.1e deg, |B| error %.1e G, "
              "hard-iron error %.1e G -> %s" % (mn, hdg, norm, hi, "PASS" if ok else "FAIL"))
        failures += 0 if ok else 1

    with tempfile.TemporaryDirectory() as d:
        # Bit errors and dropped packets: the probe's link check fails by design, but every
        # sample that does come out must still be exactly right.
        res, truth, out, _ = run(args.probe, d, args.seconds, ["--corrupt", "5e-5", "--drop", "0.01"])
        if probe_failed(res, out):
            return 1
        n, worst, mono = compare(truth, out)
        ok = n > 140 * args.seconds and worst < 1e-3 and mono
        print("corrupted link: %d samples matched, worst attitude error %.1e deg, monotonic %s -> %s"
              % (n, worst, mono, "PASS" if ok else "FAIL"))
        failures += 0 if ok else 1
    with tempfile.TemporaryDirectory() as d:
        # E-013: connected through the VN-200's serial port 2 while port 1 stays at its factory
        # 115200. The driver must find port 2 by itself and stream only there.
        res, truth, out, _ = run(args.probe, d, 4, ["--port-number", "2"])
        if probe_failed(res, out):
            return 1
        n, worst, mono = compare(truth, out)
        found = "connected through VN-200 serial port 2" in res.stdout + res.stderr
        ok = res.returncode == 0 and found and n > 150 * 4 and worst < 1e-3 and mono
        print("serial port 2:  port detected %s, %d samples matched -> %s"
              % (found, n, "PASS" if ok else "FAIL"))
        if not ok:
            print(res.stdout[-3000:], res.stderr[-3000:])
        failures += 0 if ok else 1

    with tempfile.TemporaryDirectory() as d:
        # E-013 as the real unit showed it: outputs on both ports cannot fit the other port's
        # 115200, so the unit refuses them, and the error must say what to do.
        res, truth, out, _ = run(args.probe, d, 2, [], ["--async-port", "3"])
        text = res.stdout + res.stderr
        ok = res.returncode != 0 and "insufficient baud rate" in text and "async_port 0" in text
        print("both ports:     refused with 'insufficient baud rate' and a hint %s -> %s"
              % (ok, "PASS" if ok else "FAIL"))
        if not ok:
            print(text[-3000:])
        failures += 0 if ok else 1
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
