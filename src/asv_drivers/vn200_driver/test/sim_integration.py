#!/usr/bin/env python3
"""End-to-end check of the VN-200 driver core against the fake VN-200, no ROS needed.

Starts vn200_sim.py on a pty, runs vn200_probe against it (autobaud from 115200, switch to
921600, INS configuration, flash save + reset, streaming), then compares every published
attitude with the simulator's ground truth.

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


def run(probe, workdir, seconds, sim_args):
    link = os.path.join(workdir, "vn200_sim")
    truth = os.path.join(workdir, "truth.csv")
    out = os.path.join(workdir, "probe.csv")
    sim = subprocess.Popen([sys.executable, SIM, "--link", link, "--truth", truth, "--quiet"] + sim_args)
    try:
        for _ in range(50):
            if os.path.exists(link):
                break
            time.sleep(0.1)
        res = subprocess.run([probe, "--port", link, "--seconds", str(seconds), "--csv", out,
                              "--apply-ins", "--quiet"], capture_output=True, text=True, timeout=seconds + 60)
    finally:
        sim.terminate()
        sim.wait()
    return res, truth, out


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


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--probe", required=True)
    p.add_argument("--seconds", type=float, default=8.0)
    args = p.parse_args()
    failures = 0
    with tempfile.TemporaryDirectory() as d:
        res, truth, out = run(args.probe, d, args.seconds, [])
        n, worst, mono = compare(truth, out)
        ok = res.returncode == 0 and n > 150 * args.seconds and worst < 1e-3 and mono
        print("clean link:     probe rc=%d, %d samples matched, worst attitude error %.1e deg, "
              "monotonic stamps %s -> %s" % (res.returncode, n, worst, mono, "PASS" if ok else "FAIL"))
        if not ok:
            print(res.stdout[-3000:], res.stderr[-3000:])
            failures += 1

    with tempfile.TemporaryDirectory() as d:
        # Bit errors and dropped packets: the probe's link check fails by design, but every
        # sample that does come out must still be exactly right.
        res, truth, out = run(args.probe, d, args.seconds, ["--corrupt", "5e-5", "--drop", "0.01"])
        n, worst, mono = compare(truth, out)
        ok = n > 140 * args.seconds and worst < 1e-3 and mono
        print("corrupted link: %d samples matched, worst attitude error %.1e deg, monotonic %s -> %s"
              % (n, worst, mono, "PASS" if ok else "FAIL"))
        failures += 0 if ok else 1
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
