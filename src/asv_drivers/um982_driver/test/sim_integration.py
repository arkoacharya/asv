#!/usr/bin/env python3
"""End-to-end check of the UM982 driver core against the fake UM982, no ROS needed.

Starts um982_sim.py on a pty, runs um982_probe against it (the driver's own code path) and
compares every position, velocity and heading it produced with the simulator's truth, then
checks the receiver behaviours that broke or could break things: settings written to flash
only on change, a corrupted link, another receiver port at another baud, a refused output
rate, a wrong baseline, an undisciplined host clock, a setting the CONFIG dump hides, and an
indoor start without a fix.

    test/sim_integration.py --probe build/um982_driver/um982_probe

Run it as the user the boat runs as, not root (E-012). On failure it prints what the probe
and the simulator said.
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
SIM = os.path.join(HERE, "..", "tools", "um982_sim.py")


class Run:
    def __init__(self, rc, out, sim_err, truth, probe_csv):
        self.rc, self.out, self.sim_err, self.truth, self.csv = rc, out, sim_err, truth, probe_csv

    def show(self):
        print("---- probe output (rc=%d) ----\n%s" % (self.rc, self.out[-4000:]))
        print("---- simulator said ----\n%s" % self.sim_err[-1500:])


def run(probe, workdir, seconds, sim_args=(), probe_args=(), name="run"):
    link = os.path.join(workdir, "um982_sim_" + name)
    truth = os.path.join(workdir, name + "_truth.csv")
    out_csv = os.path.join(workdir, name + "_probe.csv")
    err_path = os.path.join(workdir, name + "_sim.err")
    with open(err_path, "w") as err:
        sim = subprocess.Popen([sys.executable, SIM, "--link", link, "--truth", truth] + list(sim_args),
                               stderr=err, stdout=subprocess.DEVNULL)
        try:
            for _ in range(50):
                if os.path.exists(link):
                    break
                time.sleep(0.1)
            res = subprocess.run([probe, "--port", link, "--seconds", str(seconds), "--csv", out_csv]
                                 + list(probe_args), capture_output=True, text=True, timeout=seconds + 90)
        finally:
            sim.terminate()
            sim.wait()
    return Run(res.returncode, res.stdout + res.stderr, open(err_path).read(), truth, out_csv)


def rows(path):
    return list(csv.DictReader(open(path))) if os.path.exists(path) else []


def compare(r):
    """Every published sample against the truth at the same epoch."""
    truth = {int(t["epoch_ns"]): t for t in rows(r.truth)}
    n_fix = n_hdg = 0
    worst = {"pos_deg": 0.0, "alt_m": 0.0, "vel_mps": 0.0, "hdg_deg": 0.0, "stamp_ms": 0.0}
    invalid_at_int = valid_not_int = 0
    for p in rows(r.csv):
        t = truth.get(int(p["epoch_ns"]))
        if p["kind"] == "fix" and t and p["valid"] == "1":
            n_fix += 1
            worst["pos_deg"] = max(worst["pos_deg"], abs(float(p["lat_deg"]) - float(t["lat"])),
                                   abs(float(p["lon_deg"]) - float(t["lon"])))
            worst["alt_m"] = max(worst["alt_m"], abs(float(p["alt_m"]) - float(t["alt_ellipsoid"])))
            for k in ("ve", "vn", "vu"):
                worst["vel_mps"] = max(worst["vel_mps"], abs(float(p[k]) - float(t[k])))
            worst["stamp_ms"] = max(worst["stamp_ms"], abs(int(p["stamp_ns"]) - int(p["epoch_ns"])) / 1e6)
        if p["kind"] == "heading" and t:
            is_int = p["type"] == "50"
            if is_int and p["valid"] == "1":
                n_hdg += 1
                d = (float(p["heading_deg"]) - float(t["heading_deg"]) + 180.0) % 360.0 - 180.0
                worst["hdg_deg"] = max(worst["hdg_deg"], abs(d))
            invalid_at_int += is_int and p["valid"] != "1"
            valid_not_int += (not is_int) and p["valid"] == "1"
    return n_fix, n_hdg, worst, invalid_at_int, valid_not_int


def check(label, ok, detail, r=None):
    print("%-26s %s -> %s" % (label, detail, "PASS" if ok else "FAIL"))
    if not ok and r is not None:
        r.show()
    return 0 if ok else 1


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--probe", required=True)
    p.add_argument("--seconds", type=float, default=6.0)
    args = p.parse_args()
    if not os.path.exists(args.probe):
        print("FAIL: no probe at %s (build um982_driver first)" % args.probe)
        return 1
    if os.geteuid() == 0:
        print("note: running as root; tty exclusive-mode bugs only show as a normal user (E-012)")
    s = args.seconds
    fails = 0
    with tempfile.TemporaryDirectory() as d:
        state = os.path.join(d, "flash.json")
        # 1. Clean link, settings applied and saved once.
        r = run(args.probe, d, s, ["--state", state], ["--baseline", "1.0", "--apply-settings", "--save",
                                                       "--require-heading"], "clean")
        n_fix, n_hdg, w, bad_int, bad_float = compare(r)
        ok = (r.rc == 0 and n_fix > 8 * s and n_hdg > 6 * (s - 3) and w["pos_deg"] < 1e-9 and w["alt_m"] < 1e-4
              and w["vel_mps"] < 1e-6 and w["hdg_deg"] < 1e-4 and w["stamp_ms"] < 1e-6 and bad_int == 0
              and bad_float == 0 and "SAVECONFIG (1)" in r.sim_err)
        fails += check("clean link", ok, "fixes %d, headings %d, worst pos %.0e deg alt %.0e m vel %.0e m/s "
                       "hdg %.0e deg stamp-epoch %.0e ms, flash saved once %s" % (
                           n_fix, n_hdg, w["pos_deg"], w["alt_m"], w["vel_mps"], w["hdg_deg"], w["stamp_ms"],
                           "SAVECONFIG (1)" in r.sim_err), r)

        # 2. Restart with the same flash: nothing to write, no second save.
        r = run(args.probe, d, 3, ["--state", state], ["--baseline", "1.0", "--apply-settings", "--save"], "again")
        ok = r.rc == 0 and "SAVECONFIG" not in r.sim_err and "already in place" in r.out
        fails += check("restart: no flash write", ok, "rc %d, SAVECONFIG sent %s" % (r.rc, "SAVECONFIG" in r.sim_err), r)

    with tempfile.TemporaryDirectory() as d:
        # 3. Bit errors and dropped frames: the link check fails by design, every sample is still right.
        r = run(args.probe, d, s, ["--corrupt", "5e-5", "--drop", "0.02"], ["--baseline", "1.0"], "corrupt")
        n_fix, n_hdg, w, bad_int, bad_float = compare(r)
        ok = n_fix > 6 * s and w["pos_deg"] < 1e-9 and w["hdg_deg"] < 1e-4 and bad_int == 0 and bad_float == 0
        fails += check("corrupted link", ok, "fixes %d, headings %d, worst pos %.0e deg hdg %.0e deg" % (
            n_fix, n_hdg, w["pos_deg"], w["hdg_deg"]), r)

        # 4. Connected through COM2, which boots at 460800: found, detected, switched to 115200.
        r = run(args.probe, d, 3, ["--port-name", "COM2", "--boot-baud", "460800"], ["--baseline", "1.0"], "com2")
        ok = (r.rc == 0 and "connected through receiver port COM2" in r.out and "switched COM2 from 460800 to 115200"
              in r.out)
        fails += check("COM2 at 460800", ok, "detected and switched %s" % ok, r)

        # 5. A rate the authorization refuses: refused in the receiver's words, with a hint.
        r = run(args.probe, d, 3, ["--max-rate", "10"], ["--rate", "20", "--baseline", "1.0"], "rate")
        ok = r.rc != 0 and "OUTPUT RATE NOT AUTHORIZED" in r.out and "lower position_rate_hz" in r.out
        fails += check("refused 20 Hz", ok, "refusal and hint shown %s" % ok, r)

        # 6. Wrong baseline (antennas moved / extrinsics wrong): heading never valid, says why.
        r = run(args.probe, d, s, ["--baseline-error", "0.12"], ["--baseline", "1.0", "--require-heading"], "baseline")
        _, n_hdg, _, _, _ = compare(r)
        ok = r.rc != 0 and n_hdg == 0 and "baseline 1.120 m, measured 1.000" in r.out
        fails += check("wrong baseline", ok, "valid headings %d, reason shown %s" % (
            n_hdg, "baseline 1.120 m, measured 1.000" in r.out), r)

        # 7. Host clock 1.5 s off GNSS (no chrony yet): stamps follow the host clock.
        r = run(args.probe, d, s, ["--host-offset-ms", "1500"], ["--baseline", "1.0"], "offset")
        offs = [(int(x["stamp_ns"]) - int(x["epoch_ns"])) / 1e6 for x in rows(r.csv)
                if x["kind"] == "fix" and x["valid"] == "1"][10:]
        ok = r.rc == 0 and offs and all(abs(o - 1500.0) < 3.0 for o in offs) and "NOT disciplined" in r.out
        fails += check("host clock 1.5 s off", ok, "stamp - epoch %s ms" % (
            "%.1f..%.1f" % (min(offs), max(offs)) if offs else "none"), r)

        # 8. A setting the CONFIG dump does not print: accepted, reported, never saved for it.
        r = run(args.probe, d, 3, ["--hidden-config", "CONFIG HEADING LENGTH"],
                ["--baseline", "1.0", "--apply-settings", "--save"], "hidden")
        ok = r.rc == 0 and "accepted but not shown by CONFIG: CONFIG HEADING LENGTH 100 5" in r.out and \
            "SAVECONFIG" not in r.sim_err
        fails += check("hidden setting", ok, "reported, not saved %s" % ok, r)

        # 9. Indoors: no fix, time UNKNOWN. The bench check still passes (fix/heading advisory).
        r = run(args.probe, d, 3, ["--no-fix"], [], "indoors")
        ok = r.rc == 0 and "no fix" in r.out
        fails += check("indoors (no fix)", ok, "rc %d" % r.rc, r)

        # 10. Like our unit (E-016): before the fix the header says week 1 with a time status
        # outside the table, and the log list comes a while after its OK.
        r = run(args.probe, d, 3, ["--no-fix", "--nofix-time-status", "201", "--loglist-delay-ms", "700"],
                [], "unit before fix")
        ok = (r.rc == 0 and "0 of " in r.out and "not verified" not in r.out
              and "host clock minus GNSS" not in r.out)
        fails += check("week 1, odd status", ok, "time not trusted, log list read %s" % ok, r)
    print("RESULT: %s" % ("PASS" if fails == 0 else "FAIL (%d)" % fails))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
