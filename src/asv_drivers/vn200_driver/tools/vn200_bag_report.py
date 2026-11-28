#!/usr/bin/env python3
"""Summarise a VN-200 bag recorded by scripts/record_vn200.sh.

    python3 src/asv_drivers/vn200_driver/tools/vn200_bag_report.py data/bags/<run>

Prints, for a quick verdict without plotting:
  * every topic: message count and rate
  * /vn200/imu: stamp gaps and monotonicity; roll/pitch at the start and end; drift of the
    attitude AND of the tilt seen by the accelerometer alone. If both drift the same, the unit
    physically moved (settling on a cable, a soft surface); if only the attitude drifts, it is
    the VN-200's filter (first ROS bench run, 2026-11-29: roll 13.0 -> 11.7 deg in 2 min).
  * /vn200/mag: |B| range; whether the unit applies any hard/soft-iron correction
  * /vn200/status: INS modes, GNSS error flag, temperature, clock
  * /diagnostics: worst level of each vn200 entry, with its message

Needs a sourced ROS 2 environment with this repo's install (for asv_interfaces).
"""

import argparse
import math
import sys
from collections import defaultdict

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as e:  # pragma: no cover - environment problem, not a bug
    sys.exit("needs a sourced ROS 2 environment (%s)" % e)

DEG = 180.0 / math.pi
LEVELS = {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def roll_pitch_from_quat(q):
    """ROS (ZYX) roll and pitch of a body-to-ENU quaternion, radians."""
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


def roll_pitch_from_accel(a):
    """Tilt from specific force alone (FLU body at rest: f = g * (-sin p, cos p sin r, cos p cos r))."""
    return math.atan2(a.y, a.z), math.atan2(-a.x, math.hypot(a.y, a.z))


def slope_per_min(ts, vs):
    """Least-squares slope of vs over ts (seconds), per minute."""
    n = len(ts)
    if n < 2:
        return float("nan")
    mt, mv = sum(ts) / n, sum(vs) / n
    den = sum((t - mt) ** 2 for t in ts)
    return 60.0 * sum((t - mt) * (v - mv) for t, v in zip(ts, vs)) / den if den > 0 else float("nan")


def mean(vs):
    return sum(vs) / len(vs) if vs else float("nan")


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=""),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes, skipped = {}, set()
    for name, typ in types.items():
        try:
            classes[name] = get_message(typ)
        except (AttributeError, ModuleNotFoundError, ValueError):
            skipped.add(name)
    counts, first, last = defaultdict(int), {}, {}
    data = defaultdict(list)
    while reader.has_next():
        name, raw, t_ns = reader.read_next()
        counts[name] += 1
        first.setdefault(name, t_ns)
        last[name] = t_ns
        if name in classes and (name.startswith("/vn200/") or name == "/diagnostics"):
            data[name].append(deserialize_message(raw, classes[name]))
    return types, counts, first, last, data, skipped


def report(bag):
    types, counts, first, last, data, skipped = read(bag)
    print("== topics (%s)" % bag)
    for name in sorted(counts):
        span = (last[name] - first[name]) * 1e-9
        rate = (counts[name] - 1) / span if span > 0 else float("nan")
        print("  %-28s %7d msgs %8.2f Hz  %s" % (name, counts[name], rate, types[name]))
    for name in sorted(skipped):
        print("  %-28s NOT DECODED: type %s unknown here (source this repo's install)" % (name, types[name]))
    missing = [t for t in ("/vn200/imu", "/vn200/mag", "/vn200/status") if t not in counts]
    if missing:
        print("  MISSING: %s" % ", ".join(missing))

    imu = data.get("/vn200/imu", [])
    if imu:
        ts = [stamp_s(m.header) for m in imu]
        t0 = ts[0]
        rel = [t - t0 for t in ts]
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        backwards = sum(1 for g in gaps if g <= 0)
        att = [roll_pitch_from_quat(m.orientation) for m in imu]
        acc = [roll_pitch_from_accel(m.linear_acceleration) for m in imu]
        gyro = [math.sqrt(m.angular_velocity.x ** 2 + m.angular_velocity.y ** 2 + m.angular_velocity.z ** 2)
                for m in imu]
        span = rel[-1]
        head = [i for i, t in enumerate(rel) if t < min(10.0, span / 3)]
        tail = [i for i, t in enumerate(rel) if t > span - min(10.0, span / 3)]
        print("\n== /vn200/imu over %.1f s" % span)
        print("  stamps: max gap %.1f ms, %d not increasing" % (1e3 * max(gaps) if gaps else 0.0, backwards))
        print("  rotation rate: mean %.3f deg/s, max %.2f deg/s (still unit: ~0)"
              % (mean(gyro) * DEG, max(gyro) * DEG))
        for k, label in ((0, "roll "), (1, "pitch")):
            a_start, a_end = mean([att[i][k] for i in head]) * DEG, mean([att[i][k] for i in tail]) * DEG
            g_start, g_end = mean([acc[i][k] for i in head]) * DEG, mean([acc[i][k] for i in tail]) * DEG
            a_slope = slope_per_min(rel, [x[k] * DEG for x in att])
            g_slope = slope_per_min(rel, [x[k] * DEG for x in acc])
            print("  %s attitude %+7.2f -> %+7.2f deg (%+.2f deg/min); accelerometer %+7.2f -> %+7.2f deg "
                  "(%+.2f deg/min)" % (label, a_start, a_end, a_slope, g_start, g_end, g_slope))
            if mean(gyro) * DEG > 1.0:
                if k == 0:
                    print("        (unit moving: the drift comparison needs a still unit; skipped)")
            elif abs(a_slope) > 0.1 or abs(g_slope) > 0.1:
                if abs(a_slope - g_slope) < 0.1 + 0.2 * max(abs(a_slope), abs(g_slope)):
                    verdict = "the unit itself moved (the accelerometer sees the same change)"
                else:
                    verdict = "attitude changes but gravity does not: the VN-200 filter is drifting"
                print("        %s: %s" % (label.strip(), verdict))
        off = [(a[0] - g[0]) * DEG for a, g in zip(att, acc)]
        print("  attitude - accelerometer roll: mean %+.2f deg (still unit: ~0)" % mean(off))

    mag = data.get("/vn200/mag", [])
    if mag:
        b = [1e6 * math.sqrt(m.magnetic_field.x ** 2 + m.magnetic_field.y ** 2 + m.magnetic_field.z ** 2)
             for m in mag]
        print("\n== /vn200/mag: |B| mean %.1f, min %.1f, max %.1f uT (Earth: ~25-65)" % (mean(b), min(b), max(b)))
        raw = data.get("/vn200/mag_uncompensated", [])
        if raw:
            n = min(len(raw), len(mag))
            diff = max(max(abs(mag[i].magnetic_field.x - raw[i].magnetic_field.x),
                           abs(mag[i].magnetic_field.y - raw[i].magnetic_field.y),
                           abs(mag[i].magnetic_field.z - raw[i].magnetic_field.z)) for i in range(n))
            print("  compensated vs uncompensated: max difference %.2f uT%s"
                  % (diff * 1e6, " (the unit applies no hard/soft-iron correction)" if diff == 0 else ""))

    status = data.get("/vn200/status", [])
    if status:
        modes = sorted({m.ins_mode for m in status})
        gnss_err = sum(1 for m in status if m.gnss_error) / len(status)
        temps = [m.temperature_c for m in status]
        print("\n== /vn200/status (%d msgs)" % len(status))
        print("  INS modes seen: %s; GNSS error flag in %.0f%% of messages; fix types %s"
              % (modes, 100 * gnss_err, sorted({m.gnss_fix_type for m in status})))
        print("  temperature %.1f -> %.1f C; clock %+.1f ppm; jitter %.2f ms; CRC errors %d; reconnects %d"
              % (temps[0], temps[-1], status[-1].clock_error_ppm, status[-1].latency_jitter_ms,
                 status[-1].crc_errors, status[-1].reconnects))

    diags = data.get("/diagnostics", [])
    worst = {}
    for arr in diags:
        for st in arr.status:
            if "vn200" not in st.name:
                continue
            lvl = int.from_bytes(st.level, "little") if isinstance(st.level, (bytes, bytearray)) else int(st.level)
            if st.name not in worst or lvl > worst[st.name][0]:
                worst[st.name] = (lvl, st.message)
    if worst:
        print("\n== /diagnostics, worst level per entry")
        for name in sorted(worst):
            print("  %-22s %-5s %s" % (name, LEVELS.get(worst[name][0], "?"), worst[name][1]))
    return 0 if not missing and not skipped else 1


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag", help="bag directory (as recorded by scripts/record_vn200.sh)")
    return report(p.parse_args().bag)


if __name__ == "__main__":
    sys.exit(main())
