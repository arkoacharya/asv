#!/usr/bin/env python3
"""Summarise the UM982 topics of a bag (scripts/record_vn200.sh with the UM982 topics, or any
ros2 bag that has them).

    python3 src/asv_drivers/um982_driver/tools/um982_bag_report.py data/bags/<run>

Prints, for a quick verdict without plotting:
  * every /um982 topic: count, rate, stamp gaps, monotonic stamps
  * /um982/fix: solution types; for a STATIC log, the position wander: standard deviation east
    and north around the mean, largest excursion, and its correlation time (lag where the
    autocorrelation falls to 1/e). These two numbers replace the GUESS GNSS-noise model in
    tools/studies/dp_station_keeping (T-103 exit criterion: static 30-minute log).
  * /um982/velocity: Doppler noise (standard deviation; ~0 mean when static)
  * /um982/heading: valid fraction, types, heading spread when valid, reported baseline vs measured
  * /um982/status: host clock minus GNSS, stamping mode, chrony feed
  * if /vn200/imu is in the same bag: VN-200 yaw minus UM982 baseline yaw (preview of T-111)

Needs a sourced ROS 2 environment with this repo's install (for asv_interfaces).
"""

import argparse
import math
import sys
from collections import Counter, defaultdict

DEG = 180.0 / math.pi
EARTH_R = 6378137.0
TYPES = {0: "NONE", 8: "DOPPLER_VELOCITY", 16: "SINGLE", 17: "PSRDIFF", 18: "SBAS", 32: "L1_FLOAT",
         33: "IONOFREE_FLOAT", 34: "NARROW_FLOAT", 48: "L1_INT", 49: "WIDE_INT", 50: "NARROW_INT"}


# ---------------------------------------------------------------- pure analysis ------------
def mean(v):
    return sum(v) / len(v) if v else float("nan")


def std(v):
    if len(v) < 2:
        return float("nan")
    m = mean(v)
    return math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1))


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def to_local(lats, lons):
    """Flat-earth east/north metres around the mean (fine for a static log of a few metres)."""
    lat0, lon0 = mean(lats), mean(lons)
    k = math.cos(math.radians(lat0))
    east = [math.radians(lo - lon0) * EARTH_R * k for lo in lons]
    north = [math.radians(la - lat0) * EARTH_R for la in lats]
    return east, north


def correlation_time(t, x, max_lag_s=600.0):
    """Lag (s) where the autocorrelation of x first falls below 1/e; NaN if it never does.

    Samples are resampled onto a 1 s grid (nearest earlier sample) so gaps do not bias it.
    """
    if len(t) < 20:
        return float("nan")
    grid, j = [], 0
    t0, t1 = t[0], t[-1]
    s = t0
    while s <= t1:
        while j + 1 < len(t) and t[j + 1] <= s:
            j += 1
        grid.append(x[j])
        s += 1.0
    m = mean(grid)
    d = [g - m for g in grid]
    var = sum(v * v for v in d)
    if var <= 0:
        return float("nan")
    for lag in range(1, min(len(d) - 1, int(max_lag_s)) + 1):
        r = sum(d[i] * d[i + lag] for i in range(len(d) - lag)) / var
        if r < 1.0 / math.e:
            return float(lag)
    return float("nan")


def wander(t, lats, lons):
    e, n = to_local(lats, lons)
    return {
        "sigma_e": std(e), "sigma_n": std(n),
        "max_excursion": max(math.hypot(a, b) for a, b in zip(e, n)) if e else float("nan"),
        "tau_e": correlation_time(t, e), "tau_n": correlation_time(t, n),
    }


def gaps(stamps):
    d = [b - a for a, b in zip(stamps, stamps[1:])]
    return (max(d) if d else float("nan")), all(x > 0 for x in d)


# ---------------------------------------------------------------- bag reading -------------
def read(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=""), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes, skipped = {}, set()
    for name, typ in types.items():
        try:
            classes[name] = get_message(typ)
        except (AttributeError, ModuleNotFoundError, ValueError):
            skipped.add(name)
    data = defaultdict(list)
    counts, first, last = Counter(), {}, {}
    wanted = {"/um982/fix", "/um982/velocity", "/um982/heading", "/um982/status", "/um982/time_reference",
              "/vn200/imu"}
    while reader.has_next():
        name, raw, t_ns = reader.read_next()
        counts[name] += 1
        first.setdefault(name, t_ns)
        last[name] = t_ns
        if name in wanted and name in classes:
            data[name].append(deserialize_message(raw, classes[name]))
    return types, counts, first, last, data, skipped


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag")
    p.add_argument("--mount-yaw-deg", type=float, default=0.0,
                   help="yaw of the ANT1->ANT2 baseline in base_link (for the VN-200 comparison)")
    a = p.parse_args()
    try:
        types, counts, first, last, data, skipped = read(a.bag)
    except ImportError as e:
        sys.exit("needs a sourced ROS 2 environment (%s)" % e)

    print("== topics")
    for name in sorted(counts):
        dur = (last[name] - first[name]) * 1e-9
        rate = (counts[name] - 1) / dur if dur > 0 else float("nan")
        print("  %-28s %7d msgs  %7.2f Hz  %s" % (name, counts[name], rate, types.get(name, "?")))
    if skipped & {"/um982/heading", "/um982/status"}:
        print("  !! could not decode %s: source this repo's install/setup.bash before reading/recording" %
              ", ".join(sorted(skipped)))

    fixes = data.get("/um982/fix", [])
    if fixes:
        st = [stamp(m.header) for m in fixes]
        g, mono = gaps(st)
        print("\n== /um982/fix: largest stamp gap %.3f s, monotonic %s" % (g, mono))
        status = Counter(m.status.status for m in fixes)
        print("  NavSatFix status: %s" % dict(status))
        good = [m for m in fixes if m.status.status >= 0]
        if len(good) > 20:
            w = wander([stamp(m.header) for m in good], [m.latitude for m in good], [m.longitude for m in good])
            print("  wander (if static): sigma east %.3f m, north %.3f m, max excursion %.2f m, "
                  "correlation time east %.0f s, north %.0f s" % (w["sigma_e"], w["sigma_n"], w["max_excursion"],
                                                                     w["tau_e"], w["tau_n"]))
            sig = [math.sqrt(m.position_covariance[0]) for m in good]
            print("  receiver sigma east: median %.2f m (compare with the measured wander)" % sorted(sig)[len(sig) // 2])
            alt = [m.altitude for m in good]
            print("  ellipsoidal height: mean %.2f m, sigma %.2f m" % (mean(alt), std(alt)))

    vel = data.get("/um982/velocity", [])
    if vel:
        ve, vn = [m.twist.twist.linear.x for m in vel], [m.twist.twist.linear.y for m in vel]
        print("\n== /um982/velocity: %d samples, east mean %.3f sd %.3f, north mean %.3f sd %.3f m/s" % (
            len(vel), mean(ve), std(ve), mean(vn), std(vn)))

    hd = data.get("/um982/heading", [])
    if hd:
        valid = [m for m in hd if m.valid]
        types_c = Counter(TYPES.get(m.solution_type, str(m.solution_type)) for m in hd)
        print("\n== /um982/heading: %d, valid %.1f %%, types %s" % (len(hd), 100.0 * len(valid) / len(hd), dict(types_c)))
        reasons = Counter(m.invalid_reason for m in hd if not m.valid)
        for r, n in reasons.most_common(3):
            print("  invalid x%d: %s" % (n, r))
        if valid:
            h = [m.heading * DEG for m in valid]
            ref = h[0]
            spread = [wrap_deg(x - ref) for x in h]
            bl = [m.baseline_length_m for m in valid]
            print("  heading (if static): mean %.2f deg, sd %.3f deg; reported sigma median %.3f deg" % (
                (ref + mean(spread)) % 360.0, std(spread), sorted(m.heading_stddev * DEG for m in valid)[len(valid) // 2]))
            print("  baseline reported %.4f +/- %.4f m, measured %.4f m; pitch mean %.2f deg" % (
                mean(bl), std(bl), valid[0].baseline_expected_m, mean([m.pitch * DEG for m in valid])))

    stat = data.get("/um982/status", [])
    if stat:
        off = [m.host_minus_gnss_ms for m in stat if not math.isnan(m.host_minus_gnss_ms)]
        print("\n== /um982/status: host minus GNSS %s ms; stamped at the GNSS epoch %.0f %% of the time; "
              "chrony feed ok %.0f %%; CRC errors %d, reconnects %d" % (
                  "%.2f..%.2f" % (min(off), max(off)) if off else "unknown",
                  100.0 * mean([1.0 if m.stamps_at_gnss_epoch else 0.0 for m in stat]),
                  100.0 * mean([1.0 if m.time_feed_ok else 0.0 for m in stat]), stat[-1].crc_errors, stat[-1].reconnects))

    imu = data.get("/vn200/imu", [])
    if imu and hd:
        # VN-200 ENU yaw vs the UM982 baseline's ENU yaw minus its mounting yaw (T-111 preview).
        def yaw(q):
            return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) * DEG
        it = [stamp(m.header) for m in imu]
        diffs, j = [], 0
        for m in hd:
            if not m.valid:
                continue
            t = stamp(m.header)
            while j + 1 < len(it) and it[j + 1] <= t:
                j += 1
            if abs(it[j] - t) < 0.01:
                diffs.append(wrap_deg(yaw(imu[j].orientation) - (m.yaw_enu * DEG - a.mount_yaw_deg)))
        if diffs:
            print("\n== VN-200 yaw minus UM982 yaw (mount %.1f deg): mean %+.2f deg, sd %.2f deg, worst %.1f deg (%d pairs)" % (
                a.mount_yaw_deg, mean(diffs), std(diffs), max(abs(x) for x in diffs), len(diffs)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
