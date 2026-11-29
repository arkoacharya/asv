// um982_probe: bench tool for the UM982 that needs no ROS.
//
//   um982_probe --scan                                   find the receiver on any serial port and baud
//   um982_probe --port P --query                         print identity, CONFIG, MODE, log list (read only)
//   um982_probe [--port P] [--seconds 30] [--baseline M] stream with the driver's code path, check, verdict
//   um982_probe --port P --apply-settings [--save]       also write the settings the driver owns
//   um982_probe --port P --factory-reset --yes           FRESET (clears everything, 115200 baud)
//   um982_probe --port P --send "CMD" [--send "CMD2"]    send commands, print every reply (e.g. to set
//                                                        up the Pixhawk port, docs/sensors/um982.md)
//   um982_probe --port P --raw --send "CMD"              print the raw bytes that come back, unvalidated
//
// Streaming uses exactly the driver's code (Um982Device + Processor), so "the probe passes"
// means "the ROS driver will work". By default it never writes a setting or saves anything:
// it only requests its logs on its own port (lost at the next power cycle) and reports which
// owned settings differ.
#include <glob.h>
#include <limits.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "um982_driver/decoder.hpp"
#include "um982_driver/device.hpp"
#include "um982_driver/processor.hpp"

using namespace um982;
using namespace std::chrono_literals;

namespace
{
struct Args
{
  std::string port;
  uint32_t baud{115200};
  double seconds{30.0};
  double rate_hz{10.0};
  double heading_rate_hz{-1.0};
  double baseline_m{std::nan("")};
  double tolerance_m{0.05};
  std::string receiver_port;
  bool scan{false};
  bool query{false};
  bool apply_settings{false};
  bool save{false};
  bool factory_reset{false};
  bool yes{false};
  bool require_heading{false};
  std::string time_source{"auto"};
  std::string csv;
  bool quiet{false};
  std::vector<std::string> send;
  bool raw{false};
};

void usage()
{
  std::puts(
    "usage: um982_probe [--port PATH] [--baud B] [--seconds S] [--rate HZ] [--heading-rate HZ]\n"
    "                   [--baseline METRES] [--tolerance METRES] [--require-heading]\n"
    "                   [--receiver-port COMx] [--time-source auto|gnss|receive] [--csv FILE] [--quiet]\n"
    "                   [--apply-settings [--save]]   write the settings the driver owns (and SAVECONFIG)\n"
    "       um982_probe --scan\n"
    "       um982_probe --port PATH --query\n"
    "       um982_probe --port PATH --factory-reset --yes\n"
    "       um982_probe --port PATH [--raw] --send \"COMMAND\" [--send ...]");
}

Args parse(int argc, char ** argv)
{
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string s = argv[i];
    auto next = [&]() -> std::string {
        if (i + 1 >= argc) {throw std::runtime_error("missing value after " + s);}
        return argv[++i];
      };
    if (s == "--port") {a.port = next();} else if (s == "--baud") {
      a.baud = static_cast<uint32_t>(std::stoul(next()));
    } else if (s == "--seconds") {a.seconds = std::stod(next());} else if (s == "--rate") {
      a.rate_hz = std::stod(next());
    } else if (s == "--heading-rate") {a.heading_rate_hz = std::stod(next());} else if (s == "--baseline") {
      a.baseline_m = std::stod(next());
    } else if (s == "--tolerance") {a.tolerance_m = std::stod(next());} else if (s == "--receiver-port") {
      a.receiver_port = next();
    } else if (s == "--scan") {a.scan = true;} else if (s == "--query") {a.query = true;} else if (s == "--apply-settings") {
      a.apply_settings = true;
    } else if (s == "--save") {a.save = true;} else if (s == "--factory-reset") {a.factory_reset = true;} else if (s == "--yes") {
      a.yes = true;
    } else if (s == "--require-heading") {a.require_heading = true;} else if (s == "--time-source") {
      a.time_source = next();
    } else if (s == "--send") {a.send.push_back(next());} else if (s == "--raw") {a.raw = true;} else if (s == "--csv") {a.csv = next();} else if (s == "--quiet") {a.quiet = true;} else if (s == "-h" || s == "--help") {
      usage();
      std::exit(0);
    } else {
      throw std::runtime_error("unknown argument " + s);
    }
  }
  if (a.heading_rate_hz < 0) {a.heading_rate_hz = a.rate_hz;}
  return a;
}

std::string defaultPort()
{
  if (::access("/dev/asv/um982", F_OK) == 0) {
    return "/dev/asv/um982";
  }
  return "/dev/ttyUSB0";
}

LogFn printer(bool quiet)
{
  return [quiet](LogLevel level, const std::string & text) {
           if (level == LogLevel::kDebug || (quiet && level == LogLevel::kInfo)) {
             return;
           }
           const char * tag = level == LogLevel::kWarn ? "WARN " : level == LogLevel::kError ? "ERROR " : "";
           std::printf("  %s%s\n", tag, text.c_str());
           std::fflush(stdout);
         };
}

/// USB vendor:product of a tty, or "" (walks up sysfs from /sys/class/tty/<name>/device).
std::string usbId(const std::string & resolved)
{
  const std::string name = resolved.substr(resolved.find_last_of('/') + 1);
  char real[PATH_MAX];
  if (!::realpath(("/sys/class/tty/" + name + "/device").c_str(), real)) {
    return "";
  }
  std::string dir = real;
  for (int up = 0; up < 4 && dir.size() > 1; ++up) {
    std::ifstream v(dir + "/idVendor"), pr(dir + "/idProduct");
    std::string vid, pid;
    if (v >> vid && pr >> pid) {
      return vid + ":" + pid;
    }
    dir = dir.substr(0, dir.find_last_of('/'));
  }
  return "";
}

/// Devices the scan must not write to: flight controllers (their console/MAVLink ports) and
/// the VN-200 (already identified by its own udev name).
std::string skipReason(const std::string & resolved, const std::string & id)
{
  char real[PATH_MAX];
  if (::realpath("/dev/asv/vn200", real) && resolved == real) {
    return "VN-200 (/dev/asv/vn200)";
  }
  const std::string vid = id.substr(0, id.find(':'));
  if (id == "1209:5740" || id == "1209:5741" || vid == "2dae" || vid == "3162" || vid == "26ac" ||
    vid == "3185")
  {
    return "flight controller (USB " + id + ")";
  }
  return "";
}

int scan()
{
  std::vector<std::string> paths;
  for (const char * pattern : {"/dev/asv/*", "/dev/ttyUSB*", "/dev/ttyACM*", "/dev/ttyTHS*"}) {
    glob_t g{};
    if (::glob(pattern, 0, nullptr, &g) == 0) {
      for (size_t i = 0; i < g.gl_pathc; ++i) {paths.emplace_back(g.gl_pathv[i]);}
    }
    globfree(&g);
  }
  int found = 0;
  std::vector<std::string> seen;
  for (const auto & p : paths) {
    char real[PATH_MAX];
    const std::string resolved = ::realpath(p.c_str(), real) ? real : p;
    if (std::find(seen.begin(), seen.end(), resolved) != seen.end()) {
      continue;  // a /dev/asv name for a device already tried
    }
    seen.push_back(resolved);
    const std::string id = usbId(resolved);
    std::printf("%-22s -> %-14s %-10s ", p.c_str(), resolved.c_str(), id.empty() ? "-" : id.c_str());
    std::fflush(stdout);
    const std::string skip = skipReason(resolved, id);
    if (!skip.empty()) {
      std::printf("skipped: %s (nothing sent)\n", skip.c_str());
      continue;
    }
    Um982Device dev;
    try {
      const auto v = dev.openAndIdentify(p, 115200, {115200, 460800, 921600, 230400, 38400, 9600});
      std::printf("%s firmware %s at %u baud\n", v.model.c_str(), v.firmware.c_str(), dev.port().baud());
      ++found;
    } catch (const std::exception & e) {
      std::printf("no Unicore receiver\n");
    }
    dev.disconnect();
  }
  return found ? 0 : 1;
}

int query(const Args & a)
{
  Um982Device dev(printer(false));
  const auto v = dev.openAndIdentify(a.port, a.baud, {115200, 460800, 921600, 230400, 57600, 38400, 19200, 9600});
  std::printf("model %s, firmware %s, authorization %s, serial %s, built %s, at %u baud\n",
    v.model.c_str(), v.firmware.c_str(), v.authorization.c_str(), v.serial_number.c_str(),
    v.build_date.c_str(), dev.port().baud());
  std::printf("\n-- CONFIG\n");
  for (const auto & c : dev.readConfig()) {std::printf("  %-12s %s\n", c.item.c_str(), c.command.c_str());}
  std::printf("\n-- MODE\n  %s\n", dev.readMode().value_or("(no answer)").c_str());
  std::printf("\n-- UNILOGLIST (logs running on every port)\n");
  const auto logs = dev.readLogList();
  if (!logs) {
    std::printf("  (no readable answer)\n");
  } else {
    for (const auto & l : *logs) {
      std::printf("  %-5s %-14s %-9s %g s\n", l.port.c_str(), l.message.c_str(), l.trigger.c_str(), l.period_s);
    }
  }
  std::printf("\n-- this link is receiver port: ");
  std::fflush(stdout);
  try {
    std::printf("%s\n", dev.detectPort().c_str());
  } catch (const std::exception & e) {
    std::printf("%s\n", e.what());
  }
  std::printf("(read only: nothing was changed; the logs on this port were not touched)\n");
  return 0;
}

struct Stats
{
  uint64_t nav{0}, heading{0}, fixes{0}, fine{0}, heading_valid{0};
  // Epoch continuity from the receiver's own counter (works before a fix too: it counts from boot).
  int64_t last_nav_ms{-1}, max_nav_gap_ms{0};
  uint64_t missing_epochs{0};
  std::map<uint32_t, uint64_t> pos_types, heading_types;
  double max_baseline_err{0};
  int64_t first_ns{0}, last_ns{0};
};
}  // namespace

int main(int argc, char ** argv)
{
  Args a;
  try {
    a = parse(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "%s\n", e.what());
    usage();
    return 2;
  }
  if (a.port.empty()) {
    a.port = defaultPort();
  }
  try {
    if (a.scan) {
      return scan();
    }
    if (a.query) {
      return query(a);
    }
    if (!a.send.empty()) {
      Um982Device dev(printer(false));
      const auto v = dev.openAndIdentify(a.port, a.baud, {115200, 460800, 921600, 230400, 38400, 9600});
      std::printf("%s firmware %s at %u baud\n", v.model.c_str(), v.firmware.c_str(), dev.port().baud());
      for (const auto & cmd : a.send) {
        std::printf("> %s\n", cmd.c_str());
        if (a.raw) {
          // Like 'cat -v': printable as is, CR as ^M, other bytes as <hh>; binary frames shown too.
          // Each line starts with the ms (after the command) at which its first byte arrived.
          std::string line;
          int line_ms = -1;
          for (const auto & [ms, chunk] : dev.rawExchange(cmd, 2000ms)) {
            for (uint8_t c : chunk) {
              if (line_ms < 0) {line_ms = ms;}
              if (c == '\n') {
                std::printf("  %5d ms  %s\n", line_ms, line.c_str());
                line.clear();
                line_ms = -1;
              } else if (c == '\r') {
                line += "^M";
              } else if (c >= 0x20 && c < 0x7F) {
                line += static_cast<char>(c);
              } else {
                char hex[8];
                std::snprintf(hex, sizeof(hex), "<%02x>", c);
                line += hex;
              }
            }
          }
          if (!line.empty()) {std::printf("  %5d ms  %s\n", line_ms, line.c_str());}
          continue;
        }
        for (const auto & f : dev.query(cmd, 400ms)) {
          std::printf("  %c%s\n", f.sync, f.text.text.c_str());
        }
      }
      std::puts("(nothing saved unless you sent SAVECONFIG)");
      return 0;
    }
    if (a.factory_reset) {
      if (!a.yes) {
        std::puts("FRESET clears every setting, saved log and the almanac, and resets the baud to 115200.\n"
          "Add --yes to do it.");
        return 2;
      }
      Um982Device dev(printer(false));
      dev.openAndIdentify(a.port, a.baud, {115200, 460800, 921600, 230400, 38400, 9600});
      dev.command("FRESET");
      std::puts("FRESET sent: the receiver restarts at 115200 baud with factory settings.");
      return 0;
    }

    // ---- Stream ------------------------------------------------------------------------
    DeviceConfig cfg;
    cfg.port = a.port;
    cfg.baud = a.baud;
    cfg.receiver_port = a.receiver_port;
    cfg.position_rate_hz = a.rate_hz;
    cfg.heading_rate_hz = a.heading_rate_hz;
    cfg.apply_settings = a.apply_settings;
    cfg.persist_if_changed = a.save;
    if (std::isfinite(a.baseline_m)) {
      cfg.heading_length_m = a.baseline_m;
      cfg.heading_length_tolerance_m = a.tolerance_m;
    }
    Processor::Params pp;
    pp.baseline_m = a.baseline_m;
    pp.baseline_tolerance_m = a.tolerance_m;
    pp.time_source = a.time_source == "gnss" ? TimeSource::kGnss :
      a.time_source == "receive" ? TimeSource::kReceive : TimeSource::kAuto;
    Processor proc(pp);

    std::printf("== connecting to %s\n", a.port.c_str());
    Um982Device dev(printer(a.quiet));
    const DeviceInfo info = dev.connect(cfg);
    std::printf("== %s firmware %s on receiver port %s at %u baud, link load %.0f%%, logs %s\n",
      info.version.model.c_str(), info.version.firmware.c_str(), info.receiver_port.c_str(), info.baud,
      100.0 * linkLoad(cfg, info.baud), info.logs_verified ? "verified" : "NOT verified");

    std::ofstream csv;
    if (!a.csv.empty()) {
      csv.open(a.csv);
      csv << "kind,stamp_ns,epoch_ns,rx_ns,status,type,lat_deg,lon_deg,alt_m,sig_e,sig_n,sig_u,"
        "ve,vn,vu,heading_deg,pitch_deg,heading_sigma_deg,baseline_m,valid\n";
      csv.precision(12);
    }
    Stats st;
    const auto start = std::chrono::steady_clock::now();
    auto next_print = start + 1s;
    std::optional<HeadingSample> last_heading;
    std::optional<FixSample> last_fix;
    while (std::chrono::steady_clock::now() - start < std::chrono::duration<double>(a.seconds)) {
      dev.poll(50ms, [&](Frame & f) {
          if (f.kind != Frame::Kind::kBinary) {return;}
          const auto m = decodeBinary(f.bytes.data(), f.bytes.size());
          if (!m) {return;}
          const int64_t transfer = static_cast<int64_t>(f.bytes.size() * 10.0 / dev.port().baud() * 1e9);
          const auto out = proc.process(*m, f.rx_time_ns, transfer);
          if (st.first_ns == 0) {st.first_ns = f.rx_time_ns;}
          st.last_ns = f.rx_time_ns;
          if (m->header.epochUsable() && !std::holds_alternative<RecTime>(m->payload)) {++st.fine;}
          if (out.fix) {
            ++st.nav;
            const int64_t ems = static_cast<int64_t>(m->header.week) * 604800000LL + m->header.ms_of_week;
            const int64_t period = static_cast<int64_t>(std::llround(1000.0 / a.rate_hz));
            if (st.last_nav_ms >= 0 && ems > st.last_nav_ms) {
              const int64_t gap = ems - st.last_nav_ms;
              st.max_nav_gap_ms = std::max(st.max_nav_gap_ms, gap);
              if (gap > period + period / 2) {st.missing_epochs += static_cast<uint64_t>((gap + period / 2) / period - 1);}
            }
            st.last_nav_ms = ems;
            st.pos_types[out.fix->pos_type]++;
            if (out.fix->has_fix) {++st.fixes;}
            last_fix = out.fix;
            if (csv.is_open()) {
              const auto & x = *out.fix;
              const auto & v = *out.velocity;
              csv << "fix," << x.stamp_ns << ',' << x.epoch_unix_ns << ',' << f.rx_time_ns << ',' << x.pos_status
                  << ',' << x.pos_type << ',' << x.latitude_deg << ',' << x.longitude_deg << ','
                  << x.altitude_ellipsoid_m << ',' << x.sigma_enu_m[0] << ',' << x.sigma_enu_m[1] << ','
                  << x.sigma_enu_m[2] << ',' << v.velocity_enu_mps[0] << ',' << v.velocity_enu_mps[1] << ','
                  << v.velocity_enu_mps[2] << ",,,,," << (x.has_fix ? 1 : 0) << '\n';
            }
          }
          if (out.heading) {
            ++st.heading;
            const auto & h = *out.heading;
            st.heading_types[h.pos_type]++;
            if (h.valid) {++st.heading_valid;}
            if (h.pos_type == static_cast<uint32_t>(PosType::kNarrowInt) && std::isfinite(a.baseline_m)) {
              st.max_baseline_err = std::max(st.max_baseline_err, std::abs(h.baseline_m - a.baseline_m));
            }
            last_heading = h;
            if (csv.is_open()) {
              csv << "heading," << h.stamp_ns << ',' << gpsToUnixNs(m->header.week, m->header.ms_of_week,
                proc.health().leap_seconds) << ',' << f.rx_time_ns << ',' << h.sol_status << ',' << h.pos_type
                  << ",,,,,,,,,," << h.heading_rad * 180.0 / M_PI << ',' << h.pitch_rad * 180.0 / M_PI << ','
                  << h.heading_sigma_rad * 180.0 / M_PI << ',' << h.baseline_m << ',' << (h.valid ? 1 : 0) << '\n';
            }
          }
        });
      if (!a.quiet && std::chrono::steady_clock::now() >= next_print) {
        next_print += 1s;
        const auto & hl = proc.health();
        std::printf("  time %-8s", hl.time_usable ? timeStatusName(hl.time_status) :
          (timeStatusText(hl.time_status) + " wk" + std::to_string(hl.week)).c_str());
        if (last_fix) {
          std::printf(" | pos %-12s sats %2u/%2u sig e/n/u %.2f/%.2f/%.2f m",
            posTypeName(last_fix->pos_type), last_fix->num_sats_used, last_fix->num_sats_tracked,
            last_fix->sigma_enu_m[0], last_fix->sigma_enu_m[1], last_fix->sigma_enu_m[2]);
        }
        if (last_heading) {
          std::printf(" | hdg %-12s %7.2f deg sig %.2f len %.3f m %s", posTypeName(last_heading->pos_type),
            last_heading->heading_rad * 180.0 / M_PI, last_heading->heading_sigma_rad * 180.0 / M_PI,
            last_heading->baseline_m, last_heading->valid ? "VALID" : last_heading->invalid_reason.c_str());
        }
        if (std::isfinite(hl.host_minus_gnss_ms)) {
          std::printf(" | host-gnss %+.1f ms", hl.host_minus_gnss_ms);
        }
        std::printf("\n");
        std::fflush(stdout);
      }
    }

    // ---- Verdict --------------------------------------------------------------------------
    const double span = std::max(1e-3, (st.last_ns - st.first_ns) * 1e-9);
    const double nav_hz = st.nav / span;
    const double hdg_hz = st.heading / span;
    const auto & fs = dev.framerStats();
    const auto & hl = proc.health();
    int fails = 0;
    auto line = [&](const char * verdict, const std::string & text) {
        std::printf("  %-5s %s\n", verdict, text.c_str());
        if (std::strcmp(verdict, "FAIL") == 0) {++fails;}
      };
    char b[256];
    std::puts("\n---- um982_probe verdict ----");
    line(info.version.model.find("982") != std::string::npos ? "PASS" : "WARN",
      "receiver " + info.version.model + ", firmware " + info.version.firmware + ", auth " + info.version.authorization);
    std::snprintf(b, sizeof(b), "link: %s at %u baud, %llu CRC errors, %llu bytes discarded", info.receiver_port.c_str(),
      info.baud, static_cast<unsigned long long>(fs.crc_errors), static_cast<unsigned long long>(fs.discarded_bytes));
    line(fs.crc_errors == 0 ? "PASS" : "FAIL", b);
    std::snprintf(b, sizeof(b), "rates: position %.1f Hz (asked %.0f), heading %.1f Hz (asked %.0f), %llu duplicate "
      "epochs, %llu missing (largest gap %lld ms)", nav_hz, a.rate_hz, hdg_hz, a.heading_rate_hz,
      static_cast<unsigned long long>(hl.duplicates), static_cast<unsigned long long>(st.missing_epochs),
      static_cast<long long>(st.max_nav_gap_ms));
    line(nav_hz >= 0.9 * a.rate_hz && hdg_hz >= 0.9 * a.heading_rate_hz ? "PASS" : "FAIL", b);
    line(info.logs_verified ? "PASS" : "WARN", info.logs_verified ? "log list read back and verified" :
      "log list not verified (UNILOGLIST unreadable or different)");
    if (!info.mismatched.empty()) {
      std::string s = "settings differ from what the driver will set:";
      for (const auto & m : info.mismatched) {s += "\n          " + m;}
      line("INFO", s + "\n          (the driver writes them on its first start; or rerun with --apply-settings --save)");
    } else if (!info.changed.empty()) {
      std::string s = std::string("settings written") + (info.saved ? " and saved:" : " (not saved):");
      for (const auto & m : info.changed) {s += "\n          " + m;}
      line("PASS", s);
    } else {
      line("PASS", "owned settings already in place (mode, PPS, heading length)");
    }
    for (const auto & u : info.unverifiable) {line("WARN", "accepted but not shown by CONFIG: " + u);}
    std::snprintf(b, sizeof(b), "time: %llu of %llu solutions at FINE time, leap seconds %d (%s)",
      static_cast<unsigned long long>(st.fine), static_cast<unsigned long long>(st.nav + st.heading),
      hl.leap_seconds, hl.leap_valid ? "from the almanac" : "default");
    line(st.fine > 0 ? "PASS" : "INFO", std::string(b) + (st.fine ? "" : " -- no sky view yet?"));
    std::string types;
    for (auto & [t, n] : st.pos_types) {types += std::string(" ") + posTypeName(t) + " x" + std::to_string(n);}
    line(st.fixes > 0 ? "PASS" : "INFO", "position:" + (types.empty() ? std::string(" none") : types) +
      (st.fixes ? "" : " -- no fix (antennas outside with sky view?)"));
    types.clear();
    for (auto & [t, n] : st.heading_types) {types += std::string(" ") + posTypeName(t) + " x" + std::to_string(n);}
    std::snprintf(b, sizeof(b), "heading: valid %llu of %llu;%s", static_cast<unsigned long long>(st.heading_valid),
      static_cast<unsigned long long>(st.heading), types.empty() ? " none" : types.c_str());
    std::string htext = b;
    if (std::isfinite(a.baseline_m)) {
      std::snprintf(b, sizeof(b), "; worst |baseline - %.3f| at NARROW_INT %.3f m (tolerance %.3f)", a.baseline_m,
        st.max_baseline_err, a.tolerance_m);
      htext += b;
    } else {
      htext += "; no --baseline given, so heading can never be valid (C-005)";
    }
    if (last_heading && !last_heading->valid) {htext += "\n          last reason: " + last_heading->invalid_reason;}
    const bool heading_ok = st.heading_valid > 0;
    line(heading_ok ? "PASS" : (a.require_heading ? "FAIL" : "INFO"), htext);
    if (std::isfinite(hl.host_minus_gnss_ms)) {
      std::snprintf(b, sizeof(b), "host clock minus GNSS %+.1f ms, typical arrival %.0f ms after the epoch (%s)",
        hl.host_minus_gnss_ms, hl.latency_ms, std::abs(hl.host_minus_gnss_ms) < 5.0 ?
        "host disciplined to GNSS" : "host NOT disciplined: chrony + PPS not locked yet");
      line(std::abs(hl.host_minus_gnss_ms) < 5.0 ? "PASS" : "INFO", b);
    } else {
      line("INFO", "host clock vs GNSS unknown (no FINE time)");
    }
    std::printf("\nRESULT: %s\n", fails ? "FAIL" : "PASS");
    return fails ? 1 : 0;
  } catch (const std::exception & e) {
    std::printf("\nERROR: %s\nRESULT: FAIL\n", e.what());
    return 1;
  }
}
