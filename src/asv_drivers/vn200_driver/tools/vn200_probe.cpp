// vn200_probe: bench tool for the VN-200 that needs no ROS.
//
//   vn200_probe --scan                         find the VN-200 on any serial port and baud
//   vn200_probe [--port P] [--seconds 20]      configure outputs (not saved), stream, check
//   vn200_probe --port P --save-baud 921600    change the baud and save it to flash
//   vn200_probe --port P --factory-reset       restore factory settings
//
// The streaming mode uses exactly the driver's code path (Vn200Device + Processor) and ends
// with PASS/FAIL checks, so "the probe passes" means "the ROS driver will work".
#include <glob.h>
#include <limits.h>
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "vn200_driver/decoder.hpp"
#include "vn200_driver/device.hpp"
#include "vn200_driver/frames.hpp"
#include "vn200_driver/processor.hpp"

using namespace vn200;
using namespace std::chrono_literals;

namespace
{
struct Args
{
  std::string port;
  uint32_t baud{921600};
  double seconds{20.0};
  bool scan{false};
  bool factory_reset{false};
  uint32_t save_baud{0};
  bool apply_ins{false};
  int fast_div{4}, ins_div{16}, gnss_div{80};
  std::string csv;
  std::string mag_csv;
  bool no_mag{false};
  int async_port{0};
  bool quiet{false};
};

void usage()
{
  std::puts(
    "usage: vn200_probe [--port PATH] [--baud B] [--seconds S] [--csv FILE] [--mag-csv FILE] [--quiet]\n"
    "                   [--rates FAST,INS,GNSS (rate divisors of 800 Hz, default 4,16,80)]\n"
    "                   [--no-mag]      leave the magnetometer out of the INS output\n"
    "                   [--async-port N] VN-200 serial port for output: 0 detect (default), 1, 2, 3 both\n"
    "                   [--apply-ins]   also apply INS scenario 2 + AHRS aiding and save\n"
    "       vn200_probe --scan\n"
    "       vn200_probe --port PATH --save-baud B\n"
    "       vn200_probe --port PATH --factory-reset");
}

bool parse(int argc, char ** argv, Args & a)
{
  for (int i = 1; i < argc; ++i) {
    const std::string s = argv[i];
    auto next = [&]() -> std::string {
        if (i + 1 >= argc) {
          throw std::runtime_error("missing value for " + s);
        }
        return argv[++i];
      };
    if (s == "--port") {a.port = next();} else if (s == "--baud") {
      a.baud = std::stoul(next());
    } else if (s == "--seconds") {a.seconds = std::stod(next());} else if (s == "--scan") {
      a.scan = true;
    } else if (s == "--factory-reset") {a.factory_reset = true;} else if (s == "--save-baud") {
      a.save_baud = std::stoul(next());
    } else if (s == "--apply-ins") {a.apply_ins = true;} else if (s == "--csv") {
      a.csv = next();
    } else if (s == "--mag-csv") {a.mag_csv = next();} else if (s == "--async-port") {
      a.async_port = std::stoi(next());
      if (a.async_port < 0 || a.async_port > 3) {throw std::runtime_error("--async-port must be 0-3");}
    } else if (s == "--no-mag") {
      a.no_mag = true;
    } else if (s == "--quiet") {a.quiet = true;} else if (s == "--rates") {
      if (std::sscanf(next().c_str(), "%d,%d,%d", &a.fast_div, &a.ins_div, &a.gnss_div) != 3) {
        throw std::runtime_error("--rates wants three integers, e.g. 4,16,80");
      }
    } else if (s == "-h" || s == "--help") {
      return false;
    } else {
      throw std::runtime_error("unknown argument " + s);
    }
  }
  if (a.port.empty()) {
    struct stat st;
    a.port = ::stat("/dev/asv/vn200", &st) == 0 ? "/dev/asv/vn200" : "/dev/ttyUSB0";
  }
  return true;
}

void printLog(LogLevel level, const std::string & text)
{
  static const char * names[] = {"debug", "info", "WARN", "ERROR"};
  if (level == LogLevel::kDebug) {
    return;
  }
  std::fprintf(stderr, "[%s] %s\n", names[int(level)], text.c_str());
}

std::string readFile(const std::string & path)
{
  std::ifstream f(path);
  std::string s;
  std::getline(f, s);
  return s;
}

/// USB vendor/product/serial of the adapter behind a tty, by walking up sysfs.
std::string usbIdentity(const std::string & dev)
{
  char resolved[PATH_MAX];
  if (!::realpath(dev.c_str(), resolved)) {
    return "";
  }
  std::string name(resolved);
  name = name.substr(name.find_last_of('/') + 1);
  char sys[PATH_MAX];
  if (!::realpath(("/sys/class/tty/" + name + "/device").c_str(), sys)) {
    return "";
  }
  std::string dir(sys);
  while (dir.size() > 1) {
    const std::string vendor = readFile(dir + "/idVendor");
    if (!vendor.empty()) {
      return "idVendor=" + vendor + " idProduct=" + readFile(dir + "/idProduct") +
             " serial=" + readFile(dir + "/serial") + " (" + readFile(dir + "/product") + ")";
    }
    dir = dir.substr(0, dir.find_last_of('/'));
  }
  return "";
}

int scan()
{
  std::vector<std::string> candidates;
  for (const char * pattern : {"/dev/ttyUSB*", "/dev/ttyACM*", "/dev/ttyTHS*", "/dev/ttyS[0-3]"}) {
    glob_t g{};
    if (::glob(pattern, 0, nullptr, &g) == 0) {
      for (size_t i = 0; i < g.gl_pathc; ++i) {
        candidates.emplace_back(g.gl_pathv[i]);
      }
    }
    ::globfree(&g);
  }
  if (candidates.empty()) {
    std::puts("No serial ports found. Is the cable plugged in? (dmesg | tail shows new USB devices)");
    return 1;
  }
  int found = 0;
  for (const auto & dev : candidates) {
    std::printf("%-16s ", dev.c_str());
    std::fflush(stdout);
    Vn200Device d(nullptr);
    try {
      const uint32_t baud = d.openAndFindBaud(dev, 921600,
          {115200, 230400, 460800, 57600, 38400, 19200, 9600});
      const std::string model = d.readRegister(1).at(0);
      const std::string serial = d.readRegister(3).at(0);
      const std::string fw = d.readRegister(4).at(0);
      std::printf("%s  serial %s  firmware %s  at %u baud\n", model.c_str(), serial.c_str(),
        fw.c_str(), baud);
      const std::string usb = usbIdentity(dev);
      if (!usb.empty()) {
        std::printf("                 USB adapter: %s\n", usb.c_str());
      }
      ++found;
    } catch (const std::exception & e) {
      std::printf("no VN-200 (%s)\n", e.what());
    }
  }
  return found ? 0 : 1;
}

const char * insModeName(InsMode m)
{
  switch (m) {
    case InsMode::kNotTracking: return "NOT_TRACKING";
    case InsMode::kAligning: return "ALIGNING";
    case InsMode::kTracking: return "TRACKING";
    case InsMode::kGnssLost: return "GNSS_LOST";
  }
  return "?";
}

struct Check
{
  std::string name;
  bool pass;
  std::string detail;
};
}  // namespace

int main(int argc, char ** argv)
{
  Args args;
  try {
    if (!parse(argc, argv, args)) {
      usage();
      return 0;
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "%s\n", e.what());
    usage();
    return 2;
  }

  if (args.scan) {
    return scan();
  }

  Vn200Device device(printLog);
  try {
    if (args.factory_reset || args.save_baud) {
      const uint32_t baud = device.openAndFindBaud(args.port, args.baud,
          {921600, 115200, 230400, 460800, 57600, 38400, 19200, 9600});
      if (args.factory_reset) {
        std::printf("Restoring factory settings (device answered at %u baud)...\n", baud);
        device.restoreFactorySettings();
        std::puts("Done. The VN-200 is rebooting at its factory baud (115200).");
        return 0;
      }
      device.switchBaud(args.save_baud);
      device.writeSettings();
      std::printf("Saved %u baud to flash.\n", args.save_baud);
      return 0;
    }

    DeviceConfig cfg;
    cfg.port = args.port;
    cfg.baud = args.baud;
    cfg.outputs = makeStandardOutputs(uint16_t(args.fast_div), uint16_t(args.ins_div),
        uint16_t(args.gnss_div), 3, !args.no_mag);
    if (args.apply_ins) {
      cfg.ins = InsBasicConfig{};
    }
    cfg.persist_if_changed = args.apply_ins;
    cfg.async_port = uint8_t(args.async_port);
    const DeviceInfo info = device.connect(cfg);
    std::printf("Connected: %s  hw rev %s  serial %s  firmware %s  on %s at %u baud, VN-200 serial port %u\n",
      info.model.c_str(), info.hardware_revision.c_str(), info.serial_number.c_str(),
      info.firmware.c_str(), args.port.c_str(), info.baud, unsigned(info.serial_port));
    const int latency = device.port().latencyTimerMs();
    std::printf("USB latency timer: %s\n",
      latency < 0 ? "n/a (not a USB-serial adapter)" : (std::to_string(latency) + " ms").c_str());
    std::printf("Link load: %.1f%%\n\n", 100.0 * linkLoad(cfg.outputs, info.baud));

    std::FILE * csv = nullptr;
    if (!args.csv.empty()) {
      csv = std::fopen(args.csv.c_str(), "w");
      if (csv) {
        std::fputs("time_startup_ns,stamp_ns,roll_rad,pitch_rad,yaw_enu_rad,"
          "wx,wy,wz,ax,ay,az\n", csv);
      }
    }

    std::FILE * mag_csv = nullptr;
    if (!args.mag_csv.empty()) {
      mag_csv = std::fopen(args.mag_csv.c_str(), "w");
      if (mag_csv) {
        std::fputs("time_startup_ns,stamp_ns,bx_gauss,by_gauss,bz_gauss,"
          "ux_gauss,uy_gauss,uz_gauss,mag_heading_deg,vn_heading_deg\n", mag_csv);
      }
    }

    Processor proc;
    const auto t0 = std::chrono::steady_clock::now();
    auto next_print = t0 + 1s;
    uint64_t imu_n = 0, ins_n = 0, gnss_n = 0, mag_n = 0;
    uint64_t imu_total = 0, ins_total = 0, gnss_total = 0, mag_total = 0;
    double last_mag_heading = std::nan("");
    // Running mean and spread of (magnetometer heading - VN-200 heading), circular-safe
    // because every difference is wrapped before it is accumulated.
    double diff_sum = 0.0, diff_sq = 0.0, b_min = 1e9, b_max = 0.0;
    uint64_t diff_n = 0;
    frames::Rpy last_rpy{0, 0, 0};
    double max_gyro = 0.0;
    double elapsed = 0.0;
    while ((elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()) <
      args.seconds)
    {
      device.poll(50ms, [&](Frame & f) {
          if (f.kind != Frame::Kind::kBinary) {
            return;
          }
          const auto m = decodeBinary(f.bytes.data(), f.bytes.size());
          if (!m) {
            return;
          }
          const auto out = proc.process(*m, f.rx_time_ns, info.baud);
          if (out.imu) {
            ++imu_n;
            last_rpy = frames::rpyFromRotation(out.imu->orientation_enu_flu.toRotationMatrix());
            max_gyro = std::max(max_gyro, out.imu->angular_velocity_flu.norm());
            if (csv) {
              const auto & w = out.imu->angular_velocity_flu;
              const auto & a = out.imu->linear_acceleration_flu;
              std::fprintf(csv, "%llu,%lld,%.7f,%.7f,%.7f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f\n",
              (unsigned long long)*m->time_startup_ns, (long long)out.imu->stamp_ns,
              last_rpy.roll, last_rpy.pitch, last_rpy.yaw, w.x(), w.y(), w.z(), a.x(), a.y(), a.z());
            }
          }
          ins_n += out.ins ? 1 : 0;
          gnss_n += out.gnss ? 1 : 0;
          if (out.mag) {
            ++mag_n;
            const auto & g = *out.mag;
            const double b_ut = g.field_flu_gauss.norm() * 100.0;
            b_min = std::min(b_min, b_ut);
            b_max = std::max(b_max, b_ut);
            last_mag_heading = g.magnetic_heading_rad;
            const double vn_heading = frames::compassFromEnuYaw(last_rpy.yaw);
            if (std::isfinite(g.magnetic_heading_rad)) {
              const double d = frames::wrapPi(g.magnetic_heading_rad - vn_heading) / frames::kDegToRad;
              diff_sum += d;
              diff_sq += d * d;
              ++diff_n;
            }
            if (mag_csv) {
              const auto & b = g.field_flu_gauss;
              const auto & u = g.uncompensated_flu_gauss;
              std::fprintf(mag_csv, "%llu,%lld,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f\n",
                (unsigned long long)*m->time_startup_ns, (long long)g.stamp_ns, b.x(), b.y(), b.z(),
                u.x(), u.y(), u.z(), g.magnetic_heading_rad / frames::kDegToRad,
                vn_heading / frames::kDegToRad);
            }
          }
        });
      const auto now = std::chrono::steady_clock::now();
      if (now >= next_print) {
        const auto & h = proc.health();
        const auto & c = proc.clock();
        if (!args.quiet) {
          auto compass = [](double rad) {
              return std::isfinite(rad) ? std::fmod(rad / frames::kDegToRad + 360.0, 360.0) : std::nan("");
            };
          std::printf(
            "t=%4.0fs imu %5.1f ins %4.1f gnss %3.1f mag %4.1f Hz | roll %+6.2f pitch %+6.2f yaw(ENU) %+7.2f deg"
            " | hdg %5.1f mag-hdg %5.1f |B| %5.1f uT"
            " | |a| %6.3f grav %4.1f deg | INS %-12s fix %u sats %2u | clock %+6.1f ppm jitter %.2f ms"
            " host-gnss %s | crc %llu\n",
            elapsed, double(imu_n), double(ins_n), double(gnss_n), double(mag_n),
            last_rpy.roll / frames::kDegToRad, last_rpy.pitch / frames::kDegToRad,
            last_rpy.yaw / frames::kDegToRad, compass(frames::compassFromEnuYaw(last_rpy.yaw)),
            compass(last_mag_heading), h.mag_norm_ut ? double(*h.mag_norm_ut) : std::nan(""),
            h.accel_norm_mps2, h.gravity_angle_deg,
            h.ins_status ? insModeName(h.ins_status->mode) : "-", unsigned(h.gnss_fix),
            unsigned(h.gnss_num_sats), c.deviceClockErrorPpm(), c.latencyStdS() * 1e3,
            std::isnan(h.host_minus_gnss_ms) ? "   n/a" :
            (std::to_string(int(std::lround(h.host_minus_gnss_ms))) + " ms").c_str(),
            (unsigned long long)device.framerStats().crc_errors);
        }
        imu_total += imu_n;
        ins_total += ins_n;
        gnss_total += gnss_n;
        mag_total += mag_n;
        imu_n = ins_n = gnss_n = mag_n = 0;
        next_print += 1s;
      }
    }
    if (csv) {
      std::fclose(csv);
    }
    if (mag_csv) {
      std::fclose(mag_csv);
    }

    // ---- Verdict --------------------------------------------------------------------------
    imu_total += imu_n;
    ins_total += ins_n;
    gnss_total += gnss_n;
    mag_total += mag_n;
    const auto & h = proc.health();
    const auto & st = device.framerStats();
    const double fast_hz = cfg.outputs[0].rateHz();
    const double ins_hz = cfg.outputs[1].rateHz();
    const double imu_rate = imu_total / elapsed;
    const double ins_rate = ins_total / elapsed;
    std::vector<Check> checks;
    char d[160];
    std::snprintf(d, sizeof(d), "%.1f Hz (want %.0f)", imu_rate, fast_hz);
    checks.push_back({"inertial rate", std::abs(imu_rate - fast_hz) < 0.05 * fast_hz, d});
    std::snprintf(d, sizeof(d), "%.1f Hz (want %.0f)", ins_rate, ins_hz);
    checks.push_back({"INS rate", ins_hz == 0 || std::abs(ins_rate - ins_hz) < 0.1 * ins_hz, d});
    const bool want_mag = !args.no_mag && ins_hz > 0;
    if (want_mag) {
      const double mag_rate = mag_total / elapsed;
      std::snprintf(d, sizeof(d), "%.1f Hz (want %.0f)", mag_rate, ins_hz);
      checks.push_back({"magnetometer rate", std::abs(mag_rate - ins_hz) < 0.1 * ins_hz, d});
    }
    const double total = double(st.binary_frames + st.crc_errors);
    std::snprintf(d, sizeof(d), "%llu CRC errors in %.0f packets",
      (unsigned long long)st.crc_errors, total);
    checks.push_back({"link integrity", st.crc_errors <= total * 1e-4 + 1, d});
    std::snprintf(d, sizeof(d), "%.2f deg between measured and expected gravity",
      h.gravity_angle_deg);
    checks.push_back({"frame conventions", h.gravity_angle_deg < 5.0, d});
    std::snprintf(d, sizeof(d), "|a| = %.3f m/s^2 averaged (should be ~9.8 when still or "
      "rocking gently)", h.accel_norm_mps2);
    checks.push_back({"accelerometer", std::abs(h.accel_norm_mps2 - 9.80665) < 0.5, d});
    std::snprintf(d, sizeof(d), "VN-200 clock %+.1f ppm, jitter removed %.2f ms, %llu resets",
      proc.clock().deviceClockErrorPpm(), proc.clock().latencyStdS() * 1e3,
      (unsigned long long)proc.clock().resets());
    checks.push_back({"clock sync", proc.clock().ready() && std::abs(proc.clock().deviceClockErrorPpm()) < 200, d});
    const int latency_ms = device.port().latencyTimerMs();
    std::snprintf(d, sizeof(d), "%d ms", latency_ms);
    checks.push_back({"USB latency timer", latency_ms <= 1, latency_ms < 0 ? "n/a" : d});

    std::puts("\n---- vn200_probe verdict ----");
    bool all = true;
    for (const auto & c : checks) {
      std::printf("  [%s] %-18s %s\n", c.pass ? "PASS" : "FAIL", c.name.c_str(), c.detail.c_str());
      all = all && c.pass;
    }
    // Advisory items that depend on the environment rather than on the integration.
    const bool fix = h.gnss_fix >= 3;
    std::printf("  [%s] %-18s fix %u, %u satellites%s\n", fix ? "INFO" : "NOTE", "VN-200 GNSS",
      unsigned(h.gnss_fix), unsigned(h.gnss_num_sats),
      fix ? "" : " (needs sky view and an antenna on the VN-200)");
    if (h.ins_status) {
      std::printf("  [INFO] %-18s %s%s\n", "INS mode", insModeName(h.ins_status->mode),
        h.ins_status->mode == InsMode::kTracking ? "" :
        " (TRACKING needs a 3D fix; heading may wait for motion)");
    }
    if (want_mag && mag_total > 0) {
      // Earth's field is ~25-65 uT everywhere; far outside that, something magnetic or a
      // current-carrying cable is next to the unit.
      const bool b_ok = b_min > 20.0 && b_max < 70.0;
      std::printf("  [%s] %-18s |B| %.1f .. %.1f uT%s\n", b_ok ? "INFO" : "NOTE", "magnetic field",
        b_min, b_max, b_ok ? "" : " (outside 20-70 uT: steel, a magnet or a current-carrying cable "
        "near the VN-200?)");
      if (diff_n > 0) {
        const double mean = diff_sum / double(diff_n);
        const double sd = std::sqrt(std::max(0.0, diff_sq / double(diff_n) - mean * mean));
        std::printf("  [INFO] %-18s mag heading - VN-200 heading: mean %+.1f deg, spread %.1f deg "
          "(a constant offset is declination or calibration; a difference that changes as you "
          "turn the unit is a frame or calibration problem)\n", "heading check", mean, sd);
      }
    }
    if (!std::isnan(h.host_minus_gnss_ms)) {
      std::printf("  [%s] %-18s host clock minus GNSS time: %.1f ms%s\n",
        std::abs(h.host_minus_gnss_ms) < 5 ? "INFO" : "NOTE", "host clock",
        h.host_minus_gnss_ms,
        std::abs(h.host_minus_gnss_ms) < 5 ? "" : " (fine for now; PPS + chrony will fix it)");
    }
    std::printf("\n%s\n", all ? "RESULT: PASS" : "RESULT: FAIL");
    return all ? 0 : 1;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
