#include "vn200_driver/device.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace vn200
{
namespace
{
using namespace std::chrono_literals;

BinaryOutputConfig disabledOutput()
{
  BinaryOutputConfig c;
  c.async_mode = 0;
  c.rate_divisor = 800;
  c.fields[kCommon] = common_field::kTimeStartup;
  return c;
}

std::optional<long> toLong(const std::string & s, int base = 10)
{
  char * end = nullptr;
  const long v = std::strtol(s.c_str(), &end, base);
  if (s.empty() || end == s.c_str() || *end != '\0') {
    return std::nullopt;
  }
  return v;
}

std::optional<double> toDouble(const std::string & s)
{
  char * end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (s.empty() || end == s.c_str() || *end != '\0') {
    return std::nullopt;
  }
  return v;
}

std::string fmt(const char * f, double a, double b, double c)
{
  char buf[96];
  std::snprintf(buf, sizeof(buf), f, a, b, c);
  return buf;
}
}  // namespace

std::array<BinaryOutputConfig, 3> makeStandardOutputs(
  uint16_t fast_divisor, uint16_t ins_divisor, uint16_t gnss_divisor, uint8_t async_mode,
  bool with_magnetometer)
{
  std::array<BinaryOutputConfig, 3> out{};

  BinaryOutputConfig & fast = out[0];
  fast.async_mode = fast_divisor ? async_mode : 0;
  fast.rate_divisor = fast_divisor;
  fast.fields[kCommon] = common_field::kTimeStartup | common_field::kYawPitchRoll |
    common_field::kAngularRate | common_field::kAccel | common_field::kInsStatus;
  fast.fields[kAttitude] = attitude_field::kYprU;

  BinaryOutputConfig & ins = out[1];
  ins.async_mode = ins_divisor ? async_mode : 0;
  ins.rate_divisor = ins_divisor;
  ins.fields[kCommon] = common_field::kTimeStartup;
  ins.fields[kIns] = ins_field::kInsStatus | ins_field::kPosLla | ins_field::kVelNed |
    ins_field::kPosU | ins_field::kVelU;
  if (with_magnetometer) {
    // Analysis data, not control data: kept out of the 200 Hz packet (docs/sensors/vn200.md).
    ins.fields[kImu] = imu_field::kUncompMag | imu_field::kMag;
  }

  BinaryOutputConfig & gnss = out[2];
  gnss.async_mode = gnss_divisor ? async_mode : 0;
  gnss.rate_divisor = gnss_divisor;
  gnss.fields[kTime] = time_field::kTimeStartup | time_field::kTimeGps | time_field::kTimeStatus;
  gnss.fields[kImu] = imu_field::kTemp | imu_field::kPres;
  gnss.fields[kGnss] = gnss_field::kTow | gnss_field::kWeek | gnss_field::kNumSats |
    gnss_field::kFix | gnss_field::kPosLla | gnss_field::kVelNed | gnss_field::kPosU |
    gnss_field::kVelU | gnss_field::kTimeInfo;
  return out;
}

double linkLoad(const std::array<BinaryOutputConfig, 3> & outputs, uint32_t baud)
{
  double bytes_per_s = 0.0;
  for (const auto & o : outputs) {
    bytes_per_s += o.wireBytesPerSecond();
  }
  return baud ? bytes_per_s / (static_cast<double>(baud) / 10.0) : 1e9;
}

Vn200Device::Vn200Device(LogFn log)
: log_(std::move(log)) {}

int64_t Vn200Device::hostNowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

void Vn200Device::log(LogLevel level, const std::string & text) const
{
  if (log_) {
    log_(level, text);
  }
}

void Vn200Device::disconnect()
{
  port_.close();
  framer_.reset();
}

void Vn200Device::poll(std::chrono::milliseconds timeout, const std::function<void(Frame &)> & on_frame)
{
  uint8_t buf[4096];
  const std::size_t n = port_.read(buf, sizeof(buf), timeout);
  const int64_t now = hostNowNs();
  framer_.push(buf, n, now);
  framer_.checkStall(now);
  Frame f;
  while (framer_.pop(f)) {
    on_frame(f);
  }
}

AsciiMessage Vn200Device::command(
  const std::string & body, const std::string & expect_header, std::optional<int> expect_register,
  std::chrono::milliseconds timeout, int attempts)
{
  const std::string cmd = makeCommand(body);
  uint8_t buf[1024];
  for (int attempt = 1; attempt <= attempts; ++attempt) {
    port_.write(cmd);
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    bool retry_now = false;
    while (!retry_now && std::chrono::steady_clock::now() < deadline) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now());
      const std::size_t n = port_.read(buf, sizeof(buf), std::clamp(left, 1ms, 50ms));
      const int64_t now = hostNowNs();
      framer_.push(buf, n, now);
      framer_.checkStall(now);
      Frame f;
      while (framer_.pop(f)) {
        if (f.kind != Frame::Kind::kAscii) {
          continue;  // binary output keeps streaming during configuration
        }
        const auto msg = parseAscii(
          std::string_view(reinterpret_cast<const char *>(f.bytes.data()), f.bytes.size()));
        if (!msg) {
          continue;
        }
        if (msg->header == "VNERR") {
          const int code = msg->fields.empty() ? -1 : int(toLong(msg->fields[0], 16).value_or(-1));
          if (code == 3 || code == 2) {
            retry_now = true;  // corrupted on the wire: send again
            break;
          }
          throw DeviceError("VN-200 rejected '" + body + "': " + errorCodeName(code));
        }
        if (msg->header != expect_header) {
          continue;
        }
        if (!expect_register) {
          return *msg;
        }
        if (!msg->fields.empty() && toLong(msg->fields[0]) == *expect_register) {
          return *msg;
        }
      }
    }
    if (attempt < attempts) {
      log(LogLevel::kDebug, "no valid reply to '" + body + "', retrying");
    }
  }
  throw DeviceError("no reply from VN-200 to '" + body + "' on " + port_.path() + " at " +
          std::to_string(port_.baud()) + " baud");
}

std::vector<std::string> Vn200Device::readRegister(int id)
{
  char body[32];
  std::snprintf(body, sizeof(body), "VNRRG,%02d", id);
  auto msg = command(body, "VNRRG", id, response_timeout_, retries_);
  msg.fields.erase(msg.fields.begin());
  return msg.fields;
}

void Vn200Device::writeRegister(int id, const std::string & args)
{
  char head[32];
  std::snprintf(head, sizeof(head), "VNWRG,%02d,", id);
  command(std::string(head) + args, "VNWRG", id, response_timeout_, retries_);
}

void Vn200Device::writeSettings()
{
  command("VNWNV", "VNWNV", std::nullopt, 3000ms, 1);
}

void Vn200Device::resetDevice()
{
  try {
    command("VNRST", "VNRST", std::nullopt, 500ms, 1);
  } catch (const DeviceError &) {
    // The acknowledgement can be lost as the device reboots.
  }
}

void Vn200Device::restoreFactorySettings()
{
  try {
    command("VNRFS", "VNRFS", std::nullopt, 3000ms, 1);
  } catch (const DeviceError &) {
  }
}

bool Vn200Device::probeAt(uint32_t baud)
{
  try {
    port_.setBaud(baud);
  } catch (const SerialError &) {
    return false;
  }
  std::this_thread::sleep_for(10ms);
  port_.flushInput();
  framer_.reset();
  // Long enough for the largest packet to arrive three times over at this baud.
  const double packet_s = double(maxBinaryPacketSize()) * 10.0 / double(baud);
  framer_.setStallTimeoutNs(static_cast<int64_t>(std::max(0.02, 3.0 * packet_s) * 1e9));
  try {
    command("VNRRG,01", "VNRRG", 1, std::max(response_timeout_, 250ms), 2);
    return true;
  } catch (const DeviceError &) {
    return false;
  }
}

uint32_t Vn200Device::openAndFindBaud(
  const std::string & port, uint32_t preferred, const std::vector<uint32_t> & bauds)
{
  port_.open(port, SerialPort::isSupportedBaud(preferred) ? preferred : 115200);
  std::vector<uint32_t> order{preferred};
  for (uint32_t b : bauds) {
    if (std::find(order.begin(), order.end(), b) == order.end()) {
      order.push_back(b);
    }
  }
  for (uint32_t b : order) {
    if (!SerialPort::isSupportedBaud(b)) {
      continue;
    }
    if (probeAt(b)) {
      log(LogLevel::kInfo, "VN-200 answered on " + port + " at " + std::to_string(b) + " baud");
      return b;
    }
  }
  port_.close();
  throw DeviceError("VN-200 not answering on " + port + " at any baud rate. Check power, the "
          "cable, and that nothing else holds the port. If you just changed its baud, "
          "power-cycle it.");
}

void Vn200Device::switchBaud(uint32_t baud)
{
  if (baud == port_.baud()) {
    return;
  }
  try {
    // The acknowledgement is sent at the old rate, then the device switches.
    command("VNWRG,05," + std::to_string(baud), "VNWRG", 5, response_timeout_, 1);
  } catch (const DeviceError & e) {
    log(LogLevel::kDebug, std::string("baud change acknowledgement: ") + e.what());
  }
  std::this_thread::sleep_for(20ms);
  if (!probeAt(baud)) {
    throw DeviceError("VN-200 stopped answering after switching to " + std::to_string(baud) +
            " baud. The adapter may not support it; power-cycle the VN-200 to restore its "
            "saved rate.");
  }
}

DeviceInfo Vn200Device::connect(const DeviceConfig & config)
{
  response_timeout_ = config.response_timeout;
  retries_ = std::max(1, config.retries);
  if (!SerialPort::isSupportedBaud(config.baud)) {
    throw DeviceError("unsupported baud " + std::to_string(config.baud));
  }

  for (int pass = 0; pass < 2; ++pass) {
    const uint32_t found = openAndFindBaud(config.port, config.baud, config.probe_bauds);
    const int latency = port_.latencyTimerMs();
    if (latency > 1) {
      log(LogLevel::kWarn, "USB latency timer on " + config.port + " is " + std::to_string(latency) +
        " ms (want 1). Install the udev rules from asv_bringup/udev.");
    }
    if (found != config.baud) {
      log(LogLevel::kInfo, "switching VN-200 from " + std::to_string(found) + " to " +
        std::to_string(config.baud) + " baud");
      switchBaud(config.baud);
    }

    info_ = DeviceInfo{};
    info_.model = readRegister(1).at(0);
    info_.hardware_revision = readRegister(2).at(0);
    info_.serial_number = readRegister(3).at(0);
    info_.firmware = readRegister(4).at(0);
    info_.baud = port_.baud();
    if (info_.model.rfind("VN-200", 0) != 0) {
      log(LogLevel::kWarn, "expected a VN-200 but the device reports '" + info_.model +
        "'; continuing, but GNSS/INS outputs may be missing");
    }

    const bool reset_done = configure(config, pass == 0 && config.persist_if_changed);
    if (!reset_done) {
      port_.flushInput();
      framer_.reset();
      framer_.resetStats();  // count link errors from streaming only, not from baud switching
      return info_;
    }
    log(LogLevel::kInfo, "saved new settings to VN-200 flash and reset it; reconnecting");
    port_.close();
    std::this_thread::sleep_for(2500ms);
  }
  throw DeviceError("VN-200 configuration did not settle after a reset");
}

uint8_t Vn200Device::detectActivePort()
{
  // A test output on register 75: TimeStartup only, 20 Hz (14-byte packets, 280 B/s), small
  // enough for any baud, so the unit accepts it whichever port it names; only whether the
  // packets arrive on our link tells which port we are on. Its layout (Common group with
  // TimeStartup alone) is used by no real output, so packets from outputs still running from
  // saved settings cannot be mistaken for it.
  for (const uint8_t candidate : {uint8_t{1}, uint8_t{2}}) {
    BinaryOutputConfig test;
    test.async_mode = candidate;
    test.rate_divisor = 40;
    test.fields[kCommon] = common_field::kTimeStartup;
    try {
      writeRegister(75, test.registerArgs());
    } catch (const DeviceError & e) {
      log(LogLevel::kDebug, "port test " + std::to_string(candidate) + ": " + e.what());
      continue;
    }
    bool seen = false;
    const auto deadline = std::chrono::steady_clock::now() + 400ms;
    while (!seen && std::chrono::steady_clock::now() < deadline) {
      poll(20ms, [&](Frame & f) {
          seen = seen || (f.kind == Frame::Kind::kBinary && f.bytes.size() == 14 &&
          f.bytes[1] == (1u << kCommon) && f.bytes[2] == common_field::kTimeStartup && f.bytes[3] == 0);
        });
    }
    if (seen) {
      writeRegister(75, disabledOutput().registerArgs());
      return candidate;
    }
  }
  writeRegister(75, disabledOutput().registerArgs());
  throw DeviceError("VN-200 answers commands but sends no binary output on either serial port "
          "setting; set async_port to 1 or 2 explicitly and check the cable");
}

bool Vn200Device::configure(const DeviceConfig & config, bool allow_persist)
{
  const double load = linkLoad(config.outputs, port_.baud());
  char text[160];
  if (load > 0.85) {
    std::snprintf(text, sizeof(text),
      "configured outputs need %.0f%% of the serial link at %u baud; raise the baud or lower "
      "the rates", load * 100.0, port_.baud());
    throw DeviceError(text);
  }
  if (load > 0.5) {
    std::snprintf(text, sizeof(text), "serial link load is %.0f%%", load * 100.0);
    log(LogLevel::kWarn, text);
  }

  writeRegister(6, "0");  // ASCII async output off: binary only

  uint8_t port = config.async_port;
  if (port == 0) {
    port = detectActivePort();
    log(LogLevel::kInfo, "connected through VN-200 serial port " + std::to_string(port) +
      "; outputs go to that port only");
  }
  info_.serial_port = port;
  std::array<BinaryOutputConfig, 3> outputs = config.outputs;
  for (auto & o : outputs) {
    if (o.enabled()) {
      o.async_mode = port;
    }
  }

  bool flash_dirty = false;

  if (config.ins) {
    const InsBasicConfig & want = *config.ins;
    try {
      const auto f = readRegister(67);
      const bool same = f.size() >= 3 && toLong(f[0]) == want.scenario &&
        toLong(f[1]) == long(want.ahrs_aiding) && toLong(f[2]) == long(want.est_baseline);
      if (!same) {
        char args[32];
        std::snprintf(args, sizeof(args), "%u,%u,%u,0", unsigned(want.scenario),
          unsigned(want.ahrs_aiding), unsigned(want.est_baseline));
        writeRegister(67, args);
        flash_dirty = true;
        log(LogLevel::kInfo, std::string("INS configuration set to ") + args);
      }
    } catch (const DeviceError & e) {
      log(LogLevel::kWarn, std::string("INS configuration not applied: ") + e.what());
    }
  }

  if (config.gnss_antenna_offset_m) {
    const auto & want = *config.gnss_antenna_offset_m;
    try {
      const auto f = readRegister(57);
      bool same = f.size() >= 3;
      for (std::size_t i = 0; same && i < 3; ++i) {
        const auto v = toDouble(f[i]);
        same = v && std::abs(*v - want[i]) < 1e-3;
      }
      if (!same) {
        writeRegister(57, fmt("%.4f,%.4f,%.4f", want[0], want[1], want[2]));
        flash_dirty = true;
        log(LogLevel::kInfo, "GNSS antenna offset set to " +
          fmt("[%.3f, %.3f, %.3f] m", want[0], want[1], want[2]));
      }
    } catch (const DeviceError & e) {
      log(LogLevel::kWarn, std::string("GNSS antenna offset not applied: ") + e.what());
    }
  }

  for (int i = 0; i < 3; ++i) {
    const int reg = 75 + i;
    const BinaryOutputConfig want = outputs[i].enabled() ? outputs[i] : disabledOutput();
    const auto current = BinaryOutputConfig::fromRegisterFields(readRegister(reg));
    if (current && *current == want) {
      continue;
    }
    try {
      writeRegister(reg, want.registerArgs());
    } catch (const DeviceError & e) {
      if (config.async_port != 0 && std::string(e.what()).find("insufficient baud") != std::string::npos) {
        throw DeviceError(std::string(e.what()) + (port == 3 ?
                ". async_port 3 sends on both VN-200 serial ports, but the baud change applied "
                "only to the port we are on; use async_port 0 (detect)" :
                ". async_port " + std::to_string(port) + " is probably not the port this cable is "
                "on (the other one is still at its own, lower baud); use async_port 0 (detect)"));
      }
      throw;
    }
    const auto back = BinaryOutputConfig::fromRegisterFields(readRegister(reg));
    if (!back || *back != want) {
      throw DeviceError("binary output " + std::to_string(i + 1) +
              " read back differently from what was written (" + want.registerArgs() + ")");
    }
  }

  if (flash_dirty && allow_persist) {
    writeSettings();
    resetDevice();
    return true;
  }
  if (flash_dirty) {
    log(LogLevel::kWarn, "INS/antenna settings are active but were not saved to flash");
  }
  return false;
}

}  // namespace vn200
