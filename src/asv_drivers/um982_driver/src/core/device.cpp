#include "um982_driver/device.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <thread>

namespace um982
{
namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

std::string upperWord(const std::string & s)
{
  std::string w = s.substr(0, s.find(' '));
  for (auto & c : w) {c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));}
  return w;
}

constexpr std::size_t kBestNavWire = kHeaderSize + 120 + kCrcSize;
constexpr std::size_t kHeadingWire = kHeaderSize + 44 + kCrcSize;
constexpr std::size_t kRecTimeWire = kHeaderSize + 44 + kCrcSize;
}  // namespace

double linkLoad(const DeviceConfig & c, uint32_t baud)
{
  const double bytes = c.position_rate_hz * kBestNavWire + c.heading_rate_hz * kHeadingWire +
    c.time_rate_hz * kRecTimeWire;
  return baud ? bytes / (static_cast<double>(baud) / 10.0) : 1e9;
}

std::vector<std::string> ownedSettings(const DeviceConfig & c)
{
  std::vector<std::string> out;
  if (c.rover_mode) {out.push_back(normalizeCommand(*c.rover_mode));}
  if (c.pps) {out.push_back(normalizeCommand(*c.pps));}
  if (c.heading_length_m) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "CONFIG HEADING LENGTH %.0f %.0f",
      std::round(*c.heading_length_m * 100.0),
      std::max(1.0, std::round(c.heading_length_tolerance_m * 100.0)));
    out.emplace_back(buf);
  }
  return out;
}

Um982Device::Um982Device(LogFn log)
: log_(std::move(log)) {}

int64_t Um982Device::hostNowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

void Um982Device::log(LogLevel level, const std::string & text) const
{
  if (log_) {
    log_(level, text);
  }
}

void Um982Device::disconnect()
{
  port_.close();
  framer_.reset();
}

void Um982Device::setStallTimeout()
{
  const double baud = std::max<uint32_t>(port_.baud(), 9600);
  const double s = std::max(0.2, 3.0 * 2048.0 * 10.0 / baud);
  framer_.setStallTimeoutNs(static_cast<int64_t>(s * 1e9));
}

void Um982Device::poll(std::chrono::milliseconds timeout, const std::function<void(Frame &)> & on_frame)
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

bool Um982Device::probeAt(uint32_t baud, VersionInfo & out)
{
  if (port_.baud() != baud) {
    port_.setBaud(baud);
  }
  setStallTimeout();
  for (int attempt = 0; attempt < 2; ++attempt) {
    port_.flushInput();
    framer_.reset();
    port_.write("\r\nVERSIONA\r\n");
    const auto deadline = Clock::now() + 700ms;
    bool found = false;
    while (Clock::now() < deadline && !found) {
      poll(50ms, [&](Frame & f) {
          if (f.kind == Frame::Kind::kText && f.text.kind == TextKind::kUnicoreAscii) {
            if (auto v = parseVersion(f.text.text)) {
              out = *v;
              found = true;
            }
          }
        });
    }
    if (found) {
      return true;
    }
  }
  return false;
}

VersionInfo Um982Device::openAndIdentify(
  const std::string & port, uint32_t preferred, const std::vector<uint32_t> & bauds)
{
  std::vector<uint32_t> order{preferred};
  for (auto b : bauds) {
    if (std::find(order.begin(), order.end(), b) == order.end()) {
      order.push_back(b);
    }
  }
  port_.open(port, order.front());
  framer_.reset();
  VersionInfo v;
  for (auto b : order) {
    if (!SerialPort::isSupportedBaud(b)) {
      continue;
    }
    log(LogLevel::kDebug, "trying " + std::to_string(b) + " baud");
    if (probeAt(b, v)) {
      info_.baud = b;
      return v;
    }
  }
  throw DeviceError("no Unicore receiver answering VERSIONA on " + port + " at any baud (" +
          std::to_string(order.size()) + " tried): check power, the USB cable and the port");
}

CommandReply Um982Device::command(const std::string & cmd)
{
  const std::string want = upperWord(cmd);
  for (int attempt = 0; attempt <= retries_; ++attempt) {
    port_.write(cmd + "\r\n");
    const auto deadline = Clock::now() + response_timeout_;
    std::optional<CommandReply> reply;
    while (Clock::now() < deadline && !reply) {
      poll(50ms, [&](Frame & f) {
          if (f.kind == Frame::Kind::kText && f.text.kind == TextKind::kCommandReply) {
            auto r = parseCommandReply(f.text.text);
            if (r && upperWord(r->echo) == want) {
              reply = r;
            }
          }
        });
    }
    if (reply) {
      if (!reply->ok()) {
        std::string hint;
        if (want.size() > 1 && want.back() == 'B' && cmd.find(' ') != std::string::npos) {
          hint = " (if this is a rate the receiver's authorization does not allow, lower "
            "position_rate_hz / heading_rate_hz, e.g. to 10)";
        }
        throw DeviceError("receiver refused '" + cmd + "': " + reply->response + hint);
      }
      return *reply;
    }
    log(LogLevel::kDebug, "no reply to '" + cmd + "', retrying");
  }
  throw DeviceError("receiver did not answer '" + cmd + "'");
}

std::vector<Frame> Um982Device::query(const std::string & cmd, std::chrono::milliseconds quiet)
{
  std::vector<Frame> out;
  port_.write(cmd + "\r\n");
  const auto start = Clock::now();
  auto last_text = start;
  bool any = false;
  while (Clock::now() - start < 2500ms) {
    poll(50ms, [&](Frame & f) {
        if (f.kind == Frame::Kind::kText) {
          any = true;
          last_text = Clock::now();
          out.push_back(f);
        }
      });
    if (any && Clock::now() - last_text > quiet) {
      break;
    }
  }
  return out;
}

std::vector<std::pair<int, std::vector<uint8_t>>> Um982Device::rawExchange(const std::string & cmd,
  std::chrono::milliseconds duration)
{
  std::vector<std::pair<int, std::vector<uint8_t>>> out;
  port_.write(cmd + "\r\n");
  const auto start = Clock::now();
  const auto end = start + duration;
  uint8_t buf[4096];
  while (Clock::now() < end) {
    const std::size_t n = port_.read(buf, sizeof(buf), 20ms);
    if (n > 0) {
      const int ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
          Clock::now() - start).count());
      out.emplace_back(ms, std::vector<uint8_t>(buf, buf + n));
    }
  }
  framer_.reset();
  return out;
}

std::vector<ConfigLine> Um982Device::readConfig()
{
  std::vector<ConfigLine> out;
  for (const auto & f : query("CONFIG")) {
    if (f.text.kind == TextKind::kConfig) {
      if (auto c = parseConfigLine(f.text.text)) {
        out.push_back(*c);
      }
    }
  }
  return out;
}

std::optional<std::string> Um982Device::readMode()
{
  for (const auto & f : query("MODE")) {
    if (f.text.kind == TextKind::kUnicoreAscii) {
      if (auto m = parseMode(f.text.text)) {
        return m;
      }
    }
  }
  return std::nullopt;
}

std::optional<std::vector<LogEntry>> Um982Device::readLogList()
{
  auto isList = [](const Frame & f) {
      return f.kind == Frame::Kind::kText && f.text.kind == TextKind::kUnicoreAscii &&
             f.text.text.rfind("UNILOGLIST", 0) == 0;
    };
  for (const auto & f : query("UNILOGLIST")) {
    if (isList(f)) {return parseLogList(f.text.text);}
  }
  // The "$command ... OK" can come well before the list itself (E-016): keep waiting for it.
  std::optional<std::vector<LogEntry>> found;
  const auto end = Clock::now() + 2000ms;
  while (!found && Clock::now() < end) {
    poll(50ms, [&](Frame & f) {if (!found && isList(f)) {found = parseLogList(f.text.text);}});
  }
  return found;
}

std::string Um982Device::detectPort()
{
  for (const char * p : {"COM1", "COM2", "COM3"}) {
    port_.write(std::string("VERSIONA ") + p + "\r\n");
    const auto deadline = Clock::now() + 600ms;
    bool here = false;
    while (Clock::now() < deadline && !here) {
      poll(50ms, [&](Frame & f) {
          if (f.kind == Frame::Kind::kText && f.text.kind == TextKind::kUnicoreAscii &&
          f.text.text.rfind("VERSION", 0) == 0)
          {
            here = true;
          }
        });
    }
    if (here) {
      return p;
    }
  }
  throw DeviceError("could not tell which receiver port (COM1/COM2/COM3) this link is: "
          "set receiver_port by hand");
}

void Um982Device::switchBaud(const std::string & receiver_port, uint32_t baud)
{
  if (!SerialPort::isSupportedBaud(baud)) {
    throw DeviceError("unsupported baud " + std::to_string(baud));
  }
  const uint32_t old = port_.baud();
  port_.write("CONFIG " + receiver_port + " " + std::to_string(baud) + "\r\n");
  std::this_thread::sleep_for(150ms);  // the reply may come at either rate; we do not need it
  port_.setBaud(baud);
  VersionInfo v;
  if (probeAt(baud, v)) {
    info_.baud = baud;
    log(LogLevel::kInfo, "switched " + receiver_port + " from " + std::to_string(old) + " to " +
      std::to_string(baud) + " baud (not saved unless a setting changes)");
    return;
  }
  // Fall back to where we were, so the session can continue at the old rate.
  if (probeAt(old, v)) {
    info_.baud = old;
    throw DeviceError("receiver did not answer after switching to " + std::to_string(baud) +
            " baud (back at " + std::to_string(old) + "): the USB-serial bridge may not "
            "support it; set baud to " + std::to_string(old));
  }
  throw DeviceError("lost the receiver while switching to " + std::to_string(baud) + " baud");
}

void Um982Device::saveConfig()
{
  command("SAVECONFIG");
}

void Um982Device::applySettings(const DeviceConfig & config, DeviceInfo & info)
{
  auto dump = readConfig();
  auto mode = readMode();
  auto present = [&](const std::string & cmd) {
      if (upperWord(cmd) == "MODE") {
        return mode && sameCommand(*mode, cmd);
      }
      return std::any_of(dump.begin(), dump.end(),
               [&](const ConfigLine & l) {return sameCommand(l.command, cmd);});
    };
  if (dump.empty()) {
    log(LogLevel::kWarn, "receiver printed no CONFIG lines: settings cannot be verified");
  }
  std::vector<std::string> written;
  for (const auto & cmd : ownedSettings(config)) {
    if (present(cmd)) {
      log(LogLevel::kDebug, "already set: " + cmd);
      continue;
    }
    if (!config.apply_settings) {
      info.mismatched.push_back(cmd);
      log(LogLevel::kWarn, "receiver does not have '" + cmd + "' (not changed: settings are read-only here)");
      continue;
    }
    log(LogLevel::kInfo, "setting: " + cmd);
    command(cmd);
    written.push_back(cmd);
  }
  if (written.empty()) {
    info.config = dump;
    info.mode = mode;
    return;
  }
  dump = readConfig();
  mode = readMode();
  bool verified_change = false;
  for (const auto & cmd : written) {
    if (present(cmd)) {
      info.changed.push_back(cmd);
      verified_change = true;
    } else {
      // Accepted ("OK") but the dump does not show it: some firmware prints only part of the
      // configuration. Not saved on its own account, so a silent mismatch cannot wear flash.
      info.unverifiable.push_back(cmd);
      log(LogLevel::kWarn, "receiver accepted '" + cmd + "' but its CONFIG/MODE output does not "
        "show it; cannot verify (sent again on every start)");
    }
  }
  info.config = dump;
  info.mode = mode;
  if (verified_change && config.persist_if_changed) {
    saveConfig();
    info.saved = true;
    log(LogLevel::kInfo, "saved the changed settings to the receiver (SAVECONFIG)");
  }
}

void Um982Device::requestLogs(const DeviceConfig & config, DeviceInfo & info)
{
  const std::string & p = info.receiver_port;
  command("UNLOG " + p);
  struct Want
  {
    std::string message;
    double rate;
  };
  std::vector<Want> wants;
  if (config.position_rate_hz > 0) {wants.push_back({"BESTNAVB", config.position_rate_hz});}
  if (config.heading_rate_hz > 0) {wants.push_back({"UNIHEADINGB", config.heading_rate_hz});}
  if (config.time_rate_hz > 0) {wants.push_back({"RECTIMEB", config.time_rate_hz});}
  for (const auto & w : wants) {
    command(w.message + " " + p + " " + periodText(w.rate));
  }
  const auto list = readLogList();
  if (!list) {
    log(LogLevel::kWarn, "UNILOGLIST gave no readable answer: log list not verified");
    info.logs_verified = false;
    return;
  }
  info.logs = *list;
  bool ok = true;
  for (const auto & w : wants) {
    const bool found = std::any_of(list->begin(), list->end(), [&](const LogEntry & e) {
          return e.port == p && e.message == w.message &&
          std::abs(e.period_s - 1.0 / w.rate) < 1e-3;
        });
    if (!found) {
      ok = false;
      log(LogLevel::kWarn, "UNILOGLIST does not show " + w.message + " on " + p + " every " +
        periodText(w.rate) + " s");
    }
  }
  for (const auto & e : *list) {
    const bool ours = std::any_of(wants.begin(), wants.end(),
        [&](const Want & w) {return w.message == e.message;});
    if (e.port == p && !ours) {
      log(LogLevel::kWarn, "unexpected log on our port after UNLOG: " + e.message);
    }
  }
  info.logs_verified = ok;
}

void Um982Device::waitForData(const DeviceConfig & config)
{
  if (config.position_rate_hz <= 0) {
    return;
  }
  const auto deadline = Clock::now() + 3s;
  bool got = false;
  while (Clock::now() < deadline && !got) {
    poll(50ms, [&](Frame & f) {
        if (f.kind == Frame::Kind::kBinary) {
          got = true;
        }
      });
  }
  if (!got) {
    throw DeviceError("receiver accepted the logs but no binary frame arrived within 3 s");
  }
}

DeviceInfo Um982Device::connect(const DeviceConfig & config)
{
  response_timeout_ = config.response_timeout;
  retries_ = config.retries;
  info_ = DeviceInfo{};
  DeviceInfo info;
  info.version = openAndIdentify(config.port, config.baud, config.probe_bauds);
  info.baud = info_.baud;
  log(LogLevel::kInfo, "found " + info.version.model + " firmware " + info.version.firmware +
    " (" + info.version.authorization + ") at " + std::to_string(info.baud) + " baud");
  if (info.version.model.find("982") == std::string::npos) {
    log(LogLevel::kWarn, "model is " + info.version.model + ", not UM982: dual-antenna heading may "
      "not be available");
  }

  // Stop whatever our port streams (factory NMEA, saved logs) before anything else, so the
  // replies we wait for are not buried and port detection cannot be fooled.
  command("UNLOG");

  info.receiver_port = config.receiver_port.empty() ? detectPort() : config.receiver_port;
  log(LogLevel::kInfo, "connected through receiver port " + info.receiver_port);

  if (config.baud != info.baud) {
    switchBaud(info.receiver_port, config.baud);
    info.baud = info_.baud;
  }
  const double load = linkLoad(config, info.baud);
  if (load > 0.7) {
    throw DeviceError("our logs need " + std::to_string(static_cast<int>(load * 100)) + "% of " +
            std::to_string(info.baud) + " baud: lower the rates or raise baud");
  }

  applySettings(config, info);
  requestLogs(config, info);
  waitForData(config);
  info_ = info;
  return info;
}

}  // namespace um982
