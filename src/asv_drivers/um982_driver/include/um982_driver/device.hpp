// High-level UM982 session: open the port, find the baud, identify the receiver, find which
// receiver port (COM1/2/3) we are connected to, check and (only on change) write the settings
// the driver owns, request our binary logs on OUR port only, verify, and stream.
// No ROS dependency: the ROS node, the um982_probe bench tool and the tests share it.
//
// Ownership (docs/sensors/um982.md, "Who configures what"):
//   driver  : the logs on its own port; PPS output; heading baseline length; rover mode
//   nobody  : other ports' logs (the Pixhawk port is set up once by um982_probe and checked)
//   never   : signal groups, FRESET, anything that resets the receiver on its own
#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "um982_driver/framer.hpp"
#include "um982_driver/protocol.hpp"
#include "um982_driver/serial_port.hpp"

namespace um982
{

class DeviceError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

enum class LogLevel { kDebug, kInfo, kWarn, kError };
using LogFn = std::function<void(LogLevel, const std::string &)>;

struct DeviceInfo
{
  VersionInfo version;
  uint32_t baud{0};
  std::string receiver_port;            ///< COM1/COM2/COM3 we are connected through
  std::vector<ConfigLine> config;       ///< CONFIG dump after configuration
  std::optional<std::string> mode;      ///< e.g. "MODE ROVER UAV"
  std::vector<LogEntry> logs;           ///< UNILOGLIST after configuration (all ports)
  bool logs_verified{false};
  std::vector<std::string> changed;     ///< settings written this connect
  std::vector<std::string> unverifiable;///< settings the CONFIG dump does not show
  std::vector<std::string> mismatched;  ///< owned settings that differ (apply_settings false)
  bool saved{false};                    ///< SAVECONFIG issued
};

struct DeviceConfig
{
  std::string port{"/dev/asv/um982"};
  uint32_t baud{115200};                ///< run the link at this baud (switch if different)
  std::vector<uint32_t> probe_bauds{115200, 460800, 921600, 230400, 57600, 38400, 19200, 9600};
  std::string receiver_port;            ///< "" = detect; or COM1/COM2/COM3
  double position_rate_hz{10.0};        ///< BESTNAVB
  double heading_rate_hz{10.0};         ///< UNIHEADINGB
  double time_rate_hz{1.0};             ///< RECTIMEB
  /// Settings the driver owns. Each is written only if the receiver does not already have it.
  std::optional<std::string> rover_mode{"MODE ROVER UAV"};
  std::optional<std::string> pps{"CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0"};
  /// Baseline length constraint for the heading engine (tape-measured), and its tolerance.
  std::optional<double> heading_length_m;
  double heading_length_tolerance_m{0.05};
  /// false: only report owned settings that differ (bench probe default), never write them.
  bool apply_settings{true};
  /// SAVECONFIG when a setting changed (logs alone never trigger a save).
  bool persist_if_changed{true};
  std::chrono::milliseconds response_timeout{800};
  int retries{2};
};

/// Bytes per second our logs put on the link, and the fraction of the baud it uses.
double linkLoad(const DeviceConfig & config, uint32_t baud);

/// The commands for the settings the driver owns, in the order they are applied.
std::vector<std::string> ownedSettings(const DeviceConfig & config);

class Um982Device
{
public:
  explicit Um982Device(LogFn log = {});

  /// Open, find baud, identify, detect our port, configure, verify. Throws DeviceError or
  /// SerialError with the receiver's own words when it refuses something.
  DeviceInfo connect(const DeviceConfig & config);
  void disconnect();
  bool isOpen() const {return port_.isOpen();}
  const DeviceInfo & info() const {return info_;}

  /// Wait up to `timeout` for bytes and deliver every completed frame.
  void poll(std::chrono::milliseconds timeout, const std::function<void(Frame &)> & on_frame);

  const FramerStats & framerStats() const {return framer_.stats();}
  const SerialPort & port() const {return port_;}

  // Lower layer, public for the bench tool --------------------------------------------
  /// Open the port and find the receiver's baud (answers VERSIONA). Returns the version.
  VersionInfo openAndIdentify(const std::string & port, uint32_t preferred, const std::vector<uint32_t> & bauds);
  /// Send a command and wait for its "$command,...,response:" reply. Throws DeviceError if
  /// the receiver refuses it (with its text) or never answers.
  CommandReply command(const std::string & cmd);
  /// Send a query and collect every frame until the link has been quiet for `quiet`.
  std::vector<Frame> query(const std::string & cmd, std::chrono::milliseconds quiet = std::chrono::milliseconds(300));
  /// Send a command and return every byte that arrives for `duration`, unvalidated (bench
  /// tool: shows exactly what the receiver said when a reply does not parse).
  /// Each chunk comes with the milliseconds since the command was written.
  std::vector<std::pair<int, std::vector<uint8_t>>> rawExchange(const std::string & cmd,
    std::chrono::milliseconds duration);
  std::vector<ConfigLine> readConfig();
  std::optional<std::string> readMode();
  std::optional<std::vector<LogEntry>> readLogList();
  /// Which receiver port is on the other end of our link (one-shot VERSIONA to each port).
  std::string detectPort();
  void switchBaud(const std::string & receiver_port, uint32_t baud);
  void saveConfig();

  static int64_t hostNowNs();

private:
  bool probeAt(uint32_t baud, VersionInfo & out);
  void applySettings(const DeviceConfig & config, DeviceInfo & info);
  void requestLogs(const DeviceConfig & config, DeviceInfo & info);
  void waitForData(const DeviceConfig & config);
  void log(LogLevel level, const std::string & text) const;
  void setStallTimeout();

  LogFn log_;
  SerialPort port_;
  Framer framer_;
  DeviceInfo info_;
  std::chrono::milliseconds response_timeout_{800};
  int retries_{2};
};

}  // namespace um982
