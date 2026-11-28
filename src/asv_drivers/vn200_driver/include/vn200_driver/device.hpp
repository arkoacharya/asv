// High-level VN-200 session: open the port, find the device's baud rate, identify it,
// configure exactly the outputs we need, verify every write by reading it back, and stream.
// No ROS dependency, so the same code runs in the ROS node, the vn200_probe bench tool and
// the tests.
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "vn200_driver/framer.hpp"
#include "vn200_driver/protocol.hpp"
#include "vn200_driver/serial_port.hpp"

namespace vn200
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
  std::string model;
  std::string hardware_revision;
  std::string serial_number;
  std::string firmware;
  uint32_t baud{0};
  /// VN-200 serial port(s) the outputs go to: 1 or 2 (detected or forced), 3 if forced both.
  uint8_t serial_port{0};
};

/// INS Basic Configuration register (67).
struct InsBasicConfig
{
  /// 0 AHRS, 1 GNSS/INS with barometer, 2 GNSS/INS without barometer.
  uint8_t scenario{2};
  /// Let the magnetometer stabilise the INS heading when motion alone cannot (slow boat).
  bool ahrs_aiding{true};
  bool est_baseline{false};  ///< VN-300 only
};

struct DeviceConfig
{
  std::string port{"/dev/asv/vn200"};
  uint32_t baud{921600};
  std::vector<uint32_t> probe_bauds{921600, 115200, 230400, 460800, 57600, 38400, 19200, 9600};
  std::array<BinaryOutputConfig, 3> outputs{};   ///< registers 75, 76, 77
  /// Which VN-200 serial port the outputs go to; replaces the async mode of every enabled
  /// output. 0 = detect the port we are connected through (default). 1 or 2 = that port.
  /// 3 = both, which only works if the other port's baud can carry the outputs too: a
  /// baud change applies only to the port it is sent on (E-013).
  uint8_t async_port{0};
  std::optional<InsBasicConfig> ins;              ///< managed only when set
  std::optional<std::array<double, 3>> gnss_antenna_offset_m;  ///< FRD, sensor to antenna
  /// Save to flash and reset only when a flash-backed register actually changed.
  bool persist_if_changed{true};
  std::chrono::milliseconds response_timeout{300};
  int retries{3};
};

/// The three binary outputs the driver uses. Divisors are relative to 800 Hz; 0 disables.
///   1: attitude and inertial data at the control rate (default 200 Hz)
///   2: INS position/velocity solution (default 50 Hz), plus the magnetometer (compensated
///      and uncompensated) when with_magnetometer is set
///   3: VN-200's own GNSS receiver, time, temperature and pressure (default 10 Hz; fixes are
///      5 Hz and de-duplicated by time of week)
std::array<BinaryOutputConfig, 3> makeStandardOutputs(
  uint16_t fast_divisor, uint16_t ins_divisor, uint16_t gnss_divisor, uint8_t async_mode,
  bool with_magnetometer = true);

/// Fraction of the serial link the outputs would use at this baud (8N1).
double linkLoad(const std::array<BinaryOutputConfig, 3> & outputs, uint32_t baud);

class Vn200Device
{
public:
  explicit Vn200Device(LogFn log = {});

  /// Open, find baud, identify, configure, verify. Throws DeviceError or SerialError.
  DeviceInfo connect(const DeviceConfig & config);
  void disconnect();
  bool isOpen() const {return port_.isOpen();}
  const DeviceInfo & info() const {return info_;}

  /// Wait up to `timeout` for bytes and deliver every completed frame.
  void poll(std::chrono::milliseconds timeout, const std::function<void(Frame &)> & on_frame);

  const FramerStats & framerStats() const {return framer_.stats();}
  const SerialPort & port() const {return port_;}

  // Command layer, public for the bench tool.
  std::vector<std::string> readRegister(int id);
  void writeRegister(int id, const std::string & args);
  void writeSettings();
  void resetDevice();
  void restoreFactorySettings();
  /// Open the port and find the device's current baud without configuring anything.
  uint32_t openAndFindBaud(const std::string & port, uint32_t preferred, const std::vector<uint32_t> & bauds);
  /// Change the baud of the port we are talking on, and follow it.
  void switchBaud(uint32_t baud);

  static int64_t hostNowNs();

private:
  AsciiMessage command(const std::string & body, const std::string & expect_header,
    std::optional<int> expect_register, std::chrono::milliseconds timeout, int attempts);
  bool probeAt(uint32_t baud);
  /// Which VN-200 serial port (1 or 2) is on the other end of our link. Throws DeviceError.
  uint8_t detectActivePort();
  /// Returns true if flash was written and the device reset (caller must reconnect).
  bool configure(const DeviceConfig & config, bool allow_persist);
  void log(LogLevel level, const std::string & text) const;

  LogFn log_;
  SerialPort port_;
  Framer framer_;
  DeviceInfo info_;
  std::chrono::milliseconds response_timeout_{300};
  int retries_{3};
};

}  // namespace vn200
