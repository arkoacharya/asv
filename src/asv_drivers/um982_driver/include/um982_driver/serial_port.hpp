// Minimal POSIX serial port for a sensor link: raw 8N1, no flow control, exclusive lock,
// low-latency mode, poll()-based reads that report disconnects as exceptions.
// Copied from vn200_driver (with its E-012 fix) so the two drivers stay independent; keep
// the two in step (see docs/sensors/um982.md, "Serial port code").
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

namespace um982
{

class SerialError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  /// Open and configure. Throws SerialError (missing device, permission, already locked by
  /// another process, unsupported baud).
  void open(const std::string & path, uint32_t baud);
  void close();
  bool isOpen() const {return fd_ >= 0;}

  void setBaud(uint32_t baud);
  uint32_t baud() const {return baud_;}
  const std::string & path() const {return path_;}

  /// Read whatever is available, waiting up to `timeout` for the first byte.
  /// Returns 0 on timeout. Throws SerialError if the device went away.
  std::size_t read(uint8_t * buffer, std::size_t capacity, std::chrono::milliseconds timeout);

  void write(std::string_view data);

  /// Discard everything received but not yet read.
  void flushInput();

  /// FTDI-style adapters expose their USB latency timer in sysfs; -1 if not applicable.
  int latencyTimerMs() const;
  /// Whether the kernel accepted the ASYNC_LOW_LATENCY request.
  bool lowLatency() const {return low_latency_;}

  static bool isSupportedBaud(uint32_t baud);

private:
  void applyTermios(uint32_t baud);

  int fd_{-1};
  uint32_t baud_{0};
  std::string path_;
  bool low_latency_{false};
};

}  // namespace um982
