// Splits the raw serial byte stream into validated binary packets and ASCII messages.
//
// The VN-200 interleaves binary output packets with ASCII command responses on the same
// port, binary payloads can contain '$' and 0xFA, and bytes get lost or corrupted on a
// noisy line. The framer therefore:
//   * accepts a binary candidate only if its group/field layout is fully known AND its CRC
//     checks, and on any failure discards exactly one byte and rescans (no lost packets
//     behind a false sync byte);
//   * accepts an ASCII line only if it is printable and its checksum checks;
//   * never waits forever on a partial frame: if the head of the buffer has been waiting
//     longer than the stall timeout, it is treated as garbage.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace vn200
{

struct Frame
{
  enum class Kind { kBinary, kAscii };
  Kind kind{Kind::kBinary};
  std::vector<uint8_t> bytes;  ///< binary: sync..CRC inclusive; ascii: '$'..checksum (no CR/LF)
  int64_t rx_time_ns{0};       ///< host time of the read() that completed this frame
};

struct FramerStats
{
  uint64_t binary_frames{0};
  uint64_t ascii_frames{0};
  uint64_t crc_errors{0};        ///< binary candidates with a valid layout but a bad CRC
  uint64_t ascii_errors{0};      ///< '$' lines that failed validation
  uint64_t discarded_bytes{0};   ///< bytes skipped while searching for a frame start
  uint64_t stalls{0};            ///< partial frames abandoned after the stall timeout
};

class Framer
{
public:
  Framer();

  /// Append bytes received at host time rx_time_ns and extract every complete frame.
  void push(const uint8_t * data, std::size_t length, int64_t rx_time_ns);

  /// Abandon a partial frame at the head if it has waited longer than the stall timeout.
  void checkStall(int64_t now_ns);

  /// Pop the oldest complete frame. Returns false when none is ready.
  bool pop(Frame & out);

  void reset();
  void resetStats() {stats_ = FramerStats{};}
  void setStallTimeoutNs(int64_t ns) { stall_timeout_ns_ = ns; }
  const FramerStats & stats() const { return stats_; }
  std::size_t buffered() const { return buffer_.size() - head_; }

private:
  enum class Result { kOk, kNeedMore, kInvalid };

  void process(int64_t rx_time_ns);
  Result tryBinary(std::size_t pos, std::size_t & length);
  Result tryAscii(std::size_t pos, std::size_t & length, std::size_t & content_length);
  void compact();

  std::vector<uint8_t> buffer_;
  std::size_t head_{0};
  std::deque<Frame> ready_;
  FramerStats stats_;
  std::size_t max_binary_size_;
  int64_t stall_timeout_ns_{50'000'000};
  int64_t head_waiting_since_ns_{-1};
};

}  // namespace vn200
