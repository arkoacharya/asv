// Splits the receiver's byte stream into validated frames: Unicore binary logs, Unicore ASCII
// logs (#...*crc32), and $-lines (command replies, CONFIG dump, NMEA).
//
// The same port carries all of them, interleaved; binary payloads contain '#', '$' and 0xAA
// bytes; bytes get lost or flipped on a noisy line. So:
//   * a binary candidate is accepted only if its message ID is one we know, its length is the
//     length that ID must have, and its CRC32 checks; on any failure exactly one byte is
//     dropped and the scan resumes (a false sync never hides a real frame behind it);
//   * a text candidate is accepted only if it is printable and its checksum checks (CRC32 for
//     '#' logs with 8 hex digits, XOR for 2 hex digits); '#' logs may span several lines
//     when the continuation lines start with '<' (UNILOGLIST);
//   * a partial frame never blocks the stream forever (stall timeout).
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

#include "um982_driver/protocol.hpp"

namespace um982
{

struct Frame
{
  enum class Kind { kBinary, kText };
  Kind kind{Kind::kBinary};
  std::vector<uint8_t> bytes;  ///< binary: sync..CRC inclusive
  TextFrame text;              ///< text frames: kind + body without sync and checksum
  char sync{0};                ///< '#' or '$' for text frames
  int64_t rx_time_ns{0};       ///< host time of the read() that completed this frame
};

struct FramerStats
{
  uint64_t binary_frames{0};
  uint64_t text_frames{0};
  uint64_t crc_errors{0};        ///< binary frames with a known ID and length but a bad CRC
  uint64_t text_errors{0};       ///< text lines that failed validation
  uint64_t discarded_bytes{0};   ///< bytes skipped while searching for a frame start
  uint64_t stalls{0};            ///< partial frames abandoned after the stall timeout
};

class Framer
{
public:
  Framer() = default;

  void push(const uint8_t * data, std::size_t length, int64_t rx_time_ns);
  void checkStall(int64_t now_ns);
  bool pop(Frame & out);

  void reset();
  void resetStats() {stats_ = FramerStats{};}
  void setStallTimeoutNs(int64_t ns) {stall_timeout_ns_ = ns;}
  const FramerStats & stats() const {return stats_;}
  std::size_t buffered() const {return buffer_.size() - head_;}

  static constexpr std::size_t kMaxDollarLine = 1024;
  static constexpr std::size_t kMaxHashLog = 8192;

private:
  enum class Result { kOk, kNeedMore, kInvalid };

  void process(int64_t rx_time_ns);
  Result tryBinary(std::size_t pos, std::size_t & length);
  Result tryText(std::size_t pos, std::size_t & length, Frame & frame);
  void compact();

  std::vector<uint8_t> buffer_;
  std::size_t head_{0};
  std::deque<Frame> ready_;
  FramerStats stats_;
  int64_t stall_timeout_ns_{200'000'000};
  int64_t head_waiting_since_ns_{-1};
};

}  // namespace um982
