#include "um982_driver/framer.hpp"

#include <cctype>
#include <string_view>

namespace um982
{
namespace
{
int hexValue(uint8_t c)
{
  if (c >= '0' && c <= '9') {return c - '0';}
  if (c >= 'a' && c <= 'f') {return c - 'a' + 10;}
  if (c >= 'A' && c <= 'F') {return c - 'A' + 10;}
  return -1;
}
bool printable(uint8_t c) {return c >= 0x20 && c <= 0x7E;}
}  // namespace

void Framer::reset()
{
  buffer_.clear();
  head_ = 0;
  ready_.clear();
  head_waiting_since_ns_ = -1;
}

void Framer::push(const uint8_t * data, std::size_t length, int64_t rx_time_ns)
{
  if (length > 0) {
    buffer_.insert(buffer_.end(), data, data + length);
  }
  process(rx_time_ns);
}

void Framer::checkStall(int64_t now_ns)
{
  while (head_waiting_since_ns_ >= 0 && now_ns - head_waiting_since_ns_ > stall_timeout_ns_ &&
    head_ < buffer_.size())
  {
    ++head_;
    ++stats_.stalls;
    ++stats_.discarded_bytes;
    head_waiting_since_ns_ = -1;
    process(now_ns);
  }
}

bool Framer::pop(Frame & out)
{
  if (ready_.empty()) {
    return false;
  }
  out = std::move(ready_.front());
  ready_.pop_front();
  return true;
}

Framer::Result Framer::tryBinary(std::size_t pos, std::size_t & length)
{
  const std::size_t avail = buffer_.size() - pos;
  if (avail >= 2 && buffer_[pos + 1] != kSync1) {return Result::kInvalid;}
  if (avail >= 3 && buffer_[pos + 2] != kSync2) {return Result::kInvalid;}
  if (avail < kHeaderSize) {
    return Result::kNeedMore;
  }
  const uint16_t id = static_cast<uint16_t>(buffer_[pos + 4] | (buffer_[pos + 5] << 8));
  const uint16_t len = static_cast<uint16_t>(buffer_[pos + 6] | (buffer_[pos + 7] << 8));
  const auto expected = expectedPayloadSize(id);
  if (!expected || *expected != len) {
    return Result::kInvalid;
  }
  length = kHeaderSize + len + kCrcSize;
  if (avail < length) {
    return Result::kNeedMore;
  }
  const uint8_t * p = &buffer_[pos];
  const uint32_t want = static_cast<uint32_t>(p[length - 4]) |
    (static_cast<uint32_t>(p[length - 3]) << 8) |
    (static_cast<uint32_t>(p[length - 2]) << 16) |
    (static_cast<uint32_t>(p[length - 1]) << 24);
  if (crc32(p, length - kCrcSize) != want) {
    ++stats_.crc_errors;
    return Result::kInvalid;
  }
  return Result::kOk;
}

Framer::Result Framer::tryText(std::size_t pos, std::size_t & length, Frame & frame)
{
  const uint8_t sync = buffer_[pos];
  const std::size_t limit = sync == '#' ? kMaxHashLog : kMaxDollarLine;
  const std::size_t avail = buffer_.size() - pos;
  std::size_t i = 1;
  // Body: printable characters; '#' logs may continue on lines that start with '<'.
  while (true) {
    if (i >= avail) {
      return avail >= limit ? Result::kInvalid : Result::kNeedMore;
    }
    if (i >= limit) {
      return Result::kInvalid;
    }
    const uint8_t c = buffer_[pos + i];
    if (c == '*') {
      break;
    }
    if (c == '\r' || c == '\n') {
      if (sync != '#') {
        ++stats_.text_errors;
        return Result::kInvalid;  // line ended without a checksum
      }
      std::size_t j = i;
      bool blank_line = false;  // the run of line ends contains an empty line
      bool seen_lf = false;
      while (j < avail && (buffer_[pos + j] == '\r' || buffer_[pos + j] == '\n')) {
        if (seen_lf) {blank_line = true;}
        seen_lf |= buffer_[pos + j] == '\n';
        ++j;
      }
      // UNILOGLIST on firmware R4.10Build25623 has no checksum at all: header line, '<' lines,
      // then an empty line. Accepted only for that log, marked unchecked (verification only).
      const std::string_view so_far(reinterpret_cast<const char *>(&buffer_[pos + 1]), i - 1);
      const bool loglist = so_far.rfind("UNILOGLIST,", 0) == 0 && so_far.find(';') != std::string_view::npos;
      if (loglist && (blank_line || (j < avail && buffer_[pos + j] != '<'))) {
        frame.kind = Frame::Kind::kText;
        frame.sync = '#';
        frame.text.text = std::string(so_far);
        frame.text.kind = TextKind::kUnicoreAscii;
        frame.text.checked = false;
        length = j;
        return Result::kOk;
      }
      if (j >= avail) {
        return Result::kNeedMore;
      }
      if (buffer_[pos + j] != '<') {
        ++stats_.text_errors;
        return Result::kInvalid;
      }
      i = j;
      continue;
    }
    // A TAB follows the '<' of every UNILOGLIST line on R4.10Build25623 (E-016).
    if (!printable(c) && !(c == '\t' && sync == '#')) {
      return Result::kInvalid;  // binary data that happens to contain '#' or '$'
    }
    ++i;
  }
  const std::size_t star = i;
  // Checksum: hex digits up to the line end.
  std::size_t k = star + 1;
  uint32_t value = 0;
  std::size_t digits = 0;
  while (k < avail && hexValue(buffer_[pos + k]) >= 0 && digits < 8) {
    value = (value << 4) | static_cast<uint32_t>(hexValue(buffer_[pos + k]));
    ++digits;
    ++k;
  }
  if (k >= avail) {
    return Result::kNeedMore;  // the terminator decides between 2 and 8 digits
  }
  if (buffer_[pos + k] != '\r' && buffer_[pos + k] != '\n') {
    ++stats_.text_errors;
    return Result::kInvalid;
  }
  const uint8_t * body = &buffer_[pos + 1];
  const std::size_t body_len = star - 1;
  bool ok = false;
  if (digits == 2) {
    // NMEA sentences XOR the characters between the sync and '*'. Unicore replies
    // ($command, $CONFIG, #MODE) on R4.10Build25623 include the sync character too
    // (measured 2026-11-29). Accept either; the data itself travels in CRC32 binary frames.
    uint8_t x = 0;
    for (std::size_t m = 0; m < body_len; ++m) {x ^= body[m];}
    ok = x == value || static_cast<uint8_t>(x ^ sync) == value;
  } else if (digits == 8 && sync == '#') {
    ok = crc32(body, body_len) == value;
  }
  if (!ok) {
    ++stats_.text_errors;
    return Result::kInvalid;
  }
  // Consume the terminator (CR, LF or CRLF).
  length = k + 1;
  if (buffer_[pos + k] == '\r' && k + 1 < avail && buffer_[pos + k + 1] == '\n') {
    length = k + 2;
  }
  frame.kind = Frame::Kind::kText;
  frame.sync = static_cast<char>(sync);
  const std::string_view text(reinterpret_cast<const char *>(body), body_len);
  frame.text.text = std::string(text);
  frame.text.kind = classifyText(static_cast<char>(sync), text);
  return Result::kOk;
}

void Framer::process(int64_t rx_time_ns)
{
  while (head_ < buffer_.size()) {
    const uint8_t b = buffer_[head_];
    if (b == '\r' || b == '\n') {
      ++head_;  // line ends between frames: not noise
      continue;
    }
    Result r = Result::kInvalid;
    if (b == kSync0) {
      std::size_t length = 0;
      r = tryBinary(head_, length);
      if (r == Result::kOk) {
        Frame f;
        f.kind = Frame::Kind::kBinary;
        f.bytes.assign(buffer_.begin() + static_cast<std::ptrdiff_t>(head_),
          buffer_.begin() + static_cast<std::ptrdiff_t>(head_ + length));
        f.rx_time_ns = rx_time_ns;
        ready_.push_back(std::move(f));
        ++stats_.binary_frames;
        head_ += length;
        head_waiting_since_ns_ = -1;
        continue;
      }
    } else if (b == '$' || b == '#') {
      std::size_t length = 0;
      Frame f;
      r = tryText(head_, length, f);
      if (r == Result::kOk) {
        f.rx_time_ns = rx_time_ns;
        ready_.push_back(std::move(f));
        ++stats_.text_frames;
        head_ += length;
        head_waiting_since_ns_ = -1;
        continue;
      }
    }
    if (r == Result::kNeedMore) {
      if (head_waiting_since_ns_ < 0) {
        head_waiting_since_ns_ = rx_time_ns;
      }
      break;
    }
    // Not a frame start, or an invalid candidate: skip exactly one byte and rescan.
    ++head_;
    ++stats_.discarded_bytes;
    head_waiting_since_ns_ = -1;
  }
  compact();
}

void Framer::compact()
{
  if (head_ == 0) {
    return;
  }
  if (head_ >= buffer_.size()) {
    buffer_.clear();
    head_ = 0;
    return;
  }
  if (head_ > 4096 || head_ > buffer_.size() / 2) {
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(head_));
    head_ = 0;
  }
}

}  // namespace um982
