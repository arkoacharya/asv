#include "vn200_driver/framer.hpp"

#include <string_view>

#include "vn200_driver/protocol.hpp"

namespace vn200
{

Framer::Framer()
: max_binary_size_(maxBinaryPacketSize())
{
  buffer_.reserve(8192);
}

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
  if (avail < 2) {
    return Result::kNeedMore;
  }
  const uint8_t groups = buffer_[pos + 1];
  if (groups == 0 || (groups & 0x80)) {
    return Result::kInvalid;
  }
  std::size_t n_groups = 0;
  for (std::size_t g = 0; g < kNumGroups; ++g) {
    n_groups += (groups >> g) & 1u;
  }
  const std::size_t header = 2 + 2 * n_groups;
  if (avail < header) {
    return Result::kNeedMore;
  }
  std::size_t payload = 0;
  std::size_t idx = pos + 2;
  for (std::size_t g = 0; g < kNumGroups; ++g) {
    if (!(groups & (1u << g))) {
      continue;
    }
    const uint16_t field = static_cast<uint16_t>(buffer_[idx] | (buffer_[idx + 1] << 8));
    idx += 2;
    if (field == 0) {
      return Result::kInvalid;
    }
    const auto size = groupPayloadSize(g, field);
    if (!size) {
      return Result::kInvalid;
    }
    payload += *size;
  }
  length = header + payload + 2;
  if (length > max_binary_size_) {
    return Result::kInvalid;
  }
  if (avail < length) {
    return Result::kNeedMore;
  }
  if (crc16(&buffer_[pos + 1], length - 1) != 0) {
    ++stats_.crc_errors;
    return Result::kInvalid;
  }
  return Result::kOk;
}

Framer::Result Framer::tryAscii(std::size_t pos, std::size_t & length, std::size_t & content_length)
{
  const std::size_t avail = buffer_.size() - pos;
  const std::size_t limit = avail < kMaxAsciiLength ? avail : kMaxAsciiLength;
  for (std::size_t i = 1; i < limit; ++i) {
    const uint8_t c = buffer_[pos + i];
    if (c == '\n') {
      content_length = (buffer_[pos + i - 1] == '\r') ? i - 1 : i;
      length = i + 1;
      const std::string_view line(reinterpret_cast<const char *>(&buffer_[pos]), content_length);
      if (!parseAscii(line)) {
        ++stats_.ascii_errors;
        return Result::kInvalid;
      }
      return Result::kOk;
    }
    if (c == '\r') {
      continue;
    }
    if (c < 0x20 || c > 0x7E) {
      return Result::kInvalid;  // binary data that happens to contain '$'
    }
  }
  return avail >= kMaxAsciiLength ? Result::kInvalid : Result::kNeedMore;
}

void Framer::process(int64_t rx_time_ns)
{
  while (head_ < buffer_.size()) {
    const uint8_t b = buffer_[head_];
    if (b == kBinarySync) {
      std::size_t length = 0;
      const Result r = tryBinary(head_, length);
      if (r == Result::kOk) {
        Frame f;
        f.kind = Frame::Kind::kBinary;
        f.bytes.assign(buffer_.begin() + head_, buffer_.begin() + head_ + length);
        f.rx_time_ns = rx_time_ns;
        ready_.push_back(std::move(f));
        ++stats_.binary_frames;
        head_ += length;
        head_waiting_since_ns_ = -1;
        continue;
      }
      if (r == Result::kNeedMore) {
        if (head_waiting_since_ns_ < 0) {
          head_waiting_since_ns_ = rx_time_ns;
        }
        break;
      }
    } else if (b == '$') {
      std::size_t length = 0;
      std::size_t content = 0;
      const Result r = tryAscii(head_, length, content);
      if (r == Result::kOk) {
        Frame f;
        f.kind = Frame::Kind::kAscii;
        f.bytes.assign(buffer_.begin() + head_, buffer_.begin() + head_ + content);
        f.rx_time_ns = rx_time_ns;
        ready_.push_back(std::move(f));
        ++stats_.ascii_frames;
        head_ += length;
        head_waiting_since_ns_ = -1;
        continue;
      }
      if (r == Result::kNeedMore) {
        if (head_waiting_since_ns_ < 0) {
          head_waiting_since_ns_ = rx_time_ns;
        }
        break;
      }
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

}  // namespace vn200
