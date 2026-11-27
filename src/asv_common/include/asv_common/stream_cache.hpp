// StreamCache: the latest sample of one input stream, with its age checked on every read.
// ROS-free, header-only, thread-safe.
//
// Why (engineering rule from the rx26 review, PROJECT_MEMORY.md C-007): a node that reads
// "the last message I got" without looking at its age keeps acting on a dead sensor. Every
// node keeps each input in a StreamCache and reads it with fresh(now), which returns nothing
// when the sample is too old, so a stalled input becomes an explicit, handled case.
//
// Rules:
//   - latest wins by STAMP, not by arrival: an older stamp than the held one is rejected
//     (late or reordered message) and counted;
//   - a sample stamped further in the future than max_future_ns is not fresh (clock fault);
//   - stamps are int64 nanoseconds in whatever clock the caller uses (ROS time on the boat,
//     sim time in replay), the same clock as `now`.
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

namespace asv::common
{

template<typename T>
class StreamCache
{
public:
  struct Sample
  {
    T value;
    int64_t stamp_ns;
  };

  struct Stats
  {
    uint64_t accepted;
    uint64_t out_of_order;
    uint64_t stale_reads;
  };

  explicit StreamCache(int64_t max_age_ns, int64_t max_future_ns = 50'000'000)
  : max_age_ns_(max_age_ns), max_future_ns_(max_future_ns)
  {
    if (max_age_ns <= 0 || max_future_ns < 0) {
      throw std::invalid_argument("StreamCache: max_age_ns must be > 0, max_future_ns >= 0");
    }
  }

  /// Store a sample. Returns false (and keeps the held one) if it is older than the held one.
  bool put(T value, int64_t stamp_ns)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (sample_ && stamp_ns < sample_->stamp_ns) {
      ++out_of_order_;
      return false;
    }
    sample_ = Sample{std::move(value), stamp_ns};
    ++accepted_;
    return true;
  }

  /// The held sample whatever its age (for diagnostics and logging only).
  std::optional<Sample> latest() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return sample_;
  }

  /// The held value if 0 <= now - stamp <= max_age (future stamps tolerated up to max_future).
  std::optional<T> fresh(int64_t now_ns) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!sample_) {
      return std::nullopt;
    }
    const int64_t age = now_ns - sample_->stamp_ns;
    if (age > max_age_ns_ || age < -max_future_ns_) {
      stale_reads_.fetch_add(1, std::memory_order_relaxed);
      return std::nullopt;
    }
    return sample_->value;
  }

  /// Age of the held sample, or nothing if no sample yet.
  std::optional<int64_t> age_ns(int64_t now_ns) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!sample_) {
      return std::nullopt;
    }
    return now_ns - sample_->stamp_ns;
  }

  Stats stats() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return {accepted_, out_of_order_, stale_reads_.load(std::memory_order_relaxed)};
  }

  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sample_.reset();
  }

  int64_t max_age_ns() const {return max_age_ns_;}

private:
  const int64_t max_age_ns_;
  const int64_t max_future_ns_;
  mutable std::mutex mutex_;
  std::optional<Sample> sample_;
  uint64_t accepted_{0};
  uint64_t out_of_order_{0};
  mutable std::atomic<uint64_t> stale_reads_{0};
};

}  // namespace asv::common
