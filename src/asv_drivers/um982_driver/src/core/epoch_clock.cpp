#include "um982_driver/epoch_clock.hpp"

#include <cmath>

namespace um982
{

void EpochClock::reset()
{
  window_.clear();
  samples_ = 0;
  above_count_ = 0;
  latency_ema_ns_ = std::numeric_limits<double>::quiet_NaN();
}

void EpochClock::update(int64_t rx_ns, int64_t epoch_ns, int64_t fixed_delay_ns)
{
  const int64_t y = rx_ns - epoch_ns - fixed_delay_ns;
  if (!window_.empty()) {
    const int64_t floor = window_.front().y_ns;
    if (y < floor - static_cast<int64_t>(params_.below_reset_s * 1e9)) {
      ++resets_;
      reset();
    } else if (y > floor + static_cast<int64_t>(params_.above_reset_s * 1e9)) {
      if (++above_count_ >= params_.above_count_for_reset) {
        ++resets_;
        reset();
      } else {
        return;  // probably a stall; do not let it into the window yet
      }
    } else {
      above_count_ = 0;
    }
  }
  // Sliding-window minimum with a monotonic deque.
  while (!window_.empty() && window_.back().y_ns >= y) {
    window_.pop_back();
  }
  window_.push_back({rx_ns, y});
  const int64_t horizon = rx_ns - static_cast<int64_t>(params_.window_s * 1e9);
  while (!window_.empty() && window_.front().rx_ns < horizon) {
    window_.pop_front();
  }
  ++samples_;

  const double latency = static_cast<double>(rx_ns - epoch_ns);
  if (std::isnan(latency_ema_ns_)) {
    latency_ema_ns_ = latency;
  } else {
    // Robust running estimate: move a fixed step toward each sample (tracks the median).
    const double step = 0.2e6;  // 0.2 ms per sample
    latency_ema_ns_ += latency > latency_ema_ns_ ? step : -step;
  }
}

int64_t EpochClock::hostMinusGnssNs() const
{
  return window_.empty() ? 0 : window_.front().y_ns;
}

}  // namespace um982
