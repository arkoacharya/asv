#include "vn200_driver/clock_sync.hpp"

#include <algorithm>
#include <cmath>

namespace vn200
{

ClockSync::ClockSync()
: ClockSync(Params{}) {}

ClockSync::ClockSync(const Params & params)
: params_(params) {}

void ClockSync::reset()
{
  initialized_ = false;
  samples_ = 0;
  bins_.clear();
  below_count_ = 0;
  above_count_ = 0;
  intercept_ = slope_ = anchor_t_ = 0.0;
  lat_mean_ = lat_var_ = 0.0;
}

void ClockSync::initialize(uint64_t device_ns, int64_t obs_ns)
{
  reset();
  initialized_ = true;
  ref_device_ns_ = device_ns;
  ref_offset_ns_ = obs_ns;
  last_device_ns_ = device_ns;
  samples_ = 1;
  bin_start_t_ = 0.0;
  open_bin_ = {0.0, 0.0};
}

double ClockSync::latencyStdS() const
{
  return std::sqrt(std::max(lat_var_, 0.0));
}

void ClockSync::update(uint64_t device_ns, int64_t host_rx_ns)
{
  const int64_t obs_ns = host_rx_ns - static_cast<int64_t>(device_ns);
  if (!initialized_) {
    initialize(device_ns, obs_ns);
    return;
  }
  if (device_ns < last_device_ns_) {
    // Device clock went backwards: the VN-200 restarted.
    ++resets_;
    initialize(device_ns, obs_ns);
    return;
  }
  last_device_ns_ = device_ns;
  ++samples_;

  const double t = static_cast<double>(device_ns - ref_device_ns_) * 1e-9;
  const double y = static_cast<double>(obs_ns - ref_offset_ns_) * 1e-9;
  const double r = y - predict(t);

  if (r < -params_.below_reset_s) {
    if (++below_count_ >= params_.below_count_for_reset) {
      ++resets_;  // host clock stepped backwards
      initialize(device_ns, obs_ns);
    }
    return;
  }
  below_count_ = 0;

  if (r > params_.above_reset_s) {
    if (++above_count_ >= params_.above_count_for_reset) {
      ++resets_;  // host clock stepped forwards (or the link stalled for good)
      initialize(device_ns, obs_ns);
    }
    return;
  }
  above_count_ = 0;

  if (r < 0.0) {
    // A faster path than any seen so far: lower the envelope immediately.
    intercept_ += r;
  } else {
    constexpr double kAlpha = 0.01;
    const double d = r - lat_mean_;
    lat_mean_ += kAlpha * d;
    lat_var_ = (1.0 - kAlpha) * (lat_var_ + kAlpha * d * d);
  }

  if (t - bin_start_t_ >= params_.bin_duration_s) {
    bins_.push_back(open_bin_);
    bin_start_t_ = t;
    open_bin_ = {t, y};
    closeBinAndRefit();
  } else if (y < open_bin_.y) {
    open_bin_ = {t, y};
  }
}

void ClockSync::closeBinAndRefit()
{
  const double newest = bins_.back().t;
  while (!bins_.empty() && bins_.front().t < newest - params_.window_s) {
    bins_.pop_front();
  }

  double slope = 0.0;
  if (bins_.size() >= params_.min_bins_for_skew) {
    double mt = 0.0, my = 0.0;
    for (const auto & b : bins_) {
      mt += b.t;
      my += b.y;
    }
    mt /= static_cast<double>(bins_.size());
    my /= static_cast<double>(bins_.size());
    double stt = 0.0, sty = 0.0;
    for (const auto & b : bins_) {
      stt += (b.t - mt) * (b.t - mt);
      sty += (b.t - mt) * (b.y - my);
    }
    if (stt > 1e-9) {
      slope = sty / stt;
    }
    const double limit = params_.max_abs_skew_ppm * 1e-6;
    slope = std::clamp(slope, -limit, limit);
  }

  // Lower the line until it touches the lowest bin (including the bin being filled).
  anchor_t_ = newest;
  double lowest = open_bin_.y - slope * (open_bin_.t - anchor_t_);
  for (const auto & b : bins_) {
    lowest = std::min(lowest, b.y - slope * (b.t - anchor_t_));
  }
  slope_ = slope;
  intercept_ = lowest;
}

int64_t ClockSync::toHost(uint64_t device_ns) const
{
  const double t = static_cast<double>(static_cast<int64_t>(device_ns - ref_device_ns_)) * 1e-9;
  const double y = predict(t);
  return static_cast<int64_t>(device_ns) + ref_offset_ns_ + static_cast<int64_t>(std::llround(y * 1e9));
}

}  // namespace vn200
