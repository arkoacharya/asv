// Maps the VN-200's own clock (TimeStartup) onto the host clock.
//
// Every packet gives one observation  y = t_host_rx - t_device = offset(t) + latency,
// where latency >= a fixed floor and is only ever *added* by serial transfer, USB polling
// and OS scheduling. The mean of y therefore drifts with load, but its lower envelope is the
// true offset (plus the constant floor). We track that envelope:
//
//   * observations are grouped in short bins and only each bin's minimum is kept;
//   * a least-squares line through the bin minima over a sliding window gives the clock skew
//     (crystal error, a few ppm to tens of ppm);
//   * the line is then lowered until it touches the lowest bin, so it is a lower bound.
//
// Result: timestamps with the device clock's microsecond smoothness, in the host time
// base, unaffected by USB batching. When the host clock is disciplined to GNSS by chrony
// and PPS, this lands within the transport floor (~1 ms) of true GNSS time, with no
// dependency on the VN-200 having its own fix.
//
// Resets automatically when the device restarts (its clock goes backwards) or when the host
// clock steps (observations fall impossibly far below the envelope, or sit far above it for
// a sustained period).
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>

namespace vn200
{

class ClockSync
{
public:
  struct Params
  {
    double bin_duration_s{0.25};
    double window_s{30.0};
    std::size_t min_bins_for_skew{8};
    double max_abs_skew_ppm{1000.0};
    double below_reset_s{0.010};      ///< observation this far below the envelope is impossible
    int below_count_for_reset{5};
    double above_reset_s{0.25};       ///< sustained gap above the envelope means a clock step
    int above_count_for_reset{400};
    std::size_t min_samples_ready{10};
  };

  ClockSync();
  explicit ClockSync(const Params & params);

  /// host_rx_ns must already have the packet's own transmission time subtracted.
  void update(uint64_t device_ns, int64_t host_rx_ns);

  bool ready() const {return initialized_ && samples_ >= params_.min_samples_ready;}

  /// Host-clock time corresponding to a device timestamp. Valid only when ready().
  int64_t toHost(uint64_t device_ns) const;

  /// Device crystal error relative to the host clock: positive when the VN-200's clock
  /// runs fast. Typically within +/-20 ppm.
  double deviceClockErrorPpm() const {return -slope_ * 1e6;}
  /// Mean and standard deviation of how far observations sit above the envelope: this is
  /// the transport latency jitter that the envelope removes.
  double latencyMeanS() const {return lat_mean_;}
  double latencyStdS() const;
  uint64_t resets() const {return resets_;}
  uint64_t samples() const {return samples_;}
  void reset();

private:
  struct Bin
  {
    double t;   ///< device time of the bin minimum, seconds from reference
    double y;   ///< minimum observation, seconds from reference offset
  };

  void initialize(uint64_t device_ns, int64_t obs_ns);
  void closeBinAndRefit();
  double predict(double t) const {return intercept_ + slope_ * (t - anchor_t_);}

  Params params_;
  bool initialized_{false};
  uint64_t ref_device_ns_{0};
  int64_t ref_offset_ns_{0};
  uint64_t last_device_ns_{0};
  uint64_t samples_{0};
  uint64_t resets_{0};

  std::deque<Bin> bins_;
  double bin_start_t_{0.0};
  Bin open_bin_{0.0, 0.0};

  double intercept_{0.0};
  double slope_{0.0};
  double anchor_t_{0.0};

  int below_count_{0};
  int above_count_{0};
  double lat_mean_{0.0};
  double lat_var_{0.0};
};

}  // namespace vn200
