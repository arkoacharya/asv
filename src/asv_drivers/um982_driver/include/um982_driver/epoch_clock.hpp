// Relates GNSS epochs to the host clock.
//
// Each solution is computed for a GNSS epoch t_gnss and arrives at host time
//     t_rx = t_gnss + (host - GNSS clock offset) + output delay + serial transfer + USB/OS latency.
// The receiver reports its own output delay in every header and we know the transfer time
// from the frame size and baud, so  y = t_rx - t_gnss - output_delay - transfer  is the clock
// offset plus a latency that is only ever added (USB polling, scheduling). The minimum of y
// over a short window is therefore the clock offset plus a small constant floor (< ~1 ms on a
// USB-serial bridge): exactly what the timing diagnostics, the chrony time feed and the
// fallback stamping need. Over a 10 s window, 20 ppm of host drift moves it by 0.2 ms.
//
// The window restarts when the host clock steps (chrony): an observation impossibly far below
// the envelope, or a sustained jump above it.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>

namespace um982
{

class EpochClock
{
public:
  struct Params
  {
    double window_s{10.0};
    double below_reset_s{0.005};   ///< y this far below the envelope = host clock stepped back
    double above_reset_s{0.200};   ///< sustained gap above the envelope = host clock stepped forward
    int above_count_for_reset{20};
    std::size_t min_samples{5};
  };

  EpochClock() = default;
  explicit EpochClock(const Params & params) : params_(params) {}

  /// rx_ns: host arrival time; epoch_ns: GNSS epoch as UTC (Unix ns); fixed_delay_ns: the
  /// receiver's output delay + serial transfer time of this frame.
  void update(int64_t rx_ns, int64_t epoch_ns, int64_t fixed_delay_ns);

  bool ready() const {return samples_ >= params_.min_samples && !window_.empty();}
  /// Host clock minus GNSS time (ns), lower envelope. Valid only when ready().
  int64_t hostMinusGnssNs() const;
  /// Typical arrival delay after the epoch, without the clock offset (median-like, ns).
  double typicalLatencyNs() const {return latency_ema_ns_;}
  uint64_t resets() const {return resets_;}
  uint64_t samples() const {return samples_;}
  void reset();

private:
  struct Obs
  {
    int64_t rx_ns;
    int64_t y_ns;
  };

  Params params_;
  std::deque<Obs> window_;   ///< monotonic deque: y increasing, so front() is the minimum
  uint64_t samples_{0};
  uint64_t resets_{0};
  int above_count_{0};
  double latency_ema_ns_{std::numeric_limits<double>::quiet_NaN()};
};

}  // namespace um982
