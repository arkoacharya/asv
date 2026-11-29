// Turns decoded UM982 messages into timestamped, ROS-convention samples. Pure logic, no ROS
// and no I/O, so the node, the probe and the tests share it.
//
//   * stamps: every solution at its GNSS epoch (C-005), mapped into host time only when the
//     host clock is not disciplined to GNSS (see Params::time_source);
//   * duplicates: an epoch already published for that message is dropped;
//   * position: ellipsoidal height (NavSatFix wants WGS84 height, BESTNAV gives height above
//     the geoid), receiver sigmas as ENU covariance, never a constant;
//   * velocity: Doppler speed + track -> ENU, at the epoch minus the receiver's velocity latency;
//   * heading: valid ONLY at NARROW_INT with the receiver's baseline length within tolerance
//     of the measured one (C-005); every rejection says why.
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>

#include "um982_driver/decoder.hpp"
#include "um982_driver/epoch_clock.hpp"

namespace um982
{

inline constexpr int64_t kGpsEpochUnixS = 315964800;  // 1980-01-06T00:00:00Z
inline constexpr int64_t kSecondsPerWeek = 604800;

/// GPS week + ms of week + leap seconds -> UTC as Unix nanoseconds.
int64_t gpsToUnixNs(uint16_t week, uint32_t ms_of_week, int leap_seconds);

enum class TimeSource
{
  kAuto,     ///< GNSS epoch while the host clock agrees with GNSS; else epoch mapped into host time
  kGnss,     ///< always the GNSS epoch (requires chrony + PPS)
  kReceive,  ///< arrival time minus the transfer time (debug only)
};

struct FixSample
{
  int64_t stamp_ns{0};
  int64_t epoch_unix_ns{0};
  bool has_fix{false};          ///< solution computed and a position type other than NONE
  uint32_t pos_status{0};
  uint32_t pos_type{0};
  double latitude_deg{0}, longitude_deg{0};
  double altitude_ellipsoid_m{0};
  std::array<double, 3> sigma_enu_m{{0, 0, 0}};
  uint8_t num_sats_tracked{0}, num_sats_used{0};
  float differential_age_s{0};
  uint8_t gal_bds3_mask{0}, gps_glo_bds2_mask{0};
};

struct VelocitySample
{
  int64_t stamp_ns{0};
  bool valid{false};
  uint32_t vel_type{0};
  std::array<double, 3> velocity_enu_mps{{0, 0, 0}};
  double horizontal_sigma_mps{std::numeric_limits<double>::quiet_NaN()};
  double vertical_sigma_mps{std::numeric_limits<double>::quiet_NaN()};
};

struct HeadingSample
{
  int64_t stamp_ns{0};
  double heading_rad{0};        ///< compass: true north, clockwise, [0, 2pi)
  double yaw_enu_rad{0};        ///< (-pi, pi]
  double pitch_rad{0};
  double heading_sigma_rad{std::numeric_limits<double>::quiet_NaN()};
  double pitch_sigma_rad{std::numeric_limits<double>::quiet_NaN()};
  double baseline_m{0};
  double baseline_expected_m{std::numeric_limits<double>::quiet_NaN()};
  uint32_t sol_status{0};
  uint32_t pos_type{0};
  uint8_t num_sats_tracked{0}, num_sats_used{0};
  bool valid{false};
  std::string invalid_reason;
};

struct TimeSample
{
  int64_t host_ns{0};    ///< host time of the epoch (estimate)
  int64_t gnss_utc_ns{0};
};

struct Health
{
  std::optional<BestNav> nav;
  std::optional<UniHeading> heading;
  std::optional<RecTime> rectime;
  bool heading_valid{false};
  std::string heading_reason{"no heading yet"};
  uint8_t time_status{0};
  uint16_t week{0};
  bool time_usable{false};      ///< FINE (listed value) and a plausible week
  int leap_seconds{0};
  bool leap_valid{false};
  bool stamps_at_gnss_epoch{false};
  double host_minus_gnss_ms{std::numeric_limits<double>::quiet_NaN()};
  double latency_ms{std::numeric_limits<double>::quiet_NaN()};
  uint64_t nav_count{0}, heading_count{0}, rectime_count{0}, duplicates{0};
};

class Processor
{
public:
  struct Params
  {
    TimeSource time_source{TimeSource::kAuto};
    /// Auto: stamp at the GNSS epoch while |host - GNSS| stays below this...
    double disciplined_threshold_ms{20.0};
    /// ...and return to it once below this (hysteresis).
    double disciplined_return_ms{10.0};
    /// Tape-measured ANT1-ANT2 distance; NaN = not configured (heading never valid then,
    /// unless require_baseline is false).
    double baseline_m{std::numeric_limits<double>::quiet_NaN()};
    double baseline_tolerance_m{0.05};
    bool require_baseline{true};
    /// Heading with a larger reported sigma is not valid.
    double max_heading_sigma_deg{1.0};
    /// Used only until the receiver reports leap seconds.
    int default_leap_seconds{18};
    EpochClock::Params clock;
  };

  struct Output
  {
    std::optional<FixSample> fix;
    std::optional<VelocitySample> velocity;
    std::optional<HeadingSample> heading;
    std::optional<TimeSample> time;   ///< on whole GNSS seconds
  };

  Processor() : Processor(Params{}) {}
  explicit Processor(const Params & params);

  /// rx_time_ns: host time the frame arrived; transfer_ns: time the frame took on the wire.
  Output process(const Message & m, int64_t rx_time_ns, int64_t transfer_ns);

  const Health & health() const {return health_;}
  const EpochClock & clock() const {return clock_;}
  const Params & params() const {return params_;}
  void reset();

  /// Heading validity rules (C-005), public for the tests and the probe.
  static bool headingValid(const UniHeading & h, bool time_fine, const Params & p, std::string & reason);

private:
  int leapSeconds(const Header & h);
  int64_t stampFor(int64_t epoch_ns, int64_t rx_ns, int64_t transfer_ns, int64_t fixed_delay_ns, bool time_fine);

  Params params_;
  EpochClock clock_;
  Health health_;
  bool mapped_{false};
  uint64_t last_nav_epoch_{0}, last_heading_epoch_{0};
};

}  // namespace um982
