// Turns decoded VN-200 packets into timestamped, ROS-convention samples. Pure logic with no
// ROS or I/O, so the node, the bench tool and the tests all share it.
//
// Responsibilities:
//   * timestamps: device clock mapped to host time (ClockSync), transmission time removed;
//   * conventions: FRD/NED -> FLU/ENU, degrees -> radians, sigma -> covariance, gauss kept;
//   * GNSS fixes stamped at the fix epoch (from GPS time of week), duplicates dropped;
//   * health: latest INS/time status, host-vs-GNSS clock error, and a gravity-consistency
//     check that catches a wrong frame conversion or a wrongly declared mounting.
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <optional>

#include <Eigen/Geometry>

#include "vn200_driver/clock_sync.hpp"
#include "vn200_driver/decoder.hpp"

namespace vn200
{

struct ImuSample
{
  int64_t stamp_ns{0};
  bool has_orientation{false};
  Eigen::Quaterniond orientation_enu_flu{Eigen::Quaterniond::Identity()};
  std::array<double, 9> orientation_covariance{};
  Eigen::Vector3d angular_velocity_flu{Eigen::Vector3d::Zero()};      ///< rad/s
  Eigen::Vector3d linear_acceleration_flu{Eigen::Vector3d::Zero()};   ///< m/s^2, includes gravity
};

struct InsSample
{
  int64_t stamp_ns{0};
  InsStatus status;
  double latitude_deg{0}, longitude_deg{0}, altitude_m{0};
  Eigen::Vector3d velocity_enu{Eigen::Vector3d::Zero()};
  double position_sigma_m{0};
  double velocity_sigma_mps{0};
};

struct GnssSample
{
  int64_t stamp_ns{0};
  bool stamped_at_fix_epoch{false};
  uint8_t fix{0};
  uint8_t num_sats{0};
  double latitude_deg{0}, longitude_deg{0}, altitude_m{0};
  Eigen::Vector3d position_sigma_enu{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity_enu{Eigen::Vector3d::Zero()};
  double velocity_sigma_mps{0};
};

struct MagSample
{
  int64_t stamp_ns{0};
  Eigen::Vector3d field_flu_gauss{Eigen::Vector3d::Zero()};   ///< compensated (what the INS uses)
  bool has_uncompensated{false};
  Eigen::Vector3d uncompensated_flu_gauss{Eigen::Vector3d::Zero()};  ///< raw, for our own HSI fit
  /// Tilt-compensated magnetic heading (compass, rad) using the latest roll/pitch, NaN if no
  /// attitude within 20 ms. Analysis aid only; never fused (D-004).
  double magnetic_heading_rad{std::numeric_limits<double>::quiet_NaN()};
};

/// Temperature and barometric pressure inside the VN-200.
struct EnvSample
{
  int64_t stamp_ns{0};
  double temperature_c{std::numeric_limits<double>::quiet_NaN()};
  double pressure_pa{std::numeric_limits<double>::quiet_NaN()};
};

struct TimeSample
{
  int64_t stamp_ns{0};   ///< host time of the packet
  int64_t utc_ns{0};     ///< GNSS time of the same instant, as UTC (Unix epoch)
};

struct Health
{
  std::optional<InsStatus> ins_status;
  std::optional<TimeStatus> time_status;
  uint8_t gnss_fix{0};
  uint8_t gnss_num_sats{0};
  std::optional<std::array<float, 3>> ypr_sigma_deg;
  std::optional<float> ins_position_sigma_m;
  std::optional<float> ins_velocity_sigma_mps;
  std::optional<float> temperature_c;
  std::optional<float> pressure_kpa;
  std::optional<float> mag_norm_ut;   ///< |B| of the compensated field; Earth: ~25-65 uT
  double host_minus_gnss_ms{std::numeric_limits<double>::quiet_NaN()};
  /// Angle between "up" and the measured specific force rotated into ENU with the published
  /// orientation, averaged over ~2.5 s so wave accelerations cancel. Near 0 when every
  /// conversion is right; about twice the tilt for a flipped roll/pitch sign; ~180 for a
  /// flipped accelerometer sign. accel_norm_mps2 is the magnitude of that average (~g).
  double gravity_angle_deg{std::numeric_limits<double>::quiet_NaN()};
  double accel_norm_mps2{std::numeric_limits<double>::quiet_NaN()};
  uint64_t imu_samples{0}, ins_samples{0}, gnss_samples{0}, mag_samples{0}, dropped_unsynced{0},
    stamp_fixups{0};
};

class Processor
{
public:
  struct Params
  {
    bool use_device_clock{true};       ///< false: stamp with receive time (debug only)
    double min_attitude_stddev_rad{0.001};
    std::optional<double> yaw_stddev_override_rad;  ///< set when the VN-200 yaw is not trusted
    int default_leap_seconds{18};
    ClockSync::Params clock;
  };

  struct Output
  {
    std::optional<ImuSample> imu;
    std::optional<InsSample> ins;
    std::optional<GnssSample> gnss;
    std::optional<MagSample> mag;
    std::optional<EnvSample> env;
    std::optional<TimeSample> time;
  };

  Processor();
  explicit Processor(const Params & params);

  Output process(const Measurement & m, int64_t rx_time_ns, uint32_t baud);

  const ClockSync & clock() const {return clock_;}
  const Health & health() const {return health_;}
  void reset();

private:
  std::optional<int64_t> stampFor(uint64_t device_ns, int64_t rx_adjusted_ns) const;

  Params params_;
  ClockSync clock_;
  Health health_;
  int64_t last_imu_stamp_ns_{std::numeric_limits<int64_t>::min()};
  uint64_t last_fix_gps_ns_{0};
  Eigen::Vector3d gravity_avg_enu_{Eigen::Vector3d::Zero()};
  bool gravity_init_{false};
  // Latest attitude, for the tilt-compensated magnetic heading.
  int64_t last_attitude_stamp_ns_{std::numeric_limits<int64_t>::min()};
  double last_roll_{0.0}, last_pitch_{0.0};
};

/// Seconds from the Unix epoch to the GPS epoch (1980-01-06T00:00:00Z).
inline constexpr int64_t kGpsEpochUnixS = 315964800;
inline constexpr int64_t kNsPerWeek = 604800LL * 1000000000LL;

}  // namespace vn200
