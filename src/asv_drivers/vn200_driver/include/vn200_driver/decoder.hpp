// Decodes a CRC-validated binary packet into typed fields, all still in VectorNav
// conventions (body frame forward-right-down, navigation frame north-east-down, degrees
// for attitude). Frame conversion to ROS conventions happens in frames.hpp, once.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace vn200
{

using Vec3f = std::array<float, 3>;
using Vec3d = std::array<double, 3>;

/// INS filter mode, bits 0-1 of InsStatus.
enum class InsMode : uint8_t
{
  kNotTracking = 0,  ///< filter not running (no GNSS since power-up, or reset)
  kAligning = 1,     ///< running, heading not yet converged (insufficient motion)
  kTracking = 2,     ///< full INS solution
  kGnssLost = 3,     ///< GNSS lost for more than 45 s, dead reckoning
};

struct InsStatus
{
  InsMode mode{InsMode::kNotTracking};
  bool gnss_fix{false};
  bool time_error{false};      ///< filter loop overran
  bool imu_error{false};
  bool mag_pres_error{false};
  bool gnss_error{false};
  bool gnss_heading_ins{false};
  bool gnss_compass{false};

  static InsStatus decode(uint16_t raw);
};

/// TimeStatus byte of the Time group (and of TimeInfo in the GNSS group).
struct TimeStatus
{
  bool tow_valid{false};    ///< GPS time of week valid
  bool date_valid{false};   ///< GPS week valid, so TimeGps is absolute
  bool utc_valid{false};

  static TimeStatus decode(uint8_t raw);
};

struct GnssSolution
{
  std::optional<uint64_t> tow_ns;     ///< GPS time of week of the fix
  std::optional<uint16_t> week;
  std::optional<uint8_t> num_sats;
  std::optional<uint8_t> fix;         ///< 0 none, 1 time only, 2 2D, 3 3D
  std::optional<Vec3d> lla;           ///< deg, deg, m (ellipsoid)
  std::optional<Vec3f> vel_ned;       ///< m/s
  std::optional<Vec3f> pos_u_ned;     ///< 1-sigma, m, per NED axis
  std::optional<float> vel_u;         ///< 1-sigma, m/s
  std::optional<uint8_t> time_info_status;
  std::optional<int8_t> leap_seconds;
};

struct Measurement
{
  uint8_t groups{0};
  std::array<uint16_t, 7> fields{};
  std::size_t wire_bytes{0};

  // Time
  std::optional<uint64_t> time_startup_ns;   ///< device clock since power-up
  std::optional<uint64_t> time_gps_ns;       ///< since GPS epoch (1980-01-06)
  std::optional<uint64_t> time_gps_pps_ns;   ///< since last GNSS PPS
  std::optional<uint64_t> gps_tow_ns;
  std::optional<uint16_t> gps_week;
  std::optional<uint8_t> time_status;
  std::optional<uint32_t> sync_in_count;

  // Attitude and motion (body FRD, NED)
  std::optional<Vec3f> ypr_deg;              ///< yaw, pitch, roll (3-2-1), body w.r.t. NED
  std::optional<std::array<float, 4>> quaternion;  ///< x, y, z, w; body->NED
  std::optional<Vec3f> ypr_u_deg;            ///< 1-sigma of yaw, pitch, roll
  std::optional<Vec3f> angular_rate;         ///< rad/s, bias compensated
  std::optional<Vec3f> accel;                ///< m/s^2, specific force incl. gravity, compensated
  std::optional<Vec3f> uncomp_accel;
  std::optional<Vec3f> uncomp_gyro;
  std::optional<Vec3f> linear_accel_body;    ///< gravity removed by the device
  std::optional<Vec3f> mag;                  ///< gauss, body FRD, compensated (factory + user HSI)
  std::optional<Vec3f> uncomp_mag;           ///< gauss, body FRD, no hard/soft-iron compensation
  std::optional<float> temperature_c;
  std::optional<float> pressure_kpa;

  // INS solution
  std::optional<uint16_t> ins_status_raw;
  std::optional<Vec3d> ins_lla;              ///< deg, deg, m
  std::optional<Vec3f> ins_vel_ned;          ///< m/s
  std::optional<Vec3f> ins_vel_body;         ///< m/s, FRD
  std::optional<float> ins_pos_u;            ///< 1-sigma, m
  std::optional<float> ins_vel_u;            ///< 1-sigma, m/s

  // GNSS receivers
  GnssSolution gnss;
  GnssSolution gnss2;
};

/// Decode a full binary frame (sync byte through CRC). Returns nullopt if the layout or the
/// CRC is invalid, so it is safe to call on unvalidated bytes.
std::optional<Measurement> decodeBinary(const uint8_t * frame, std::size_t length);

}  // namespace vn200
