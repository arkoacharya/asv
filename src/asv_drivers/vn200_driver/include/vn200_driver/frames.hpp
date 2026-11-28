// Conversion from VectorNav conventions to ROS REP-103 conventions, done once, here.
//
//   VectorNav: body frame x-forward, y-right, z-down (FRD); navigation frame North-East-Down;
//              attitude as yaw-pitch-roll (3-2-1) of FRD relative to NED, degrees;
//              accelerometer reports specific force, so at rest and level z reads -g.
//   ROS:       body frame x-forward, y-left, z-up (FLU); world frame East-North-Up;
//              at rest and level an IMU reads +g on z (REP-145).
//
// The published vn200_link frame is FLU with x along the sensor's x-axis. For a VN-200
// mounted label-up with its x-axis toward the bow, vn200_link is aligned with base_link.
#pragma once

#include <array>
#include <optional>

#include <Eigen/Geometry>

#include "vn200_driver/decoder.hpp"

namespace vn200::frames
{

inline constexpr double kDegToRad = 0.017453292519943295;
inline constexpr double kStandardGravity = 9.80665;

/// (x, y, z)_FRD -> (x, -y, -z)_FLU. Applies to angular rate, acceleration, magnetic field.
Eigen::Vector3d frdToFlu(const Eigen::Vector3d & v);

/// (n, e, d) -> (e, n, -d). Applies to velocities and positions.
Eigen::Vector3d nedToEnu(const Eigen::Vector3d & v);

/// R such that v_ned = R * v_frd, from 3-2-1 Euler angles in radians.
Eigen::Matrix3d nedFrdFromYpr(double yaw, double pitch, double roll);

/// Orientation of the FLU body in ENU (the quaternion sensor_msgs/Imu expects).
Eigen::Quaterniond enuFluFromYprDeg(const Vec3f & ypr_deg);

struct Rpy
{
  double roll;
  double pitch;
  double yaw;
};

/// ZYX roll/pitch/yaw of a rotation (ROS convention). Roll and pitch do not depend on yaw,
/// which is why a wrong VN-200 heading cannot corrupt the attitude we take from it.
Rpy rpyFromRotation(const Eigen::Matrix3d & r);

/// Row-major 3x3 orientation covariance (roll, pitch, yaw) in rad^2 from the VN-200's
/// yaw/pitch/roll 1-sigma (deg). Each sigma is floored at min_stddev_rad; when
/// yaw_stddev_override_rad is set it replaces the reported yaw sigma.
std::array<double, 9> orientationCovariance(
  const Vec3f & ypr_u_deg, double min_stddev_rad, std::optional<double> yaw_stddev_override_rad);

/// Specific force an ideal accelerometer at rest would read in the FLU body frame.
Eigen::Vector3d restSpecificForceFlu(const Eigen::Quaterniond & q_enu_flu, double g = kStandardGravity);

/// Tilt-compensated magnetic heading of the body x-axis: compass convention (clockwise from
/// magnetic north, radians, wrapped to [-pi, pi]). mag_flu is the field in the FLU body
/// frame (any unit); roll and pitch are the ROS (ZYX) angles of the body in ENU. Only roll
/// and pitch are used, so the result is independent of the VN-200's own yaw: this is what
/// lets the logs compare the raw magnetometer, the VN-200 yaw and the UM982 heading.
/// True heading = magnetic heading + declination (east positive).
double magneticHeadingRad(const Eigen::Vector3d & mag_flu, double roll, double pitch);

/// ENU yaw (counter-clockwise from east) <-> compass heading (clockwise from north).
double compassFromEnuYaw(double yaw_enu);

double wrapPi(double angle);

}  // namespace vn200::frames
