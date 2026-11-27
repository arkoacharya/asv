// Roll/pitch of the hull from the IMU orientation, independent of the IMU's heading.
#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Geometry>

namespace asv::attitude
{

struct RollPitch
{
  double roll;
  double pitch;
};

/// q_enu_imu: IMU frame orientation in ENU (sensor_msgs/Imu.orientation).
/// r_base_imu: rotation of the IMU frame expressed in base_link (from the URDF mount).
/// Returns base_link roll and pitch (ROS ZYX convention). Any heading error in q_enu_imu is a
/// rotation about the world vertical, which leaves roll and pitch unchanged.
inline RollPitch hullRollPitch(const Eigen::Quaterniond & q_enu_imu, const Eigen::Matrix3d & r_base_imu)
{
  const Eigen::Matrix3d r_enu_base = q_enu_imu.normalized().toRotationMatrix() * r_base_imu.transpose();
  RollPitch rp;
  rp.pitch = std::asin(std::clamp(-r_enu_base(2, 0), -1.0, 1.0));
  rp.roll = std::atan2(r_enu_base(2, 1), r_enu_base(2, 2));
  return rp;
}

/// Rotation from base_footprint (yaw-only, on the water plane) to base_link.
inline Eigen::Quaterniond footprintToBase(const RollPitch & rp)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(rp.pitch, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(rp.roll, Eigen::Vector3d::UnitX()));
}

}  // namespace asv::attitude
