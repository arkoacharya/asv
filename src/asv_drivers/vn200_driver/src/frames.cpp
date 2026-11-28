#include "vn200_driver/frames.hpp"

#include <algorithm>
#include <cmath>

namespace vn200::frames
{
namespace
{
const Eigen::Matrix3d & enuFromNed()
{
  static const Eigen::Matrix3d m = (Eigen::Matrix3d() << 0, 1, 0, 1, 0, 0, 0, 0, -1).finished();
  return m;
}

const Eigen::Matrix3d & frdFromFlu()
{
  static const Eigen::Matrix3d m = Eigen::Vector3d(1, -1, -1).asDiagonal();
  return m;
}
}  // namespace

Eigen::Vector3d frdToFlu(const Eigen::Vector3d & v)
{
  return {v.x(), -v.y(), -v.z()};
}

Eigen::Vector3d nedToEnu(const Eigen::Vector3d & v)
{
  return {v.y(), v.x(), -v.z()};
}

Eigen::Matrix3d nedFrdFromYpr(double yaw, double pitch, double roll)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

Eigen::Quaterniond enuFluFromYprDeg(const Vec3f & ypr_deg)
{
  const Eigen::Matrix3d r_ned_frd =
    nedFrdFromYpr(ypr_deg[0] * kDegToRad, ypr_deg[1] * kDegToRad, ypr_deg[2] * kDegToRad);
  Eigen::Quaterniond q(enuFromNed() * r_ned_frd * frdFromFlu());
  q.normalize();
  if (q.w() < 0.0) {
    q.coeffs() *= -1.0;  // canonical sign, purely cosmetic
  }
  return q;
}

Rpy rpyFromRotation(const Eigen::Matrix3d & r)
{
  Rpy out;
  out.pitch = std::asin(std::clamp(-r(2, 0), -1.0, 1.0));
  out.roll = std::atan2(r(2, 1), r(2, 2));
  out.yaw = std::atan2(r(1, 0), r(0, 0));
  return out;
}

std::array<double, 9> orientationCovariance(
  const Vec3f & ypr_u_deg, double min_stddev_rad, std::optional<double> yaw_stddev_override_rad)
{
  const double s_yaw = yaw_stddev_override_rad ? *yaw_stddev_override_rad :
    std::max<double>(ypr_u_deg[0] * kDegToRad, min_stddev_rad);
  const double s_pitch = std::max<double>(ypr_u_deg[1] * kDegToRad, min_stddev_rad);
  const double s_roll = std::max<double>(ypr_u_deg[2] * kDegToRad, min_stddev_rad);
  return {s_roll * s_roll, 0.0, 0.0,
    0.0, s_pitch * s_pitch, 0.0,
    0.0, 0.0, s_yaw * s_yaw};
}

Eigen::Vector3d restSpecificForceFlu(const Eigen::Quaterniond & q_enu_flu, double g)
{
  return q_enu_flu.toRotationMatrix().transpose() * Eigen::Vector3d(0.0, 0.0, g);
}

double magneticHeadingRad(const Eigen::Vector3d & mag_flu, double roll, double pitch)
{
  // R_enu_flu = Rz(yaw) Ry(pitch) Rx(roll). Removing roll and pitch gives the field in a
  // level frame that shares the body's heading: x forward, y left, z up.
  const Eigen::Vector3d level = (Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())) * mag_flu;
  // Horizontal field points to magnetic north. North at angle a to the left of the nose
  // (counter-clockwise) means the nose points a clockwise from north.
  return wrapPi(std::atan2(level.y(), level.x()));
}

double compassFromEnuYaw(double yaw_enu)
{
  return wrapPi(M_PI / 2.0 - yaw_enu);
}

double wrapPi(double angle)
{
  return std::remainder(angle, 2.0 * M_PI);
}

}  // namespace vn200::frames
