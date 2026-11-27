// Angle helpers shared by every package. ROS-free, header-only.
//
// Conventions (docs/conventions.md):
//   - radians everywhere inside the stack;
//   - yaw is ENU (REP-103): 0 = east, counter-clockwise positive;
//   - "compass heading" is what receivers report: degrees from true north, clockwise.
#pragma once

#include <cmath>

namespace asv::common
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

constexpr double deg2rad(double deg) {return deg * kPi / 180.0;}
constexpr double rad2deg(double rad) {return rad * 180.0 / kPi;}

/// Wrap to [0, 2*pi).
inline double wrap_2pi(double a)
{
  a = std::fmod(a, kTwoPi);
  if (a < 0.0) {
    a += kTwoPi;
  }
  // fmod of a tiny negative number plus 2*pi rounds to exactly 2*pi.
  if (a >= kTwoPi) {
    a = 0.0;
  }
  return a;
}

/// Wrap to [-pi, pi).
inline double wrap_pi(double a) {return wrap_2pi(a + kPi) - kPi;}

/// Shortest signed rotation from b to a, in [-pi, pi).
inline double angle_diff(double a, double b) {return wrap_pi(a - b);}

/// Compass heading (deg from true north, clockwise) -> ENU yaw (rad), in [-pi, pi).
inline double compass_deg_to_enu_yaw(double heading_deg)
{
  return wrap_pi(deg2rad(90.0 - heading_deg));
}

/// ENU yaw (rad) -> compass heading (deg from true north, clockwise), in [0, 360).
inline double enu_yaw_to_compass_deg(double yaw)
{
  return rad2deg(wrap_2pi(deg2rad(90.0) - yaw));
}

}  // namespace asv::common
