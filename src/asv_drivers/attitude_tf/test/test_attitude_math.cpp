#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "attitude_tf/attitude_math.hpp"

using namespace asv::attitude;

namespace
{
Eigen::Quaterniond rpyQuat(double roll, double pitch, double yaw)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
}
constexpr double kDeg = M_PI / 180.0;
}  // namespace

TEST(AttitudeMath, AlignedMountPassesRollPitchThrough)
{
  const auto rp = hullRollPitch(rpyQuat(10 * kDeg, -4 * kDeg, 1.3), Eigen::Matrix3d::Identity());
  EXPECT_NEAR(rp.roll, 10 * kDeg, 1e-9);
  EXPECT_NEAR(rp.pitch, -4 * kDeg, 1e-9);
}

TEST(AttitudeMath, HeadingErrorDoesNotLeakIntoRollPitch)
{
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> tilt(-0.3, 0.3), yaw(-M_PI, M_PI);
  for (int i = 0; i < 200; ++i) {
    const double r = tilt(rng), p = tilt(rng);
    const auto a = hullRollPitch(rpyQuat(r, p, yaw(rng)), Eigen::Matrix3d::Identity());
    const auto b = hullRollPitch(rpyQuat(r, p, yaw(rng)), Eigen::Matrix3d::Identity());
    EXPECT_NEAR(a.roll, b.roll, 1e-9);
    EXPECT_NEAR(a.pitch, b.pitch, 1e-9);
  }
}

TEST(AttitudeMath, SensorMountedSidewaysIsCompensated)
{
  // IMU x-axis points to port: the mount is a +90 deg yaw of the IMU frame in base_link.
  const Eigen::Matrix3d mount = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  // Hull rolled 8 deg (starboard down) and pitched 3 deg, heading 0.
  const Eigen::Quaterniond q_enu_base = rpyQuat(8 * kDeg, 3 * kDeg, 0.0);
  const Eigen::Quaterniond q_enu_imu = q_enu_base * Eigen::Quaterniond(mount);
  const auto rp = hullRollPitch(q_enu_imu, mount);
  EXPECT_NEAR(rp.roll, 8 * kDeg, 1e-9);
  EXPECT_NEAR(rp.pitch, 3 * kDeg, 1e-9);
}

TEST(AttitudeMath, FootprintToBaseRebuildsHullTilt)
{
  const RollPitch rp{0.1, -0.05};
  const Eigen::Quaterniond q = footprintToBase(rp);
  // base_footprint carries the yaw; composing them must give back the full attitude.
  const double yaw = 0.7;
  const Eigen::Quaterniond full = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ())) * q;
  EXPECT_TRUE(full.isApprox(rpyQuat(0.1, -0.05, yaw), 1e-12));
}
