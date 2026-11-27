#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "vn200_driver/frames.hpp"

using namespace vn200;
using namespace vn200::frames;

namespace
{
constexpr double kTol = 1e-6;

Rpy rosRpy(float yaw, float pitch, float roll)
{
  return rpyFromRotation(enuFluFromYprDeg({yaw, pitch, roll}).toRotationMatrix());
}

double deg(double rad) {return rad / kDegToRad;}
}  // namespace

TEST(Frames, FacingNorthIsEnuYawNinety)
{
  const Rpy r = rosRpy(0, 0, 0);
  EXPECT_NEAR(deg(r.yaw), 90.0, kTol);
  EXPECT_NEAR(r.roll, 0.0, kTol);
  EXPECT_NEAR(r.pitch, 0.0, kTol);
}

TEST(Frames, FacingEastIsEnuYawZero)
{
  EXPECT_NEAR(deg(rosRpy(90, 0, 0).yaw), 0.0, kTol);
  EXPECT_NEAR(deg(rosRpy(180, 0, 0).yaw), -90.0, kTol);
}

TEST(Frames, RightSideDownIsPositiveRollInBothConventions)
{
  EXPECT_NEAR(deg(rosRpy(0, 0, 10).roll), 10.0, 1e-4);
}

TEST(Frames, NoseUpIsPositiveVectorNavPitchButNegativeRosPitch)
{
  EXPECT_NEAR(deg(rosRpy(0, 5, 0).pitch), -5.0, 1e-4);
}

TEST(Frames, GeneralMappingHoldsForRandomAttitudes)
{
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> yaw(-180, 180), tilt(-60, 60);
  for (int i = 0; i < 1000; ++i) {
    const float y = yaw(rng), p = tilt(rng), r = tilt(rng);
    const Rpy out = rosRpy(y, p, r);
    EXPECT_NEAR(deg(out.roll), r, 1e-3);
    EXPECT_NEAR(deg(out.pitch), -p, 1e-3);
    EXPECT_NEAR(deg(wrapPi(out.yaw - (M_PI / 2 - y * kDegToRad))), 0.0, 1e-3);
  }
}

TEST(Frames, RollAndPitchDoNotDependOnYaw)
{
  for (float y : {-170.f, -30.f, 0.f, 45.f, 120.f}) {
    const Rpy out = rosRpy(y, 7.0f, -12.0f);
    EXPECT_NEAR(deg(out.roll), -12.0, 1e-3);
    EXPECT_NEAR(deg(out.pitch), -7.0, 1e-3);
  }
}

TEST(Frames, VectorConversions)
{
  const Eigen::Vector3d v(1, 2, 3);
  EXPECT_TRUE(frdToFlu(v).isApprox(Eigen::Vector3d(1, -2, -3)));
  EXPECT_TRUE(nedToEnu(v).isApprox(Eigen::Vector3d(2, 1, -3)));
}

TEST(Frames, StaticAccelerometerAgreesWithOrientationForAnyAttitude)
{
  // A VectorNav at rest reads specific force f_frd = R_frd_ned * (0, 0, -g). After our
  // conversions it must equal what the published orientation implies. This single check
  // ties the quaternion, the vector conversion and the accelerometer sign together.
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> yaw(-M_PI, M_PI), tilt(-1.0, 1.0);
  for (int i = 0; i < 500; ++i) {
    const double y = yaw(rng), p = tilt(rng), r = tilt(rng);
    const Eigen::Matrix3d r_ned_frd = nedFrdFromYpr(y, p, r);
    const Eigen::Vector3d f_frd = r_ned_frd.transpose() * Eigen::Vector3d(0, 0, -kStandardGravity);
    const Eigen::Vector3d f_flu = frdToFlu(f_frd);
    const Eigen::Quaterniond q = enuFluFromYprDeg(
      {float(y / kDegToRad), float(p / kDegToRad), float(r / kDegToRad)});
    EXPECT_LT((restSpecificForceFlu(q) - f_flu).norm(), 1e-4);
  }
  // Level: +g on z, as REP-145 requires.
  const Eigen::Vector3d level = frdToFlu(Eigen::Vector3d(0, 0, -kStandardGravity));
  EXPECT_NEAR(level.z(), kStandardGravity, kTol);
}

TEST(Frames, AngularRateAboutVerticalHasOppositeSign)
{
  // Turning right (clockwise seen from above) is +r about the down axis in FRD and must be a
  // negative yaw rate about the up axis in FLU.
  EXPECT_LT(frdToFlu(Eigen::Vector3d(0, 0, 0.5)).z(), 0.0);
}

TEST(Frames, CovarianceOrderAndFloor)
{
  const auto c = orientationCovariance({2.0f, 0.0f, 0.5f}, 0.001, std::nullopt);
  EXPECT_NEAR(c[0], std::pow(0.5 * kDegToRad, 2), 1e-12);   // roll
  EXPECT_NEAR(c[4], 1e-6, 1e-12);                            // pitch floored
  EXPECT_NEAR(c[8], std::pow(2.0 * kDegToRad, 2), 1e-12);   // yaw
  const auto u = orientationCovariance({2.0f, 0.1f, 0.1f}, 0.001, M_PI);
  EXPECT_NEAR(u[8], M_PI * M_PI, 1e-9);
}
