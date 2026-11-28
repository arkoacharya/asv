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

TEST(Frames, MagneticHeadingMatchesVectorNavYawAtAnyTilt)
{
  // Earth field in NED with declination D (east of true north) and dip I: what the VN-200
  // magnetometer reads is that field in its FRD axes. Heading must come out as yaw - D for
  // any attitude a boat can have, using only roll and pitch.
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> yaw_d(-180.0, 180.0), tilt_d(-35.0, 35.0);
  for (const double decl_deg : {0.0, -0.4, 12.5}) {
    const double dip = 30.0 * kDegToRad, decl = decl_deg * kDegToRad;
    const Eigen::Vector3d b_ned(0.43 * std::cos(dip) * std::cos(decl),
      0.43 * std::cos(dip) * std::sin(decl), 0.43 * std::sin(dip));
    for (int i = 0; i < 500; ++i) {
      const double yaw = yaw_d(rng), pitch = tilt_d(rng), roll = tilt_d(rng);
      const Eigen::Matrix3d r = nedFrdFromYpr(yaw * kDegToRad, pitch * kDegToRad, roll * kDegToRad);
      const Eigen::Vector3d b_flu = frdToFlu(r.transpose() * b_ned);
      const Rpy ros = rosRpy(float(yaw), float(pitch), float(roll));
      const double heading = magneticHeadingRad(b_flu, ros.roll, ros.pitch);
      EXPECT_NEAR(deg(wrapPi((heading - (yaw - decl_deg) * kDegToRad))), 0.0, 1e-3)
        << "yaw " << yaw << " pitch " << pitch << " roll " << roll << " decl " << decl_deg;
      // The VN-200's own yaw, published as ENU, converts back to the same compass heading.
      EXPECT_NEAR(deg(wrapPi(compassFromEnuYaw(ros.yaw) - yaw * kDegToRad)), 0.0, 1e-3);
    }
  }
}

TEST(Frames, MagneticHeadingCardinalDirections)
{
  // Level, field pointing north and down. Facing east, north is on the left (+y in FLU).
  EXPECT_NEAR(deg(magneticHeadingRad({0.3, 0.0, -0.3}, 0, 0)), 0.0, kTol);
  EXPECT_NEAR(deg(magneticHeadingRad({0.0, 0.3, -0.3}, 0, 0)), 90.0, kTol);
  EXPECT_NEAR(deg(magneticHeadingRad({0.0, -0.3, -0.3}, 0, 0)), -90.0, kTol);
  EXPECT_NEAR(std::abs(deg(magneticHeadingRad({-0.3, 0.0, -0.3}, 0, 0))), 180.0, kTol);
}

TEST(Frames, MagneticHeadingHoldsAtAnyAttitudeAwayFromGimbalLock)
{
  // Bench handling reaches roll +-180 deg (first real run, 2026-11-29); the formula must not
  // depend on small tilts. Only pitch near +-90 (heading undefined) is excluded.
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> yaw_d(-180.0, 180.0), roll_d(-180.0, 180.0), pitch_d(-80.0, 80.0);
  const double dip = 30.0 * kDegToRad;
  const Eigen::Vector3d b_ned(0.43 * std::cos(dip), 0.0, 0.43 * std::sin(dip));
  for (int i = 0; i < 2000; ++i) {
    const double yaw = yaw_d(rng), pitch = pitch_d(rng), roll = roll_d(rng);
    const Eigen::Matrix3d r = nedFrdFromYpr(yaw * kDegToRad, pitch * kDegToRad, roll * kDegToRad);
    const Eigen::Vector3d b_flu = frdToFlu(r.transpose() * b_ned);
    const Rpy ros = rosRpy(float(yaw), float(pitch), float(roll));
    EXPECT_NEAR(deg(wrapPi(magneticHeadingRad(b_flu, ros.roll, ros.pitch) - yaw * kDegToRad)), 0.0, 1e-2)
      << "yaw " << yaw << " pitch " << pitch << " roll " << roll;
  }
}
