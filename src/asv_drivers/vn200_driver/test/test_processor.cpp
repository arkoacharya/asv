#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "packet_builder.hpp"
#include "vn200_driver/decoder.hpp"
#include "vn200_driver/device.hpp"
#include "vn200_driver/frames.hpp"
#include "vn200_driver/processor.hpp"

using namespace vn200;

namespace
{
constexpr uint32_t kBaud = 921600;
constexpr int64_t kHostOrigin = 1'791'849'600'000'000'000LL;  // 2026-10-13T00:00:00Z

Measurement decode(const std::vector<uint8_t> & p)
{
  auto m = decodeBinary(p.data(), p.size());
  EXPECT_TRUE(m);
  return *m;
}

/// Specific force a VN-200 at rest reads, in FRD, for a given attitude (degrees).
std::array<float, 3> restAccel(double yaw, double pitch, double roll)
{
  const auto r = frames::nedFrdFromYpr(yaw * frames::kDegToRad, pitch * frames::kDegToRad,
      roll * frames::kDegToRad);
  const Eigen::Vector3d f = r.transpose() * Eigen::Vector3d(0, 0, -frames::kStandardGravity);
  return {float(f.x()), float(f.y()), float(f.z())};
}

std::vector<uint8_t> gnssPacket(uint64_t startup_ns, uint64_t time_gps_ns, uint64_t fix_tow_ns, uint16_t week)
{
  const auto outputs = makeStandardOutputs(4, 16, 80, 3);
  test::PacketBuilder b(outputs[2].fields);
  b.put<uint64_t>(startup_ns).put<uint64_t>(time_gps_ns).put<uint8_t>(0x07)
  .put(30.0f).put(101.0f)
  .put<uint64_t>(fix_tow_ns).put<uint16_t>(week).put<uint8_t>(12).put<uint8_t>(3)
  .put3d(23.81, 90.41, 10.0).put3f(1.0f, 2.0f, 0.0f).put3f(1.5f, 2.5f, 3.5f).put(0.1f)
  .put<uint8_t>(0x07).put<int8_t>(18);
  return b.build();
}
/// Output 2 (INS + magnetometer) as the driver configures it.
std::vector<uint8_t> insMagPacket(uint64_t startup_ns, const Eigen::Vector3d & mag_frd,
  const Eigen::Vector3d & uncomp_frd)
{
  const auto outputs = makeStandardOutputs(4, 16, 80, 3);
  test::PacketBuilder b(outputs[1].fields);
  b.put<uint64_t>(startup_ns)                                         // Common: TimeStartup
  .put3f(float(uncomp_frd.x()), float(uncomp_frd.y()), float(uncomp_frd.z()))  // IMU: UncompMag
  .put3f(float(mag_frd.x()), float(mag_frd.y()), float(mag_frd.z()))  // IMU: Mag
  .put<uint16_t>(0x0006).put3d(23.81, 90.41, 4.0).put3f(0.1f, 0.2f, 0.0f)  // INS
  .put(1.5f).put(0.05f);
  return b.build();
}

/// Earth field (gauss, NED, no declination, 30 deg dip) seen by a VN-200 at this attitude.
Eigen::Vector3d earthFieldFrd(double yaw, double pitch, double roll)
{
  const Eigen::Vector3d b_ned(0.43 * std::cos(0.5236), 0.0, 0.43 * std::sin(0.5236));
  return frames::nedFrdFromYpr(yaw * frames::kDegToRad, pitch * frames::kDegToRad,
           roll * frames::kDegToRad).transpose() * b_ned;
}
}  // namespace

TEST(Processor, MagnetometerConvertedToFluWithTiltCompensatedHeading)
{
  Processor proc;
  const double yaw = 30.0, pitch = 3.0, roll = -6.0;
  uint64_t dev = 1'000'000'000ULL;
  for (int k = 0; k < 400; ++k, dev += 5'000'000ULL) {
    const auto p = test::makeFastPacket(dev, float(yaw), float(pitch), float(roll), {0, 0, 0},
        restAccel(yaw, pitch, roll), 0x0006);
    proc.process(decode(p), kHostOrigin + int64_t(dev) + 1'000'000, kBaud);
  }
  const Eigen::Vector3d b = earthFieldFrd(yaw, pitch, roll);
  const Eigen::Vector3d hard_iron(0.02, -0.01, 0.015);
  const uint64_t at = dev - 5'000'000ULL;  // same instant as the last attitude
  const auto m = decode(insMagPacket(at, b, b + hard_iron));
  ASSERT_TRUE(m.mag);
  ASSERT_TRUE(m.uncomp_mag);
  const auto out = proc.process(m, kHostOrigin + int64_t(at) + 1'100'000, kBaud);
  ASSERT_TRUE(out.mag);
  ASSERT_TRUE(out.ins);  // the INS solution in the same packet is still published
  EXPECT_NEAR(out.mag->field_flu_gauss.x(), b.x(), 1e-6);
  EXPECT_NEAR(out.mag->field_flu_gauss.y(), -b.y(), 1e-6);
  EXPECT_NEAR(out.mag->field_flu_gauss.z(), -b.z(), 1e-6);
  ASSERT_TRUE(out.mag->has_uncompensated);
  EXPECT_NEAR(out.mag->uncompensated_flu_gauss.y(), -(b.y() + hard_iron.y()), 1e-6);
  EXPECT_NEAR(out.mag->magnetic_heading_rad / frames::kDegToRad, yaw, 1e-3);
  EXPECT_NEAR(proc.health().mag_norm_ut.value(), 43.0, 1e-3);
  EXPECT_EQ(proc.health().mag_samples, 1u);

  // 0.5 s without attitude: the field is still published, the heading is left undefined.
  const auto late = proc.process(decode(insMagPacket(at + 500'000'000ULL, b, b)),
      kHostOrigin + int64_t(at) + 501'000'000, kBaud);
  ASSERT_TRUE(late.mag);
  EXPECT_TRUE(std::isnan(late.mag->magnetic_heading_rad));
}

TEST(Processor, ImuSamplesAreSyncedConvertedAndMonotonic)
{
  Processor proc;
  std::mt19937 rng(11);
  std::exponential_distribution<double> jitter(1.0 / 0.001);
  int64_t last = 0;
  int outputs = 0;
  for (int k = 0; k < 2000; ++k) {
    const uint64_t dev = 2'000'000'000ULL + uint64_t(k) * 5'000'000ULL;
    const auto p = test::makeFastPacket(dev, 30.0f, 3.0f, -6.0f, {0.0f, 0.0f, 0.2f},
        restAccel(30, 3, -6), 0x0006);
    const int64_t rx = kHostOrigin + int64_t(dev) + 1'500'000 + int64_t(jitter(rng) * 1e9);
    const auto out = proc.process(decode(p), rx, kBaud);
    if (!out.imu) {
      continue;
    }
    ++outputs;
    EXPECT_GT(out.imu->stamp_ns, last);
    last = out.imu->stamp_ns;
    EXPECT_NEAR(out.imu->angular_velocity_flu.z(), -0.2, 1e-6);
    const auto rpy = frames::rpyFromRotation(out.imu->orientation_enu_flu.toRotationMatrix());
    EXPECT_NEAR(rpy.roll / frames::kDegToRad, -6.0, 1e-3);
    EXPECT_NEAR(rpy.pitch / frames::kDegToRad, -3.0, 1e-3);
  }
  EXPECT_GT(outputs, 1980);
  EXPECT_LT(proc.health().gravity_angle_deg, 0.1);
  EXPECT_NEAR(proc.health().accel_norm_mps2, frames::kStandardGravity, 1e-3);
  EXPECT_EQ(proc.health().ins_status->mode, InsMode::kTracking);
}

TEST(Processor, FlippedAccelerometerSignIsCaughtByGravityCheck)
{
  Processor proc;
  for (int k = 0; k < 3000; ++k) {
    const uint64_t dev = uint64_t(k + 1) * 5'000'000ULL;
    auto a = restAccel(0, 0, 0);
    for (auto & v : a) {
      v = -v;  // what a wrong sign convention would look like
    }
    const auto p = test::makeFastPacket(dev, 0, 0, 0, {0, 0, 0}, a, 0x0006);
    proc.process(decode(p), kHostOrigin + int64_t(dev) + 1'000'000, kBaud);
  }
  EXPECT_GT(proc.health().gravity_angle_deg, 170.0);
}

TEST(Processor, GnssFixStampedAtEpochAndDeduplicated)
{
  Processor proc;
  // Warm up the clock with fast packets: device time t maps to host time t + origin + 1 ms.
  for (int k = 0; k < 400; ++k) {
    const uint64_t dev = 1'000'000'000ULL + uint64_t(k) * 5'000'000ULL;
    const auto p = test::makeFastPacket(dev, 0, 0, 0, {0, 0, 0}, restAccel(0, 0, 0), 0x0006);
    proc.process(decode(p), kHostOrigin + int64_t(dev) + 1'000'000, kBaud);
  }
  const uint16_t week = 2440;
  const uint64_t fix_tow = 172'818'000'000'000ULL;
  const uint64_t fix_gps = uint64_t(week) * uint64_t(kNsPerWeek) + fix_tow;
  // Packet produced 70 ms after the fix epoch.
  const uint64_t dev = 3'000'000'000ULL;
  const auto p = gnssPacket(dev, fix_gps + 70'000'000ULL, fix_tow, week);
  const int64_t rx = kHostOrigin + int64_t(dev) + 1'000'000 + 300'000;
  const auto out = proc.process(decode(p), rx, kBaud);
  ASSERT_TRUE(out.gnss);
  EXPECT_TRUE(out.gnss->stamped_at_fix_epoch);
  const int64_t expected = proc.clock().toHost(dev - 70'000'000ULL);
  EXPECT_EQ(out.gnss->stamp_ns, expected);
  EXPECT_NEAR(out.gnss->position_sigma_enu.x(), 2.5, 1e-6);  // east sigma came from index 1
  EXPECT_NEAR(out.gnss->velocity_enu.x(), 2.0, 1e-6);        // east velocity
  EXPECT_NEAR(out.gnss->velocity_enu.y(), 1.0, 1e-6);        // north velocity
  ASSERT_TRUE(out.env);                                       // temperature + pressure
  EXPECT_NEAR(out.env->pressure_pa, 101000.0, 1e-2);
  EXPECT_NEAR(out.env->temperature_c, 30.0, 1e-6);

  // Same fix again 100 ms later: no new sample.
  const auto p2 = gnssPacket(dev + 100'000'000ULL, fix_gps + 170'000'000ULL, fix_tow, week);
  const auto out2 = proc.process(decode(p2), rx + 100'000'000, kBaud);
  EXPECT_FALSE(out2.gnss);

  // Time reference: GPS week 2440, TOW 172818 s is 2026-10-13T00:00:00 UTC (18 leap s).
  ASSERT_TRUE(out.time);
  EXPECT_EQ(out.time->utc_ns, kHostOrigin + 70'000'000LL);
}

TEST(Processor, PacketsWithoutDeviceTimeAreRejected)
{
  Processor proc;
  std::array<uint16_t, kNumGroups> f{};
  f[kCommon] = common_field::kAngularRate | common_field::kAccel;
  test::PacketBuilder b(f);
  b.put3f(0, 0, 0).put3f(0, 0, -9.8f);
  const auto p = b.build();
  const auto out = proc.process(decode(p), kHostOrigin, kBaud);
  EXPECT_FALSE(out.imu);
  EXPECT_EQ(proc.health().dropped_unsynced, 1u);
}
