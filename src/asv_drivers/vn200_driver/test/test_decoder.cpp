#include <gtest/gtest.h>

#include "packet_builder.hpp"
#include "vn200_driver/decoder.hpp"
#include "vn200_driver/device.hpp"

using namespace vn200;

TEST(Decoder, FastPacketFields)
{
  const auto p = test::makeFastPacket(
    987654321ULL, 123.5f, -4.25f, 7.75f, {0.1f, -0.2f, 0.3f}, {0.5f, -0.6f, -9.7f}, 0x0106,
    {1.5f, 0.05f, 0.06f});
  const auto m = decodeBinary(p.data(), p.size());
  ASSERT_TRUE(m);
  EXPECT_EQ(m->wire_bytes, 66u);
  EXPECT_EQ(m->time_startup_ns.value(), 987654321ULL);
  EXPECT_FLOAT_EQ((*m->ypr_deg)[0], 123.5f);
  EXPECT_FLOAT_EQ((*m->ypr_deg)[1], -4.25f);
  EXPECT_FLOAT_EQ((*m->ypr_deg)[2], 7.75f);
  EXPECT_FLOAT_EQ((*m->angular_rate)[1], -0.2f);
  EXPECT_FLOAT_EQ((*m->accel)[2], -9.7f);
  EXPECT_FLOAT_EQ((*m->ypr_u_deg)[0], 1.5f);
  const auto s = InsStatus::decode(*m->ins_status_raw);
  EXPECT_EQ(s.mode, InsMode::kTracking);
  EXPECT_TRUE(s.gnss_fix);
  EXPECT_TRUE(s.gnss_heading_ins);
  EXPECT_FALSE(s.imu_error);
  EXPECT_FALSE(m->ins_lla);
}

TEST(Decoder, GnssPacketFields)
{
  const auto outputs = makeStandardOutputs(4, 16, 80, 3);
  test::PacketBuilder b(outputs[2].fields);
  // Time group: TimeStartup, TimeGps, TimeStatus
  b.put<uint64_t>(5'000'000'000ULL).put<uint64_t>(1'443'000'000'123'456'789ULL).put<uint8_t>(0x07);
  // IMU group: Temp, Pres
  b.put(31.5f).put(101.3f);
  // GNSS group: Tow, Week, NumSats, Fix, PosLla, VelNed, PosU, VelU, TimeInfo
  b.put<uint64_t>(345'600'000'000'000ULL).put<uint16_t>(2388).put<uint8_t>(14).put<uint8_t>(3)
  .put3d(23.8103, 90.4125, 12.5).put3f(0.5f, -0.25f, 0.01f).put3f(1.1f, 1.2f, 2.5f)
  .put(0.08f).put<uint8_t>(0x07).put<int8_t>(18);
  const auto p = b.build();
  ASSERT_EQ(p.size(), 101u);
  const auto m = decodeBinary(p.data(), p.size());
  ASSERT_TRUE(m);
  EXPECT_EQ(m->time_gps_ns.value(), 1'443'000'000'123'456'789ULL);
  EXPECT_TRUE(TimeStatus::decode(*m->time_status).date_valid);
  EXPECT_FLOAT_EQ(m->temperature_c.value(), 31.5f);
  EXPECT_EQ(m->gnss.week.value(), 2388);
  EXPECT_EQ(m->gnss.num_sats.value(), 14);
  EXPECT_EQ(m->gnss.fix.value(), 3);
  EXPECT_DOUBLE_EQ((*m->gnss.lla)[1], 90.4125);
  EXPECT_FLOAT_EQ((*m->gnss.pos_u_ned)[2], 2.5f);
  EXPECT_FLOAT_EQ(m->gnss.vel_u.value(), 0.08f);
  EXPECT_EQ(m->gnss.leap_seconds.value(), 18);
}

TEST(Decoder, RejectsTruncatedAndCorrupted)
{
  auto p = test::makeFastPacket(1, 0, 0, 0, {0, 0, 0}, {0, 0, -9.8f}, 2);
  EXPECT_FALSE(decodeBinary(p.data(), p.size() - 1));
  p[30] ^= 0x01;
  EXPECT_FALSE(decodeBinary(p.data(), p.size()));
}

TEST(Decoder, InsModeBits)
{
  EXPECT_EQ(InsStatus::decode(0x0000).mode, InsMode::kNotTracking);
  EXPECT_EQ(InsStatus::decode(0x0001).mode, InsMode::kAligning);
  EXPECT_EQ(InsStatus::decode(0x0003).mode, InsMode::kGnssLost);
  const auto s = InsStatus::decode(0x0070);
  EXPECT_TRUE(s.imu_error);
  EXPECT_TRUE(s.mag_pres_error);
  EXPECT_TRUE(s.gnss_error);
}
