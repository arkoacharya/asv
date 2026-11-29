#include <gtest/gtest.h>

#include <cmath>
#include <variant>

#include "frame_builder.hpp"
#include "um982_driver/decoder.hpp"
#include "um982_driver/framer.hpp"

using namespace um982;
using namespace um982::test;

namespace
{
// Real frames captured from a Unicore UM98x receiver (same NebulasIV firmware family as the
// UM982), taken from the test data of the BSD-3-licensed pyunigps project
// (github.com/semuconsulting/pyunigps, tests/pygpsdata_um981.log). They pin the CRC, header
// layout, BESTNAV/RECTIME field offsets and the binary time-status value (160 = FINE) to the
// real receiver rather than to our reading of the manual.
const char * kRealBestNav =
  "aa44b5594608780000a06509e85b80040000000000120d0000000000100000005904ac65aeb94a40ebfaca0027ec01c0"
  "0000627c14294240ecb54e423d000000c0d327407273f63fa36b3140300000000000000000000000191515000112115100"
  "000000080000000000000000000000b24f3b95dbe5ae3f8b021f8507116840003f69e5331e59bfde02163eb473ee3d9815a5f1";
const char * kRealRecTime =
  "aa44b55966002c0000a06509e85b80040000000000120e0000000000fc1401cb726f2ebfa4c304710653473e00000000"
  "000032c0ea0700000208143ad859000001000000cbc57063";
}  // namespace

TEST(Decoder, RealBestNavFrame)
{
  const auto b = fromHex(kRealBestNav);
  ASSERT_EQ(b.size(), 148u);
  // The framer accepts it (CRC and length) ...
  Framer f;
  f.push(b.data(), b.size(), 0);
  Frame fr;
  ASSERT_TRUE(f.pop(fr));
  // ... and the fields land where the manual says.
  const auto m = decodeBinary(fr.bytes.data(), fr.bytes.size());
  ASSERT_TRUE(m);
  EXPECT_EQ(m->header.message_id, 2118);
  EXPECT_EQ(m->header.time_status, 160);
  EXPECT_EQ(m->header.week, 2405);
  EXPECT_EQ(m->header.ms_of_week, 75521000u);
  EXPECT_EQ(m->header.leap_seconds, 18);
  EXPECT_EQ(m->header.output_delay_ms, 13);
  const auto & n = std::get<BestNav>(m->payload);
  EXPECT_EQ(n.pos_status, 0u);
  EXPECT_EQ(n.pos_type, 16u);
  EXPECT_NEAR(n.latitude_deg, 53.450634678833644, 1e-12);
  EXPECT_NEAR(n.longitude_deg, -2.2403087675041795, 1e-12);
  EXPECT_NEAR(n.height_msl_m, 36.32093767914921, 1e-9);
  EXPECT_NEAR(n.undulation_m, 51.677658f, 1e-4);
  EXPECT_EQ(n.datum_id, 61u);
  EXPECT_NEAR(n.latitude_sigma_m, 2.6223f, 1e-4);
  EXPECT_NEAR(n.longitude_sigma_m, 1.9254f, 1e-4);
  EXPECT_NEAR(n.height_sigma_m, 2.7722f, 1e-4);
  EXPECT_EQ(n.num_sats_tracked, 25);
  EXPECT_EQ(n.num_sats_used, 21);
  EXPECT_EQ(n.vel_status, 0u);
  EXPECT_EQ(n.vel_type, 8u);
  EXPECT_NEAR(n.horizontal_speed_mps, 0.0603474, 1e-6);
  EXPECT_NEAR(n.track_over_ground_deg, 192.532168, 1e-5);
  EXPECT_NEAR(n.vertical_speed_mps, -0.00153308, 1e-7);
  EXPECT_NEAR(n.vertical_speed_sigma_mps, 0.146495f, 1e-5);
  EXPECT_NEAR(n.horizontal_speed_sigma_mps, 0.116432f, 1e-5);
}

TEST(Decoder, RealRecTimeFrame)
{
  const auto b = fromHex(kRealRecTime);
  Framer f;
  f.push(b.data(), b.size(), 0);
  Frame fr;
  ASSERT_TRUE(f.pop(fr));
  const auto m = decodeBinary(fr.bytes.data(), fr.bytes.size());
  ASSERT_TRUE(m);
  const auto & t = std::get<RecTime>(m->payload);
  EXPECT_EQ(t.clock_status, 0u);
  EXPECT_DOUBLE_EQ(t.utc_offset_s, -18.0);
  EXPECT_EQ(t.utc_year, 2026u);
  EXPECT_EQ(t.utc_month, 2);
  EXPECT_EQ(t.utc_day, 8);
  EXPECT_EQ(t.utc_hour, 20);
  EXPECT_EQ(t.utc_minute, 58);
  EXPECT_EQ(t.utc_ms, 23000u);
  EXPECT_EQ(t.utc_status, 1u);
}

TEST(Decoder, RoundTripsEveryMessage)
{
  const auto nav = sampleNav();
  auto b = bestNavFrame(nav);
  auto m = decodeBinary(b.data(), b.size());
  ASSERT_TRUE(m);
  const auto & n = std::get<BestNav>(m->payload);
  EXPECT_DOUBLE_EQ(n.latitude_deg, nav.latitude_deg);
  EXPECT_DOUBLE_EQ(n.track_over_ground_deg, nav.track_over_ground_deg);
  EXPECT_FLOAT_EQ(n.undulation_m, nav.undulation_m);

  const auto hd = sampleHeading(50, 1.234f);
  b = headingFrame(hd);
  m = decodeBinary(b.data(), b.size());
  ASSERT_TRUE(m);
  const auto & h = std::get<UniHeading>(m->payload);
  EXPECT_EQ(h.pos_type, 50u);
  EXPECT_FLOAT_EQ(h.baseline_length_m, 1.234f);
  EXPECT_FLOAT_EQ(h.heading_deg, 30.0f);
  EXPECT_FLOAT_EQ(h.heading_sigma_deg, 0.12f);
  EXPECT_EQ(h.num_sats_used, 25);
}

TEST(Decoder, RejectsWrongLengthAndUnknownIds)
{
  auto b = bestNavFrame(sampleNav());
  EXPECT_FALSE(decodeBinary(b.data(), b.size() - 1));
  std::vector<uint8_t> p(10, 0);
  auto u = binaryFrame(12, p);
  EXPECT_FALSE(decodeBinary(u.data(), u.size()));
}
