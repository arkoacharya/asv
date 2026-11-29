#include <gtest/gtest.h>

#include <cmath>

#include "frame_builder.hpp"
#include "um982_driver/processor.hpp"

using namespace um982;
using namespace um982::test;

namespace
{
constexpr int64_t kMs = 1'000'000;

Message msg(const Payload & p, const HeaderSpec & h = {})
{
  Message m;
  m.header.week = h.week;
  m.header.ms_of_week = h.ms;
  m.header.time_status = h.time_status;
  m.header.leap_seconds = h.leap;
  m.header.output_delay_ms = h.delay_ms;
  m.payload = p;
  return m;
}

Processor::Params withBaseline(double b = 1.0)
{
  Processor::Params p;
  p.baseline_m = b;
  p.baseline_tolerance_m = 0.05;
  return p;
}
}  // namespace

TEST(Processor, GpsTimeToUnix)
{
  // GPS week 2405, 75521 s of week, 18 leap seconds = 2026-02-08 20:58:23 UTC (the real
  // RECTIME frame in test_decoder says exactly this).
  const int64_t ns = gpsToUnixNs(2405, 75521000, 18);
  EXPECT_EQ(ns, (315964800LL + 2405LL * 604800LL + 75521LL - 18LL) * 1'000'000'000LL);
  // 2026-02-08T20:58:23Z = 1770584303
  EXPECT_EQ(ns / 1'000'000'000LL, 1770584303LL);
}

TEST(Processor, HeadingValidOnlyAtNarrowIntWithTheRightBaseline)
{
  const auto p = withBaseline(1.0);
  std::string why;
  EXPECT_TRUE(Processor::headingValid(sampleHeading(50, 1.02f), true, p, why));
  EXPECT_TRUE(why.empty());

  EXPECT_FALSE(Processor::headingValid(sampleHeading(34, 1.0f), true, p, why));   // NARROW_FLOAT
  EXPECT_NE(why.find("NARROW_FLOAT"), std::string::npos);
  EXPECT_FALSE(Processor::headingValid(sampleHeading(48, 1.0f), true, p, why));   // L1_INT
  EXPECT_FALSE(Processor::headingValid(sampleHeading(49, 1.0f), true, p, why));   // WIDE_INT

  EXPECT_FALSE(Processor::headingValid(sampleHeading(50, 1.10f), true, p, why));  // wrong length
  EXPECT_NE(why.find("baseline 1.100"), std::string::npos);

  auto h = sampleHeading(50, 1.0f);
  h.sol_status = 1;
  EXPECT_FALSE(Processor::headingValid(h, true, p, why));
  EXPECT_NE(why.find("INSUFFICIENT_OBS"), std::string::npos);

  h = sampleHeading(50, 1.0f);
  h.heading_sigma_deg = 3.0f;
  EXPECT_FALSE(Processor::headingValid(h, true, p, why));

  EXPECT_FALSE(Processor::headingValid(sampleHeading(50, 1.0f), false, p, why));  // time not FINE
}

TEST(Processor, HeadingNeedsAConfiguredBaselineUnlessToldOtherwise)
{
  Processor::Params p;  // baseline NaN
  std::string why;
  EXPECT_FALSE(Processor::headingValid(sampleHeading(50, 1.0f), true, p, why));
  EXPECT_NE(why.find("not configured"), std::string::npos);
  p.require_baseline = false;
  EXPECT_TRUE(Processor::headingValid(sampleHeading(50, 1.0f), true, p, why));
}

TEST(Processor, HeadingConventions)
{
  Processor proc(withBaseline());
  for (const auto & [compass, enu] : std::vector<std::pair<float, double>>{
      {0.0f, M_PI / 2}, {90.0f, 0.0}, {180.0f, -M_PI / 2}, {270.0f, M_PI}, {30.0f, M_PI / 3}})
  {
    proc.reset();
    auto h = sampleHeading();
    h.heading_deg = compass;
    const auto out = proc.process(msg(h), 100000 * kMs, 0);
    ASSERT_TRUE(out.heading);
    EXPECT_NEAR(out.heading->heading_rad, compass * M_PI / 180.0, 1e-6);
    EXPECT_NEAR(std::remainder(out.heading->yaw_enu_rad - enu, 2 * M_PI), 0.0, 1e-6) << compass;
    EXPECT_GT(out.heading->yaw_enu_rad, -M_PI);
    EXPECT_LE(out.heading->yaw_enu_rad, M_PI);
    EXPECT_TRUE(out.heading->valid);
  }
}

TEST(Processor, FixVelocityAndStamps)
{
  Processor::Params p = withBaseline();
  p.time_source = TimeSource::kGnss;
  Processor proc(p);
  HeaderSpec h;
  const auto nav = sampleNav();
  const int64_t epoch = gpsToUnixNs(h.week, h.ms, 18);
  const auto out = proc.process(msg(nav, h), epoch + 40 * kMs, 13 * kMs);
  ASSERT_TRUE(out.fix);
  EXPECT_EQ(out.fix->stamp_ns, epoch);                      // stamped at the GNSS epoch
  EXPECT_TRUE(out.fix->has_fix);
  EXPECT_NEAR(out.fix->altitude_ellipsoid_m, 10.0 - 55.0, 1e-6);  // MSL + undulation
  EXPECT_NEAR(out.fix->sigma_enu_m[0], 0.7, 1e-6);           // east = longitude sigma
  EXPECT_NEAR(out.fix->sigma_enu_m[1], 0.9, 1e-6);           // north = latitude sigma
  EXPECT_NEAR(out.fix->sigma_enu_m[2], 1.6, 1e-6);
  ASSERT_TRUE(out.velocity);
  EXPECT_TRUE(out.velocity->valid);
  EXPECT_NEAR(out.velocity->velocity_enu_mps[0], 1.0, 1e-9);  // track 90 deg = east
  EXPECT_NEAR(out.velocity->velocity_enu_mps[1], 0.0, 1e-9);
  EXPECT_NEAR(out.velocity->velocity_enu_mps[2], 0.1, 1e-9);
  EXPECT_NEAR(static_cast<double>(out.velocity->stamp_ns - (epoch - 50 * kMs)), 0.0, 1000.0);  // minus the velocity latency (a float)
}

TEST(Processor, DuplicateEpochsDropped)
{
  Processor proc(withBaseline());
  const auto nav = sampleNav();
  HeaderSpec h;
  EXPECT_TRUE(proc.process(msg(nav, h), 1, 0).fix);
  EXPECT_FALSE(proc.process(msg(nav, h), 2, 0).fix);
  h.ms += 100;
  EXPECT_TRUE(proc.process(msg(nav, h), 3, 0).fix);
  EXPECT_EQ(proc.health().duplicates, 1u);
}

TEST(Processor, NoFixWhileTimeIsNotFine)
{
  Processor proc(withBaseline());
  HeaderSpec h;
  h.time_status = 20;
  const auto out = proc.process(msg(sampleNav(), h), 5 * kMs, kMs);
  ASSERT_TRUE(out.fix);
  EXPECT_FALSE(out.fix->has_fix);
  EXPECT_EQ(out.fix->stamp_ns, 4 * kMs);  // arrival minus transfer: there is no epoch to use
  EXPECT_FALSE(proc.health().stamps_at_gnss_epoch);
}

TEST(Processor, WeekOneOrAnUnlistedStatusIsNotGnssTime)
{
  // E-016: before its first fix our unit sent week 1 with a time status outside the table.
  EXPECT_FALSE(timeIsFine(255));
  EXPECT_FALSE(timeIsFine(165));
  EXPECT_TRUE(timeIsFine(160));
  EXPECT_EQ(timeStatusText(255), "?255");
  EXPECT_EQ(timeStatusText(201), "UNKNOWN");  // measured on our unit with ASCII "UNKNOWN"
  EXPECT_FALSE(timeIsFine(201));
  EXPECT_EQ(timeStatusText(160), "FINE");
  for (uint8_t status : {uint8_t{160}, uint8_t{201}, uint8_t{255}}) {
    Processor proc(withBaseline());
    HeaderSpec h;
    h.time_status = status;
    h.week = 1;
    h.ms = 462000;
    for (int i = 0; i < 50; ++i) {
      h.ms += 100;
      const auto out = proc.process(msg(sampleNav(), h), (5 + i * 100) * kMs, kMs);
      ASSERT_TRUE(out.fix);
      EXPECT_FALSE(out.fix->has_fix);
      EXPECT_FALSE(out.time);
    }
    EXPECT_FALSE(proc.health().time_usable);
    EXPECT_TRUE(std::isnan(proc.health().host_minus_gnss_ms));  // the clock never saw it
  }
}

TEST(Processor, AutoStampingFollowsTheHostClock)
{
  Processor proc(withBaseline());
  HeaderSpec h;
  // Host clock 2 s ahead of GNSS (no chrony): stamps are mapped into host time.
  for (int i = 0; i < 20; ++i, h.ms += 100) {
    const int64_t epoch = gpsToUnixNs(h.week, h.ms, 18);
    const auto out = proc.process(msg(sampleNav(), h), epoch + 2000 * kMs + 25 * kMs, 0);
    ASSERT_TRUE(out.fix);
    EXPECT_NEAR(static_cast<double>(out.fix->stamp_ns - epoch) / kMs, 2005.0, 0.001);  // 2000 + (25 - 20 delay)
  }
  EXPECT_FALSE(proc.health().stamps_at_gnss_epoch);
  EXPECT_NEAR(proc.health().host_minus_gnss_ms, 2005.0, 0.001);

  // chrony locks: the host clock steps to GNSS; stamps return to the exact epoch.
  proc.reset();
  for (int i = 0; i < 20; ++i, h.ms += 100) {
    const int64_t epoch = gpsToUnixNs(h.week, h.ms, 18);
    const auto out = proc.process(msg(sampleNav(), h), epoch + 24 * kMs, 0);
    EXPECT_EQ(out.fix->stamp_ns, epoch);
  }
  EXPECT_TRUE(proc.health().stamps_at_gnss_epoch);
}

TEST(Processor, LeapSecondsFromRecTimeWhenValid)
{
  Processor proc(withBaseline());
  HeaderSpec h;
  h.leap = 0;  // header without leap seconds
  RecTime rt;
  rt.utc_offset_s = -18.0;
  rt.utc_status = 2;  // WARNING: default leap seconds
  proc.process(msg(rt, h), 0, 0);
  EXPECT_FALSE(proc.health().leap_valid);
  EXPECT_EQ(proc.health().leap_seconds, 18);  // the default
  rt.utc_status = 1;
  h.ms += 1000;
  proc.process(msg(rt, h), 0, 0);
  EXPECT_TRUE(proc.health().leap_valid);
  EXPECT_EQ(proc.health().leap_seconds, 18);
}

TEST(Processor, TimeSampleOnWholeSeconds)
{
  Processor proc(withBaseline());
  HeaderSpec h;
  h.ms = 100000;
  EXPECT_TRUE(proc.process(msg(sampleNav(), h), 0, 0).time);
  h.ms = 100100;
  EXPECT_FALSE(proc.process(msg(sampleNav(), h), 0, 0).time);
}
