// Unit tests for the asv_common headers. The Python tests in this folder check the same
// values, so the C++ and Python sides cannot drift apart.
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <thread>
#include <vector>

#include "asv_common/angles.hpp"
#include "asv_common/geo.hpp"
#include "asv_common/stream_cache.hpp"

using asv::common::Geodetic;
using asv::common::kPi;
using asv::common::LocalTangentPlane;
using asv::common::StreamCache;

TEST(Angles, WrapPiRange)
{
  for (double a = -20.0; a <= 20.0; a += 0.01) {
    const double w = asv::common::wrap_pi(a);
    EXPECT_GE(w, -kPi);
    EXPECT_LT(w, kPi);
    EXPECT_NEAR(std::sin(w), std::sin(a), 1e-12);
    EXPECT_NEAR(std::cos(w), std::cos(a), 1e-12);
  }
  EXPECT_DOUBLE_EQ(asv::common::wrap_pi(kPi), -kPi);
  EXPECT_LT(asv::common::wrap_2pi(-1e-17), 2.0 * kPi);
}

TEST(Angles, DiffIsShortestRotation)
{
  EXPECT_NEAR(asv::common::angle_diff(asv::common::deg2rad(179.0),
    asv::common::deg2rad(-179.0)), asv::common::deg2rad(-2.0), 1e-12);
  EXPECT_NEAR(asv::common::angle_diff(asv::common::deg2rad(-179.0),
    asv::common::deg2rad(179.0)), asv::common::deg2rad(2.0), 1e-12);
}

TEST(Angles, CompassToEnu)
{
  // north, east, south, west
  EXPECT_NEAR(asv::common::compass_deg_to_enu_yaw(0.0), kPi / 2.0, 1e-12);
  EXPECT_NEAR(asv::common::compass_deg_to_enu_yaw(90.0), 0.0, 1e-12);
  EXPECT_NEAR(std::abs(asv::common::compass_deg_to_enu_yaw(270.0)), kPi, 1e-12);
  EXPECT_NEAR(asv::common::compass_deg_to_enu_yaw(180.0), -kPi / 2.0, 1e-12);
  for (double h = 0.0; h < 360.0; h += 7.3) {
    const double back = asv::common::enu_yaw_to_compass_deg(asv::common::compass_deg_to_enu_yaw(h));
    EXPECT_NEAR(back, h, 1e-9);
  }
}

TEST(Geo, EcefKnownPoints)
{
  const auto eq = asv::common::geodetic_to_ecef({0.0, 0.0, 0.0});
  EXPECT_NEAR(eq.x, 6378137.0, 1e-6);
  EXPECT_NEAR(eq.y, 0.0, 1e-6);
  EXPECT_NEAR(eq.z, 0.0, 1e-6);
  const auto pole = asv::common::geodetic_to_ecef({90.0, 0.0, 0.0});
  EXPECT_NEAR(pole.z, 6356752.314245, 1e-5);  // semi-minor axis b = a (1 - f)
  EXPECT_NEAR(std::hypot(pole.x, pole.y), 0.0, 1e-6);
}

TEST(Geo, EcefRoundTrip)
{
  const std::vector<Geodetic> pts = {
    {27.37, -82.45, -25.0}, {-33.9, 151.2, 40.0}, {0.0, 0.0, 0.0}, {89.999, 10.0, 5.0},
    {-60.0, -179.9, 1000.0}};
  for (const auto & g : pts) {
    const auto back = asv::common::ecef_to_geodetic(asv::common::geodetic_to_ecef(g));
    EXPECT_NEAR(back.lat_deg, g.lat_deg, 1e-9);
    EXPECT_NEAR(back.lon_deg, g.lon_deg, 1e-9);
    EXPECT_NEAR(back.alt_m, g.alt_m, 1e-4);
  }
}

TEST(Geo, TangentPlaneSmallOffsetsAtEquator)
{
  const LocalTangentPlane ltp({0.0, 0.0, 0.0});
  const double a = asv::common::wgs84::kA;
  const double e2 = asv::common::wgs84::kE2;
  const double dlat = 1e-5;  // deg
  // Meridional radius at the equator: a (1 - e2); prime vertical radius: a.
  const auto n = ltp.to_enu({dlat, 0.0, 0.0});
  EXPECT_NEAR(n.y, a * (1.0 - e2) * asv::common::deg2rad(dlat), 1e-6);
  EXPECT_NEAR(n.x, 0.0, 1e-9);
  const auto e = ltp.to_enu({0.0, dlat, 0.0});
  EXPECT_NEAR(e.x, a * asv::common::deg2rad(dlat), 1e-6);
  EXPECT_NEAR(e.y, 0.0, 1e-9);
  const auto u = ltp.to_enu({0.0, 0.0, 3.0});
  EXPECT_NEAR(u.z, 3.0, 1e-9);
}

TEST(Geo, TangentPlaneRoundTripOverACourse)
{
  const LocalTangentPlane ltp({27.3735, -82.4502, -24.0});
  for (double east = -600.0; east <= 600.0; east += 150.0) {
    for (double north = -600.0; north <= 600.0; north += 150.0) {
      const auto g = ltp.to_geodetic({east, north, 0.5});
      const auto enu = ltp.to_enu(g);
      EXPECT_NEAR(enu.x, east, 1e-6);
      EXPECT_NEAR(enu.y, north, 1e-6);
      EXPECT_NEAR(enu.z, 0.5, 1e-6);
    }
  }
  EXPECT_NEAR(ltp.to_enu(ltp.datum()).x, 0.0, 1e-9);
}

TEST(Geo, RejectsBadDatum)
{
  EXPECT_THROW(LocalTangentPlane({91.0, 0.0, 0.0}), std::invalid_argument);
  EXPECT_THROW(LocalTangentPlane({NAN, 0.0, 0.0}), std::invalid_argument);
}

TEST(StreamCache, FreshAndStale)
{
  StreamCache<double> c(100);  // 100 ns max age, 50 ms future tolerance
  EXPECT_FALSE(c.fresh(0).has_value());
  EXPECT_FALSE(c.age_ns(0).has_value());
  EXPECT_TRUE(c.put(1.5, 1000));
  ASSERT_TRUE(c.fresh(1050).has_value());
  EXPECT_DOUBLE_EQ(*c.fresh(1100), 1.5);
  EXPECT_FALSE(c.fresh(1101).has_value());
  EXPECT_EQ(*c.age_ns(1101), 101);
  EXPECT_EQ(c.stats().stale_reads, 1u);
  ASSERT_TRUE(c.latest().has_value());
  EXPECT_EQ(c.latest()->stamp_ns, 1000);
}

TEST(StreamCache, LatestWinsByStamp)
{
  StreamCache<std::string> c(1'000'000'000);
  EXPECT_TRUE(c.put("b", 2000));
  EXPECT_FALSE(c.put("a", 1000));  // late message
  EXPECT_TRUE(c.put("c", 2000));   // equal stamp replaces
  EXPECT_EQ(*c.fresh(2500), "c");
  EXPECT_EQ(c.stats().accepted, 2u);
  EXPECT_EQ(c.stats().out_of_order, 1u);
}

TEST(StreamCache, FutureStampIsNotFresh)
{
  StreamCache<int> c(1'000'000'000, 10);
  c.put(7, 1000);
  EXPECT_TRUE(c.fresh(995).has_value());   // 5 ns in the future: tolerated
  EXPECT_FALSE(c.fresh(980).has_value());  // 20 ns in the future: clock fault
  c.clear();
  EXPECT_FALSE(c.latest().has_value());
}

TEST(StreamCache, RejectsBadConfig)
{
  EXPECT_THROW(StreamCache<int>(0), std::invalid_argument);
  EXPECT_THROW(StreamCache<int>(10, -1), std::invalid_argument);
}

TEST(StreamCache, ConcurrentWritersKeepNewest)
{
  StreamCache<int64_t> c(1'000'000'000'000);
  std::vector<std::thread> threads;
  for (int t = 0; t < 4; ++t) {
    threads.emplace_back([&c, t]() {
        for (int64_t i = 0; i < 2000; ++i) {
          const int64_t stamp = i * 4 + t;
          c.put(stamp, stamp);
        }
      });
  }
  for (auto & th : threads) {
    th.join();
  }
  EXPECT_EQ(c.latest()->stamp_ns, 1999 * 4 + 3);
  const auto s = c.stats();
  EXPECT_EQ(s.accepted + s.out_of_order, 8000u);
}
