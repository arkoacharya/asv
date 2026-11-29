#include <gtest/gtest.h>

#include "um982_driver/device.hpp"

using namespace um982;

TEST(DeviceConfig, OwnedSettings)
{
  DeviceConfig c;
  auto s = ownedSettings(c);
  ASSERT_EQ(s.size(), 2u);
  EXPECT_EQ(s[0], "MODE ROVER UAV");
  EXPECT_EQ(s[1], "CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0");
  c.heading_length_m = 1.234;
  c.heading_length_tolerance_m = 0.03;
  s = ownedSettings(c);
  ASSERT_EQ(s.size(), 3u);
  EXPECT_EQ(s[2], "CONFIG HEADING LENGTH 123 3");  // centimetres, as the receiver wants
  c.heading_length_tolerance_m = 0.001;
  EXPECT_EQ(ownedSettings(c)[2], "CONFIG HEADING LENGTH 123 1");  // never a zero tolerance
  c.rover_mode.reset();
  c.pps.reset();
  EXPECT_EQ(ownedSettings(c).size(), 1u);
}

TEST(DeviceConfig, LinkLoad)
{
  DeviceConfig c;
  c.position_rate_hz = 20;
  c.heading_rate_hz = 20;
  c.time_rate_hz = 1;
  // 20*148 + 20*72 + 72 = 4472 B/s; 115200 baud carries 11520 B/s.
  EXPECT_NEAR(linkLoad(c, 115200), 4472.0 / 11520.0, 1e-9);
  EXPECT_LT(linkLoad(c, 115200), 0.4);
}
