#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "vn200_driver/clock_sync.hpp"

using namespace vn200;

namespace
{
struct Link
{
  std::mt19937 rng{99};
  std::exponential_distribution<double> queue{1.0 / 0.0008};   // mean 0.8 ms
  std::uniform_real_distribution<double> unit{0.0, 1.0};
  double floor_s = 0.0012;
  double skew = 25e-6;
  int64_t host_origin = 1'790'000'000'000'000'000LL;

  int64_t trueHost(uint64_t device_ns) const
  {
    return host_origin + static_cast<int64_t>(double(device_ns) * (1.0 + skew));
  }

  int64_t rx(uint64_t device_ns)
  {
    double lat = floor_s + queue(rng);
    if (unit(rng) < 0.05) {
      lat += 0.016 * unit(rng);  // USB latency-timer batching spikes
    }
    return trueHost(device_ns) + static_cast<int64_t>(lat * 1e9);
  }
};
}  // namespace

TEST(ClockSync, RecoversOffsetAndSkewUnderHeavyJitter)
{
  Link link;
  ClockSync sync;
  const uint64_t start = 3'000'000'000ULL;
  double worst = 0.0, sum = 0.0, naive_sum = 0.0;
  int n = 0;
  for (int k = 0; k < 200 * 60; ++k) {
    const uint64_t dev = start + uint64_t(k) * 5'000'000ULL;
    const int64_t rx = link.rx(dev);
    sync.update(dev, rx);
    if (k > 200 * 20) {
      const double err = double(sync.toHost(dev) - link.trueHost(dev)) * 1e-9 - link.floor_s;
      worst = std::max(worst, std::abs(err));
      sum += std::abs(err);
      naive_sum += std::abs(double(rx - link.trueHost(dev)) * 1e-9 - link.floor_s);
      ++n;
    }
  }
  EXPECT_LT(worst, 150e-6);         // never more than 0.15 ms off
  EXPECT_LT(sum / n, 40e-6);        // typically a few tens of microseconds
  EXPECT_GT(naive_sum / n, 1e-3);   // receive-time stamping would be ~1-2 ms off on average
  // host = device * (1 + 25 ppm): the device clock is 25 ppm slow.
  EXPECT_NEAR(sync.deviceClockErrorPpm(), -25.0, 3.0);
  EXPECT_EQ(sync.resets(), 0u);
}

TEST(ClockSync, DeviceRestartResets)
{
  Link link;
  ClockSync sync;
  for (int k = 0; k < 2000; ++k) {
    const uint64_t dev = 5'000'000'000ULL + uint64_t(k) * 5'000'000ULL;
    sync.update(dev, link.rx(dev));
  }
  // VN-200 rebooted: its clock restarts near zero while host time keeps going.
  link.host_origin += 15'000'000'000LL;
  for (int k = 0; k < 4000; ++k) {
    const uint64_t dev = 100'000'000ULL + uint64_t(k) * 5'000'000ULL;
    sync.update(dev, link.rx(dev));
  }
  EXPECT_EQ(sync.resets(), 1u);
  const uint64_t dev = 100'000'000ULL + 3999ULL * 5'000'000ULL;
  const double err = double(sync.toHost(dev) - link.trueHost(dev)) * 1e-9 - link.floor_s;
  EXPECT_LT(std::abs(err), 200e-6);
}

TEST(ClockSync, HostClockStepBackwardsResetsQuickly)
{
  Link link;
  ClockSync sync;
  uint64_t dev = 1'000'000'000ULL;
  for (int k = 0; k < 4000; ++k, dev += 5'000'000ULL) {
    sync.update(dev, link.rx(dev));
  }
  link.host_origin -= 1'000'000'000LL;  // chrony stepped the clock back one second
  for (int k = 0; k < 4000; ++k, dev += 5'000'000ULL) {
    sync.update(dev, link.rx(dev));
  }
  EXPECT_EQ(sync.resets(), 1u);
  const double err = double(sync.toHost(dev) - link.trueHost(dev)) * 1e-9 - link.floor_s;
  EXPECT_LT(std::abs(err), 200e-6);
}

TEST(ClockSync, HostClockStepForwardResetsAfterSustainedGap)
{
  Link link;
  ClockSync sync;
  uint64_t dev = 1'000'000'000ULL;
  for (int k = 0; k < 4000; ++k, dev += 5'000'000ULL) {
    sync.update(dev, link.rx(dev));
  }
  link.host_origin += 2'000'000'000LL;
  for (int k = 0; k < 4000; ++k, dev += 5'000'000ULL) {
    sync.update(dev, link.rx(dev));
  }
  EXPECT_EQ(sync.resets(), 1u);
  const double err = double(sync.toHost(dev) - link.trueHost(dev)) * 1e-9 - link.floor_s;
  EXPECT_LT(std::abs(err), 300e-6);
}

TEST(ClockSync, ReadyAfterFewSamples)
{
  ClockSync sync;
  EXPECT_FALSE(sync.ready());
  for (int k = 0; k < 10; ++k) {
    sync.update(uint64_t(k) * 5'000'000ULL, 1'000'000'000LL + k * 5'000'000LL);
  }
  EXPECT_TRUE(sync.ready());
}
