#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "um982_driver/epoch_clock.hpp"

using um982::EpochClock;

namespace
{
constexpr int64_t kMs = 1'000'000;
}

TEST(EpochClock, LowerEnvelopeFindsTheOffsetThroughUsbJitter)
{
  std::mt19937 rng(3);
  std::exponential_distribution<double> jitter(1.0 / 2.0);  // mean 2 ms
  std::bernoulli_distribution spike(0.02);
  EpochClock c;
  const int64_t offset = 37 * kMs;  // host clock 37 ms ahead of GNSS
  for (int i = 0; i < 200; ++i) {
    const int64_t epoch = 1'700'000'000'000'000'000LL + i * 100 * kMs;
    const int64_t fixed = 20 * kMs + 13 * kMs / 10;  // output delay + transfer
    double extra = 0.2 + jitter(rng) + (spike(rng) ? 16.0 : 0.0);
    c.update(epoch + offset + fixed + static_cast<int64_t>(extra * kMs), epoch, fixed);
  }
  ASSERT_TRUE(c.ready());
  // Within the 0.2 ms floor plus the minimum of 100 exponential draws (~0.02 ms).
  EXPECT_NEAR(static_cast<double>(c.hostMinusGnssNs()) / kMs, 37.2, 0.3);
}

TEST(EpochClock, RestartsWhenTheHostClockSteps)
{
  EpochClock c;
  int64_t t = 1'700'000'000'000'000'000LL;
  for (int i = 0; i < 50; ++i, t += 100 * kMs) {
    c.update(t + 500 * kMs, t, 0);  // host 500 ms ahead (chrony not locked yet)
  }
  EXPECT_NEAR(static_cast<double>(c.hostMinusGnssNs()) / kMs, 500.0, 1e-6);
  // chrony steps the clock back by 500 ms: impossible "below the envelope" -> restart.
  for (int i = 0; i < 10; ++i, t += 100 * kMs) {
    c.update(t + 1 * kMs, t, 0);
  }
  EXPECT_EQ(c.resets(), 1u);
  EXPECT_NEAR(static_cast<double>(c.hostMinusGnssNs()) / kMs, 1.0, 1e-6);
  // A forward step needs to persist before it is believed (a single stall is not a step).
  c.update(t + 900 * kMs, t, 0);
  EXPECT_NEAR(static_cast<double>(c.hostMinusGnssNs()) / kMs, 1.0, 1e-6);
  for (int i = 0; i < 30; ++i, t += 100 * kMs) {
    c.update(t + 900 * kMs, t, 0);
  }
  EXPECT_EQ(c.resets(), 2u);
  EXPECT_NEAR(static_cast<double>(c.hostMinusGnssNs()) / kMs, 900.0, 1e-6);
}

TEST(EpochClock, WindowForgetsOldMinima)
{
  EpochClock::Params p;
  p.window_s = 1.0;
  EpochClock c(p);
  int64_t t = 0;
  c.update(t + 2 * kMs, t, 0);   // an early low value
  for (int i = 1; i < 30; ++i) {
    t += 100 * kMs;
    c.update(t + 5 * kMs, t, 0);
  }
  EXPECT_NEAR(static_cast<double>(c.hostMinusGnssNs()) / kMs, 5.0, 1e-6);
}
