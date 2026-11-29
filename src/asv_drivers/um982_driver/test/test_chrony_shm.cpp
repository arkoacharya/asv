#include <gtest/gtest.h>

#include <sys/ipc.h>
#include <sys/shm.h>

#include <cstring>
#include <ctime>

#include "um982_driver/chrony_shm.hpp"

namespace
{
// Same layout chrony reads (ntpd SHM, refclock_shm.c).
struct ShmTime
{
  int mode;
  volatile int count;
  time_t clockTimeStampSec;
  int clockTimeStampUSec;
  time_t receiveTimeStampSec;
  int receiveTimeStampUSec;
  int leap;
  int precision;
  int nsamples;
  volatile int valid;
  unsigned clockTimeStampNSec;
  unsigned receiveTimeStampNSec;
  int dummy[8];
};
constexpr int kUnit = 7;   // unlikely to collide with a real chrony on the test machine
}  // namespace

TEST(ChronyShm, NoSegmentMeansNoFeedAndAClearError)
{
  um982::ChronyShm shm(kUnit + 1);
  EXPECT_FALSE(shm.attach());
  EXPECT_NE(shm.error().find("not found"), std::string::npos);
  EXPECT_FALSE(shm.write(1, 2));
}

TEST(ChronyShm, WritesWhatChronyReads)
{
  // Play chrony: create the segment the way 'refclock SHM 7:perm=0666' does.
  const int id = ::shmget(0x4e545030 + kUnit, sizeof(ShmTime), IPC_CREAT | 0666);
  if (id < 0) {
    GTEST_SKIP() << "System V shared memory not available here";
  }
  auto * seg = static_cast<ShmTime *>(::shmat(id, nullptr, 0));
  ASSERT_NE(seg, reinterpret_cast<ShmTime *>(-1));
  std::memset(seg, 0, sizeof(ShmTime));

  um982::ChronyShm shm(kUnit);
  ASSERT_TRUE(shm.attach()) << shm.error();
  const int64_t gnss = 1'770'584'303'000'000'000LL;        // 2026-02-08T20:58:23Z exactly
  const int64_t host = gnss + 1'234'567;                   // host 1.234567 ms ahead
  ASSERT_TRUE(shm.write(host, gnss));
  EXPECT_EQ(seg->mode, 1);
  EXPECT_EQ(seg->valid, 1);
  EXPECT_EQ(seg->count % 2, 0);                            // even: write complete
  EXPECT_EQ(seg->clockTimeStampSec, 1'770'584'303);
  EXPECT_EQ(seg->clockTimeStampNSec, 0u);
  EXPECT_EQ(seg->receiveTimeStampSec, 1'770'584'303);
  EXPECT_EQ(seg->receiveTimeStampNSec, 1'234'567u);
  EXPECT_EQ(seg->receiveTimeStampUSec, 1234);
  EXPECT_EQ(seg->leap, 0);
  EXPECT_EQ(shm.samples(), 1u);

  shm.detach();
  ::shmdt(seg);
  ::shmctl(id, IPC_RMID, nullptr);
}
