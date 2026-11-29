#include "um982_driver/chrony_shm.hpp"

#include <sys/ipc.h>
#include <sys/shm.h>

#include <cerrno>
#include <cstring>
#include <ctime>

namespace um982
{
namespace
{
// The ntpd SHM layout that chrony reads (refclock_shm.c), mode 1.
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
constexpr key_t kShmKeyBase = 0x4e545030;  // "NTP0"
}  // namespace

ChronyShm::~ChronyShm()
{
  detach();
}

bool ChronyShm::attach()
{
  if (shm_ != nullptr) {
    return true;
  }
  const int id = ::shmget(kShmKeyBase + unit_, sizeof(ShmTime), 0);
  if (id < 0) {
    error_ = std::string("chrony SHM ") + std::to_string(unit_) + " not found (" + std::strerror(errno) +
      "): chrony not running or 'refclock SHM' not configured (scripts/setup_um982_time.sh)";
    return false;
  }
  void * p = ::shmat(id, nullptr, 0);
  if (p == reinterpret_cast<void *>(-1)) {
    error_ = std::string("chrony SHM attach failed (") + std::strerror(errno) +
      "): the refclock SHM line needs 0:perm=0666 (scripts/setup_um982_time.sh)";
    return false;
  }
  shm_ = p;
  error_.clear();
  return true;
}

void ChronyShm::detach()
{
  if (shm_ != nullptr) {
    ::shmdt(shm_);
    shm_ = nullptr;
  }
}

bool ChronyShm::write(int64_t host_ns, int64_t gnss_ns)
{
  if (shm_ == nullptr) {
    return false;
  }
  auto * t = static_cast<ShmTime *>(shm_);
  t->mode = 1;
  t->valid = 0;
  t->count = t->count + 1;
  __sync_synchronize();
  t->clockTimeStampSec = static_cast<time_t>(gnss_ns / 1'000'000'000LL);
  t->clockTimeStampNSec = static_cast<unsigned>(gnss_ns % 1'000'000'000LL);
  t->clockTimeStampUSec = static_cast<int>(t->clockTimeStampNSec / 1000);
  t->receiveTimeStampSec = static_cast<time_t>(host_ns / 1'000'000'000LL);
  t->receiveTimeStampNSec = static_cast<unsigned>(host_ns % 1'000'000'000LL);
  t->receiveTimeStampUSec = static_cast<int>(t->receiveTimeStampNSec / 1000);
  t->leap = 0;
  t->precision = -7;  // ~8 ms: coarse; the PPS gives the precision
  t->nsamples = 3;
  __sync_synchronize();
  t->count = t->count + 1;
  t->valid = 1;
  ++samples_;
  return true;
}

}  // namespace um982
