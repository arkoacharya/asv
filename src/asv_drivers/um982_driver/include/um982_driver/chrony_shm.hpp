// Hands coarse GNSS time to chrony through its SHM reference clock (the ntpd shared-memory
// protocol), so chrony can number the PPS pulses without gpsd and without internet.
//
// chrony.conf (installed by scripts/setup_um982_time.sh):
//     refclock SHM 0:perm=0666 refid GNSS poll 3 precision 1e-2 offset 0.0 delay 0.2
//     refclock PPS /dev/pps0 lock GNSS refid PPS poll 4 precision 1e-7 prefer
//
// chrony creates the segment (key 0x4e545030 + unit) with the permissions given by perm=;
// this writer only attaches to it. If chrony is not running or not configured, attach()
// fails and the driver just reports time_feed_ok = false.
#pragma once

#include <cstdint>
#include <string>

namespace um982
{

class ChronyShm
{
public:
  explicit ChronyShm(int unit = 0) : unit_(unit) {}
  /// Change the unit (detaches first).
  void setUnit(int unit) {detach(); unit_ = unit;}
  ~ChronyShm();
  ChronyShm(const ChronyShm &) = delete;
  ChronyShm & operator=(const ChronyShm &) = delete;

  /// Attach to chrony's segment. Returns false (with error()) if it does not exist or is not
  /// writable. Cheap to retry.
  bool attach();
  void detach();
  bool attached() const {return shm_ != nullptr;}

  /// One sample: at host (system clock) time host_ns, true UTC time was gnss_ns.
  bool write(int64_t host_ns, int64_t gnss_ns);

  const std::string & error() const {return error_;}
  uint64_t samples() const {return samples_;}

private:
  int unit_;
  void * shm_{nullptr};
  std::string error_;
  uint64_t samples_{0};
};

}  // namespace um982
