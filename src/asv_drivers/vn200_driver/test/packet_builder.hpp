// Test helper: assemble a VN-200 binary packet field by field, in wire order.
#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include "vn200_driver/protocol.hpp"

namespace vn200::test
{

class PacketBuilder
{
public:
  explicit PacketBuilder(const std::array<uint16_t, kNumGroups> & fields)
  : fields_(fields) {}

  template<typename T>
  PacketBuilder & put(T value)
  {
    uint8_t raw[sizeof(T)];
    std::memcpy(raw, &value, sizeof(T));
    payload_.insert(payload_.end(), raw, raw + sizeof(T));
    return *this;
  }

  PacketBuilder & put3f(float a, float b, float c) {return put(a).put(b).put(c);}
  PacketBuilder & put3d(double a, double b, double c) {return put(a).put(b).put(c);}

  std::vector<uint8_t> build() const
  {
    std::vector<uint8_t> p;
    p.push_back(kBinarySync);
    uint8_t groups = 0;
    for (std::size_t g = 0; g < kNumGroups; ++g) {
      if (fields_[g]) {
        groups |= static_cast<uint8_t>(1u << g);
      }
    }
    p.push_back(groups);
    for (std::size_t g = 0; g < kNumGroups; ++g) {
      if (fields_[g]) {
        p.push_back(static_cast<uint8_t>(fields_[g] & 0xFF));
        p.push_back(static_cast<uint8_t>(fields_[g] >> 8));
      }
    }
    p.insert(p.end(), payload_.begin(), payload_.end());
    const uint16_t crc = crc16(p.data() + 1, p.size() - 1);
    p.push_back(static_cast<uint8_t>(crc >> 8));  // CRC is big-endian on the wire
    p.push_back(static_cast<uint8_t>(crc & 0xFF));
    return p;
  }

private:
  std::array<uint16_t, kNumGroups> fields_;
  std::vector<uint8_t> payload_;
};

/// A packet laid out like the driver's fast output (binary output 1).
inline std::vector<uint8_t> makeFastPacket(
  uint64_t time_startup_ns, float yaw_deg, float pitch_deg, float roll_deg,
  std::array<float, 3> rate_frd, std::array<float, 3> accel_frd, uint16_t ins_status,
  std::array<float, 3> ypr_u = {2.0f, 0.1f, 0.1f})
{
  std::array<uint16_t, kNumGroups> f{};
  f[kCommon] = common_field::kTimeStartup | common_field::kYawPitchRoll |
    common_field::kAngularRate | common_field::kAccel | common_field::kInsStatus;
  f[kAttitude] = attitude_field::kYprU;
  PacketBuilder b(f);
  b.put(time_startup_ns)
  .put3f(yaw_deg, pitch_deg, roll_deg)
  .put3f(rate_frd[0], rate_frd[1], rate_frd[2])
  .put3f(accel_frd[0], accel_frd[1], accel_frd[2])
  .put(ins_status)
  .put3f(ypr_u[0], ypr_u[1], ypr_u[2]);
  return b.build();
}

}  // namespace vn200::test
