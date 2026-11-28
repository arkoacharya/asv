#include "vn200_driver/decoder.hpp"

#include <cstring>

#include "vn200_driver/protocol.hpp"

static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
  "VN-200 binary payloads are little-endian; this decoder assumes a little-endian host");

namespace vn200
{
namespace
{
class Cursor
{
public:
  Cursor(const uint8_t * p, std::size_t n)
  : p_(p), end_(p + n) {}

  template<typename T>
  T get()
  {
    T v;
    std::memcpy(&v, p_, sizeof(T));
    p_ += sizeof(T);
    return v;
  }

  Vec3f vec3f() {return {get<float>(), get<float>(), get<float>()};}
  Vec3d vec3d() {return {get<double>(), get<double>(), get<double>()};}
  void skip(std::size_t n) {p_ += n;}
  std::size_t remaining() const {return static_cast<std::size_t>(end_ - p_);}

private:
  const uint8_t * p_;
  const uint8_t * end_;
};

void decodeCommon(Cursor & c, unsigned bit, Measurement & m)
{
  using namespace common_field;
  switch (1u << bit) {
    case kTimeStartup: m.time_startup_ns = c.get<uint64_t>(); break;
    case kTimeGps: m.time_gps_ns = c.get<uint64_t>(); break;
    case kYawPitchRoll: m.ypr_deg = c.vec3f(); break;
    case kQuaternion: m.quaternion = {c.get<float>(), c.get<float>(), c.get<float>(), c.get<float>()}; break;
    case kAngularRate: m.angular_rate = c.vec3f(); break;
    case kPosition: m.ins_lla = c.vec3d(); break;
    case kVelocity: m.ins_vel_ned = c.vec3f(); break;
    case kAccel: m.accel = c.vec3f(); break;
    case common_field::kImu: m.uncomp_accel = c.vec3f(); m.uncomp_gyro = c.vec3f(); break;
    case kMagPres:
      m.mag = c.vec3f();
      m.temperature_c = c.get<float>();
      m.pressure_kpa = c.get<float>();
      break;
    case kInsStatus: m.ins_status_raw = c.get<uint16_t>(); break;
    case kSyncInCnt: m.sync_in_count = c.get<uint32_t>(); break;
    case kTimeGpsPps: m.time_gps_pps_ns = c.get<uint64_t>(); break;
    default: c.skip(fieldSize(kCommon, bit)); break;
  }
}

void decodeTime(Cursor & c, unsigned bit, Measurement & m)
{
  using namespace time_field;
  switch (1u << bit) {
    case kTimeStartup: m.time_startup_ns = c.get<uint64_t>(); break;
    case kTimeGps: m.time_gps_ns = c.get<uint64_t>(); break;
    case kGpsTow: m.gps_tow_ns = c.get<uint64_t>(); break;
    case kGpsWeek: m.gps_week = c.get<uint16_t>(); break;
    case kTimeGpsPps: m.time_gps_pps_ns = c.get<uint64_t>(); break;
    case kSyncInCnt: m.sync_in_count = c.get<uint32_t>(); break;
    case kTimeStatus: m.time_status = c.get<uint8_t>(); break;
    default: c.skip(fieldSize(kTime, bit)); break;
  }
}

void decodeImu(Cursor & c, unsigned bit, Measurement & m)
{
  using namespace imu_field;
  switch (1u << bit) {
    case kUncompMag: m.uncomp_mag = c.vec3f(); break;
    case kUncompAccel: m.uncomp_accel = c.vec3f(); break;
    case kUncompGyro: m.uncomp_gyro = c.vec3f(); break;
    case kTemp: m.temperature_c = c.get<float>(); break;
    case kPres: m.pressure_kpa = c.get<float>(); break;
    case kMag: m.mag = c.vec3f(); break;
    case kAccel: m.accel = c.vec3f(); break;
    case kAngularRate: m.angular_rate = c.vec3f(); break;
    default: c.skip(fieldSize(kImu, bit)); break;
  }
}

void decodeGnss(Cursor & c, unsigned bit, GnssSolution & g, std::size_t group)
{
  using namespace gnss_field;
  switch (1u << bit) {
    case kTow: g.tow_ns = c.get<uint64_t>(); break;
    case kWeek: g.week = c.get<uint16_t>(); break;
    case kNumSats: g.num_sats = c.get<uint8_t>(); break;
    case kFix: g.fix = c.get<uint8_t>(); break;
    case kPosLla: g.lla = c.vec3d(); break;
    case kVelNed: g.vel_ned = c.vec3f(); break;
    case kPosU: g.pos_u_ned = c.vec3f(); break;
    case kVelU: g.vel_u = c.get<float>(); break;
    case kTimeInfo:
      g.time_info_status = c.get<uint8_t>();
      g.leap_seconds = c.get<int8_t>();
      break;
    default: c.skip(fieldSize(group, bit)); break;
  }
}

void decodeAttitude(Cursor & c, unsigned bit, Measurement & m)
{
  using namespace attitude_field;
  switch (1u << bit) {
    case kYawPitchRoll: m.ypr_deg = c.vec3f(); break;
    case kQuaternion: m.quaternion = {c.get<float>(), c.get<float>(), c.get<float>(), c.get<float>()}; break;
    case kLinearAccelBody: m.linear_accel_body = c.vec3f(); break;
    case kYprU: m.ypr_u_deg = c.vec3f(); break;
    default: c.skip(fieldSize(kAttitude, bit)); break;
  }
}

void decodeIns(Cursor & c, unsigned bit, Measurement & m)
{
  using namespace ins_field;
  switch (1u << bit) {
    case kInsStatus: m.ins_status_raw = c.get<uint16_t>(); break;
    case kPosLla: m.ins_lla = c.vec3d(); break;
    case kVelBody: m.ins_vel_body = c.vec3f(); break;
    case kVelNed: m.ins_vel_ned = c.vec3f(); break;
    case kPosU: m.ins_pos_u = c.get<float>(); break;
    case kVelU: m.ins_vel_u = c.get<float>(); break;
    default: c.skip(fieldSize(kIns, bit)); break;
  }
}
}  // namespace

InsStatus InsStatus::decode(uint16_t raw)
{
  InsStatus s;
  s.mode = static_cast<InsMode>(raw & 0x0003);
  s.gnss_fix = raw & 0x0004;
  s.time_error = raw & 0x0008;
  s.imu_error = raw & 0x0010;
  s.mag_pres_error = raw & 0x0020;
  s.gnss_error = raw & 0x0040;
  s.gnss_heading_ins = raw & 0x0100;
  s.gnss_compass = raw & 0x0200;
  return s;
}

TimeStatus TimeStatus::decode(uint8_t raw)
{
  TimeStatus s;
  s.tow_valid = raw & 0x01;
  s.date_valid = raw & 0x02;
  s.utc_valid = raw & 0x04;
  return s;
}

std::optional<Measurement> decodeBinary(const uint8_t * frame, std::size_t length)
{
  if (length < 7 || frame[0] != kBinarySync) {
    return std::nullopt;
  }
  Measurement m;
  m.groups = frame[1];
  if (m.groups == 0 || (m.groups & 0x80)) {
    return std::nullopt;
  }
  std::size_t idx = 2;
  std::size_t payload = 0;
  for (std::size_t g = 0; g < kNumGroups; ++g) {
    if (!(m.groups & (1u << g))) {
      continue;
    }
    if (idx + 2 > length) {
      return std::nullopt;
    }
    m.fields[g] = static_cast<uint16_t>(frame[idx] | (frame[idx + 1] << 8));
    idx += 2;
    const auto size = groupPayloadSize(g, m.fields[g]);
    if (!size || m.fields[g] == 0) {
      return std::nullopt;
    }
    payload += *size;
  }
  if (idx + payload + 2 != length) {
    return std::nullopt;
  }
  if (crc16(frame + 1, length - 1) != 0) {
    return std::nullopt;
  }
  m.wire_bytes = length;

  Cursor c(frame + idx, payload);
  for (std::size_t g = 0; g < kNumGroups; ++g) {
    if (!(m.groups & (1u << g))) {
      continue;
    }
    for (unsigned bit = 0; bit < 16; ++bit) {
      if (!(m.fields[g] & (1u << bit))) {
        continue;
      }
      switch (g) {
        case kCommon: decodeCommon(c, bit, m); break;
        case kTime: decodeTime(c, bit, m); break;
        case kImu: decodeImu(c, bit, m); break;
        case kGnss: decodeGnss(c, bit, m.gnss, kGnss); break;
        case kAttitude: decodeAttitude(c, bit, m); break;
        case kIns: decodeIns(c, bit, m); break;
        case kGnss2: decodeGnss(c, bit, m.gnss2, kGnss2); break;
        default: return std::nullopt;
      }
    }
  }
  if (c.remaining() != 0) {
    return std::nullopt;  // size table and decoder disagree: never silently misalign
  }
  return m;
}

}  // namespace vn200
