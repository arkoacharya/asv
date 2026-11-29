#include "um982_driver/decoder.hpp"

#include <cstring>

namespace um982
{
namespace
{
// Explicit little-endian access, independent of the host's byte order.
uint64_t getU(const uint8_t * p, int n)
{
  uint64_t v = 0;
  for (int i = n - 1; i >= 0; --i) {v = (v << 8) | p[i];}
  return v;
}
void putU(uint8_t * p, uint64_t v, int n)
{
  for (int i = 0; i < n; ++i) {p[i] = static_cast<uint8_t>(v >> (8 * i));}
}
uint8_t u8(const uint8_t * p, std::size_t o) {return p[o];}
uint32_t u32(const uint8_t * p, std::size_t o) {return static_cast<uint32_t>(getU(p + o, 4));}
float f32(const uint8_t * p, std::size_t o)
{
  const uint32_t b = u32(p, o);
  float f;
  std::memcpy(&f, &b, 4);
  return f;
}
double f64(const uint8_t * p, std::size_t o)
{
  const uint64_t b = getU(p + o, 8);
  double d;
  std::memcpy(&d, &b, 8);
  return d;
}
std::string chars(const uint8_t * p, std::size_t o, std::size_t n)
{
  std::string s(reinterpret_cast<const char *>(p + o), n);
  const auto z = s.find('\0');
  return z == std::string::npos ? s : s.substr(0, z);
}
void w32(uint8_t * p, std::size_t o, uint32_t v) {putU(p + o, v, 4);}
void wf(uint8_t * p, std::size_t o, float f)
{
  uint32_t b;
  std::memcpy(&b, &f, 4);
  putU(p + o, b, 4);
}
void wd(uint8_t * p, std::size_t o, double d)
{
  uint64_t b;
  std::memcpy(&b, &d, 8);
  putU(p + o, b, 8);
}
void wchars(uint8_t * p, std::size_t o, const std::string & s, std::size_t n)
{
  for (std::size_t i = 0; i < n; ++i) {p[o + i] = i < s.size() ? static_cast<uint8_t>(s[i]) : 0;}
}

BestNav readBestNav(const uint8_t * p)
{
  BestNav m;
  m.pos_status = u32(p, 0);
  m.pos_type = u32(p, 4);
  m.latitude_deg = f64(p, 8);
  m.longitude_deg = f64(p, 16);
  m.height_msl_m = f64(p, 24);
  m.undulation_m = f32(p, 32);
  m.datum_id = u32(p, 36);
  m.latitude_sigma_m = f32(p, 40);
  m.longitude_sigma_m = f32(p, 44);
  m.height_sigma_m = f32(p, 48);
  m.station_id = chars(p, 52, 4);
  m.differential_age_s = f32(p, 56);
  m.solution_age_s = f32(p, 60);
  m.num_sats_tracked = u8(p, 64);
  m.num_sats_used = u8(p, 65);
  // 66..68 reserved
  m.ext_sol_status = u8(p, 69);
  m.gal_bds3_mask = u8(p, 70);
  m.gps_glo_bds2_mask = u8(p, 71);
  m.vel_status = u32(p, 72);
  m.vel_type = u32(p, 76);
  m.velocity_latency_s = f32(p, 80);
  m.velocity_age_s = f32(p, 84);
  m.horizontal_speed_mps = f64(p, 88);
  m.track_over_ground_deg = f64(p, 96);
  m.vertical_speed_mps = f64(p, 104);
  m.vertical_speed_sigma_mps = f32(p, 112);
  m.horizontal_speed_sigma_mps = f32(p, 116);
  return m;
}

UniHeading readUniHeading(const uint8_t * p)
{
  UniHeading m;
  m.sol_status = u32(p, 0);
  m.pos_type = u32(p, 4);
  m.baseline_length_m = f32(p, 8);
  m.heading_deg = f32(p, 12);
  m.pitch_deg = f32(p, 16);
  // 20: reserved float
  m.heading_sigma_deg = f32(p, 24);
  m.pitch_sigma_deg = f32(p, 28);
  m.station_id = chars(p, 32, 4);
  m.num_sats_tracked = u8(p, 36);
  m.num_sats_used = u8(p, 37);
  m.num_obs = u8(p, 38);
  m.num_multi = u8(p, 39);
  // 40: reserved
  m.ext_sol_status = u8(p, 41);
  m.gal_bds3_mask = u8(p, 42);
  m.gps_glo_bds2_mask = u8(p, 43);
  return m;
}

RecTime readRecTime(const uint8_t * p)
{
  RecTime m;
  m.clock_status = u32(p, 0);
  m.clock_offset_s = f64(p, 4);
  m.clock_offset_sigma_s = f64(p, 12);
  m.utc_offset_s = f64(p, 20);
  m.utc_year = u32(p, 28);
  m.utc_month = u8(p, 32);
  m.utc_day = u8(p, 33);
  m.utc_hour = u8(p, 34);
  m.utc_minute = u8(p, 35);
  m.utc_ms = u32(p, 36);
  m.utc_status = u32(p, 40);
  return m;
}
}  // namespace

std::optional<Message> decodeBinary(const uint8_t * frame, std::size_t length)
{
  if (length < kHeaderSize + kCrcSize) {
    return std::nullopt;
  }
  Message msg;
  msg.header = parseHeader(frame);
  const auto expected = expectedPayloadSize(msg.header.message_id);
  if (!expected || msg.header.message_length != *expected ||
    length != kHeaderSize + *expected + kCrcSize)
  {
    return std::nullopt;
  }
  const uint8_t * p = frame + kHeaderSize;
  switch (static_cast<MessageId>(msg.header.message_id)) {
    case MessageId::kBestNav: msg.payload = readBestNav(p); return msg;
    case MessageId::kUniHeading: msg.payload = readUniHeading(p); return msg;
    case MessageId::kRecTime: msg.payload = readRecTime(p); return msg;
    default: return std::nullopt;
  }
}

void putBestNav(const BestNav & m, uint8_t * p)
{
  std::memset(p, 0, 120);
  w32(p, 0, m.pos_status);
  w32(p, 4, m.pos_type);
  wd(p, 8, m.latitude_deg);
  wd(p, 16, m.longitude_deg);
  wd(p, 24, m.height_msl_m);
  wf(p, 32, m.undulation_m);
  w32(p, 36, m.datum_id);
  wf(p, 40, m.latitude_sigma_m);
  wf(p, 44, m.longitude_sigma_m);
  wf(p, 48, m.height_sigma_m);
  wchars(p, 52, m.station_id, 4);
  wf(p, 56, m.differential_age_s);
  wf(p, 60, m.solution_age_s);
  p[64] = m.num_sats_tracked;
  p[65] = m.num_sats_used;
  p[69] = m.ext_sol_status;
  p[70] = m.gal_bds3_mask;
  p[71] = m.gps_glo_bds2_mask;
  w32(p, 72, m.vel_status);
  w32(p, 76, m.vel_type);
  wf(p, 80, m.velocity_latency_s);
  wf(p, 84, m.velocity_age_s);
  wd(p, 88, m.horizontal_speed_mps);
  wd(p, 96, m.track_over_ground_deg);
  wd(p, 104, m.vertical_speed_mps);
  wf(p, 112, m.vertical_speed_sigma_mps);
  wf(p, 116, m.horizontal_speed_sigma_mps);
}

void putUniHeading(const UniHeading & m, uint8_t * p)
{
  std::memset(p, 0, 44);
  w32(p, 0, m.sol_status);
  w32(p, 4, m.pos_type);
  wf(p, 8, m.baseline_length_m);
  wf(p, 12, m.heading_deg);
  wf(p, 16, m.pitch_deg);
  wf(p, 24, m.heading_sigma_deg);
  wf(p, 28, m.pitch_sigma_deg);
  wchars(p, 32, m.station_id, 4);
  p[36] = m.num_sats_tracked;
  p[37] = m.num_sats_used;
  p[38] = m.num_obs;
  p[39] = m.num_multi;
  p[41] = m.ext_sol_status;
  p[42] = m.gal_bds3_mask;
  p[43] = m.gps_glo_bds2_mask;
}

void putRecTime(const RecTime & m, uint8_t * p)
{
  std::memset(p, 0, 44);
  w32(p, 0, m.clock_status);
  wd(p, 4, m.clock_offset_s);
  wd(p, 12, m.clock_offset_sigma_s);
  wd(p, 20, m.utc_offset_s);
  w32(p, 28, m.utc_year);
  p[32] = m.utc_month;
  p[33] = m.utc_day;
  p[34] = m.utc_hour;
  p[35] = m.utc_minute;
  w32(p, 36, m.utc_ms);
  w32(p, 40, m.utc_status);
}

}  // namespace um982
