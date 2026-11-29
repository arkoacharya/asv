// Builds UM982 wire frames for the tests: binary logs with header and CRC, $-lines with an
// XOR checksum, #-logs with a CRC32.
#pragma once

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "um982_driver/decoder.hpp"
#include "um982_driver/protocol.hpp"

namespace um982::test
{

struct HeaderSpec
{
  uint16_t week{2400};
  uint32_t ms{100000};
  uint8_t time_status{160};
  uint8_t leap{18};
  uint16_t delay_ms{20};
};

inline std::vector<uint8_t> binaryFrame(uint16_t id, const std::vector<uint8_t> & payload, const HeaderSpec & h = {})
{
  std::vector<uint8_t> f(kHeaderSize, 0);
  f[0] = kSync0; f[1] = kSync1; f[2] = kSync2;
  f[3] = 80;
  f[4] = static_cast<uint8_t>(id); f[5] = static_cast<uint8_t>(id >> 8);
  f[6] = static_cast<uint8_t>(payload.size()); f[7] = static_cast<uint8_t>(payload.size() >> 8);
  f[8] = 0;
  f[9] = h.time_status;
  f[10] = static_cast<uint8_t>(h.week); f[11] = static_cast<uint8_t>(h.week >> 8);
  for (int i = 0; i < 4; ++i) {f[12 + i] = static_cast<uint8_t>(h.ms >> (8 * i));}
  f[21] = h.leap;
  f[22] = static_cast<uint8_t>(h.delay_ms); f[23] = static_cast<uint8_t>(h.delay_ms >> 8);
  f.insert(f.end(), payload.begin(), payload.end());
  const uint32_t c = crc32(f.data(), f.size());
  for (int i = 0; i < 4; ++i) {f.push_back(static_cast<uint8_t>(c >> (8 * i)));}
  return f;
}

inline std::vector<uint8_t> bestNavFrame(const BestNav & m, const HeaderSpec & h = {})
{
  std::vector<uint8_t> p(120);
  putBestNav(m, p.data());
  return binaryFrame(static_cast<uint16_t>(MessageId::kBestNav), p, h);
}

inline std::vector<uint8_t> headingFrame(const UniHeading & m, const HeaderSpec & h = {})
{
  std::vector<uint8_t> p(44);
  putUniHeading(m, p.data());
  return binaryFrame(static_cast<uint16_t>(MessageId::kUniHeading), p, h);
}

inline std::vector<uint8_t> recTimeFrame(const RecTime & m, const HeaderSpec & h = {})
{
  std::vector<uint8_t> p(44);
  putRecTime(m, p.data());
  return binaryFrame(static_cast<uint16_t>(MessageId::kRecTime), p, h);
}

inline std::string dollarLine(const std::string & body)
{
  char cs[8];
  std::snprintf(cs, sizeof(cs), "*%02X", xorChecksum(body));
  return "$" + body + cs + "\r\n";
}

inline std::string hashLog(const std::string & body)
{
  char cs[16];
  std::snprintf(cs, sizeof(cs), "*%08x",
    crc32(reinterpret_cast<const uint8_t *>(body.data()), body.size()));
  return "#" + body + cs + "\r\n";
}

inline std::vector<uint8_t> bytes(const std::string & s) {return {s.begin(), s.end()};}

inline std::vector<uint8_t> fromHex(const std::string & hex)
{
  std::vector<uint8_t> out;
  for (std::size_t i = 0; i + 1 < hex.size(); i += 2) {
    out.push_back(static_cast<uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
  }
  return out;
}

/// A position solution typical of our receiver outdoors.
inline BestNav sampleNav()
{
  BestNav m;
  m.pos_status = 0;
  m.pos_type = 16;
  m.latitude_deg = 23.7808;
  m.longitude_deg = 90.4205;
  m.height_msl_m = 10.0;
  m.undulation_m = -55.0f;
  m.datum_id = 61;
  m.latitude_sigma_m = 0.9f;
  m.longitude_sigma_m = 0.7f;
  m.height_sigma_m = 1.6f;
  m.num_sats_tracked = 40;
  m.num_sats_used = 32;
  m.vel_status = 0;
  m.vel_type = 8;
  m.velocity_latency_s = 0.05f;
  m.horizontal_speed_mps = 1.0;
  m.track_over_ground_deg = 90.0;
  m.vertical_speed_mps = 0.1;
  m.horizontal_speed_sigma_mps = 0.03f;
  m.vertical_speed_sigma_mps = 0.05f;
  return m;
}

inline UniHeading sampleHeading(uint32_t type = 50, float length = 1.000f)
{
  UniHeading h;
  h.sol_status = 0;
  h.pos_type = type;
  h.baseline_length_m = length;
  h.heading_deg = 30.0f;
  h.pitch_deg = 1.5f;
  h.heading_sigma_deg = 0.12f;
  h.pitch_sigma_deg = 0.2f;
  h.num_sats_tracked = 30;
  h.num_sats_used = 25;
  return h;
}

}  // namespace um982::test
