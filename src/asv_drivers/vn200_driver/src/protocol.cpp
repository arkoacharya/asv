#include "vn200_driver/protocol.hpp"

#include <cstdio>
#include <cstdlib>
#include <stdexcept>

namespace vn200
{
namespace
{
// Bytes per field, indexed [group][bit]. Taken from VectorNav vnproglib 1.2
// (Packet::BinaryGroupLengths). Reserved and variable-length bits are 0 on purpose.
constexpr std::size_t kFieldSizes[kNumGroups][16] = {
  // Common: TimeStartup TimeGps TimeSyncIn YPR Quat AngRate Pos Vel Accel Imu MagPres DTheta InsStatus SyncInCnt TimeGpsPps -
  {8, 8, 8, 12, 16, 12, 24, 12, 12, 24, 20, 28, 2, 4, 8, 0},
  // Time: TimeStartup TimeGps GpsTow GpsWeek TimeSyncIn TimeGpsPps TimeUtc SyncInCnt SyncOutCnt TimeStatus
  {8, 8, 8, 2, 8, 8, 8, 4, 4, 1, 0, 0, 0, 0, 0, 0},
  // IMU: ImuStatus UncompMag UncompAccel UncompGyro Temp Pres DeltaTheta DeltaVel Mag Accel AngRate SensSat
  {2, 12, 12, 12, 4, 4, 16, 12, 12, 12, 12, 2, 0, 0, 0, 0},
  // GNSS: Utc Tow Week NumSats Fix PosLla PosEcef VelNed VelEcef PosU VelU TimeU TimeInfo Dop
  {8, 8, 2, 1, 1, 24, 24, 12, 12, 12, 4, 4, 2, 28, 0, 0},
  // Attitude: VpeStatus YPR Quat Dcm MagNed AccelNed LinAccBody LinAccNed YprU - - - Heave
  {2, 12, 16, 36, 12, 12, 12, 12, 12, 0, 0, 0, 12, 0, 0, 0},
  // INS: InsStatus PosLla PosEcef VelBody VelNed VelEcef MagEcef AccelEcef LinAccEcef PosU VelU
  {2, 24, 24, 12, 12, 12, 12, 12, 12, 4, 4, 0, 0, 0, 0, 0},
  // GNSS2: same layout as GNSS
  {8, 8, 2, 1, 1, 24, 24, 12, 12, 12, 4, 4, 2, 28, 0, 0},
};

bool isHex(char c)
{
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

std::optional<unsigned long> parseUnsigned(const std::string & s, int base)
{
  if (s.empty()) {
    return std::nullopt;
  }
  char * end = nullptr;
  const unsigned long v = std::strtoul(s.c_str(), &end, base);
  if (end == s.c_str() || *end != '\0') {
    return std::nullopt;
  }
  return v;
}
}  // namespace

std::size_t fieldSize(std::size_t group_index, unsigned bit)
{
  if (group_index >= kNumGroups || bit >= 16) {
    return 0;
  }
  return kFieldSizes[group_index][bit];
}

std::optional<std::size_t> groupPayloadSize(std::size_t group_index, uint16_t fields)
{
  if (group_index >= kNumGroups) {
    return std::nullopt;
  }
  std::size_t total = 0;
  for (unsigned bit = 0; bit < 16; ++bit) {
    if (fields & (1u << bit)) {
      const std::size_t s = kFieldSizes[group_index][bit];
      if (s == 0) {
        return std::nullopt;
      }
      total += s;
    }
  }
  return total;
}

std::size_t maxBinaryPacketSize()
{
  std::size_t total = 1 + 1 + 2 * kNumGroups + 2;
  for (std::size_t g = 0; g < kNumGroups; ++g) {
    for (unsigned b = 0; b < 16; ++b) {
      total += kFieldSizes[g][b];
    }
  }
  return total;
}

uint16_t crc16(const uint8_t * data, std::size_t length, uint16_t crc)
{
  // Same arithmetic as VectorNav's Crc16::compute.
  for (std::size_t i = 0; i < length; ++i) {
    crc = static_cast<uint16_t>((crc >> 8) | (crc << 8));
    crc ^= data[i];
    crc ^= static_cast<uint16_t>((crc & 0xFF) >> 4);
    crc ^= static_cast<uint16_t>(crc << 12);
    crc ^= static_cast<uint16_t>((crc & 0xFF) << 5);
  }
  return crc;
}

uint8_t checksum8(std::string_view text)
{
  uint8_t cs = 0;
  for (char c : text) {
    cs ^= static_cast<uint8_t>(c);
  }
  return cs;
}

std::string makeCommand(std::string_view body)
{
  char tail[8];
  std::snprintf(tail, sizeof(tail), "*%02X\r\n", checksum8(body));
  std::string out;
  out.reserve(body.size() + 6);
  out.push_back('$');
  out.append(body);
  out.append(tail);
  return out;
}

std::optional<AsciiMessage> parseAscii(std::string_view line)
{
  if (line.size() < 4 || line.front() != '$') {
    return std::nullopt;
  }
  for (char c : line) {
    if (c < 0x20 || c > 0x7E) {
      return std::nullopt;
    }
  }
  const std::size_t star = line.rfind('*');
  if (star == std::string_view::npos || star < 2) {
    return std::nullopt;
  }
  const std::string_view body = line.substr(1, star - 1);
  const std::string_view check = line.substr(star + 1);

  if (check == "XX") {
    // Device or user asked to skip error detection.
  } else if (check.size() == 2 && isHex(check[0]) && isHex(check[1])) {
    const auto expected = std::strtoul(std::string(check).c_str(), nullptr, 16);
    if (checksum8(body) != expected) {
      return std::nullopt;
    }
  } else if (check.size() == 4 && isHex(check[0]) && isHex(check[1]) && isHex(check[2]) &&
    isHex(check[3]))
  {
    const auto expected = std::strtoul(std::string(check).c_str(), nullptr, 16);
    const auto * p = reinterpret_cast<const uint8_t *>(body.data());
    if (crc16(p, body.size()) != expected) {
      return std::nullopt;
    }
  } else {
    return std::nullopt;
  }

  AsciiMessage msg;
  std::size_t start = 0;
  bool first = true;
  while (true) {
    const std::size_t comma = body.find(',', start);
    const std::string_view token =
      body.substr(start, comma == std::string_view::npos ? std::string_view::npos : comma - start);
    if (first) {
      msg.header = std::string(token);
      first = false;
    } else {
      msg.fields.emplace_back(token);
    }
    if (comma == std::string_view::npos) {
      break;
    }
    start = comma + 1;
  }
  if (msg.header.size() < 3 || msg.header.compare(0, 2, "VN") != 0) {
    return std::nullopt;
  }
  return msg;
}

uint8_t BinaryOutputConfig::groups() const
{
  uint8_t g = 0;
  for (std::size_t i = 0; i < kNumGroups; ++i) {
    if (fields[i] != 0) {
      g |= static_cast<uint8_t>(1u << i);
    }
  }
  return g;
}

std::optional<std::size_t> BinaryOutputConfig::packetSize() const
{
  std::size_t total = 1 + 1 + 2;  // sync, group byte, CRC
  for (std::size_t i = 0; i < kNumGroups; ++i) {
    if (fields[i] == 0) {
      continue;
    }
    const auto s = groupPayloadSize(i, fields[i]);
    if (!s) {
      return std::nullopt;
    }
    total += 2 + *s;
  }
  return total;
}

double BinaryOutputConfig::wireBytesPerSecond() const
{
  if (!enabled()) {
    return 0.0;
  }
  const auto size = packetSize();
  return size ? double(*size) * rateHz() : 0.0;
}

std::string BinaryOutputConfig::registerArgs() const
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%u,%u,%X", unsigned(async_mode), unsigned(rate_divisor),
    unsigned(groups()));
  std::string out(buf);
  for (std::size_t i = 0; i < kNumGroups; ++i) {
    if (fields[i] != 0) {
      std::snprintf(buf, sizeof(buf), ",%X", unsigned(fields[i]));
      out.append(buf);
    }
  }
  return out;
}

std::optional<BinaryOutputConfig> BinaryOutputConfig::fromRegisterFields(
  const std::vector<std::string> & f)
{
  if (f.size() < 2) {
    return std::nullopt;
  }
  const auto mode = parseUnsigned(f[0], 10);
  const auto div = parseUnsigned(f[1], 10);
  if (!mode || !div || *mode > 3 || *div > 0xFFFF) {
    return std::nullopt;
  }
  BinaryOutputConfig cfg;
  cfg.async_mode = static_cast<uint8_t>(*mode);
  cfg.rate_divisor = static_cast<uint16_t>(*div);
  if (f.size() < 3) {
    return cfg;
  }
  const auto groups = parseUnsigned(f[2], 16);
  if (!groups || *groups > 0x7F) {
    return std::nullopt;
  }
  std::size_t next = 3;
  for (std::size_t i = 0; i < kNumGroups; ++i) {
    if (!(*groups & (1u << i))) {
      continue;
    }
    if (next >= f.size()) {
      return std::nullopt;
    }
    const auto field = parseUnsigned(f[next++], 16);
    if (!field || *field > 0xFFFF) {
      return std::nullopt;
    }
    cfg.fields[i] = static_cast<uint16_t>(*field);
  }
  return cfg;
}

bool BinaryOutputConfig::operator==(const BinaryOutputConfig & o) const
{
  if (!enabled() && !o.enabled()) {
    return true;  // both produce no output, contents are irrelevant
  }
  return async_mode == o.async_mode && rate_divisor == o.rate_divisor && fields == o.fields;
}

std::string errorCodeName(int code)
{
  switch (code) {
    case 1: return "hard fault";
    case 2: return "serial buffer overflow";
    case 3: return "invalid checksum";
    case 4: return "invalid command";
    case 5: return "not enough parameters";
    case 6: return "too many parameters";
    case 7: return "invalid parameter";
    case 8: return "invalid register";
    case 9: return "unauthorized access";
    case 10: return "watchdog reset";
    case 11: return "output buffer overflow";
    case 12: return "insufficient baud rate";
    case 255: return "error buffer overflow";
    default: return "unknown error " + std::to_string(code);
  }
}

}  // namespace vn200
