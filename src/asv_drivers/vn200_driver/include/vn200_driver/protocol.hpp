// VectorNav VN-200 serial protocol: binary output layout, CRC/checksum, ASCII commands.
//
// Field bits and sizes follow VectorNav's own programming library (vnproglib 1.2,
// packet.cpp BinaryGroupLengths). Only fixed-size fields are accepted; any bit whose size
// is unknown or variable (SatInfo, RawMeas, reserved bits) makes a packet invalid, which
// is also what keeps false sync bytes from being accepted.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace vn200
{

inline constexpr uint8_t kBinarySync = 0xFA;
inline constexpr std::size_t kNumGroups = 7;
inline constexpr std::size_t kMaxAsciiLength = 256;
/// Binary output rate = kImuRateHz / rate_divisor.
inline constexpr uint32_t kImuRateHz = 800;

/// Group index (0..6) as used in the size table; bit value is (1 << index).
enum GroupIndex : std::size_t
{
  kCommon = 0,
  kTime = 1,
  kImu = 2,
  kGnss = 3,
  kAttitude = 4,
  kIns = 5,
  kGnss2 = 6,
};

namespace common_field
{
inline constexpr uint16_t kTimeStartup = 1u << 0;
inline constexpr uint16_t kTimeGps = 1u << 1;
inline constexpr uint16_t kTimeSyncIn = 1u << 2;
inline constexpr uint16_t kYawPitchRoll = 1u << 3;
inline constexpr uint16_t kQuaternion = 1u << 4;
inline constexpr uint16_t kAngularRate = 1u << 5;
inline constexpr uint16_t kPosition = 1u << 6;
inline constexpr uint16_t kVelocity = 1u << 7;
inline constexpr uint16_t kAccel = 1u << 8;
inline constexpr uint16_t kImu = 1u << 9;
inline constexpr uint16_t kMagPres = 1u << 10;
inline constexpr uint16_t kDeltaTheta = 1u << 11;
inline constexpr uint16_t kInsStatus = 1u << 12;
inline constexpr uint16_t kSyncInCnt = 1u << 13;
inline constexpr uint16_t kTimeGpsPps = 1u << 14;
}  // namespace common_field

namespace time_field
{
inline constexpr uint16_t kTimeStartup = 1u << 0;
inline constexpr uint16_t kTimeGps = 1u << 1;
inline constexpr uint16_t kGpsTow = 1u << 2;
inline constexpr uint16_t kGpsWeek = 1u << 3;
inline constexpr uint16_t kTimeSyncIn = 1u << 4;
inline constexpr uint16_t kTimeGpsPps = 1u << 5;
inline constexpr uint16_t kTimeUtc = 1u << 6;
inline constexpr uint16_t kSyncInCnt = 1u << 7;
inline constexpr uint16_t kSyncOutCnt = 1u << 8;
inline constexpr uint16_t kTimeStatus = 1u << 9;
}  // namespace time_field

namespace imu_field
{
inline constexpr uint16_t kImuStatus = 1u << 0;
inline constexpr uint16_t kUncompMag = 1u << 1;
inline constexpr uint16_t kUncompAccel = 1u << 2;
inline constexpr uint16_t kUncompGyro = 1u << 3;
inline constexpr uint16_t kTemp = 1u << 4;
inline constexpr uint16_t kPres = 1u << 5;
inline constexpr uint16_t kDeltaTheta = 1u << 6;
inline constexpr uint16_t kDeltaVel = 1u << 7;
inline constexpr uint16_t kMag = 1u << 8;
inline constexpr uint16_t kAccel = 1u << 9;
inline constexpr uint16_t kAngularRate = 1u << 10;
inline constexpr uint16_t kSensSat = 1u << 11;
}  // namespace imu_field

namespace gnss_field
{
inline constexpr uint16_t kUtc = 1u << 0;
inline constexpr uint16_t kTow = 1u << 1;
inline constexpr uint16_t kWeek = 1u << 2;
inline constexpr uint16_t kNumSats = 1u << 3;
inline constexpr uint16_t kFix = 1u << 4;
inline constexpr uint16_t kPosLla = 1u << 5;
inline constexpr uint16_t kPosEcef = 1u << 6;
inline constexpr uint16_t kVelNed = 1u << 7;
inline constexpr uint16_t kVelEcef = 1u << 8;
inline constexpr uint16_t kPosU = 1u << 9;
inline constexpr uint16_t kVelU = 1u << 10;
inline constexpr uint16_t kTimeU = 1u << 11;
inline constexpr uint16_t kTimeInfo = 1u << 12;
inline constexpr uint16_t kDop = 1u << 13;
}  // namespace gnss_field

namespace attitude_field
{
inline constexpr uint16_t kVpeStatus = 1u << 0;
inline constexpr uint16_t kYawPitchRoll = 1u << 1;
inline constexpr uint16_t kQuaternion = 1u << 2;
inline constexpr uint16_t kDcm = 1u << 3;
inline constexpr uint16_t kMagNed = 1u << 4;
inline constexpr uint16_t kAccelNed = 1u << 5;
inline constexpr uint16_t kLinearAccelBody = 1u << 6;
inline constexpr uint16_t kLinearAccelNed = 1u << 7;
inline constexpr uint16_t kYprU = 1u << 8;
inline constexpr uint16_t kHeave = 1u << 12;
}  // namespace attitude_field

namespace ins_field
{
inline constexpr uint16_t kInsStatus = 1u << 0;
inline constexpr uint16_t kPosLla = 1u << 1;
inline constexpr uint16_t kPosEcef = 1u << 2;
inline constexpr uint16_t kVelBody = 1u << 3;
inline constexpr uint16_t kVelNed = 1u << 4;
inline constexpr uint16_t kVelEcef = 1u << 5;
inline constexpr uint16_t kMagEcef = 1u << 6;
inline constexpr uint16_t kAccelEcef = 1u << 7;
inline constexpr uint16_t kLinearAccelEcef = 1u << 8;
inline constexpr uint16_t kPosU = 1u << 9;
inline constexpr uint16_t kVelU = 1u << 10;
}  // namespace ins_field

/// Payload bytes of one field; 0 means unknown/variable (packet must be rejected).
std::size_t fieldSize(std::size_t group_index, unsigned bit);

/// Payload bytes of a whole group, or nullopt if any requested bit has unknown size.
std::optional<std::size_t> groupPayloadSize(std::size_t group_index, uint16_t fields);

/// Largest valid binary packet (all known fields of all groups), used to bound buffering.
std::size_t maxBinaryPacketSize();

/// VectorNav CRC-16 (CCITT polynomial 0x1021, initial value 0). Running it over a whole
/// binary packet after the sync byte, CRC included, yields 0 for a valid packet.
uint16_t crc16(const uint8_t * data, std::size_t length, uint16_t crc = 0);

/// 8-bit XOR checksum used by ASCII commands (over the characters between '$' and '*').
uint8_t checksum8(std::string_view text);

/// Build a complete command: "$" + body + "*CS\r\n". body example: "VNRRG,01".
std::string makeCommand(std::string_view body);

/// A validated ASCII message: "$VNRRG,05,921600*5A" -> header "VNRRG", fields {"05","921600"}.
struct AsciiMessage
{
  std::string header;
  std::vector<std::string> fields;
};

/// Validate (8-bit checksum, 16-bit CRC or the "XX" wildcard) and split one ASCII line.
/// `line` starts with '$' and excludes the trailing CR/LF.
std::optional<AsciiMessage> parseAscii(std::string_view line);

/// One Binary Output register (75, 76 or 77).
struct BinaryOutputConfig
{
  uint8_t async_mode{0};      ///< 0 = off, 1 = serial port 1, 2 = serial port 2, 3 = both
  uint16_t rate_divisor{0};   ///< output rate = 800 Hz / rate_divisor
  std::array<uint16_t, kNumGroups> fields{};

  uint8_t groups() const;
  bool enabled() const { return async_mode != 0 && rate_divisor != 0 && groups() != 0; }
  double rateHz() const { return rate_divisor ? double(kImuRateHz) / rate_divisor : 0.0; }
  /// Full packet size including sync byte, group bytes and CRC; nullopt if a field is unknown.
  std::optional<std::size_t> packetSize() const;
  /// Bytes per second on the wire (10 bits per byte for 8N1) when enabled.
  double wireBytesPerSecond() const;
  /// Arguments for "$VNWRG,75,<args>": "3,4,11,0128,0100" style (hex group and field words).
  std::string registerArgs() const;
  /// Parse the fields of a "$VNRRG,75,..." response after the register id.
  static std::optional<BinaryOutputConfig> fromRegisterFields(const std::vector<std::string> & f);
  bool operator==(const BinaryOutputConfig & o) const;
  bool operator!=(const BinaryOutputConfig & o) const { return !(*this == o); }
};

/// VectorNav error codes returned as "$VNERR,<code>".
std::string errorCodeName(int code);

}  // namespace vn200
