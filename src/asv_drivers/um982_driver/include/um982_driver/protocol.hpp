// Unicore NebulasIV (UM982) protocol: constants, CRC, binary header, enums, and the ASCII
// command/response layer. Source: "Unicore Reference Commands Manual For N4 High Precision
// Products" (R1.1 and later), cross-checked against real binary captures (CRC, header
// layout, BESTNAV layout and time status values); see docs/sensors/um982.md.
//
// Frame kinds on the wire, all on the same port:
//   binary log      AA 44 B5 | 21 more header bytes | payload (length from header) | CRC32 LE
//   ASCII log       #NAME,header...;fields*xxxxxxxx      CRC32 over everything after '#'
//   ASCII reply     $command,<echo>,response: OK*hh     XOR checksum (NMEA style)
//   config dump     $CONFIG,COM1,CONFIG COM1 115200*hh  XOR checksum
//   NMEA sentence   $GNGGA,...*hh                       XOR checksum
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace um982
{

// ------------------------------------------------------------------ binary framing -------
inline constexpr uint8_t kSync0 = 0xAA;
inline constexpr uint8_t kSync1 = 0x44;
inline constexpr uint8_t kSync2 = 0xB5;
inline constexpr std::size_t kHeaderSize = 24;
inline constexpr std::size_t kCrcSize = 4;

/// Message IDs we decode.
enum class MessageId : uint16_t
{
  kVersion = 37,
  kRecTime = 102,
  kBestNavXyz = 240,
  kUniHeading = 972,
  kPvtSln = 1021,
  kBestNav = 2118,
};

/// Payload sizes (bytes, without header and CRC) of the binary logs the driver requests.
/// A frame with one of these IDs and another length is rejected: this is what keeps a false
/// sync pattern inside a payload from swallowing real frames.
std::optional<std::size_t> expectedPayloadSize(uint16_t message_id);

/// Unicore CRC32: reflected polynomial 0xEDB88320, initial value 0, no final XOR.
uint32_t crc32(const uint8_t * data, std::size_t length, uint32_t crc = 0);

/// GPS time status in the header (NovAtel-compatible values; 160 = FINE seen on real units).
enum class TimeStatus : uint8_t
{
  kUnknown = 20,
  kApproximate = 60,
  kCoarseAdjusting = 80,
  kCoarse = 100,
  kCoarseSteering = 120,
  kFreeWheeling = 130,
  kFineAdjusting = 140,
  kFine = 160,
  kFineBackupSteering = 170,
  kFineSteering = 180,
  kSatTime = 200,
};
/// Name of a known status, or "?<value>" (e.g. "?255") for one outside the table.
std::string timeStatusText(uint8_t status);
const char * timeStatusName(uint8_t status);
/// FINE or better, by an explicit list: a value outside the table is never trusted (E-016: our
/// unit reported an unlisted status >= 160 at GPS week 1 before its first fix).
inline bool timeIsFine(uint8_t status)
{
  switch (static_cast<TimeStatus>(status)) {
    case TimeStatus::kFine: case TimeStatus::kFineBackupSteering:
    case TimeStatus::kFineSteering: case TimeStatus::kSatTime: return true;
    default: return false;
  }
}
/// No real epoch is older than this (2024-02-04); before its first fix a receiver counts from
/// GPS week 1 (seen on our unit), which would otherwise look like a valid epoch in 1980.
constexpr uint16_t kMinPlausibleWeek = 2300;

struct Header
{
  uint8_t cpu_idle{0};
  uint16_t message_id{0};
  uint16_t message_length{0};
  uint8_t time_ref{0};          ///< 0 GPST, 1 BDST
  uint8_t time_status{0};
  uint16_t week{0};
  uint32_t ms_of_week{0};
  uint8_t version{0};
  uint8_t leap_seconds{0};
  uint16_t output_delay_ms{0};  ///< receiver's own delay between signal reception and output
  /// The epoch is real GNSS time: FINE status and a plausible week.
  bool epochUsable() const {return timeIsFine(time_status) && week >= kMinPlausibleWeek;}
};

/// Parse the 24-byte binary header (sync bytes included). No CRC check.
Header parseHeader(const uint8_t * frame);

// ------------------------------------------------------------------ enums ----------------
enum class SolStatus : uint32_t
{
  kComputed = 0,
  kInsufficientObs = 1,
  kNoConvergence = 2,
  kCovTrace = 4,
};
const char * solStatusName(uint32_t status);

/// Position, velocity or heading type.
enum class PosType : uint32_t
{
  kNone = 0,
  kFixedPos = 1,
  kFixedHeight = 2,
  kDopplerVelocity = 8,
  kSingle = 16,
  kPsrDiff = 17,
  kSbas = 18,
  kL1Float = 32,
  kIonoFreeFloat = 33,
  kNarrowFloat = 34,
  kL1Int = 48,
  kWideInt = 49,
  kNarrowInt = 50,
  kIns = 52,
  kInsPsrSp = 53,
  kInsPsrDiff = 54,
  kInsRtkFloat = 55,
  kInsRtkFixed = 56,
  kPppConverging = 68,
  kPpp = 69,
};
const char * posTypeName(uint32_t type);

// ------------------------------------------------------------------ ASCII layer ----------
/// XOR of the characters between '$' and '*' (NMEA checksum).
uint8_t xorChecksum(std::string_view body);

/// Kinds of text frame.
enum class TextKind
{
  kCommandReply,   ///< $command,<echo>,response: <text>
  kConfig,         ///< $CONFIG,<item>,<command>
  kNmea,           ///< any other $ sentence
  kUnicoreAscii,   ///< #NAME,...;...
};

/// One validated text frame, checksum stripped.
struct TextFrame
{
  TextKind kind{TextKind::kNmea};
  std::string text;   ///< from the first character after '$'/'#' up to (excluding) '*'
  bool checked{true}; ///< false: the receiver sent it without a checksum (UNILOGLIST)
};

/// Classify a validated line (no CR/LF, checksum already checked and removed).
TextKind classifyText(char sync, std::string_view body);

/// Reply to a command: "$command,BESTNAVB COM1 0.1,response: OK".
struct CommandReply
{
  std::string echo;      ///< the command as the receiver understood it
  std::string response;  ///< "OK" or the receiver's error text
  bool ok() const;
};
std::optional<CommandReply> parseCommandReply(std::string_view body);

/// "#VERSIONA,...;"UM982","R4.10Build5251","HRPT00-S10C-P","-","ffff...","2021/11/26""
struct VersionInfo
{
  std::string model;
  std::string firmware;
  std::string authorization;
  std::string serial_number;   ///< PSN; "-" on some units
  std::string build_date;
};
std::optional<VersionInfo> parseVersion(std::string_view body);

/// One line of the CONFIG dump: "$CONFIG,PPS,CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0".
struct ConfigLine
{
  std::string item;      ///< "PPS", "COM1", "HEADING", ...
  std::string command;   ///< the full command that reproduces it
};
std::optional<ConfigLine> parseConfigLine(std::string_view body);

/// One entry of UNILOGLIST: which log runs on which port at which period.
struct LogEntry
{
  std::string port;      ///< "COM1"
  std::string message;   ///< "BESTNAVB"
  double period_s{0.0};  ///< 0 for ONCE / ONCHANGED
  std::string trigger;   ///< "ONTIME", "ONCHANGED", "ONCE" or "" if not printed
};
/// Parse the body of "#UNILOGLIST,...;" (lines may be separated by '<', CR or LF).
std::vector<LogEntry> parseLogList(std::string_view body);

/// "#MODE,...;MODE ROVER SURVEY,..." -> "MODE ROVER SURVEY" (the first MODE clause).
std::optional<std::string> parseMode(std::string_view body);

/// Upper-case, single spaces, trimmed: for comparing commands with what CONFIG prints.
std::string normalizeCommand(std::string_view command);

/// Two commands mean the same thing: same words, numbers compared as numbers
/// ("CONFIG HEADING LENGTH 100.0 5" == "config heading length 100 5").
bool sameCommand(std::string_view a, std::string_view b);

/// Log period text for a rate: 20 Hz -> "0.05", 1 Hz -> "1".
std::string periodText(double rate_hz);

}  // namespace um982
