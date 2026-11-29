#include "um982_driver/protocol.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>

namespace um982
{
namespace
{
std::array<uint32_t, 256> makeCrcTable()
{
  std::array<uint32_t, 256> t{};
  for (uint32_t i = 0; i < 256; ++i) {
    uint32_t c = i;
    for (int k = 0; k < 8; ++k) {
      c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
    }
    t[i] = c;
  }
  return t;
}

uint16_t le16(const uint8_t * p) {return static_cast<uint16_t>(p[0] | (p[1] << 8));}
uint32_t le32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

std::string trim(std::string_view s)
{
  std::size_t a = 0, b = s.size();
  while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) {++a;}
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) {--b;}
  return std::string(s.substr(a, b - a));
}

std::string upper(std::string_view s)
{
  std::string out(s);
  for (auto & c : out) {c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));}
  return out;
}

std::vector<std::string> words(std::string_view s)
{
  std::vector<std::string> out;
  std::string cur;
  for (char c : s) {
    if (std::isspace(static_cast<unsigned char>(c))) {
      if (!cur.empty()) {out.push_back(cur); cur.clear();}
    } else {
      cur.push_back(c);
    }
  }
  if (!cur.empty()) {out.push_back(cur);}
  return out;
}

bool parseNumber(const std::string & s, double & v)
{
  if (s.empty()) {return false;}
  char * end = nullptr;
  v = std::strtod(s.c_str(), &end);
  return end != nullptr && *end == '\0' && std::isfinite(v);
}

/// Split "a","b",c into fields, honouring double quotes.
std::vector<std::string> splitCsv(std::string_view s)
{
  std::vector<std::string> out;
  std::string cur;
  bool quoted = false;
  for (char c : s) {
    if (c == '"') {quoted = !quoted; continue;}
    if (c == ',' && !quoted) {out.push_back(cur); cur.clear(); continue;}
    cur.push_back(c);
  }
  out.push_back(cur);
  return out;
}

/// Body after the ';' that ends a Unicore ASCII header.
std::string_view afterHeader(std::string_view body)
{
  const auto semi = body.find(';');
  return semi == std::string_view::npos ? std::string_view{} : body.substr(semi + 1);
}
}  // namespace

std::optional<std::size_t> expectedPayloadSize(uint16_t message_id)
{
  switch (static_cast<MessageId>(message_id)) {
    case MessageId::kBestNav: return 120;
    case MessageId::kUniHeading: return 44;
    case MessageId::kRecTime: return 44;
    case MessageId::kBestNavXyz: return 112;
    case MessageId::kPvtSln: return 224;
    case MessageId::kVersion: return 308;
  }
  return std::nullopt;
}

uint32_t crc32(const uint8_t * data, std::size_t length, uint32_t crc)
{
  static const auto table = makeCrcTable();
  for (std::size_t i = 0; i < length; ++i) {
    crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
  }
  return crc;
}

std::string timeStatusText(uint8_t status)
{
  const char * n = timeStatusName(status);
  return n[0] == '?' ? "?" + std::to_string(status) : std::string(n);
}

const char * timeStatusName(uint8_t status)
{
  switch (static_cast<TimeStatus>(status)) {
    case TimeStatus::kUnknown: return "UNKNOWN";
    case TimeStatus::kApproximate: return "APPROXIMATE";
    case TimeStatus::kCoarseAdjusting: return "COARSEADJUSTING";
    case TimeStatus::kCoarse: return "COARSE";
    case TimeStatus::kCoarseSteering: return "COARSESTEERING";
    case TimeStatus::kFreeWheeling: return "FREEWHEELING";
    case TimeStatus::kFineAdjusting: return "FINEADJUSTING";
    case TimeStatus::kFine: return "FINE";
    case TimeStatus::kFineBackupSteering: return "FINEBACKUPSTEERING";
    case TimeStatus::kFineSteering: return "FINESTEERING";
    case TimeStatus::kSatTime: return "SATTIME";
  }
  if (status == 201) {return "UNKNOWN";}  // our unit before its first fix (ASCII says UNKNOWN), E-016
  return "?";
}

Header parseHeader(const uint8_t * f)
{
  Header h;
  h.cpu_idle = f[3];
  h.message_id = le16(f + 4);
  h.message_length = le16(f + 6);
  h.time_ref = f[8];
  h.time_status = f[9];
  h.week = le16(f + 10);
  h.ms_of_week = le32(f + 12);
  h.version = f[20];
  h.leap_seconds = f[21];
  h.output_delay_ms = le16(f + 22);
  return h;
}

const char * solStatusName(uint32_t status)
{
  switch (static_cast<SolStatus>(status)) {
    case SolStatus::kComputed: return "SOL_COMPUTED";
    case SolStatus::kInsufficientObs: return "INSUFFICIENT_OBS";
    case SolStatus::kNoConvergence: return "NO_CONVERGENCE";
    case SolStatus::kCovTrace: return "COV_TRACE";
  }
  return "?";
}

const char * posTypeName(uint32_t type)
{
  switch (static_cast<PosType>(type)) {
    case PosType::kNone: return "NONE";
    case PosType::kFixedPos: return "FIXEDPOS";
    case PosType::kFixedHeight: return "FIXEDHEIGHT";
    case PosType::kDopplerVelocity: return "DOPPLER_VELOCITY";
    case PosType::kSingle: return "SINGLE";
    case PosType::kPsrDiff: return "PSRDIFF";
    case PosType::kSbas: return "SBAS";
    case PosType::kL1Float: return "L1_FLOAT";
    case PosType::kIonoFreeFloat: return "IONOFREE_FLOAT";
    case PosType::kNarrowFloat: return "NARROW_FLOAT";
    case PosType::kL1Int: return "L1_INT";
    case PosType::kWideInt: return "WIDE_INT";
    case PosType::kNarrowInt: return "NARROW_INT";
    case PosType::kIns: return "INS";
    case PosType::kInsPsrSp: return "INS_PSRSP";
    case PosType::kInsPsrDiff: return "INS_PSRDIFF";
    case PosType::kInsRtkFloat: return "INS_RTKFLOAT";
    case PosType::kInsRtkFixed: return "INS_RTKFIXED";
    case PosType::kPppConverging: return "PPP_CONVERGING";
    case PosType::kPpp: return "PPP";
  }
  return "?";
}

uint8_t xorChecksum(std::string_view body)
{
  uint8_t c = 0;
  for (char ch : body) {c ^= static_cast<uint8_t>(ch);}
  return c;
}

TextKind classifyText(char sync, std::string_view body)
{
  if (sync == '#') {
    return TextKind::kUnicoreAscii;
  }
  if (body.rfind("command,", 0) == 0) {
    return TextKind::kCommandReply;
  }
  if (body.rfind("CONFIG,", 0) == 0) {
    return TextKind::kConfig;
  }
  return TextKind::kNmea;
}

bool CommandReply::ok() const
{
  return upper(trim(response)) == "OK";
}

std::optional<CommandReply> parseCommandReply(std::string_view body)
{
  if (body.rfind("command,", 0) != 0) {
    return std::nullopt;
  }
  const auto key = body.rfind(",response:");
  if (key == std::string_view::npos) {
    return std::nullopt;
  }
  CommandReply r;
  r.echo = trim(body.substr(8, key - 8));
  r.response = trim(body.substr(key + 10));
  return r;
}

std::optional<VersionInfo> parseVersion(std::string_view body)
{
  if (body.rfind("VERSION", 0) != 0) {
    return std::nullopt;
  }
  const auto f = splitCsv(afterHeader(body));
  if (f.size() < 2) {
    return std::nullopt;
  }
  VersionInfo v;
  v.model = trim(f[0]);
  v.firmware = trim(f[1]);
  if (f.size() > 2) {v.authorization = trim(f[2]);}
  if (f.size() > 3) {v.serial_number = trim(f[3]);}
  if (f.size() > 5) {v.build_date = trim(f[5]);}
  if (v.model.empty()) {
    return std::nullopt;
  }
  return v;
}

std::optional<ConfigLine> parseConfigLine(std::string_view body)
{
  if (body.rfind("CONFIG,", 0) != 0) {
    return std::nullopt;
  }
  const auto rest = body.substr(7);
  const auto comma = rest.find(',');
  if (comma == std::string_view::npos) {
    return std::nullopt;
  }
  ConfigLine c;
  c.item = upper(trim(rest.substr(0, comma)));
  c.command = trim(rest.substr(comma + 1));
  if (c.item.empty() || c.command.empty()) {
    return std::nullopt;
  }
  return c;
}

std::vector<LogEntry> parseLogList(std::string_view body)
{
  std::vector<LogEntry> out;
  std::string norm(afterHeader(body));
  for (auto & c : norm) {
    if (c == '<' || c == '\r' || c == '\n') {c = '\n';}
  }
  std::istringstream lines(norm);
  std::string line;
  while (std::getline(lines, line)) {
    auto w = words(line);
    if (!w.empty() && upper(w[0]) == "LOG") {
      w.erase(w.begin());
    }
    if (w.size() < 2) {
      continue;  // the count line, or noise
    }
    LogEntry e;
    // Either "PORT MESSAGE [TRIGGER] [PERIOD]" or "MESSAGE PORT [PERIOD]" (manual example).
    const std::string a = upper(w[0]), b = upper(w[1]);
    if (a.rfind("COM", 0) == 0) {
      e.port = a; e.message = b;
    } else if (b.rfind("COM", 0) == 0) {
      e.message = a; e.port = b;
    } else {
      continue;
    }
    for (std::size_t i = 2; i < w.size(); ++i) {
      double v = 0;
      const std::string u = upper(w[i]);
      if (parseNumber(w[i], v)) {
        e.period_s = v;
      } else if (u == "ONTIME" || u == "ONCHANGED" || u == "ONCE" || u == "ONNEW") {
        e.trigger = u;
      }
    }
    out.push_back(e);
  }
  return out;
}

std::optional<std::string> parseMode(std::string_view body)
{
  if (body.rfind("MODE", 0) != 0) {
    return std::nullopt;
  }
  const auto rest = afterHeader(body);
  const auto f = splitCsv(rest);
  for (const auto & field : f) {
    const std::string t = upper(trim(field));
    if (t.rfind("MODE ", 0) == 0) {
      return normalizeCommand(t);
    }
  }
  return std::nullopt;
}

std::string normalizeCommand(std::string_view command)
{
  const auto w = words(upper(command));
  std::string out;
  for (const auto & x : w) {
    if (!out.empty()) {out += ' ';}
    out += x;
  }
  return out;
}

bool sameCommand(std::string_view a, std::string_view b)
{
  const auto wa = words(upper(a));
  const auto wb = words(upper(b));
  if (wa.size() != wb.size()) {
    return false;
  }
  for (std::size_t i = 0; i < wa.size(); ++i) {
    double x = 0, y = 0;
    if (parseNumber(wa[i], x) && parseNumber(wb[i], y)) {
      if (std::abs(x - y) > 1e-9 * std::max(1.0, std::abs(x))) {
        return false;
      }
    } else if (wa[i] != wb[i]) {
      return false;
    }
  }
  return true;
}

std::string periodText(double rate_hz)
{
  const double p = 1.0 / rate_hz;
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.3f", p);
  std::string s(buf);
  while (!s.empty() && s.back() == '0') {s.pop_back();}
  if (!s.empty() && s.back() == '.') {s.pop_back();}
  return s;
}

}  // namespace um982
