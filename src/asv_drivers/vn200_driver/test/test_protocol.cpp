#include <gtest/gtest.h>

#include <random>
#include <string>

#include "packet_builder.hpp"
#include "vn200_driver/device.hpp"
#include "vn200_driver/protocol.hpp"

using namespace vn200;

namespace
{
// Verbatim arithmetic of VectorNav vnproglib 1.2 Crc16::compute, kept here as an oracle.
uint16_t vendorCrc16(const char data[], size_t length)
{
  uint32_t i;
  uint16_t crc = 0;
  for (i = 0; i < length; i++) {
    crc = static_cast<uint16_t>((crc >> 8) | (crc << 8));
    crc ^= static_cast<uint8_t>(data[i]);
    crc ^= static_cast<uint16_t>(static_cast<uint8_t>(crc & 0xFF) >> 4);
    crc ^= static_cast<uint16_t>((crc << 8) << 4);
    crc ^= static_cast<uint16_t>(((crc & 0xFF) << 4) << 1);
  }
  return crc;
}
}  // namespace

TEST(Crc16, MatchesVendorImplementationOnRandomData)
{
  std::mt19937 rng(42);
  for (int trial = 0; trial < 500; ++trial) {
    std::vector<uint8_t> data(rng() % 300);
    for (auto & b : data) {
      b = static_cast<uint8_t>(rng());
    }
    EXPECT_EQ(crc16(data.data(), data.size()),
      vendorCrc16(reinterpret_cast<const char *>(data.data()), data.size()));
  }
}

TEST(Crc16, IsCrc16Xmodem)
{
  const std::string check = "123456789";
  EXPECT_EQ(crc16(reinterpret_cast<const uint8_t *>(check.data()), check.size()), 0x31C3);
}

TEST(Crc16, PacketWithCrcHasZeroResidue)
{
  const auto p = test::makeFastPacket(123456789, 10, 1, 2, {0.1f, 0.2f, 0.3f}, {0, 0, -9.8f}, 0x0006);
  EXPECT_EQ(crc16(p.data() + 1, p.size() - 1), 0);
}

TEST(Ascii, MakeCommandAndParseRoundTrip)
{
  const std::string cmd = makeCommand("VNRRG,01");
  ASSERT_EQ(cmd.substr(0, 10), "$VNRRG,01*");
  ASSERT_EQ(cmd.substr(cmd.size() - 2), "\r\n");
  const auto msg = parseAscii(cmd.substr(0, cmd.size() - 2));
  ASSERT_TRUE(msg);
  EXPECT_EQ(msg->header, "VNRRG");
  ASSERT_EQ(msg->fields.size(), 1u);
  EXPECT_EQ(msg->fields[0], "01");
}

TEST(Ascii, RejectsBadChecksumAcceptsWildcardAndCrc)
{
  std::string good = makeCommand("VNRRG,05,921600");
  good.resize(good.size() - 2);
  std::string bad = good;
  bad[bad.size() - 1] = bad[bad.size() - 1] == '0' ? '1' : '0';
  EXPECT_TRUE(parseAscii(good));
  EXPECT_FALSE(parseAscii(bad));
  EXPECT_TRUE(parseAscii("$VNRRG,05,921600*XX"));

  const std::string body = "VNRRG,05,921600";
  char crc[8];
  std::snprintf(crc, sizeof(crc), "*%04X",
    crc16(reinterpret_cast<const uint8_t *>(body.data()), body.size()));
  EXPECT_TRUE(parseAscii("$" + body + crc));
  EXPECT_FALSE(parseAscii("$" + body + "*0000"));
  EXPECT_FALSE(parseAscii("$XX,1*XX"));
  EXPECT_FALSE(parseAscii(std::string("$VNRRG,0\x01*XX")));
}

TEST(Layout, StandardOutputSizesAndLinkLoad)
{
  const auto outputs = makeStandardOutputs(4, 16, 80, 3);
  EXPECT_EQ(outputs[0].packetSize().value(), 66u);
  EXPECT_EQ(outputs[1].packetSize().value(), 88u);  // 62 INS + 2 group word + 2 x 12 magnetometer
  EXPECT_EQ(outputs[2].packetSize().value(), 101u);
  EXPECT_DOUBLE_EQ(outputs[0].rateHz(), 200.0);
  EXPECT_DOUBLE_EQ(outputs[1].rateHz(), 50.0);
  EXPECT_DOUBLE_EQ(outputs[2].rateHz(), 10.0);
  const double load = linkLoad(outputs, 921600);
  EXPECT_NEAR(load, (66 * 200 + 88 * 50 + 101 * 10) / 92160.0, 1e-9);
  EXPECT_LT(load, 0.21);
  EXPECT_LT(linkLoad(outputs, 460800), 0.5);   // the documented fallback baud still fits
  EXPECT_GT(linkLoad(outputs, 115200), 1.0);  // why 115200 baud cannot carry this
}

TEST(Layout, MagnetometerOnlyInTheInsOutput)
{
  const auto with = makeStandardOutputs(4, 16, 80, 3);
  const auto without = makeStandardOutputs(4, 16, 80, 3, false);
  // The 200 Hz control packet is identical either way.
  EXPECT_EQ(with[0], without[0]);
  EXPECT_EQ(with[0].fields[kImu], 0u);
  EXPECT_EQ(with[1].fields[kImu], imu_field::kUncompMag | imu_field::kMag);
  EXPECT_EQ(without[1].fields[kImu], 0u);
  EXPECT_EQ(without[1].packetSize().value(), 62u);
  EXPECT_EQ(with[1].registerArgs(), "3,16,25,1,102,613");
}

TEST(Layout, RegisterArgsRoundTrip)
{
  const auto outputs = makeStandardOutputs(4, 16, 80, 3);
  EXPECT_EQ(outputs[0].registerArgs(), "3,4,11,1129,100");
  for (const auto & o : outputs) {
    std::vector<std::string> fields;
    std::string args = o.registerArgs();
    size_t start = 0;
    while (true) {
      const size_t c = args.find(',', start);
      fields.push_back(args.substr(start, c == std::string::npos ? std::string::npos : c - start));
      if (c == std::string::npos) {
        break;
      }
      start = c + 1;
    }
    const auto parsed = BinaryOutputConfig::fromRegisterFields(fields);
    ASSERT_TRUE(parsed);
    EXPECT_EQ(*parsed, o);
  }
  // Devices print zero-padded hex; that must parse to the same thing.
  const auto padded = BinaryOutputConfig::fromRegisterFields({"3", "4", "11", "1129", "0100"});
  ASSERT_TRUE(padded);
  EXPECT_EQ(*padded, outputs[0]);
}

TEST(Layout, UnknownOrVariableFieldsAreRejected)
{
  EXPECT_FALSE(groupPayloadSize(kGnss, 1u << 14));     // SatInfo, variable length
  EXPECT_FALSE(groupPayloadSize(kCommon, 1u << 15));   // reserved
  EXPECT_FALSE(groupPayloadSize(kAttitude, 1u << 9));  // reserved
  EXPECT_EQ(groupPayloadSize(kCommon, 0x0001).value(), 8u);
}

TEST(Layout, DisabledOutputsCompareEqual)
{
  BinaryOutputConfig a;
  BinaryOutputConfig b;
  b.rate_divisor = 800;
  b.fields[kCommon] = 1;
  EXPECT_EQ(a, b);  // both produce nothing
  b.async_mode = 1;
  EXPECT_NE(a, b);
}
