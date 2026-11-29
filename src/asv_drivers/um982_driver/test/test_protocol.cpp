#include <gtest/gtest.h>

#include <string>

#include "um982_driver/protocol.hpp"

using namespace um982;

TEST(Protocol, Crc32MatchesTheManualsVersionExample)
{
  // N4 reference manual, VERSION log example: "#VERSIONA,...*e195b254" (CRC over all after '#').
  const std::string body =
    "VERSIONA,94,GPS,FINE,2190,117325000,0,0,18,160;\"UM982\",\"R4.10Build5251\","
    "\"HRPT00-S10C-P\",\"-\",\"ffff48ffff0fffff\",\"2021/11/26\"";
  EXPECT_EQ(crc32(reinterpret_cast<const uint8_t *>(body.data()), body.size()), 0xe195b254u);
}

TEST(Protocol, Crc32IsReflectedWithZeroInitAndNoFinalXor)
{
  const std::string s = "123456789";
  // Standard CRC-32 check value is 0xCBF43926 with init/xorout 0xFFFFFFFF; Unicore uses 0/0.
  EXPECT_EQ(crc32(reinterpret_cast<const uint8_t *>(s.data()), s.size()), 0x2dfd2d88u);
}

TEST(Protocol, ParsesVersion)
{
  const auto v = parseVersion(
    "VERSIONA,94,GPS,FINE,2190,117325000,0,0,18,160;\"UM982\",\"R4.10Build5251\","
    "\"HRPT00-S10C-P\",\"-\",\"ffff48ffff0fffff\",\"2021/11/26\"");
  ASSERT_TRUE(v);
  EXPECT_EQ(v->model, "UM982");
  EXPECT_EQ(v->firmware, "R4.10Build5251");
  EXPECT_EQ(v->authorization, "HRPT00-S10C-P");
  EXPECT_EQ(v->serial_number, "-");
  EXPECT_EQ(v->build_date, "2021/11/26");
}

TEST(Protocol, ParsesCommandReplies)
{
  auto r = parseCommandReply("command,BESTNAVB COM1 0.1,response: OK");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->echo, "BESTNAVB COM1 0.1");
  EXPECT_TRUE(r->ok());
  r = parseCommandReply("command,SATSXXXXB COM1 1,response: PARSING FAILD NO MATCHING FUNC  SATSXXXXB");
  ASSERT_TRUE(r);
  EXPECT_FALSE(r->ok());
  EXPECT_EQ(r->response, "PARSING FAILD NO MATCHING FUNC  SATSXXXXB");
  EXPECT_FALSE(parseCommandReply("GNGGA,1,2,3"));
}

TEST(Protocol, ClassifiesText)
{
  EXPECT_EQ(classifyText('$', "command,X,response: OK"), TextKind::kCommandReply);
  EXPECT_EQ(classifyText('$', "CONFIG,PPS,CONFIG PPS ENABLE"), TextKind::kConfig);
  EXPECT_EQ(classifyText('$', "GNGGA,123"), TextKind::kNmea);
  EXPECT_EQ(classifyText('#', "MODE,1,GPS;MODE ROVER"), TextKind::kUnicoreAscii);
}

TEST(Protocol, ParsesConfigLines)
{
  const auto c = parseConfigLine("CONFIG,PPS,CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0");
  ASSERT_TRUE(c);
  EXPECT_EQ(c->item, "PPS");
  EXPECT_EQ(c->command, "CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0");
  EXPECT_FALSE(parseConfigLine("CONFIG,"));
}

TEST(Protocol, ParsesLogListInBothLayouts)
{
  // Manual example layout: "MESSAGE PORT PERIOD" after '<'.
  auto l = parseLogList("UNILOGLIST,66,GPS,FINE,2203,447089000,0,0,18,33;\r\n<     3\r\n"
      "<     PSRPOSA COM1 1\r\n<     GPGGA COM1 1\r\n<     HWSTATUSA COM1 1");
  ASSERT_EQ(l.size(), 3u);
  EXPECT_EQ(l[0].message, "PSRPOSA");
  EXPECT_EQ(l[0].port, "COM1");
  EXPECT_DOUBLE_EQ(l[0].period_s, 1.0);
  // Table layout: "LOG PORT MESSAGE TRIGGER PERIOD".
  l = parseLogList("UNILOGLIST,66,GPS,FINE,1,2,0,0,18,33;<2<LOG COM1 BESTNAVB ONTIME 0.1"
      "<LOG COM2 GPGGA ONTIME 0.2");
  ASSERT_EQ(l.size(), 2u);
  EXPECT_EQ(l[0].port, "COM1");
  EXPECT_EQ(l[0].message, "BESTNAVB");
  EXPECT_EQ(l[0].trigger, "ONTIME");
  EXPECT_NEAR(l[0].period_s, 0.1, 1e-12);
  EXPECT_EQ(l[1].port, "COM2");
}

TEST(Protocol, ParsesMode)
{
  EXPECT_EQ(*parseMode("MODE,81,GPS,FINE,2230,547967000,0,0,18,518;MODE ROVER SURVEY,"),
    "MODE ROVER SURVEY");
  EXPECT_FALSE(parseMode("VERSIONA,1;x"));
}

TEST(Protocol, ComparesCommandsByMeaning)
{
  EXPECT_TRUE(sameCommand("CONFIG HEADING LENGTH 100 5", "config  heading length 100.0 5.00"));
  EXPECT_FALSE(sameCommand("CONFIG HEADING LENGTH 100 5", "CONFIG HEADING LENGTH 101 5"));
  EXPECT_FALSE(sameCommand("MODE ROVER UAV", "MODE ROVER SURVEY"));
  EXPECT_FALSE(sameCommand("MODE ROVER", "MODE ROVER UAV"));
  EXPECT_EQ(normalizeCommand("  mode  rover uav "), "MODE ROVER UAV");
}

TEST(Protocol, PeriodText)
{
  EXPECT_EQ(periodText(20.0), "0.05");
  EXPECT_EQ(periodText(10.0), "0.1");
  EXPECT_EQ(periodText(1.0), "1");
  EXPECT_EQ(periodText(5.0), "0.2");
}

TEST(Protocol, TimeStatusAndEnums)
{
  EXPECT_TRUE(timeIsFine(160));
  EXPECT_TRUE(timeIsFine(180));
  EXPECT_FALSE(timeIsFine(20));
  EXPECT_STREQ(timeStatusName(160), "FINE");
  EXPECT_STREQ(posTypeName(50), "NARROW_INT");
  EXPECT_STREQ(solStatusName(1), "INSUFFICIENT_OBS");
  EXPECT_EQ(*expectedPayloadSize(2118), 120u);
  EXPECT_FALSE(expectedPayloadSize(12));
}
