#include <gtest/gtest.h>

#include <random>
#include <string>
#include <vector>

#include "frame_builder.hpp"
#include "um982_driver/framer.hpp"

using namespace um982;
using namespace um982::test;

namespace
{
std::vector<Frame> drain(Framer & f)
{
  std::vector<Frame> out;
  Frame x;
  while (f.pop(x)) {out.push_back(x);}
  return out;
}

void push(Framer & f, const std::vector<uint8_t> & b, int64_t t = 0)
{
  f.push(b.data(), b.size(), t);
}
}  // namespace

TEST(Framer, BinaryFrameRoundTrip)
{
  Framer f;
  push(f, bestNavFrame(sampleNav()));
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].kind, Frame::Kind::kBinary);
  EXPECT_EQ(out[0].bytes.size(), 148u);
  EXPECT_EQ(f.stats().discarded_bytes, 0u);
}

TEST(Framer, FrameSplitAcrossReads)
{
  Framer f;
  const auto b = headingFrame(sampleHeading());
  for (std::size_t i = 0; i < b.size(); ++i) {
    f.push(&b[i], 1, static_cast<int64_t>(i));
  }
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].rx_time_ns, static_cast<int64_t>(b.size() - 1));  // stamped at the last byte
}

TEST(Framer, MixedTextAndBinary)
{
  Framer f;
  std::vector<uint8_t> s;
  auto add = [&](const std::vector<uint8_t> & x) {s.insert(s.end(), x.begin(), x.end());};
  add(bytes(dollarLine("GNGGA,000001.00,2346.848,N,09025.230,E,1,32,0.6,10.0,M,-55.0,M,,")));
  add(bestNavFrame(sampleNav()));
  add(bytes(dollarLine("command,BESTNAVB COM1 0.1,response: OK")));
  add(bytes(hashLog("MODE,81,GPS,FINE,2230,547967000,0,0,18,518;MODE ROVER UAV,")));
  add(headingFrame(sampleHeading()));
  add(bytes(dollarLine("CONFIG,PPS,CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0")));
  push(f, s);
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 6u);
  EXPECT_EQ(out[0].text.kind, TextKind::kNmea);
  EXPECT_EQ(out[1].kind, Frame::Kind::kBinary);
  EXPECT_EQ(out[2].text.kind, TextKind::kCommandReply);
  EXPECT_EQ(out[3].text.kind, TextKind::kUnicoreAscii);
  EXPECT_EQ(out[3].text.text.rfind("MODE,", 0), 0u);
  EXPECT_EQ(out[4].kind, Frame::Kind::kBinary);
  EXPECT_EQ(out[5].text.kind, TextKind::kConfig);
  EXPECT_EQ(f.stats().discarded_bytes, 0u);
}

TEST(Framer, TwoHexChecksumOnHashLog)
{
  // The manual shows "#MODE,...*1B": an XOR checksum on a '#' log. Accept either.
  std::string body = "MODE,81,GPS,FINE,2230,547967000,0,0,18,518;MODE ROVER SURVEY,";
  char cs[8];
  std::snprintf(cs, sizeof(cs), "*%02X\r\n", xorChecksum(body));
  Framer f;
  push(f, bytes("#" + body + cs));
  ASSERT_EQ(drain(f).size(), 1u);
}

TEST(Framer, MultiLineLogList)
{
  const std::string body = "UNILOGLIST,66,GPS,FINE,2203,447089000,0,0,18,33;\r\n<     2\r\n"
    "<     BESTNAVB COM1 0.1\r\n<     UNIHEADINGB COM1 0.1";
  Framer f;
  push(f, bytes(hashLog(body) + dollarLine("GNGGA,1")));
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 2u);
  const auto l = parseLogList(out[0].text.text);
  ASSERT_EQ(l.size(), 2u);
  EXPECT_EQ(l[1].message, "UNIHEADINGB");
}

TEST(Framer, BadChecksumsRejected)
{
  Framer f;
  std::string good = dollarLine("command,UNLOG,response: OK");
  good[good.size() - 3] = good[good.size() - 3] == '0' ? '1' : '0';
  push(f, bytes(good));
  EXPECT_TRUE(drain(f).empty());
  EXPECT_GE(f.stats().text_errors, 1u);

  auto b = bestNavFrame(sampleNav());
  b[60] ^= 0x01;
  push(f, b);
  EXPECT_TRUE(drain(f).empty());
  EXPECT_EQ(f.stats().crc_errors, 1u);
}

TEST(Framer, UnknownIdOrWrongLengthNeverSwallowsTheNextFrame)
{
  Framer f;
  // A false sync claiming a huge payload of an unknown ID, then a real frame.
  std::vector<uint8_t> s = {0xAA, 0x44, 0xB5, 0x50, 0x0C, 0x00, 0xEC, 0x08};
  const auto real = headingFrame(sampleHeading());
  s.insert(s.end(), real.begin(), real.end());
  push(f, s);
  auto out = drain(f);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].bytes, real);

  // Known ID with the wrong length.
  std::vector<uint8_t> w = {0xAA, 0x44, 0xB5, 0x50, 0x46, 0x08, 0x10, 0x00};
  w.insert(w.end(), real.begin(), real.end());
  push(f, w);
  out = drain(f);
  ASSERT_EQ(out.size(), 1u);
}

TEST(Framer, ResyncsThroughRandomCorruption)
{
  std::mt19937 rng(7);
  std::vector<uint8_t> stream;
  std::vector<std::vector<uint8_t>> sent;
  for (int i = 0; i < 400; ++i) {
    HeaderSpec h;
    h.ms = 100000 + static_cast<uint32_t>(i) * 100;
    auto fr = (i % 2) ? headingFrame(sampleHeading(), h) : bestNavFrame(sampleNav(), h);
    sent.push_back(fr);
    stream.insert(stream.end(), fr.begin(), fr.end());
    if (i % 7 == 0) {
      const auto t = bytes(dollarLine("GNRMC,1,A"));
      stream.insert(stream.end(), t.begin(), t.end());
    }
  }
  // Flip one bit in ~2% of frames' worth of bytes.
  std::uniform_int_distribution<std::size_t> pos(0, stream.size() - 1);
  for (int k = 0; k < 8; ++k) {
    stream[pos(rng)] ^= static_cast<uint8_t>(1u << (k % 8));
  }
  Framer f;
  std::size_t i = 0;
  while (i < stream.size()) {
    const std::size_t n = std::min<std::size_t>(1 + rng() % 300, stream.size() - i);
    f.push(&stream[i], n, 0);
    i += n;
  }
  std::size_t binary = 0;
  for (const auto & fr : drain(f)) {
    if (fr.kind == Frame::Kind::kBinary) {
      ++binary;
      // Every emitted frame is one that was sent, byte for byte.
      bool known = false;
      for (const auto & s : sent) {known |= (s == fr.bytes);}
      EXPECT_TRUE(known);
    }
  }
  EXPECT_GE(binary, 390u);   // at most 8 frames damaged
  EXPECT_LE(binary, 400u);
}

TEST(Framer, StallDropsAPartialFrame)
{
  Framer f;
  f.setStallTimeoutNs(100);
  auto fr = bestNavFrame(sampleNav());
  f.push(fr.data(), 30, 0);   // header + part of the payload, then silence
  EXPECT_TRUE(drain(f).empty());
  f.checkStall(1000);
  // The partial frame is gone; a new complete one goes through.
  auto next = headingFrame(sampleHeading());
  f.push(next.data(), next.size(), 2000);
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].bytes, next);
  EXPECT_GE(f.stats().stalls, 1u);
}

TEST(Framer, BinaryBytesInsideATextLineAreRejected)
{
  Framer f;
  std::vector<uint8_t> s = {'$', 'G', 'N', 0x01, 0xFF};
  const auto real = bestNavFrame(sampleNav());
  s.insert(s.end(), real.begin(), real.end());
  push(f, s);
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].kind, Frame::Kind::kBinary);
}

TEST(Framer, RealRepliesFromFirmwareR410Build25623)
{
  // Captured from our UM982 (GNSS.STORE ELT0213, firmware R4.10Build25623) on 2026-11-29 after
  // "UNLOG", "CONFIG", "MODE", "UNILOGLIST". Its 2-digit checksums XOR the sync character
  // too, and UNILOGLIST has no checksum at all.
  const std::string capture =
    "$command,UNLOG,response: OK*01\r\n"
    "$command,CONFIG,response: OK*54\r\n"
    "$CONFIG,HEADING,CONFIG HEADING RELIABILITY 3*67\r\n"
    "$CONFIG,HEADING,CONFIG HEADING FIXLENGTH*6F\r\n"
    "$CONFIG,PPS,CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0*6E\r\n"
    "$CONFIG,SIGNALGROUP,CONFIG SIGNALGROUP 4 5*05\r\n"
    "$CONFIG,COM1,CONFIG COM1 115200*23\r\n"
    "$command,MODE,response: OK*5D\r\n"
    "#MODE,98,GPS,UNKNOWN,1,462000,25623,0,18,979;MODE ROVER UAV,*04\r\n"
    "$command,UNILOGLIST,response: OK*4A\r\n"
    "#UNILOGLIST,98,GPS,UNKNOWN,1,463000,25623,0,18,979;\r\n"
    "<\t0\r\n"
    "\r\n";
  Framer f;
  push(f, bytes(capture));
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 11u);
  EXPECT_EQ(f.stats().text_errors, 0u);
  EXPECT_EQ(f.stats().discarded_bytes, 0u);
  auto r = parseCommandReply(out[0].text.text);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->echo, "UNLOG");
  EXPECT_TRUE(r->ok());
  EXPECT_EQ(out[2].text.kind, TextKind::kConfig);
  const auto pps = parseConfigLine(out[4].text.text);
  ASSERT_TRUE(pps);
  EXPECT_TRUE(sameCommand(pps->command, "CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0"));
  EXPECT_EQ(*parseMode(out[8].text.text), "MODE ROVER UAV");
  EXPECT_TRUE(out[8].text.checked);
  EXPECT_EQ(out[10].text.text.rfind("UNILOGLIST,", 0), 0u);
  EXPECT_FALSE(out[10].text.checked);
  EXPECT_TRUE(parseLogList(out[10].text.text).empty());   // "0" logs
}

TEST(Framer, RealLogListWithTabsAndBinaryAround)
{
  // `um982_probe --raw --send UNILOGLIST` on our unit, 2026-11-29: '<' then a TAB, a trailing
  // space, an empty line at the end; binary frames before and after.
  const std::string list =
    "#UNILOGLIST,97,GPS,UNKNOWN,1,1423500,25623,0,18,33;\r\n"
    "<\t3\r\n"
    "<\tBESTNAVB COM1 0.1 \r\n"
    "<\tUNIHEADINGB COM1 0.1 \r\n"
    "<\tRECTIMEB COM1 1 \r\n"
    "\r\n";
  const auto real = headingFrame(sampleHeading());
  std::vector<uint8_t> b(real);
  const auto l = bytes("$command,UNILOGLIST,response: OK*4A\r\n" + list);
  b.insert(b.end(), l.begin(), l.end());
  b.insert(b.end(), real.begin(), real.end());
  Framer f;
  push(f, b);
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 4u);
  EXPECT_EQ(f.stats().discarded_bytes, 0u);
  const auto logs = parseLogList(out[2].text.text);
  ASSERT_EQ(logs.size(), 3u);
  EXPECT_EQ(logs[0].message, "BESTNAVB");
  EXPECT_EQ(logs[0].port, "COM1");
  EXPECT_DOUBLE_EQ(logs[0].period_s, 0.1);
  EXPECT_EQ(logs[2].message, "RECTIMEB");
  EXPECT_DOUBLE_EQ(logs[2].period_s, 1.0);
  EXPECT_EQ(out[3].bytes, real);
}

TEST(Framer, TabNeverAcceptedInDollarLines)
{
  Framer f;
  push(f, bytes("$command,UN\tLOG,response: OK*01\r\n"));
  EXPECT_TRUE(drain(f).empty());
}

TEST(Framer, UncheckedLogListWithEntriesThenMoreData)
{
  const std::string s =
    "#UNILOGLIST,98,GPS,FINE,2400,1000,25623,0,18,979;\r\n<\t2\r\n"
    "<\tBESTNAVB COM1 0.1 \r\n<\tUNIHEADINGB COM1 0.1 \r\n\r\n";
  Framer f;
  auto b = bytes(s);
  const auto real = headingFrame(sampleHeading());
  b.insert(b.end(), real.begin(), real.end());
  push(f, b);
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 2u);
  const auto l = parseLogList(out[0].text.text);
  ASSERT_EQ(l.size(), 2u);
  EXPECT_EQ(l[1].message, "UNIHEADINGB");
  EXPECT_EQ(out[1].bytes, real);
}

TEST(Framer, OnlyUniloglistMayComeWithoutChecksum)
{
  Framer f;
  push(f, bytes("#MODE,98,GPS,UNKNOWN,1,462000,25623,0,18,979;\r\n<   x\r\n\r\n$command,UNLOG,response: OK*01\r\n"));
  const auto out = drain(f);
  ASSERT_EQ(out.size(), 1u);   // only the reply; the unchecked MODE block is rejected
  EXPECT_EQ(out[0].text.kind, TextKind::kCommandReply);
}
