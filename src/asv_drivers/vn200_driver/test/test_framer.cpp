#include <gtest/gtest.h>

#include <cstring>
#include <random>
#include <string>

#include "packet_builder.hpp"
#include "vn200_driver/framer.hpp"
#include "vn200_driver/protocol.hpp"

using namespace vn200;

namespace
{
std::vector<uint8_t> fast(uint64_t t, float roll = 1.0f)
{
  return test::makeFastPacket(t, 45, 2, roll, {0.01f, 0.02f, 0.03f}, {0.1f, 0.2f, -9.8f}, 0x0006);
}

std::vector<uint8_t> ascii(const std::string & body)
{
  const std::string s = makeCommand(body);
  return {s.begin(), s.end()};
}

void append(std::vector<uint8_t> & a, const std::vector<uint8_t> & b)
{
  a.insert(a.end(), b.begin(), b.end());
}

std::vector<Frame> drain(Framer & f)
{
  std::vector<Frame> out;
  Frame fr;
  while (f.pop(fr)) {
    out.push_back(fr);
  }
  return out;
}

uint64_t timeOf(const Frame & f)
{
  uint64_t t;
  std::memcpy(&t, f.bytes.data() + 6, 8);  // sync, groups, 2 field words, then TimeStartup
  return t;
}
}  // namespace

TEST(Framer, ArbitraryChunkingRecoversEveryFrameInOrder)
{
  std::vector<uint8_t> stream;
  for (int i = 0; i < 50; ++i) {
    append(stream, fast(1000 + i));
    if (i % 7 == 3) {
      append(stream, ascii("VNRRG,01,VN-200T-CR"));
    }
  }
  std::mt19937 rng(7);
  Framer framer;
  size_t pos = 0;
  while (pos < stream.size()) {
    const size_t n = std::min<size_t>(1 + rng() % 40, stream.size() - pos);
    framer.push(stream.data() + pos, n, int64_t(pos));
    pos += n;
  }
  const auto frames = drain(framer);
  size_t binaries = 0, asciis = 0;
  uint64_t expect = 1000;
  for (const auto & f : frames) {
    if (f.kind == Frame::Kind::kBinary) {
      EXPECT_EQ(timeOf(f), expect++);
      ++binaries;
    } else {
      ++asciis;
    }
  }
  EXPECT_EQ(binaries, 50u);
  EXPECT_EQ(asciis, 7u);
  EXPECT_EQ(framer.stats().crc_errors, 0u);
  EXPECT_EQ(framer.stats().discarded_bytes, 0u);
}

TEST(Framer, DollarAndSyncBytesInsidePayloadDoNotConfuse)
{
  // 0x24 is '$' and 0xFA the sync byte; plant both inside the payload.
  float tricky;
  const uint8_t raw[4] = {0x24, 0xFA, 0x0A, 0x24};
  std::memcpy(&tricky, raw, 4);
  std::vector<uint8_t> stream;
  for (int i = 0; i < 10; ++i) {
    append(stream, test::makeFastPacket(i, tricky, tricky, tricky, {tricky, tricky, tricky},
      {tricky, tricky, tricky}, 0x24FA));
  }
  Framer framer;
  framer.push(stream.data(), stream.size(), 0);
  const auto frames = drain(framer);
  ASSERT_EQ(frames.size(), 10u);
  for (const auto & f : frames) {
    EXPECT_EQ(f.kind, Frame::Kind::kBinary);
  }
}

TEST(Framer, CorruptedPacketIsDroppedAndNeighboursSurvive)
{
  std::vector<std::vector<uint8_t>> packets;
  std::vector<uint8_t> stream;
  for (int i = 0; i < 5; ++i) {
    packets.push_back(fast(100 + i));
  }
  packets[2][20] ^= 0x40;  // flip a bit inside packet 2's payload
  for (const auto & p : packets) {
    append(stream, p);
  }
  Framer framer;
  framer.push(stream.data(), stream.size(), 0);
  const auto frames = drain(framer);
  ASSERT_EQ(frames.size(), 4u);
  EXPECT_EQ(timeOf(frames[0]), 100u);
  EXPECT_EQ(timeOf(frames[1]), 101u);
  EXPECT_EQ(timeOf(frames[2]), 103u);
  EXPECT_EQ(timeOf(frames[3]), 104u);
  EXPECT_GE(framer.stats().crc_errors, 1u);
}

TEST(Framer, DroppedBytesResync)
{
  std::vector<uint8_t> stream;
  for (int i = 0; i < 5; ++i) {
    auto p = fast(200 + i);
    if (i == 1) {
      p.erase(p.begin() + 10, p.begin() + 13);  // lost bytes on the wire
    }
    append(stream, p);
  }
  Framer framer;
  framer.push(stream.data(), stream.size(), 0);
  const auto frames = drain(framer);
  ASSERT_EQ(frames.size(), 4u);
  EXPECT_EQ(timeOf(frames[1]), 202u);
}

TEST(Framer, LeadingGarbageWithFalseSyncBytes)
{
  std::vector<uint8_t> stream = {0xFA, 0x01, 0x00, 0x00, 0xFA, 0x7F, 0x13, '$', 'V', 'N', 0x00, 0xFA};
  append(stream, fast(1));
  append(stream, ascii("VNWRG,06,0"));
  append(stream, fast(2));
  Framer framer;
  framer.push(stream.data(), stream.size(), 0);
  const auto frames = drain(framer);
  ASSERT_EQ(frames.size(), 3u);
  EXPECT_EQ(frames[1].kind, Frame::Kind::kAscii);
}

TEST(Framer, StalledPartialFrameIsAbandoned)
{
  // A false sync claiming a long packet, then silence: without the stall timeout, the ASCII
  // reply that follows would be held hostage until enough bytes arrived.
  std::vector<uint8_t> head = {0xFA, 0x01, 0xFF, 0x0F};
  Framer framer;
  framer.setStallTimeoutNs(10'000'000);
  framer.push(head.data(), head.size(), 0);
  const auto reply = ascii("VNRRG,01,VN-200T-CR");
  framer.push(reply.data(), reply.size(), 1'000'000);
  EXPECT_TRUE(drain(framer).empty());
  framer.checkStall(20'000'000);
  const auto frames = drain(framer);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].kind, Frame::Kind::kAscii);
  EXPECT_GE(framer.stats().stalls, 1u);
}

TEST(Framer, RandomCorruptionNeverYieldsBadFrames)
{
  std::mt19937 rng(1234);
  std::vector<uint8_t> stream;
  for (int i = 0; i < 2000; ++i) {
    append(stream, fast(10'000 + i));
  }
  int flips = 0;
  for (auto & b : stream) {
    if (rng() % 2000 == 0) {
      b ^= static_cast<uint8_t>(1u << (rng() % 8));
      ++flips;
    }
  }
  Framer framer;
  framer.push(stream.data(), stream.size(), 0);
  const auto frames = drain(framer);
  // Every surviving frame must be one of the originals (CRC guarantees it), in order.
  uint64_t last = 0;
  for (const auto & f : frames) {
    ASSERT_EQ(f.kind, Frame::Kind::kBinary);
    const uint64_t t = timeOf(f);
    EXPECT_GT(t, last);
    EXPECT_LT(t, 12'000u);
    last = t;
  }
  EXPECT_GT(frames.size(), 2000u - size_t(flips) - 5);
}
