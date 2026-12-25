/* sACN (E1.31) wire-format golden tests. */
#include <gtest/gtest.h>
#include "tether/automation/sacn/E131.hpp"

using namespace tether::automation::sacn;

static const uint8_t CID[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};

TEST(E131Codec, DataPacketGoldenLayout) {
    const uint8_t dmx[4] = {10, 20, 30, 40};
    DataPacket p{};
    p.cid = CID; p.name = "testsrc"; p.priority = 100;
    p.syncAddr = 0; p.seq = 7; p.options = 0;
    p.universe = 1; p.startCode = 0; p.dmx = dmx; p.dmxLen = 4;
    const auto v = buildDataPacket(p);
    ASSERT_EQ(v.size(), 130u);
    /* ACN preamble */
    EXPECT_EQ(v[0], 0x00);
    EXPECT_EQ(v[1], 0x10);
    EXPECT_EQ(v[4], 'A');
    EXPECT_EQ(v[5], 'S');
    EXPECT_EQ(v[6], 'C');
    EXPECT_EQ(v[7], '-');
    /* root vector = data */
    EXPECT_EQ(get32be(v.data() + 18), VEC_DATA);
    /* framing vector at 40 */
    EXPECT_EQ(get32be(v.data() + 40), VEC_FRAME_DATA);
    /* source name at 44 */
    EXPECT_EQ(memcmp(v.data() + 44, "testsrc", 7), 0);
    EXPECT_EQ(v[44 + 63], 0);    /* NUL padded to 64 */
    /* priority/seq/universe */
    EXPECT_EQ(v[108], 100);
    EXPECT_EQ(v[111], 7);
    EXPECT_EQ(get16be(v.data() + 113), 1);
    /* DMP layer */
    EXPECT_EQ(v[117], VEC_DMP_SET);
    EXPECT_EQ(v[118], 0xa1);
    EXPECT_EQ(get16be(v.data() + 123), 5);  /* 4 slots + start code */
    EXPECT_EQ(v[125], 0);                   /* start code */
    EXPECT_EQ(v[126], 10);
    EXPECT_EQ(v[129], 40);
}

TEST(E131Codec, DataPacketRoundTrip) {
    const uint8_t dmx[3] = {1, 2, 3};
    DataPacket p{};
    p.cid = CID; p.name = "x"; p.priority = 90; p.syncAddr = 5;
    p.seq = 3; p.options = OPT_PREVIEW; p.universe = 42;
    p.startCode = 0; p.dmx = dmx; p.dmxLen = 3;
    const auto v = buildDataPacket(p);
    uint32_t vec = 0;
    ASSERT_TRUE(parseRoot(v.data(), v.size(), vec));
    EXPECT_EQ(vec, VEC_DATA);
    ParsedData d;
    ASSERT_TRUE(parseDataPacket(v.data(), v.size(), d));
    EXPECT_EQ(d.universe, 42);
    EXPECT_EQ(d.priority, 90);
    EXPECT_EQ(d.seq, 3);
    EXPECT_EQ(d.syncAddr, 5);
    EXPECT_TRUE(d.options & OPT_PREVIEW);
    ASSERT_EQ(d.dmxLen, 3u);
    EXPECT_EQ(d.dmx[2], 3);
    EXPECT_EQ(memcmp(d.name, "x", 1), 0);
}

TEST(E131Codec, ParseDataRejectsTruncation) {
    const uint8_t dmx[2] = {0, 0};
    DataPacket p{};
    p.cid = CID; p.name = "x"; p.priority = 100; p.syncAddr = 0;
    p.seq = 0; p.options = 0; p.universe = 1; p.startCode = 0;
    p.dmx = dmx; p.dmxLen = 2;
    const auto v = buildDataPacket(p);
    ParsedData d;
    EXPECT_FALSE(parseDataPacket(v.data(), 100, d));  /* < 126 */
    /* corrupt the DMP vector */
    auto bad = v;
    bad[117] = 0x09;
    EXPECT_FALSE(parseDataPacket(bad.data(), bad.size(), d));
}

TEST(E131Codec, SyncPacketRoundTrip) {
    const auto v = buildSyncPacket(CID, 9, 100);
    ASSERT_EQ(v.size(), 49u);
    EXPECT_EQ(get32be(v.data() + 18), VEC_EXT);
    uint8_t seq; uint16_t addr;
    ASSERT_TRUE(parseSyncPacket(v.data(), v.size(), seq, addr));
    EXPECT_EQ(seq, 9);
    EXPECT_EQ(addr, 100);
}

TEST(E131Codec, DiscoveryPacketRoundTrip) {
    const auto v = buildDiscoveryPacket(CID, "src", 7);
    ASSERT_EQ(v.size(), 122u);
    uint8_t page, last; const uint8_t* unis; size_t count;
    ASSERT_TRUE(parseDiscoveryPacket(v.data(), v.size(), page, last,
                                     &unis, &count));
    EXPECT_EQ(page, 0);
    ASSERT_EQ(count, 1u);
    EXPECT_EQ(get16be(unis), 7);
}

TEST(E131Codec, McastUniverseAddress) {
    uint8_t ip[4];
    mcastAddr(1, ip);
    EXPECT_EQ(ip[0], 239);
    EXPECT_EQ(ip[1], 255);
    EXPECT_EQ(ip[2], 0);
    EXPECT_EQ(ip[3], 1);
    mcastAddr(0x1234, ip);
    EXPECT_EQ(ip[2], 0x12);
    EXPECT_EQ(ip[3], 0x34);
}

TEST(E131Codec, RootRejectsBadPreamble) {
    uint8_t bad[64] = {};
    uint32_t vec;
    EXPECT_FALSE(parseRoot(bad, sizeof bad, vec));
}
