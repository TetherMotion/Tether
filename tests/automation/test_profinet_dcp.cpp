/* PROFINET DCP wire codec tests: header/block encoding, block walking,
 * padding, malformed-input rejection. */
#include <gtest/gtest.h>
#include "tether/automation/profinet/Dcp.hpp"

using namespace tether::automation::profinet;

TEST(ProfinetDcp, HeaderLayout) {
    uint8_t h[12];
    EXPECT_EQ(dcpHeader(h, DCP_FID_IDENT_REQ, DCP_SVC_IDENT,
                        DCP_TYPE_REQ, 0x12345678, 4), 12u);
    EXPECT_EQ(dcpRd16(h), DCP_FID_IDENT_REQ);
    EXPECT_EQ(h[2], DCP_SVC_IDENT);
    EXPECT_EQ(h[3], DCP_TYPE_REQ);
    EXPECT_EQ(uint32_t(h[4] << 24 | h[5] << 16 | h[6] << 8 | h[7]),
              0x12345678u);
    EXPECT_EQ(dcpRd16(h + 8), 0);   /* response delay */
    EXPECT_EQ(dcpRd16(h + 10), 4);
}

TEST(ProfinetDcp, SelectorAndBlockEncoding) {
    uint8_t sel[4];
    EXPECT_EQ(dcpEncodeSelector(sel, 0xFF, 0xFF), 4u);
    EXPECT_EQ(sel[0], 0xFF);
    EXPECT_EQ(dcpRd16(sel + 2), 0);

    uint8_t blk[16];
    const uint8_t payload[3] = {1, 2, 3};
    EXPECT_EQ(dcpEncodeBlock(blk, 0x02, 0x02, payload, 3), 9u);
    EXPECT_EQ(blk[0], 0x02);
    EXPECT_EQ(dcpRd16(blk + 2), 5);     /* len = 2 info + 3 data */
    EXPECT_EQ(dcpRd16(blk + 4), 0);     /* request info */
    EXPECT_EQ(blk[6], 1);
    EXPECT_EQ(blk[8], 3);
}

TEST(ProfinetDcp, WalkBlocksDecodesSequenceWithPadding) {
    /* two blocks: len 3+2=5 (odd -> padded) and len 2+2=4 */
    uint8_t resp[64];
    size_t pos = 0;
    const uint8_t d1[3] = {0xAA, 0xBB, 0xCC};
    const uint8_t d2[2] = {0x11, 0x22};
    /* hand-encode with info nonzero to test recovery */
    resp[pos++] = 0x02; resp[pos++] = 0x02;
    dcpWr16(resp + pos, 5); pos += 2;
    dcpWr16(resp + pos, 0x1234); pos += 2;
    memcpy(resp + pos, d1, 3); pos += 3;
    resp[pos++] = 0;  /* even padding */
    resp[pos++] = 0x02; resp[pos++] = 0x03;
    dcpWr16(resp + pos, 4); pos += 2;
    dcpWr16(resp + pos, 0); pos += 2;
    memcpy(resp + pos, d2, 2); pos += 2;

    int count = 0;
    DcpBlock first;
    ASSERT_TRUE(dcpWalkBlocks(resp, pos, [&](const DcpBlock& b) {
        if (count == 0) first = b;
        ++count;
        return false;
    }));
    EXPECT_EQ(count, 2);
    EXPECT_EQ(first.option, 0x02);
    EXPECT_EQ(first.sub, 0x02);
    EXPECT_EQ(first.info, 0x1234);
    ASSERT_EQ(first.len, 3u);
    EXPECT_EQ(first.data[0], 0xAA);
    EXPECT_EQ(first.data[2], 0xCC);
}

TEST(ProfinetDcp, WalkBlocksRejectsTruncation) {
    uint8_t bad[6] = {0x02, 0x02, 0x00, 0x40, 0x00, 0x00}; /* len 64 > avail */
    EXPECT_FALSE(dcpWalkBlocks(bad, sizeof bad, [&](const DcpBlock&) {
        return false;
    }));
    uint8_t shortlen[6] = {0x02, 0x02, 0x00, 0x01, 0x00, 0x00}; /* len < 2 */
    EXPECT_FALSE(dcpWalkBlocks(shortlen, sizeof shortlen, [&](const DcpBlock&) {
        return false;
    }));
}
