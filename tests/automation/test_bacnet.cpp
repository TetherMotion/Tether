/* BACnet/IP wire-format golden tests. */
#include <gtest/gtest.h>
#include "tether/automation/bacnet/BacnetIp.hpp"

using namespace tether::automation::bacnet;

TEST(BacnetCodec, TagEncodeInlineLen) {
    /* application tag 2 (unsigned), len 1, payload 0x05:
       octet = (2<<4)|1 = 0x21 */
    uint8_t b[8];
    const uint8_t d[1] = {5};
    ASSERT_EQ(putTag(b, false, 2, d, 1), 2u);
    EXPECT_EQ(b[0], 0x21);
    EXPECT_EQ(b[1], 5);
}

TEST(BacnetCodec, TagEncodeExtendedLen) {
    /* len 6 > 4: LVT=5 + one length byte */
    uint8_t b[16];
    const uint8_t d[6] = {1,2,3,4,5,6};
    ASSERT_EQ(putTag(b, false, 4, d, 6), 8u);
    EXPECT_EQ(b[0], 0x45);   /* tag 4, LVT 5 */
    EXPECT_EQ(b[1], 6);      /* extended length */
    EXPECT_EQ(b[2], 1);
}

TEST(BacnetCodec, TagEncodeExtendedTagNum) {
    /* tag number 15+: nibble 0xF, number in next byte */
    uint8_t b[8];
    const uint8_t d[1] = {0};
    ASSERT_EQ(putTag(b, true, 20, d, 1), 3u);
    EXPECT_EQ(b[0], 0xF9);   /* 0xF0 | ctx 0x08 | len 1 */
    EXPECT_EQ(b[1], 20);
}

TEST(BacnetCodec, CtagU32MinimalBytes) {
    uint8_t b[8];
    /* value 5 -> one byte; context tag 1: octet (1<<4)|0x08|len1 = 0x19 */
    ASSERT_EQ(putCtagU32(b, 1, 5), 2u);
    EXPECT_EQ(b[0], 0x19);
    EXPECT_EQ(b[1], 5);
    /* value 300 -> two bytes BE */
    ASSERT_EQ(putCtagU32(b, 1, 300), 3u);
    EXPECT_EQ(b[1], 1);
    EXPECT_EQ(b[2], 44);
    /* zero encodes as single 0 byte */
    ASSERT_EQ(putCtagU32(b, 0, 0), 2u);
    EXPECT_EQ(b[1], 0);
}

TEST(BacnetCodec, CursorRoundTrip) {
    uint8_t b[32];
    const uint8_t d1[1] = {77};
    size_t n = putCtagU32(b, 0, 42);
    n += putTag(b + n, false, 2, d1, 1);
    TagCursor c{b, n, 0};
    bool ctx; uint32_t num; const uint8_t* d; uint32_t len;
    ASSERT_TRUE(c.tag(&ctx, &num, &d, &len));
    EXPECT_TRUE(ctx);
    EXPECT_EQ(num, 0u);
    EXPECT_EQ(u32FromMinBe(d, len), 42u);
    ASSERT_TRUE(c.tag(&ctx, &num, &d, &len));
    EXPECT_FALSE(ctx);
    EXPECT_EQ(num, 2u);
    EXPECT_EQ(d[0], 77);
    EXPECT_TRUE(c.done());
}

TEST(BacnetCodec, CursorTruncationRejected) {
    /* length byte promises more than the buffer holds */
    const uint8_t bad[3] = {0x45, 6, 1};  /* len 6, only 1 payload byte */
    TagCursor c{bad, sizeof bad, 0};
    bool ctx; uint32_t num; const uint8_t* d; uint32_t len;
    EXPECT_FALSE(c.tag(&ctx, &num, &d, &len));
}

TEST(BacnetCodec, ObjIdBytes) {
    /* analog input (type 0) instance 1 -> 0x00000001;
       device (type 8) instance 100 -> (8<<22)|100 */
    EXPECT_EQ(objidBytes(0, 1), 1u);
    EXPECT_EQ(objidBytes(8, 100), (8u << 22) | 100u);
    /* instance masked to 22 bits */
    EXPECT_EQ(objidBytes(0, 0xFFFFFFFFu), 0x3FFFFFu);
}

TEST(BacnetCodec, BvlcHeader) {
    uint8_t b[4];
    putBvlc(b, BVLL_UCAST, 0x1234);
    EXPECT_EQ(b[0], 0x81);
    EXPECT_EQ(b[1], 0x0A);
    EXPECT_EQ(b[2], 0x12);
    EXPECT_EQ(b[3], 0x34);
}
