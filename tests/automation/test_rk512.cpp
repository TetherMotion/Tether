/* S5 RK512/3964 wire-format golden tests. */
#include <gtest/gtest.h>
#include "tether/automation/s5/Rk512.hpp"

using namespace tether::automation::s5;

TEST(Rk512Codec, Wrap3964BccGolden) {
    /* msg bytes {00 00 45 44}: bcc = 03 ^ 00 ^ 00 ^ 45 ^ 44 = 03^01 = 0x02 */
    const uint8_t msg[4] = {0x00, 0x00, 0x45, 0x44};
    uint8_t out[16];
    ASSERT_EQ(wrap3964(out, sizeof out, msg, 4), 7u);
    EXPECT_EQ(out[0], RK_STX);
    EXPECT_EQ(out[4], 0x44);
    EXPECT_EQ(out[5], 0x02);   /* 03 ^ 00 ^ 00 ^ 45 ^ 44 */
    EXPECT_EQ(out[6], RK_ETX);
    EXPECT_EQ(wrap3964(out, 5, msg, 4), 0u);   /* overflow */
}

TEST(Rk512Codec, Parse3964EmbeddedEtx) {
    /* payload contains a 0x03 byte — false ETX rejected by BCC check */
    uint8_t frame[16];
    const uint8_t msg[5] = {0x00, 0x00, 0x03, 0xAA, 0xBB};
    const size_t n = wrap3964(frame, sizeof frame, msg, 5);
    ASSERT_EQ(n, 8u);
    size_t flen = 0;
    const int r = parse3964(frame, n, sizeof msg, &flen);
    EXPECT_EQ(r, 5);
    EXPECT_EQ(flen, n);
}

TEST(Rk512Codec, Parse3964TruncatedAndResync) {
    uint8_t frame[16];
    const uint8_t msg[4] = {0x00, 0x00, 0x45, 0x44};
    const size_t n = wrap3964(frame, sizeof frame, msg, 4);
    /* missing tail: incomplete */
    size_t flen = 0;
    EXPECT_EQ(parse3964(frame, n - 1, 8, &flen), 0);
    /* bad leader: malformed */
    frame[0] = 0xAA;
    EXPECT_EQ(parse3964(frame, n, 8, &flen), -1);
}

TEST(Rk512Codec, BuildFetchGolden) {
    /* FETCH DB5, byte 10 len 4 -> word offset 5, 2 words */
    Rk512Addr a{10, 4, 5};
    uint8_t cmd[16];
    ASSERT_EQ(buildRk512(cmd, sizeof cmd, false, a, nullptr, 0), 10u);
    EXPECT_EQ(cmd[0], 0x00);
    EXPECT_EQ(cmd[2], RK_TYPE_FETCH);
    EXPECT_EQ(cmd[3], RK_AREA_DB);
    EXPECT_EQ(cmd[4], 5);     /* db */
    EXPECT_EQ(cmd[5], 5);     /* word offset */
    EXPECT_EQ(cmd[7], 2);     /* 2 words */
    EXPECT_EQ(cmd[8], 0xFF);
    EXPECT_EQ(cmd[9], 0xFF);
}

TEST(Rk512Codec, BuildSendPadding) {
    /* SEND 3 bytes -> ceil(3/2)=2 words = 4 payload bytes, tail padded */
    Rk512Addr a{0, 3, 5};
    const uint8_t data[3] = {1, 2, 3};
    uint8_t cmd[16];
    ASSERT_EQ(buildRk512(cmd, sizeof cmd, true, a, data, 3), 14u);
    EXPECT_EQ(cmd[2], RK_TYPE_SEND);
    EXPECT_EQ(cmd[7], 2);
    EXPECT_EQ(cmd[10], 1);
    EXPECT_EQ(cmd[12], 3);
    EXPECT_EQ(cmd[13], 0);   /* zero-padded high byte */
}

TEST(Rk512Codec, ParseResponse) {
    const uint8_t f[6] = {0x00, 0x00, 0x45, 0x00, 0x11, 0x22};
    Rk512Response r;
    ASSERT_TRUE(parseRk512Response(f, sizeof f, r));
    EXPECT_EQ(r.type, 0x45);
    EXPECT_EQ(r.status, 0x00);
    EXPECT_EQ(r.data[0], 0x11);
    const uint8_t shortf[3] = {0, 0, 0};
    EXPECT_FALSE(parseRk512Response(shortf, sizeof shortf, r));
}
