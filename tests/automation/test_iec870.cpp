/* IEC 60870-5-104 wire-format golden tests. */
#include <gtest/gtest.h>
#include "tether/automation/iec870/Iec104.hpp"

using namespace tether::automation::iec870;

TEST(Iec870Codec, UFrameGolden) {
    uint8_t f[6];
    buildUFrame(f, U_STARTDT_ACT);
    const uint8_t want[6] = {0x68, 0x04, 0x07, 0, 0, 0};
    EXPECT_EQ(memcmp(f, want, 6), 0);
}

TEST(Iec870Codec, SFrameSeqEncoding) {
    uint8_t f[6];
    buildSFrame(f, 100);   /* stored shifted left 1: 200 LE */
    EXPECT_EQ(f[2], 0x01);
    EXPECT_EQ(f[4], 200 & 0xFF);
    EXPECT_EQ(f[5], 200 >> 8);
    EXPECT_EQ(decodeSeq(f + 4), 100u);
}

TEST(Iec870Codec, SeqRoundTripMod) {
    uint8_t p[2];
    encodeSeq(p, 32767);
    EXPECT_EQ(decodeSeq(p), 32767u);
    encodeSeq(p, 0);
    EXPECT_EQ(decodeSeq(p), 0u);
}

TEST(Iec870Codec, IFrameGolden) {
    /* ASDU: type 1 (M_SP_NA), vsq 1, cot 3 (2-byte), ca 1 (2-byte) */
    uint8_t asdu[16];
    const size_t an = buildAsdu(asdu, 1, 1, 3, 1, 2, 2, nullptr, 0);
    ASSERT_EQ(an, 6u);
    EXPECT_EQ(asdu[0], 1);
    EXPECT_EQ(asdu[1], 1);
    EXPECT_EQ(asdu[2], 3);
    EXPECT_EQ(asdu[4], 1);

    uint8_t frame[32];
    const size_t n = buildIFrame(frame, sizeof frame, 5, 7, asdu, an);
    ASSERT_EQ(n, 12u);
    EXPECT_EQ(frame[0], 0x68);
    EXPECT_EQ(frame[1], 10);   /* 4 ctrl + 6 asdu */
    EXPECT_EQ(decodeSeq(frame + 2), 5u);
    EXPECT_EQ(decodeSeq(frame + 4), 7u);
}

TEST(Iec870Codec, ApciFormatClassification) {
    EXPECT_EQ(apciFormat(0x00), ApciFormat::I);
    EXPECT_EQ(apciFormat(0x02), ApciFormat::I);
    EXPECT_EQ(apciFormat(0x01), ApciFormat::S);
    EXPECT_EQ(apciFormat(0x07), ApciFormat::U);
    EXPECT_EQ(apciFormat(0x83), ApciFormat::U);
}

TEST(Iec870Codec, FrameLenValidation) {
    const uint8_t u[6] = {0x68, 0x04, 0x07, 0, 0, 0};
    EXPECT_EQ(apciFrameLen(u, sizeof u), 6);
    EXPECT_EQ(apciFrameLen(u, 4), 0);        /* incomplete */
    const uint8_t bad[6] = {0x69, 0x04, 0, 0, 0, 0};
    EXPECT_EQ(apciFrameLen(bad, sizeof bad), -1);  /* bad start char */
    const uint8_t shortf[6] = {0x68, 0x02, 0, 0, 0, 0};
    EXPECT_EQ(apciFrameLen(shortf, sizeof shortf), -1);  /* len < 6 */
}

TEST(Iec870Codec, ParseAsduFieldSizes) {
    /* 1-byte cot, 1-byte ca variant */
    uint8_t asdu[8];
    const uint8_t payload[2] = {0xAA, 0xBB};
    const size_t an = buildAsdu(asdu, 45, 1, 6, 5, 1, 1, payload, 2);
    ASSERT_EQ(an, 6u);
    AsduHeader h;
    ASSERT_TRUE(parseAsdu(asdu, an, 1, 1, h));
    EXPECT_EQ(h.type_id, 45);
    EXPECT_EQ(h.cot, 6u);
    EXPECT_EQ(h.ca, 5u);
    ASSERT_EQ(h.payload_len, 2u);
    EXPECT_EQ(h.payload[0], 0xAA);
    /* truncated: header incomplete */
    EXPECT_FALSE(parseAsdu(asdu, 3, 2, 2, h));
}
