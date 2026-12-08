/* S7comm/TPKT/COTP golden wire-format tests. */
#include <gtest/gtest.h>
#include "tether/automation/s7/S7comm.hpp"

using namespace tether::automation::s7;

TEST(S7commCodec, TpktWrapLayout) {
    uint8_t out[64];
    const uint8_t payload[3] = {0xAA, 0xBB, 0xCC};
    ASSERT_EQ(tpktWrap(out, sizeof out, payload, 3), 7u);
    EXPECT_EQ(out[0], 0x03);
    EXPECT_EQ(out[1], 0x00);
    EXPECT_EQ(get16(out + 2), 7);
    EXPECT_EQ(out[4], 0xAA);
    /* overflow: cap too small */
    EXPECT_EQ(tpktWrap(out, 5, payload, 3), 0u);
}

TEST(S7commCodec, TpktFrameLenValidation) {
    const uint8_t good[8] = {0x03, 0x00, 0x00, 0x08, 1, 2, 3, 4};
    EXPECT_EQ(tpktFrameLen(good, sizeof good), 8u);
    const uint8_t badver[8] = {0x04, 0x00, 0x00, 0x08, 0, 0, 0, 0};
    EXPECT_EQ(tpktFrameLen(badver, sizeof badver), 0u);
    const uint8_t shortlen[4] = {0x03, 0x00, 0x00, 0x05};  /* len < 7 */
    EXPECT_EQ(tpktFrameLen(shortlen, sizeof shortlen), 0u);
    EXPECT_EQ(tpktFrameLen(good, 2), 0u);  /* header incomplete */
}

TEST(S7commCodec, CotpCrTsapEncoding) {
    uint8_t cr[32];
    /* rack 1 slot 2: TSAP = 0x0100 | (1<<5) | 2 = 0x0122 */
    ASSERT_EQ(cotpCr(cr, sizeof cr, 1, 2), 18u);
    EXPECT_EQ(cr[0], 0x06);   /* LI */
    EXPECT_EQ(cr[1], 0xE0);   /* CR */
    EXPECT_EQ(cr[13], 0x01);  /* called TSAP hi */
    EXPECT_EQ(cr[14], 0x22);  /* called TSAP lo */
    EXPECT_EQ(cr[17], 0x0A);  /* PDU size exponent */
}

TEST(S7commCodec, CotpDtAndTypeChecks) {
    uint8_t dt[16];
    const uint8_t payload[2] = {0x32, 0x01};
    ASSERT_EQ(cotpDt(dt, sizeof dt, payload, 2), 5u);
    EXPECT_TRUE(cotpIsDt(dt, 5));
    EXPECT_FALSE(cotpIsDt(dt, 2));
    const uint8_t cc[4] = {0x02, 0xD0, 0x00, 0x00};
    EXPECT_TRUE(cotpIsCc(cc, 4));
    EXPECT_FALSE(cotpIsDt(cc, 4));
}

TEST(S7commCodec, S7JobHeaderGolden) {
    uint8_t pdu[64];
    const uint8_t param[4] = {0x04, 0x01, 0x12, 0x0A};
    ASSERT_EQ(s7Job(pdu, sizeof pdu, 0x0102, param, 4, nullptr, 0), 14u);
    EXPECT_EQ(pdu[0], 0x32);  /* protocol id */
    EXPECT_EQ(pdu[1], 0x01);  /* Job */
    EXPECT_EQ(get16(pdu + 4), 0x0102);
    EXPECT_EQ(get16(pdu + 6), 4);
    EXPECT_EQ(get16(pdu + 8), 0);
    EXPECT_EQ(pdu[10], 0x04);
}

TEST(S7commCodec, S7ResponseParseAckData) {
    /* AckData: 32 03 0000 ref plen dlen errw param... data... */
    uint8_t pdu[32] = {0x32, 0x03, 0, 0, 0, 7, 0, 2, 0, 4, 0, 0,
                       0x04, 0x01, 0xFF, 0x04};
    S7Response r;
    ASSERT_TRUE(s7ParseResponse(pdu, sizeof pdu, r));
    EXPECT_EQ(r.ref, 7);
    EXPECT_EQ(r.plen, 2);
    EXPECT_EQ(r.dlen, 4);
    EXPECT_EQ(r.errw, 0u);
    EXPECT_EQ(r.param[0], 0x04);
    /* negative: job type is not a response */
    uint8_t job[12] = {0x32, 0x01, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0};
    EXPECT_FALSE(s7ParseResponse(job, sizeof job, r));
}

TEST(S7commCodec, AddrItemByteAccessGolden) {
    /* DB5 area 0x84, byte 10 len 4 -> count 4, addr bits 80 */
    S7AnyAddr a{10, 0xFFFFFFFFu, 4, 5, 0x84};
    uint8_t item[12];
    ASSERT_EQ(s7AddrItem(item, a), 12u);
    EXPECT_EQ(item[0], 0x12);
    EXPECT_EQ(item[1], 0x0A);
    EXPECT_EQ(item[2], 0x10);
    EXPECT_EQ(item[3], 0x02);            /* BYTE transport */
    EXPECT_EQ(get16(item + 4), 4);       /* count */
    EXPECT_EQ(get16(item + 6), 5);       /* db */
    EXPECT_EQ(item[8], 0x84);            /* area */
    EXPECT_EQ(item[9], 0);
    EXPECT_EQ(item[10], 0);
    EXPECT_EQ(item[11], 80);             /* byte 10 * 8 */
}

TEST(S7commCodec, AddrItemBitAccessGolden) {
    S7AnyAddr a{10, 3, 0, 0, 0x83};  /* bit 3 of byte 10 in M area */
    uint8_t item[12];
    ASSERT_EQ(s7AddrItem(item, a), 12u);
    EXPECT_EQ(item[3], 0x01);            /* BIT transport */
    EXPECT_EQ(get16(item + 4), 1);
    EXPECT_EQ(item[11], 83);             /* 10*8+3 */
}

TEST(S7commCodec, WriteDataSectionBitVsByteCounts) {
    uint8_t dbuf[64];
    const uint8_t data[4] = {1, 2, 3, 4};
    /* byte access: length field in bits (4 bytes -> 32) */
    ASSERT_EQ(s7WriteDataSection(dbuf, false, data, 4, 256), 8u);
    EXPECT_EQ(dbuf[1], 0x04);
    EXPECT_EQ(get16(dbuf + 2), 32);
    /* bit access: length is a bit count of 1 */
    ASSERT_EQ(s7WriteDataSection(dbuf, true, data, 1, 256), 5u);
    EXPECT_EQ(dbuf[1], 0x03);
    EXPECT_EQ(get16(dbuf + 2), 1);
}

TEST(S7commCodec, ItemBytesLengthDecode) {
    EXPECT_EQ(s7ItemBytes(0x04, 32), 4u);  /* 32 bits -> 4 bytes */
    EXPECT_EQ(s7ItemBytes(0x05, 17), 3u);  /* ceil */
    EXPECT_EQ(s7ItemBytes(0x03, 1), 1u);   /* bit: bytes as-is */
    EXPECT_EQ(s7ItemBytes(0x09, 8), 8u);   /* octet string: bytes */
}
