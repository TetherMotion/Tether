/* EtherNet/IP encapsulation/CIP wire-format golden tests. */
#include <gtest/gtest.h>
#include "tether/automation/eip/Enip.hpp"

using namespace tether::automation::eip;

TEST(EnipCodec, EncapHeaderGolden) {
    uint8_t h[24];
    encapHeader(h, CMD_REGISTER_SESS, 4, 0x11223344);
    EXPECT_EQ(h[0], 0x65);
    EXPECT_EQ(h[1], 0x00);
    EXPECT_EQ(rd16le(h + 2), 4);
    EXPECT_EQ(rd32le(h + 4), 0x11223344u);
    EncapHeader p;
    ASSERT_TRUE(parseEncapHeader(h, p));
    EXPECT_EQ(p.cmd, CMD_REGISTER_SESS);
    EXPECT_EQ(p.session, 0x11223344u);
    EXPECT_EQ(p.status, 0u);
    for (int i = 12; i < 24; ++i) EXPECT_EQ(h[i], 0);
}

TEST(EnipCodec, SegmentWidthForms) {
    uint8_t out[8];
    /* 8-bit form for values < 256 */
    ASSERT_EQ(cipSegment(out, sizeof out, SEG_CLASS, 4), 2u);
    EXPECT_EQ(out[0], 0x20);
    EXPECT_EQ(out[1], 4);
    /* 16-bit form for 256+: tag | 1, pad byte, LE16 */
    ASSERT_EQ(cipSegment(out, sizeof out, SEG_INSTANCE, 300), 4u);
    EXPECT_EQ(out[0], 0x25);
    EXPECT_EQ(out[1], 0);
    EXPECT_EQ(rd16le(out + 2), 300);
}

TEST(EnipCodec, CipRequestGolden) {
    /* GET_ATTR class 4 instance 100 attr 3 — all 8-bit forms:
       svc, words(3), 20 04, 24 64, 30 03 */
    uint8_t out[16];
    const size_t n = cipRequest(out, sizeof out, SVC_GET_ATTR, 4, 100, 3,
                                nullptr, 0);
    ASSERT_EQ(n, 8u);
    EXPECT_EQ(out[0], 0x0E);
    EXPECT_EQ(out[1], 3);        /* 6 path bytes / 2 */
    EXPECT_EQ(out[2], 0x20);
    EXPECT_EQ(out[3], 4);
    EXPECT_EQ(out[4], 0x24);
    EXPECT_EQ(out[5], 100);
    EXPECT_EQ(out[6], 0x30);
    EXPECT_EQ(out[7], 3);
}

TEST(EnipCodec, RrDataBodyLayout) {
    uint8_t cip[2] = {0x0E, 0x01};
    uint8_t body[32];
    const size_t n = sendRrDataBody(body, sizeof body, cip, 2);
    ASSERT_EQ(n, 18u);
    EXPECT_EQ(rd32le(body), 0u);          /* interfaceHandle */
    EXPECT_EQ(rd16le(body + 4), 10);      /* timeout */
    EXPECT_EQ(rd16le(body + 6), 2);       /* itemCount */
    EXPECT_EQ(rd16le(body + 8), ITEM_NULL_ADDR);
    EXPECT_EQ(rd16le(body + 12), ITEM_UNCONNECTED);
    EXPECT_EQ(rd16le(body + 14), 2);      /* cip len */
}

TEST(EnipCodec, RrDataResponseWalk) {
    /* interfaceHandle 4 + timeout 2 + count 2 +
       item1 null-addr len 0 + item2 unconn len 4: svc res gstat asz */
    const uint8_t resp[24] = {
        0, 0, 0, 0, 0, 0, 2, 0,
        0x00, 0x00, 0, 0,
        0xB2, 0x00, 4, 0, 0x8E, 0, 0, 0,
        0xAA, 0xBB, 0, 0};
    const uint8_t* cip; size_t cl;
    ASSERT_TRUE(parseRrDataResponse(resp, sizeof resp, &cip, &cl));
    ASSERT_EQ(cl, 4u);
    EXPECT_EQ(cip[0], 0x8E);
    CipReply r;
    ASSERT_TRUE(parseCipReply(cip, cl, r));
    EXPECT_EQ(r.service, 0x8E);
    EXPECT_EQ(r.generalStatus, 0);
    EXPECT_EQ(r.dataLen, 0u);
    /* truncated second item */
    EXPECT_FALSE(parseRrDataResponse(resp, 18, &cip, &cl));
}
