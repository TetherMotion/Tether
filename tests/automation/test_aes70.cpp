/* AES70 OCP.1 wire-format golden tests (real OCP.1: sync 0x3B,
 * u16 version, u32 pduSize, u8 pduType, u16 messageCount). */
#include <gtest/gtest.h>
#include "tether/automation/aes70/Ocp.hpp"

using namespace tether::automation::aes70;

TEST(Aes70Codec, CmdFrameGolden) {
    /* param section: count=1 + one byte 0xAA */
    const uint8_t params[2] = {0x01, 0xAA};
    const auto f = buildCmdFrame(0x11223344, 1001, packId(1, 4), params, 2);
    /* sync + version */
    EXPECT_EQ(f[0], 0x3B);
    EXPECT_EQ(rd16be(f.data() + 1), 1);
    /* pduSize = message bytes = 18 */
    EXPECT_EQ(rd32be(f.data() + 3), 18u);
    EXPECT_EQ(f[7], PDU_CMDRRQ);
    EXPECT_EQ(rd16be(f.data() + 8), 1);   /* messageCount */
    /* message: size(4) handle(4) ono(4) level(2) index(2) count+params */
    EXPECT_EQ(rd32be(f.data() + 10), 18u);       /* msgSize incl. self */
    EXPECT_EQ(rd32be(f.data() + 14), 0x11223344u);
    EXPECT_EQ(rd32be(f.data() + 18), 1001u);
    EXPECT_EQ(rd16be(f.data() + 22), 1);         /* defLevel */
    EXPECT_EQ(rd16be(f.data() + 24), 4);         /* methodIndex */
    EXPECT_EQ(f[26], 1);                          /* paramCount */
    EXPECT_EQ(f[27], 0xAA);
    EXPECT_EQ(f.size(), 28u);
}

TEST(Aes70Codec, KeepaliveFrameGolden) {
    const auto f = buildKeepaliveFrame(0x01020304);
    ASSERT_EQ(f.size(), 14u);
    Ocp1Header h;
    ASSERT_TRUE(parseOcp1Header(f.data(), h));
    EXPECT_EQ(h.pduType, PDU_KA);
    EXPECT_EQ(h.msgCount, 0);
    EXPECT_EQ(h.pduSize, 4u);
    EXPECT_EQ(rd32be(f.data() + 10), 0x01020304u);
}

TEST(Aes70Codec, HeaderValidation) {
    uint8_t bad[10] = {0x3C,0,1, 0,0,0,4, 0, 0,0};
    Ocp1Header h;
    EXPECT_FALSE(parseOcp1Header(bad, h));       /* bad sync */
    bad[0] = 0x3B; bad[1] = 0; bad[2] = 2;        /* bad version */
    EXPECT_FALSE(parseOcp1Header(bad, h));
}

TEST(Aes70Codec, MessageParseResponse) {
    /* response msg: size(4) handle(4) status(1) paramCount(1) params */
    const uint8_t msg[13] = {
        0,0,0,13, 0,0,0,5, 0, 1, 0xAA,0xBB,0xCC};
    OcaMessage m;
    ASSERT_TRUE(parseOcaMessage(PDU_RSP, msg, sizeof msg, m));
    EXPECT_EQ(m.handle, 5u);
    EXPECT_EQ(m.status, 0);
    EXPECT_EQ(m.paramCount, 1);
    ASSERT_EQ(m.paramsLen, 3u);
    EXPECT_EQ(m.params[0], 0xAA);
    EXPECT_FALSE(parseOcaMessage(PDU_RSP, msg, 10, m));  /* truncated */
}

TEST(Aes70Codec, MessageParseCommand) {
    const uint8_t msg[17] = {
        0,0,0,17, 0,0,0,7, 0,0,0,9, 0,3, 0,12, 0};
    OcaMessage m;
    ASSERT_TRUE(parseOcaMessage(PDU_CMDRRQ, msg, sizeof msg, m));
    EXPECT_EQ(m.handle, 7u);
    EXPECT_EQ(m.ono, 9u);
    EXPECT_EQ(m.level, 3);
    EXPECT_EQ(m.index, 12);
    EXPECT_EQ(m.paramCount, 0);
}

TEST(Aes70Codec, MessageParseNotification) {
    /* notif1: size(4) subMethod(8) count=2(1) ctxLen(2)+ctx
       event(8) paramCount(1)+params */
    const uint8_t msg[27] = {
        0,0,0,27,          /* msgSize */
        0,0,0,4, 0,1, 0,1, /* subscriber method: ono=4 lvl1 idx1 */
        2,                 /* count = 2 */
        0,2, 0xAA,0xBB,    /* ctx blob len2 */
        0,0,3,232, 0,1, 0,1, /* event: emitter ono=1000 lvl1 idx1 */
        1,                 /* event paramCount */
        0xCC};             /* one param byte */
    OcaMessage m;
    ASSERT_TRUE(parseOcaMessage(PDU_NTF, msg, sizeof msg, m));
    EXPECT_EQ(m.ono, 4u);
    EXPECT_EQ(m.level, 1);
    EXPECT_EQ(m.index, 1);
    ASSERT_EQ(m.ctxLen, 2u);
    EXPECT_EQ(m.ctx[0], 0xAA);
    EXPECT_EQ(m.event_ono, 1000u);
    EXPECT_EQ(m.event_level, 1);
    EXPECT_EQ(m.event_index, 1);
    EXPECT_EQ(m.paramCount, 1);
    ASSERT_EQ(m.paramsLen, 1u);
    EXPECT_EQ(m.params[0], 0xCC);
}
