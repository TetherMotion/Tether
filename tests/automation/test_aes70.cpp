/* AES70 OCP1 wire-format golden tests. */
#include <gtest/gtest.h>
#include "tether/automation/aes70/Ocp.hpp"

using namespace tether::automation::aes70;

TEST(Aes70Codec, CmdFrameGolden) {
    const uint8_t params[2] = {0xAA, 0xBB};
    const auto f = buildCmdFrame(0x11223344, 1001, 0x0301, params, 2);
    /* sync + version */
    EXPECT_EQ(f[0], 'O'); EXPECT_EQ(f[1], 'C'); EXPECT_EQ(f[2], 'P');
    EXPECT_EQ(f[3], 1);
    /* dataLen = pduSize = 2 + 9 + 2 = 13 */
    EXPECT_EQ(rd16be(f.data() + 4), 13);
    EXPECT_EQ(f[6], PDU_CMD);
    EXPECT_EQ(rd16be(f.data() + 7), 1);  /* nrPdus */
    /* PDU: size, headerLen 9, msgType cmd, handle, target, method */
    EXPECT_EQ(rd16be(f.data() + 9), 13);
    EXPECT_EQ(f[11], 9);
    EXPECT_EQ(f[12], 0);
    EXPECT_EQ(rd32be(f.data() + 13), 0x11223344u);
    EXPECT_EQ(rd32be(f.data() + 17), 1001u);
    EXPECT_EQ(rd16be(f.data() + 21), 0x0301);
    EXPECT_EQ(f[23], 0xAA);
    EXPECT_EQ(f[24], 0xBB);
    EXPECT_EQ(f.size(), 25u);
}

TEST(Aes70Codec, KeepaliveFrameGolden) {
    const auto f = buildKeepaliveFrame();
    ASSERT_EQ(f.size(), 9u);
    Ocp1Header h;
    ASSERT_TRUE(parseOcp1Header(f.data(), h));
    EXPECT_EQ(h.pduType, PDU_KA);
    EXPECT_EQ(h.nrPdus, 0);
    EXPECT_EQ(h.dataLen, 0);
}

TEST(Aes70Codec, HeaderValidation) {
    const uint8_t bad[9] = {'O','C','Q',1,0,0,0,0,0};
    Ocp1Header h;
    EXPECT_FALSE(parseOcp1Header(bad, h));
    const uint8_t badver[9] = {'O','C','P',2,0,0,0,0,0};
    EXPECT_FALSE(parseOcp1Header(badver, h));
}

TEST(Aes70Codec, MessageParseResponse) {
    /* response PDU: size(2) hdrLen(1=15) msgType(1=3) handle(4)
       target(4) method(2) status(1) params — hdrLen counts from the
       blob start and includes the status byte; params follow it */
    const uint8_t pdu[18] = {
        0, 18, 15, 3, 0, 0, 0, 5, 0, 0, 0, 1, 0, 1, 0, 0xAA, 0xBB, 0xCC};
    OcaMessage m;
    ASSERT_TRUE(parseOcaMessage(pdu, sizeof pdu, m));
    EXPECT_EQ(m.msgType, 3);
    EXPECT_EQ(m.handle, 5u);
    EXPECT_EQ(m.status, 0);
    ASSERT_EQ(m.paramsLen, 3u);
    EXPECT_EQ(m.params[0], 0xAA);
    /* truncated */
    EXPECT_FALSE(parseOcaMessage(pdu, 10, m));
}
