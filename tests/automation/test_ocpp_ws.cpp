/* WebSocket RFC6455 frame codec and OCPP-J framing golden tests. */
#include <gtest/gtest.h>
#include "tether/automation/ocpp/WsFrame.hpp"
#include "tether/automation/ocpp/OcppJ.hpp"

using namespace tether::automation;

TEST(WsFrameCodec, EncodeMaskedTextSmall) {
    const uint8_t mask[4] = {0x12, 0x34, 0x56, 0x78};
    const auto f = ws::encodeTextFrame("hi", 2, mask);
    ASSERT_EQ(f.size(), 8u);   /* 2 hdr + 4 mask + 2 payload */
    EXPECT_EQ(f[0], 0x81);     /* FIN + text */
    EXPECT_EQ(f[1], 0x82);     /* masked, len 2 */
    EXPECT_EQ(f[2], 0x12);
    /* payload masked: 'h'^0x12, 'i'^0x34 */
    EXPECT_EQ(f[6], uint8_t('h' ^ 0x12));
    EXPECT_EQ(f[7], uint8_t('i' ^ 0x34));
}

TEST(WsFrameCodec, EncodeExtendedLengths) {
    std::vector<uint8_t> big(200, 'x');
    const auto f = ws::encodeFrame(ws::OP_BIN, big.data(), big.size(), nullptr);
    EXPECT_EQ(f[1], 126);
    EXPECT_EQ(f[2], 0);
    EXPECT_EQ(f[3], 200);
    EXPECT_EQ(f.size(), 4 + 200);
    std::vector<uint8_t> huge(70000, 'y');
    const auto f2 = ws::encodeFrame(ws::OP_BIN, huge.data(), huge.size(), nullptr);
    EXPECT_EQ(f2[1], 127);
    EXPECT_EQ(f2[9], 0x70);  /* 70000 = 0x011170: low byte 0x70 at index 9 */
    EXPECT_EQ(f2.size(), 10 + 70000);
}

TEST(WsFrameCodec, ParseHeaderRoundTrip) {
    const uint8_t mask[4] = {1, 2, 3, 4};
    std::vector<uint8_t> payload(300, 'z');
    const auto f = ws::encodeFrame(ws::OP_TEXT, payload.data(), payload.size(), mask);
    ws::FrameHeader h;
    ASSERT_TRUE(ws::parseFrameHeader(f.data(), f.size(), h));
    EXPECT_EQ(h.opcode, ws::OP_TEXT);
    EXPECT_TRUE(h.fin);
    EXPECT_TRUE(h.masked);
    EXPECT_EQ(h.payloadLen, 300u);
    EXPECT_EQ(h.headerLen, 8u);  /* 2 + 2 ext + 4 mask */
    /* incomplete */
    EXPECT_FALSE(ws::parseFrameHeader(f.data(), 3, h));
}

TEST(WsFrameCodec, MaskRoundTrip) {
    uint8_t data[5] = {'a', 'b', 'c', 'd', 'e'};
    const uint8_t orig[5] = {'a', 'b', 'c', 'd', 'e'};
    const uint8_t mask[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    ws::applyMask(data, 5, mask);
    EXPECT_NE(memcmp(data, orig, 5), 0);
    ws::applyMask(data, 5, mask);   /* symmetric */
    EXPECT_EQ(memcmp(data, orig, 5), 0);
}

TEST(OcppJFraming, CallGolden) {
    const std::string payload = R"({"connectorId":1})";
    const auto s = ocpp::frameCall("msg-1", "StatusNotification",
                                   (const uint8_t*)payload.data(), payload.size());
    EXPECT_EQ(s, R"([2,"msg-1","StatusNotification",{"connectorId":1}])");
    EXPECT_EQ(ocpp::parseMessageType(s.data(), s.size()), 2);
}

TEST(OcppJFraming, ResultAndErrorGolden) {
    const std::string payload = "{}";
    const auto r = ocpp::frameResult("id9", (const uint8_t*)payload.data(), 2);
    EXPECT_EQ(r, R"([3,"id9",{}])");
    EXPECT_EQ(ocpp::parseMessageType(r.data(), r.size()), 3);
    const auto e = ocpp::frameCallError("id9", "NotSupported", "x",
                                        (const uint8_t*)payload.data(), 2);
    EXPECT_EQ(e, R"([4,"id9","NotSupported","x",{}])");
    EXPECT_EQ(ocpp::parseMessageType(e.data(), e.size()), 4);
    EXPECT_EQ(ocpp::parseMessageType("garbage", 7), -1);
}

TEST(OcppJFraming, JsonCheckGolden) {
    const std::string good = R"({"a":1,"b":[true,null,"x\n"],"c":{"d":-1.5e2}})";
    EXPECT_EQ(ocpp::jsonErrorPos(
        (const uint8_t*)good.data(), good.size()), -1);
    const std::string bad1 = R"({"a":1,)";
    EXPECT_GE(ocpp::jsonErrorPos(
        (const uint8_t*)bad1.data(), bad1.size()), 0);
    const std::string bad2 = R"({"a":01})";   /* leading zero illegal */
    EXPECT_GE(ocpp::jsonErrorPos(
        (const uint8_t*)bad2.data(), bad2.size()), 0);
    const std::string bad3 = "{\"a\":\"unterminated";
    EXPECT_GE(ocpp::jsonErrorPos(
        (const uint8_t*)bad3.data(), bad3.size()), 0);
    const std::string trail = R"({"a":1} extra)";
    EXPECT_GE(ocpp::jsonErrorPos(
        (const uint8_t*)trail.data(), trail.size()), 0);
    const std::string scal = "42";
    EXPECT_EQ(ocpp::jsonErrorPos(
        (const uint8_t*)scal.data(), scal.size()), -1);
}

TEST(OcppJFraming, JsonTopKey) {
    const std::string doc = R"({"chargePointVendor":"T","nested":{"x":1},"meterValue":[{}]})";
    const uint8_t* d = (const uint8_t*)doc.data();
    EXPECT_TRUE(ocpp::jsonHasTopKey(d, doc.size(), "chargePointVendor"));
    EXPECT_TRUE(ocpp::jsonHasTopKey(d, doc.size(), "meterValue"));
    EXPECT_FALSE(ocpp::jsonHasTopKey(d, doc.size(), "x"));       /* nested */
    EXPECT_FALSE(ocpp::jsonHasTopKey(d, doc.size(), "missing"));
    const std::string arr = "[1,2]";
    EXPECT_FALSE(ocpp::jsonHasTopKey(
        (const uint8_t*)arr.data(), arr.size(), "a"));
}
