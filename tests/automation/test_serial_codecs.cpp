#include <gtest/gtest.h>
#include "tether/automation/protocols/Mbus.hpp"
#include "tether/automation/protocols/Genibus.hpp"
#include "tether/automation/protocols/Enocean.hpp"
#include "tether/automation/protocols/Mpbus.hpp"
#include "tether/automation/protocols/Dmx.hpp"

#include <vector>
#include <tuple>

namespace mbus = tether::automation::mbus;
namespace genibus = tether::automation::genibus;
namespace enocean = tether::automation::enocean;
namespace mpbus = tether::automation::mpbus;
namespace dmx = tether::automation::dmx;

namespace {
template <typename T, size_t N>
std::vector<uint8_t> vec(const T (&a)[N]) { return std::vector<uint8_t>(a, a + N); }
}

TEST(AutomationMbusCodec, ShortAndLongGoldenFrames) {
    const uint8_t shortExpected[] = {0x10, 0x40, 0x03, 0x43, 0x16};
    EXPECT_EQ(mbus::encodeShortFrame(0x40, 0x03), vec(shortExpected));

    const uint8_t payload[] = {0x04, 0x05};
    const auto longFrame = mbus::encodeLongFrame(0x01, 0x02, 0x03, payload);
    ASSERT_TRUE(longFrame);
    const uint8_t longExpected[] = {
        0x68, 0x05, 0x05, 0x68, 0x01, 0x02, 0x03, 0x04, 0x05, 0x0F, 0x16};
    EXPECT_EQ(*longFrame, vec(longExpected));
}

TEST(AutomationMbusCodec, DecodeAckLongNoiseAndBadChecksum) {
    const uint8_t bytes[] = {0x99, 0xE5};
    const auto ack = mbus::decodeBuffered(bytes);
    ASSERT_TRUE(ack);
    EXPECT_EQ(ack->kind, mbus::Frame::Kind::Ack);
    EXPECT_EQ(ack->consumed, 2u);

    const uint8_t payload[] = {0x04, 0x05};
    auto frame = *mbus::encodeLongFrame(1, 2, 3, payload);
    std::vector<uint8_t> noisy{0x00, 0x68, 0x68};
    noisy.insert(noisy.end(), frame.begin(), frame.end());
    const auto decoded = mbus::decodeBuffered(noisy);
    ASSERT_TRUE(decoded);
    EXPECT_EQ(decoded->kind, mbus::Frame::Kind::Long);
    EXPECT_EQ(decoded->consumed, noisy.size());
    const uint8_t body[] = {1, 2, 3, 4, 5};
    EXPECT_EQ(decoded->body, vec(body));

    frame[frame.size() - 2] ^= 0x55;
    EXPECT_FALSE(mbus::decodeBuffered(frame));
}

TEST(AutomationGenibusCodec, GoldenTelegramAndDecode) {
    const uint8_t apdu[] = {0x03, 0x04};
    const auto encoded = genibus::encodeTelegram(1, 2, apdu);
    ASSERT_TRUE(encoded);
    const uint8_t expected[] = {
        0x27, 0x04, 0x04, 0x01, 0x02, 0x03, 0x04, 0x8C, 0xB4};
    EXPECT_EQ(*encoded, vec(expected));

    std::vector<uint8_t> noisy{0x00, 0x27, 0x99};
    noisy.insert(noisy.end(), encoded->begin(), encoded->end());
    const auto decoded = genibus::decodeBuffered(noisy);
    ASSERT_TRUE(decoded);
    EXPECT_EQ(decoded->da, 1);
    EXPECT_EQ(decoded->sa, 2);
    EXPECT_EQ(decoded->apdu, vec(apdu));
    EXPECT_EQ(decoded->consumed, noisy.size());

    auto bad = *encoded;
    bad[3] ^= 1;
    EXPECT_FALSE(genibus::decodeBuffered(bad));
}

TEST(AutomationEnoceanCodec, GoldenRadioPacketAndDecode) {
    const uint8_t payload[] = {0x10};
    const auto encoded = enocean::encodeRadio(0xF6, 0x01020304, 0x05060708, payload);
    const uint8_t expected[] = {
        0x55, 0x00, 0x07, 0x06, 0x01, 0x6F,
        0xF6, 0x10, 0x01, 0x02, 0x03, 0x04, 0x00,
        0x05, 0x06, 0x07, 0x08, 0x30, 0x00,
        0x35};
    EXPECT_EQ(encoded, vec(expected));

    const auto decoded = enocean::decodeBuffered(encoded);
    ASSERT_TRUE(decoded);
    EXPECT_EQ(decoded->packet_type, 1);
    EXPECT_EQ(decoded->consumed, encoded.size());
    ASSERT_EQ(decoded->data.size(), 7u);
    EXPECT_EQ(decoded->data[0], 0xF6);
    EXPECT_EQ(decoded->data[1], 0x10);
}

TEST(AutomationMpbusCodec, RoundTripAndBadChecksum) {
    const uint8_t payload[] = {0xAA, 0x55};
    const auto encoded = mpbus::encodeFrame(7, 3, payload);
    ASSERT_TRUE(encoded);
    const uint8_t expected[] = {7, 3, 2, 0xAA, 0x55, 0xF9};
    EXPECT_EQ(*encoded, vec(expected));

    const auto decoded = mpbus::decodeBuffered(*encoded);
    ASSERT_TRUE(decoded);
    EXPECT_EQ(decoded->da, 7);
    EXPECT_EQ(decoded->cmd, 3);
    EXPECT_EQ(decoded->payload, vec(payload));

    auto bad = *encoded;
    bad[bad.size() - 1] ^= 1;
    EXPECT_FALSE(mpbus::decodeBuffered(bad));
}

TEST(AutomationDmxCodec, FrameLayoutAndChannelWrites) {
    dmx::Frame frame;
    const uint8_t values[] = {11, 22};
    dmx::writeChannels(frame, 0, values);
    const auto encoded = dmx::encodeFrame(frame);
    static_assert(std::tuple_size_v<decltype(encoded)> == 513);
    EXPECT_EQ(encoded[0], 0);
    EXPECT_EQ(encoded[1], 11);
    EXPECT_EQ(encoded[2], 22);
    EXPECT_EQ(encoded[512], 0);
}
