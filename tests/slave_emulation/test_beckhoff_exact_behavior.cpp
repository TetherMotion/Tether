// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include "tether/ethercat/BeckhoffEsiRuntime.hpp"
#include "tether/slave/profiles/CiA401Slave.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <optional>
#include <vector>

using EtherCAT::slave::CiA401Slave;
using EtherCAT::slave::CiA401SlaveConfig;
namespace Esi = EtherCAT::Beckhoff::Esi;

namespace {

struct Field {
    uint32_t bit = 0;
    uint8_t bits = 0;
};

std::optional<Field> findField(const Esi::DeviceDef& dev, bool tx,
                               uint16_t index, uint8_t sub) {
    const auto sms = Esi::runtimeSms(dev);
    for (const auto& sm : sms) {
        if (sm.type != (tx ? 4 : 3) || !sm.length) continue;
        uint32_t bitInSm = 0;
        for (uint16_t ei = 0; ei < dev.entry_count; ++ei) {
            const auto& e = Esi::kEntries[dev.first_entry + ei];
            if ((e.tx != 0) != tx || e.sm != sm.channel) continue;
            if (e.index == index && e.subindex == sub)
                return Field{(static_cast<uint32_t>(sm.phys - 0x1000) * 8) + bitInSm,
                             e.bit_length};
            bitInSm += e.bit_length;
        }
    }
    return std::nullopt;
}

void writeBits(uint8_t* ram, const Field& f, uint64_t value) {
    for (uint8_t i = 0; i < f.bits; ++i) {
        const uint32_t at = f.bit + i;
        if (value & (1ull << i)) ram[at / 8] |= static_cast<uint8_t>(1u << (at % 8));
        else                     ram[at / 8] &= static_cast<uint8_t>(~(1u << (at % 8)));
    }
}

uint64_t readBits(const uint8_t* ram, const Field& f) {
    uint64_t v = 0;
    for (uint8_t i = 0; i < f.bits; ++i) {
        const uint32_t at = f.bit + i;
        if (ram[at / 8] & (1u << (at % 8))) v |= 1ull << i;
    }
    return v;
}

int64_t readSigned(const uint8_t* ram, const Field& f) {
    const uint64_t v = readBits(ram, f);
    if (f.bits >= 64) return static_cast<int64_t>(v);
    const uint64_t sign = 1ull << (f.bits - 1);
    return (v & sign) ? static_cast<int64_t>(v | (~0ull << f.bits))
                      : static_cast<int64_t>(v);
}

std::unique_ptr<CiA401Slave> makeSlave(const char* part) {
    const auto* dev = Esi::findByPart(part);
    EXPECT_NE(dev, nullptr);
    CiA401SlaveConfig cfg;
    cfg.identity.vendorId = 2;
    cfg.identity.productCode = dev->product_code;
    cfg.identity.deviceName = dev->part;
    cfg.esiDevice = dev;
    return std::make_unique<CiA401Slave>(cfg);
}

void pump(CiA401Slave& s, uint64_t ns = 1000000) {
    s.processRxPDO();
    s.simulate(ns);
    s.updateTxPDO();
}

} // namespace

TEST(BeckhoffExactBehavior, EL5101EncoderIntegratesAndSetCounter) {
    auto slave = makeSlave("EL5101");
    const auto* dev = Esi::findByPart("EL5101");
    ASSERT_TRUE(slave->setSimulationVariable("enc0.velocity", 1000));

    pump(*slave, 100000000); // 100 ms -> 100 increments at 1000 inc/s
    auto value = findField(*dev, true, 0x6000, 0x02);
    ASSERT_TRUE(value);
    EXPECT_NEAR(readSigned(slave->getCore().getProcessDataRAM(), *value), 100, 2);

    auto ctrl = findField(*dev, false, 0x7000, 0x01);
    auto preset = findField(*dev, false, 0x7000, 0x02);
    ASSERT_TRUE(ctrl);
    ASSERT_TRUE(preset);
    ASSERT_TRUE(slave->setSimulationVariable("enc0.velocity", 0));
    writeBits(slave->getCore().getProcessDataRAM(), *preset, 42);
    writeBits(slave->getCore().getProcessDataRAM(), *ctrl, 0x04); // set counter
    pump(*slave);
    EXPECT_EQ(readSigned(slave->getCore().getProcessDataRAM(), *value), 42);
}

TEST(BeckhoffExactBehavior, EL5101ExternalLatchCapturesOnceUntilRearmed) {
    auto slave = makeSlave("EL5101");
    const auto* dev = Esi::findByPart("EL5101");
    auto ctrl = findField(*dev, false, 0x7000, 0x01);
    auto status = findField(*dev, true, 0x6000, 0x01);
    auto latch = findField(*dev, true, 0x6000, 0x03);
    ASSERT_TRUE(ctrl); ASSERT_TRUE(status); ASSERT_TRUE(latch);
    ASSERT_TRUE(slave->setSimulationVariable("enc0.position", 100));
    uint8_t* ram = slave->getCore().getProcessDataRAM();
    writeBits(ram, *ctrl, 0x02); // enable external positive-edge latch
    pump(*slave);
    ASSERT_TRUE(slave->setSimulationVariable("enc0.latch_ext", 1));
    pump(*slave);
    EXPECT_EQ(readBits(ram, *latch), 100);
    EXPECT_NE(readBits(ram, *status) & 0x02, 0);

    ASSERT_TRUE(slave->setSimulationVariable("enc0.position", 200));
    ASSERT_TRUE(slave->setSimulationVariable("enc0.latch_ext", 0));
    pump(*slave);
    ASSERT_TRUE(slave->setSimulationVariable("enc0.latch_ext", 1));
    pump(*slave);
    EXPECT_EQ(readBits(ram, *latch), 100); // no re-capture before re-arming

    writeBits(ram, *ctrl, 0x00);
    pump(*slave);
    EXPECT_EQ(readBits(ram, *status) & 0x02, 0);
    writeBits(ram, *ctrl, 0x02);
    pump(*slave);
    ASSERT_TRUE(slave->setSimulationVariable("enc0.latch_ext", 0));
    pump(*slave);
    ASSERT_TRUE(slave->setSimulationVariable("enc0.position", 300));
    ASSERT_TRUE(slave->setSimulationVariable("enc0.latch_ext", 1));
    pump(*slave);
    EXPECT_EQ(readBits(ram, *latch), 300);
}

TEST(BeckhoffExactBehavior, EL7031PosDriveMovesCounterAndReportsStatus) {
    auto slave = makeSlave("EL7031");
    const auto* dev = Esi::findByPart("EL7031");
    ASSERT_TRUE(slave->setSimulationVariable("drive0.din1", 1));

    auto enable = findField(*dev, false, 0x7010, 0x01);
    auto velocity = findField(*dev, false, 0x7010, 0x21);
    ASSERT_TRUE(enable);
    ASSERT_TRUE(velocity);
    writeBits(slave->getCore().getProcessDataRAM(), *enable, 1);
    writeBits(slave->getCore().getProcessDataRAM(), *velocity, 1000);
    pump(*slave, 100000000);

    auto counter = findField(*dev, true, 0x6000, 0x11);
    auto ready = findField(*dev, true, 0x6010, 0x02);
    auto movingPos = findField(*dev, true, 0x6010, 0x05);
    auto din1 = findField(*dev, true, 0x6010, 0x0c);
    ASSERT_TRUE(counter);
    ASSERT_TRUE(ready);
    ASSERT_TRUE(movingPos);
    ASSERT_TRUE(din1);
    const auto* ram = slave->getCore().getProcessDataRAM();
    EXPECT_NEAR(readSigned(ram, *counter), 100, 2);
    EXPECT_EQ(readBits(ram, *ready), 1u);
    EXPECT_EQ(readBits(ram, *movingPos), 1u);
    EXPECT_EQ(readBits(ram, *din1), 1u);
}

TEST(BeckhoffExactBehavior, ELM7211Ds402StateMachineAndPositionFeedback) {
    auto slave = makeSlave("ELM7211-9019");
    const auto* dev = Esi::findByPart("ELM7211-9019");
    auto cw = findField(*dev, false, 0x6040, 0x00);
    auto sw = findField(*dev, true, 0x6041, 0x00);
    auto target = findField(*dev, false, 0x607a, 0x00);
    auto actual = findField(*dev, true, 0x6064, 0x00);
    ASSERT_TRUE(cw);
    ASSERT_TRUE(sw);
    ASSERT_TRUE(target);
    ASSERT_TRUE(actual);
    uint8_t* ram = slave->getCore().getProcessDataRAM();

    writeBits(ram, *target, 1000);
    writeBits(ram, *cw, 0x0006);
    pump(*slave);
    EXPECT_EQ(readBits(ram, *sw) & 0x006f, 0x0021);
    writeBits(ram, *cw, 0x0007);
    pump(*slave);
    EXPECT_EQ(readBits(ram, *sw) & 0x006f, 0x0023);
    writeBits(ram, *cw, 0x000f);
    pump(*slave);
    EXPECT_EQ(readBits(ram, *sw) & 0x006f, 0x0027);

    for (int i = 0; i < 20; ++i) pump(*slave, 10000000);
    EXPECT_GT(readSigned(ram, *actual), 100);
    auto following = findField(*dev, true, 0x60f4, 0x00);
    ASSERT_TRUE(following);
    EXPECT_LT(std::abs(readSigned(ram, *following)), 1000);
}

TEST(BeckhoffExactBehavior, EL6001SerialLoopbackEchoesFifoBytes) {
    auto slave = makeSlave("EL6001");
    const auto* dev = Esi::findByPart("EL6001");
    auto ctrl = findField(*dev, false, 0x3003, 0x01);
    auto status = findField(*dev, true, 0x3103, 0x01);
    auto out0 = findField(*dev, false, 0x3003, 0x02);
    auto out1 = findField(*dev, false, 0x3003, 0x03);
    auto in0 = findField(*dev, true, 0x3103, 0x02);
    auto in1 = findField(*dev, true, 0x3103, 0x03);
    ASSERT_TRUE(ctrl);
    ASSERT_TRUE(status);
    ASSERT_TRUE(out0);
    ASSERT_TRUE(out1);
    ASSERT_TRUE(in0);
    ASSERT_TRUE(in1);
    uint8_t* ram = slave->getCore().getProcessDataRAM();
    writeBits(ram, *ctrl, 2);
    writeBits(ram, *out0, 'O');
    writeBits(ram, *out1, 'K');
    pump(*slave);
    EXPECT_EQ(readBits(ram, *in0), static_cast<uint64_t>('O'));
    EXPECT_EQ(readBits(ram, *in1), static_cast<uint64_t>('K'));
}

TEST(BeckhoffExactBehavior, ELM7211FaultInjectionAndResetUseDs402FaultState) {
    auto slave = makeSlave("ELM7211-9019");
    const auto* dev = Esi::findByPart("ELM7211-9019");
    auto cw = findField(*dev, false, 0x6040, 0x00);
    auto sw = findField(*dev, true, 0x6041, 0x00);
    ASSERT_TRUE(cw); ASSERT_TRUE(sw);
    ASSERT_TRUE(slave->setSimulationVariable("axis.fault", 1));
    uint8_t* ram = slave->getCore().getProcessDataRAM();
    writeBits(ram, *cw, 0x000f);
    pump(*slave);
    EXPECT_EQ(readBits(ram, *sw) & 0x0008, 0x0008);
    writeBits(ram, *cw, 0x0080);
    pump(*slave);
    writeBits(ram, *cw, 0x0000);
    pump(*slave);
    EXPECT_EQ(readBits(ram, *sw) & 0x0008, 0);
}

TEST(BeckhoffExactBehavior, EL7411VendorDs402InterfaceUsesSameStateMachine) {
    auto slave = makeSlave("EL7411");
    const auto* dev = Esi::findByPart("EL7411");
    auto cw = findField(*dev, false, 0x7010, 0x01);
    auto sw = findField(*dev, true, 0x6010, 0x01);
    auto target = findField(*dev, false, 0x7010, 0x05);
    auto actual = findField(*dev, true, 0x6000, 0x11);
    ASSERT_TRUE(cw);
    ASSERT_TRUE(sw);
    ASSERT_TRUE(target);
    ASSERT_TRUE(actual);
    uint8_t* ram = slave->getCore().getProcessDataRAM();
    writeBits(ram, *target, 500);
    writeBits(ram, *cw, 0x0006); pump(*slave);
    writeBits(ram, *cw, 0x0007); pump(*slave);
    writeBits(ram, *cw, 0x000f); pump(*slave);
    EXPECT_EQ(readBits(ram, *sw) & 0x006f, 0x0027);
    for (int i = 0; i < 12; ++i) pump(*slave, 10000000);
    EXPECT_GT(readSigned(ram, *actual), 50);
}

TEST(BeckhoffExactBehavior, EL3403PowerMeasurementsAreExternallyControllableFloats) {
    auto slave = makeSlave("EL3403-0333");
    const auto* dev = Esi::findByPart("EL3403-0333");
    ASSERT_TRUE(slave->setSimulationVariable("power.x6000.12", 231.5));
    pump(*slave);
    auto voltage = findField(*dev, true, 0x6000, 0x12);
    ASSERT_TRUE(voltage);
    const uint32_t bits = static_cast<uint32_t>(readBits(slave->getCore().getProcessDataRAM(), *voltage));
    float got = 0.0f;
    std::memcpy(&got, &bits, 4);
    EXPECT_FLOAT_EQ(got, 231.5f);
}

TEST(BeckhoffExactBehavior, EL6001SerialAcceptsInjectedPeerBytes) {
    auto slave = makeSlave("EL6001");
    const auto* dev = Esi::findByPart("EL6001");
    ASSERT_TRUE(slave->setSimulationVariable("comm0.rx0", 'H'));
    ASSERT_TRUE(slave->setSimulationVariable("comm0.rx1", 'I'));
    ASSERT_TRUE(slave->setSimulationVariable("comm0.rx_valid", 1));
    auto ctrl = findField(*dev, false, 0x3003, 0x01);
    auto in0 = findField(*dev, true, 0x3103, 0x02);
    auto in1 = findField(*dev, true, 0x3103, 0x03);
    ASSERT_TRUE(ctrl); ASSERT_TRUE(in0); ASSERT_TRUE(in1);
    writeBits(slave->getCore().getProcessDataRAM(), *ctrl, 2);
    pump(*slave);
    const auto* ram = slave->getCore().getProcessDataRAM();
    EXPECT_EQ(readBits(ram, *in0), static_cast<uint64_t>('H'));
    EXPECT_EQ(readBits(ram, *in1), static_cast<uint64_t>('I'));
}

TEST(BeckhoffExactBehavior, EL2522PulseTrainIntegratesFrequencyIntoCounterAndStopsAtTarget) {
    auto slave = makeSlave("EL2522");
    const auto* dev = Esi::findByPart("EL2522");
    auto freqSel = findField(*dev, false, 0x7000, 0x01);
    auto goCounter = findField(*dev, false, 0x7000, 0x03);
    auto frequency = findField(*dev, false, 0x7000, 0x11);
    auto target = findField(*dev, false, 0x7000, 0x12);
    auto counter = findField(*dev, true, 0x6020, 0x11);
    auto endCounter = findField(*dev, true, 0x6000, 0x01);
    auto rampActive = findField(*dev, true, 0x6000, 0x02);
    ASSERT_TRUE(freqSel); ASSERT_TRUE(goCounter); ASSERT_TRUE(frequency);
    ASSERT_TRUE(target); ASSERT_TRUE(counter); ASSERT_TRUE(endCounter); ASSERT_TRUE(rampActive);
    uint8_t* ram = slave->getCore().getProcessDataRAM();
    writeBits(ram, *frequency, 1000);
    writeBits(ram, *target, 500);
    writeBits(ram, *freqSel, 1);
    writeBits(ram, *goCounter, 1);
    for (int i = 0; i < 25; ++i) pump(*slave, 10000000);
    EXPECT_EQ(readBits(ram, *rampActive), 1);
    for (int i = 0; i < 35; ++i) pump(*slave, 10000000);
    EXPECT_NEAR(readSigned(ram, *counter), 500, 2);
    EXPECT_EQ(readBits(ram, *rampActive), 0);
    EXPECT_EQ(readBits(ram, *endCounter), 1);
}

TEST(BeckhoffExactBehavior, EL3783OversamplingSamplesAreControllable) {
    auto slave = makeSlave("EL3783-0100");
    const auto* dev = Esi::findByPart("EL3783-0100");
    ASSERT_TRUE(slave->setSimulationVariable("meas.x6002.value", 123));
    pump(*slave);
    auto sample0 = findField(*dev, true, 0x6002, 0x01);
    auto sample1 = findField(*dev, true, 0x6002, 0x02);
    ASSERT_TRUE(sample0); ASSERT_TRUE(sample1);
    const auto* ram = slave->getCore().getProcessDataRAM();
    EXPECT_EQ(readSigned(ram, *sample0), 123);
    EXPECT_EQ(readSigned(ram, *sample1), 123);
}

TEST(BeckhoffExactBehavior, EL3351HighPrecisionMeasurementIsControllable) {
    auto slave = makeSlave("EL3351");
    const auto* dev = Esi::findByPart("EL3351");
    ASSERT_TRUE(slave->setSimulationVariable("meas.x6000.11", 123456));
    pump(*slave);
    auto value = findField(*dev, true, 0x6000, 0x11);
    ASSERT_TRUE(value);
    EXPECT_EQ(readSigned(slave->getCore().getProcessDataRAM(), *value), 123456);
}

TEST(BeckhoffExactBehavior, EL2502PwmDutyIsVisibleThroughAnalogOutputSurface) {
    auto slave = makeSlave("EL2502");
    const auto* dev = Esi::findByPart("EL2502");
    auto duty0 = findField(*dev, false, 0x7000, 0x11);
    auto duty1 = findField(*dev, false, 0x7010, 0x11);
    ASSERT_TRUE(duty0); ASSERT_TRUE(duty1);
    uint8_t* ram = slave->getCore().getProcessDataRAM();
    writeBits(ram, *duty0, 12345);
    writeBits(ram, *duty1, 23456);
    slave->processRxPDO();
    EXPECT_EQ(slave->getAnalogOutput(0), 12345);
    EXPECT_EQ(slave->getAnalogOutput(1), 23456);
}

TEST(BeckhoffExactBehavior, EL1904PublishesFsoeFrameAndSafeInputControl) {
    auto slave = makeSlave("EL1904");
    ASSERT_TRUE(slave->setSimulationVariable("safety.in0", 1));
    pump(*slave);
    const auto* ram = slave->getCore().getProcessDataRAM();
    // A live FSoE slave must not leave the command byte at zero after cyclic
    // processing; the exact frame bytes are protocol-owned by FSoESlave.
    const auto* dev = Esi::findByPart("EL1904");
    auto cmd = findField(*dev, true, 0x6000, 0x01);
    ASSERT_TRUE(cmd);
    EXPECT_NE(readBits(ram, *cmd), 0u);
}
