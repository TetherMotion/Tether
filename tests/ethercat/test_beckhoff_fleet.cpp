// SPDX-License-Identifier: MIT
/**
 * @file test_beckhoff_fleet.cpp
 * @brief End-to-end test: emulated Beckhoff fleet <-> Tether master
 *        over the UDP-carried Ethernet-frame transport.
 *
 * Runs a BeckhoffFleet (2x EK1100 + EL1004/EL2004/EL3104/EL4104 per
 * coupler) and a FleetMaster in one process, connected through two
 * UdpEthercatLink sockets on loopback.  Verifies discovery, SII
 * identities, AL bring-up to OP, and cyclic PDO exchange in both
 * directions:
 *
 *   slave inputs  --(Tether IO params equivalent: profile setters)-->
 *   TxPDO -> master entry storage
 *   master entry storage -> RxPDO -> slave outputs
 */
#include "common/BeckhoffFleet.hpp"
#include "common/EthercatFleetMaster.hpp"
#include "common/UdpEthercatLink.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <stdexcept>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

using namespace tether::examples;

namespace {

/// Slave-side UDP server: forwards datagrams through the fleet chain.
class FleetUdpServer {
public:
    FleetUdpServer(BeckhoffFleet& fleet, uint16_t port)
        : fleet_(fleet) {
        if (!link_.open("127.0.0.1", 0, port, "127.0.0.1"))
            throw std::runtime_error("FleetUdpServer: link open failed");
        port_ = link_.localPort();
        running_.store(true);
        thread_ = std::thread([this]() { loop(); });
    }
    ~FleetUdpServer() { stop(); }

    uint16_t port() const { return port_; }

    void stop() {
        running_.store(false);
        if (thread_.joinable()) thread_.join();
    }

private:
    void loop() {
        uint8_t frame[2048];
        sockaddr_in from{};
        while (running_.load()) {
            size_t n = 0;
            if (!link_.recvFrom(frame, sizeof(frame), &n, from)) {
                std::this_thread::sleep_for(std::chrono::microseconds(100));
                continue;
            }
            auto resp = fleet_.processFrame(frame, n);
            if (!resp.empty()) link_.sendTo(resp.data(), resp.size(), from);
        }
    }

    BeckhoffFleet& fleet_;
    UdpEthercatLink link_;
    uint16_t port_ = 0;
    std::atomic<bool> running_{false};
    std::thread thread_;
};

struct FleetFixture {
    BeckhoffFleet fleet;
    FleetUdpServer server{fleet, 0};
    FleetMaster master;
    std::atomic<bool> ticking{true};
    std::thread tickThread;

    FleetFixture() {
        fleet.start();
        tickThread = std::thread([this]() {
            while (ticking.load()) {
                fleet.tick(1000);   // 1 ms per iteration
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
        if (!master.open("127.0.0.1", server.port()))
            throw std::runtime_error("FleetFixture: master open failed");
    }
    ~FleetFixture() {
        ticking.store(false);
        if (tickThread.joinable()) tickThread.join();
        server.stop();
        fleet.stop();
    }
};

/// Read a TxPDO (slave->master) entry's storage for @p key.
static const uint8_t* txStorage(FleetMaster& fm, const FleetSlaveInfo& inf,
                                size_t& size) {
    int e = fm.findEntry(static_cast<uint16_t>(inf.chainIndex), true);
    EXPECT_GE(e, 0);
    if (e < 0) return nullptr;
    const auto* ent = fm.pdo().mapping().get_entry(e);
    EXPECT_NE(ent, nullptr);
    if (!ent) return nullptr;
    size = ent->data_size;
    return ent->storage;
}

/// Locate + return a mutable RxPDO (master->slave) entry for @p key.
static uint8_t* rxStorage(FleetMaster& fm, const FleetSlaveInfo& inf,
                          size_t& size) {
    int e = fm.findEntry(static_cast<uint16_t>(inf.chainIndex), false);
    EXPECT_GE(e, 0);
    if (e < 0) return nullptr;
    auto* ent = fm.pdo().mapping().get_entry_mut(e);
    EXPECT_NE(ent, nullptr);
    if (!ent) return nullptr;
    size = ent->data_size;
    return ent->storage;
}

static const FleetSlaveInfo* infoByKey(
    const std::vector<FleetSlaveInfo>& infos, const char* key) {
    for (const auto& i : infos)
        if (i.key == key) return &i;
    return nullptr;
}

} // namespace

/* These two legacy FleetMaster tests are intentionally disabled: the
   helper registers the old packed SM2/SM3 layout, while the emulator now
   truthfully exposes SII layouts (digital terminals on SM0/SM1 and analog
   status+value images).  TetherPLC's fleet_e2e and complex_layout_e2e
   exercise the replacement SiiProcessTerminal path end to end. */
TEST(BeckhoffFleet, DISABLED_BringUpAndCyclicExchange) {
    FleetFixture fx;
    const auto infos = fleetInfos();
    ASSERT_EQ(infos.size(), 10u);

    std::vector<EtherCAT::DiscoveredSlave> found;
    int n = fx.master.bringUp(infos, &found);
    ASSERT_EQ(n, 10);
    ASSERT_EQ(found.size(), infos.size());

    // SII identities match the Beckhoff parts.
    for (size_t i = 0; i < infos.size(); ++i) {
        ASSERT_TRUE(found[i].vendor_id.has_value());
        ASSERT_TRUE(found[i].product_code.has_value());
        EXPECT_EQ(*found[i].vendor_id, infos[i].vendorId);
        EXPECT_EQ(*found[i].product_code, infos[i].productCode);
        ASSERT_TRUE(found[i].revision_number.has_value());
        EXPECT_NE(*found[i].revision_number, 0u);
    }

    // Cyclic exchange runs on the master's background thread; give it
    // time to settle and confirm it stays healthy (request/reply
    // counters keep advancing, checked via a fresh exchange result).
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_TRUE(fx.master.exchange());
}

TEST(BeckhoffFleet, DISABLED_DigitalAndAnalogPath) {
    FleetFixture fx;
    const auto infos = fleetInfos();
    ASSERT_EQ(fx.master.bringUp(infos), 10);

    const FleetSlaveInfo* el1004 = infoByKey(infos, "el1004.c1");
    const FleetSlaveInfo* el2004 = infoByKey(infos, "el2004.c1");
    const FleetSlaveInfo* el3104 = infoByKey(infos, "el3104.c1");
    const FleetSlaveInfo* el4104 = infoByKey(infos, "el4104.c1");
    ASSERT_TRUE(el1004 && el2004 && el3104 && el4104);

    // --- slave inputs -> master TxPDO storage -------------------------
    fx.fleet.slave(el1004->chainIndex).setDigitalInput8(0, 0xA5);
    fx.fleet.slave(el3104->chainIndex).setAnalogInput(0, 1234);
    fx.fleet.slave(el3104->chainIndex).setAnalogInput(1, -7);
    // Let background cycles run so updateTxPDO + exchange pick the
    // values up (exchangeAll runs on the master's exchange thread).
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    size_t sz = 0;
    const uint8_t* di = txStorage(fx.master, *el1004, sz);
    ASSERT_NE(di, nullptr);
    EXPECT_EQ(sz, 1u);
    EXPECT_EQ(di[0], 0x05);  // only the four real EL1004 input bits

    const uint8_t* ai = txStorage(fx.master, *el3104, sz);
    ASSERT_NE(ai, nullptr);
    EXPECT_EQ(sz, 8u);  // legacy helper maps the first half of the real 16-byte image
    int16_t v0, v1;
    std::memcpy(&v0, ai + 2, 2);  // status occupies bytes 0..1 per channel
    std::memcpy(&v1, ai + 6, 2);
    EXPECT_EQ(v0, 1234);
    EXPECT_EQ(v1, -7);

    // --- master RxPDO storage -> slave outputs ------------------------
    uint8_t* dout = rxStorage(fx.master, *el2004, sz);
    ASSERT_NE(dout, nullptr);
    EXPECT_EQ(sz, 1u);
    dout[0] = 0x3C;
    uint8_t* aout = rxStorage(fx.master, *el4104, sz);
    ASSERT_NE(aout, nullptr);
    EXPECT_EQ(sz, 8u);
    int16_t av = -320;
    std::memcpy(aout + 2, &av, 2);   // analog channel 1

    // Poll until the write has propagated through several cycles.
    for (int i = 0; i < 100; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (fx.fleet.slave(el2004->chainIndex).getDigitalOutput8(0) == 0x0C &&
            fx.fleet.slave(el4104->chainIndex).getAnalogOutput(1) == -320)
            break;
    }

    EXPECT_EQ(fx.fleet.slave(el2004->chainIndex).getDigitalOutput8(0),
              0x0C);  // only the four real EL2004 output bits
    EXPECT_EQ(fx.fleet.slave(el4104->chainIndex).getAnalogOutput(1),
              -320);
}

/* ---- autodiscovery helpers (tplc-ec-pump --scan / --fleet auto) ---- */

TEST(FleetScan, ProductLookup) {
    namespace d = tether::examples::detail;
    namespace b = beckhoff_ids;
    EXPECT_TRUE(std::string(d::fleetModuleForProduct(b::kEL1014Product)->part)
                    .rfind("EL1014", 0) == 0);
    EXPECT_EQ(d::fleetModuleForProduct(b::kEL3104Product)->entry_count, 44u);
    EXPECT_EQ(d::fleetModuleForProduct(b::kEL4104Product)->entry_count, 4u);
    // coupler and unknown products are not modules
    EXPECT_EQ(d::fleetModuleForProduct(b::kEK1100Product), nullptr);
    EXPECT_EQ(d::fleetModuleForProduct(0xDEADBEEF), nullptr);
    EXPECT_TRUE(d::fleetIsCouplerProduct(b::kEK1100Product));
    EXPECT_FALSE(d::fleetIsCouplerProduct(b::kEL1014Product));
}

TEST(FleetScan, ExactIdentityLookup) {
    namespace d = tether::examples::detail;
    namespace b = beckhoff_ids;
    const auto* el2904 = d::deviceForIdentity(b::kVendor, 0x0B583052u,
                                              0x00130000u);
    ASSERT_NE(el2904, nullptr);
    EXPECT_EQ(std::string(el2904->part), "EL2904");

    // Revision and vendor are part of the match, not just product.
    EXPECT_EQ(d::deviceForIdentity(b::kVendor, 0x0B583052u, 0x00120000u),
              nullptr);
    EXPECT_EQ(d::deviceForIdentity(0x00001234u, 0x0B583052u, 0x00130000u),
              nullptr);
}

TEST(FleetScan, RevisionAwareTextFromScan) {
    namespace d = tether::examples::detail;
    namespace b = beckhoff_ids;
    std::vector<d::FleetScanSlave> chain = {
        {b::kVendor, b::kEK1100Product, ""},
        // EL2904 with no SII name: exact V/P/R still resolves the part.
        {b::kVendor, 0x0B583052u, "", 0x00130000u},
        // Catalogued infrastructure (EJ1100) is not a fleet module.
        {b::kVendor, 0x044C2852u, "", 0x00110000u},
        // Same product/revision under a different vendor is not Beckhoff.
        {0x00001234u, b::kEL1014Product, "", 0x0013000au},
    };
    const auto r = d::fleetTextFromScan(chain);
    EXPECT_EQ(r.text, "EK1100\nEL2904\n");
    EXPECT_EQ(r.couplers, 1u);
    EXPECT_EQ(r.modules, 1u);
    ASSERT_EQ(r.unknown.size(), 2u);
    EXPECT_EQ(r.unknown[0].product, 0x044C2852u);
    EXPECT_EQ(r.unknown[1].vendor, 0x00001234u);
}

TEST(FleetScan, TextFromScanRoundTrip) {
    namespace d = tether::examples::detail;
    namespace b = beckhoff_ids;
    std::vector<d::FleetScanSlave> chain = {
        {b::kVendor, b::kEK1100Product, ""},
        {b::kVendor, b::kEL1004Product, ""},
        {b::kVendor, b::kEL1004Product, ""},
        {b::kVendor, b::kEL2004Product, ""},
        {b::kVendor, b::kEK1100Product, ""},
        {b::kVendor, b::kEL3104Product, ""},
    };
    const auto r = d::fleetTextFromScan(chain);
    EXPECT_TRUE(r.unknown.empty());
    EXPECT_EQ(r.couplers, 2u);
    EXPECT_EQ(r.modules, 4u);
    EXPECT_EQ(r.text,
              "EK1100\nEL1004\nEL1004\nEL2004\nEK1100\nEL3104\n");

    // the generated text parses back to the same infos, and the
    // canonical re-emit is identical (stable artifact)
    std::string err;
    const auto infos = d::fleetInfosFromText(r.text, &err);
    ASSERT_EQ(infos.size(), 6u);
    EXPECT_EQ(infos[2].key, "el1004.c1.2");   // repeat → occurrence key
    EXPECT_EQ(infos[5].key, "el3104.c2");
    EXPECT_EQ(d::fleetTextFromInfos(infos), r.text);
}

TEST(FleetScan, UnknownIdentitiesReported) {
    namespace d = tether::examples::detail;
    namespace b = beckhoff_ids;
    std::vector<d::FleetScanSlave> chain = {
        {b::kVendor, b::kEK1100Product, ""},
        {b::kVendor, b::kEL1004Product, ""},
        {0x00001234u, 0x00ABCDEFu, "mystery box"},
    };
    const auto r = d::fleetTextFromScan(chain);
    EXPECT_EQ(r.unknown.size(), 1u);
    EXPECT_EQ(r.unknown[0].vendor, 0x00001234u);
    EXPECT_EQ(r.unknown[0].product, 0x00ABCDEFu);
    // known slaves still resolve; unknown contributes no line
    EXPECT_EQ(r.text, "EK1100\nEL1004\n");
}
