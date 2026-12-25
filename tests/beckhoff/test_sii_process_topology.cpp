/* Synthetic-discovery tests for the migrated SII process topology logic.
 * No hardware: DiscoveredSlave/PDO structures are built in-memory. */
#include <gtest/gtest.h>
#include "tether/ethercat/SiiProcessTopology.hpp"

namespace topo = tether::ethercat::topology;
using EtherCAT::DiscoveredSlave;
using namespace EtherCAT::SII;

namespace {

SIISyncManager makeSm(uint8_t type, uint16_t len, uint16_t phys = 0x1000) {
    SIISyncManager sm{};
    sm.phys_start_address = phys;
    sm.length = len;
    sm.sm_type = type;
    sm.enable.enable = 1;
    return sm;
}

SIIPDO makePdo(uint16_t index, uint8_t smChannel,
               std::initializer_list<std::pair<uint16_t, uint8_t>> idxBits) {
    SIIPDO p{};
    p.pdo_index = index;
    p.sync_manager = smChannel;
    for (auto [idx, bits] : idxBits) {
        SIIPDOEntry e{};
        e.index = idx;
        e.subindex = 0;
        e.bit_length = bits;
        p.entries.push_back(e);
    }
    return p;
}

} // namespace

TEST(SiiProcessTopology, ExtractsPartTokens) {
    EXPECT_EQ(topo::extractPartToken("EL3104 4Ch. Ana. Input"), "EL3104");
    EXPECT_EQ(topo::extractPartToken("EK1100 EtherCAT Coupler"), "EK1100");
    EXPECT_EQ(topo::extractPartToken("no part here"), "");
}

TEST(SiiProcessTopology, ProcessRegionsDeriveBitDeviceLength) {
    /* EL2004-style: SM length 0, but the PDO bit total rounds up to 1 byte. */
    DiscoveredSlave s;
    s.sync_managers = std::vector<SIISyncManager>{
        makeSm(SM_TYPE_MBX_WRITE, 0x80),
        makeSm(SM_TYPE_MBX_READ, 0x80),
        makeSm(SM_TYPE_PROCESS_OUT, 0, 0x1100),  // channel 2: len 0
        makeSm(SM_TYPE_PROCESS_IN, 0),
    };
    SIIPDOEntry e{};  // unused — silence older compilers about shadowing
    s.rx_pdos = std::vector<SIIPDO>{
        makePdo(0x1600, 2, {{0x7000, 1}, {0x7010, 1}, {0x7020, 1}, {0x7030, 1}}),
    };
    const auto regions = topo::processRegions(s, false);
    ASSERT_EQ(regions.size(), 1u);
    EXPECT_EQ(regions[0].length, 1u);   // 4 bits -> 1 byte
    EXPECT_EQ(regions[0].channel, 2u);
    EXPECT_EQ(topo::processImageSize(s, false), 1u);
}

TEST(SiiProcessTopology, MultiRegionOffsetsAreByteConcatenated) {
    DiscoveredSlave s;
    s.sync_managers = std::vector<SIISyncManager>{
        makeSm(SM_TYPE_PROCESS_OUT, 2, 0x1100),  // channel 0: 2 bytes
        makeSm(SM_TYPE_PROCESS_IN, 4, 0x1200),   // channel 1
        makeSm(SM_TYPE_PROCESS_OUT, 3, 0x1300),  // channel 2: 3 bytes
        makeSm(SM_TYPE_PROCESS_IN, 1, 0x1400),   // channel 3
    };
    const auto rx = topo::processRegions(s, false);
    ASSERT_EQ(rx.size(), 2u);
    EXPECT_EQ(rx[0].image_offset, 0u);
    EXPECT_EQ(rx[1].image_offset, 2u);
    const auto tx = topo::processRegions(s, true);
    ASSERT_EQ(tx.size(), 2u);
    EXPECT_EQ(tx[0].length, 4u);
    EXPECT_EQ(tx[1].image_offset, 4u);
    EXPECT_EQ(topo::processImageSize(s, false), 5u);
    EXPECT_EQ(topo::processImageSize(s, true), 5u);
}

TEST(SiiProcessTopology, PdoEntriesCarryBitExactOffsets) {
    DiscoveredSlave s;
    s.sync_managers = std::vector<SIISyncManager>{
        makeSm(SM_TYPE_PROCESS_IN, 2, 0x1200),
    };
    s.tx_pdos = std::vector<SIIPDO>{
        makePdo(0x1A00, 0, {{0x6000, 1}, {0x6010, 8}, {0x6020, 3}}),
    };
    const auto entries = topo::pdoEntries(s, true);
    ASSERT_EQ(entries.size(), 3u);
    EXPECT_EQ(entries[0].bit_offset, 0u);
    EXPECT_EQ(entries[1].bit_offset, 1u);
    EXPECT_EQ(entries[2].bit_offset, 9u);
    EXPECT_TRUE(entries[0].tx);
    EXPECT_EQ(entries[1].index, 0x6010u);
}

TEST(SiiProcessTopology, TopologyAssignsCouplerSegmentedKeys) {
    namespace ids = tether::ethercat::beckhoff::ids;
    std::vector<DiscoveredSlave> found(4);

    found[0].vendor_id = ids::kVendor;
    found[0].product_code = ids::kEK1100Product;
    found[0].device_name = "EK1100";
    found[0].sync_managers = std::vector<SIISyncManager>{};

    /* two identical output terminals on segment 1 -> occurrence suffix */
    for (int i : {1, 2}) {
        found[i].vendor_id = ids::kVendor;
        found[i].product_code = 0x07D43052u;  // EL2004 family product code shape
        found[i].device_name = "EL2004";
        found[i].order_code = "EL2004";
        found[i].sync_managers = std::vector<SIISyncManager>{
            makeSm(SM_TYPE_PROCESS_OUT, 1, 0x1100),
        };
        found[i].rx_pdos = std::vector<SIIPDO>{
            makePdo(0x1600, 0, {{0x7000, 1}}),
        };
    }
    /* input terminal with tx data */
    found[3].vendor_id = ids::kVendor;
    found[3].product_code = 0x03F23052u;
    found[3].device_name = "EL1008 8Ch. Dig. Input";
    found[3].order_code = "EL1008";
    found[3].sync_managers = std::vector<SIISyncManager>{
        makeSm(SM_TYPE_PROCESS_IN, 1, 0x1200),
    };
    found[3].tx_pdos = std::vector<SIIPDO>{
        makePdo(0x1A00, 0, {{0x6000, 1}}),
    };

    const auto topo_result = topo::processTopologyFromSii(found);
    ASSERT_EQ(topo_result.size(), 4u);
    EXPECT_TRUE(topo_result[0].isCoupler);
    EXPECT_EQ(topo_result[0].key, "ek1100.c1");
    EXPECT_EQ(topo_result[1].key, "el2004.c1");
    EXPECT_EQ(topo_result[2].key, "el2004.c1.2");
    EXPECT_EQ(topo_result[3].key, "el1008.c1");
    EXPECT_FALSE(topo_result[1].entries.empty());
}

TEST(SiiProcessTopology, PartForSlaveUsesExactCatalogIdentity) {
    namespace ids = tether::ethercat::beckhoff::ids;
    DiscoveredSlave s;
    s.vendor_id = ids::kVendor;
    s.product_code = ids::kEK1100Product;
    s.revision_number = 0x00120000u;
    // EK1100 is not in the terminal-driver registries, so this can only come
    // from the exact vendor/product/revision catalog match — no SII strings.
    EXPECT_EQ(topo::partForSlave(s), "EK1100");

    s.product_code = 0x0B583052u;   // EL2904
    s.revision_number = 0x00130000u;
    EXPECT_EQ(topo::partForSlave(s), "EL2904");

    // A non-catalogued revision falls back to the product-keyed path.
    s.product_code = ids::kEK1100Product;
    s.revision_number = 0x00130000u;
    EXPECT_EQ(topo::partForSlave(s), "P044C2C52");
}

TEST(SiiProcessTopology, DeepSiiUsableRejectsEmptyDiscovery) {
    EXPECT_FALSE(topo::deepSiiUsable({}));
    DiscoveredSlave s;  // identity missing -> unusable
    EXPECT_FALSE(topo::deepSiiUsable({s}));
}
