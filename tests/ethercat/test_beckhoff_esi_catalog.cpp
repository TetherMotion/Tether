// SPDX-License-Identifier: MIT
/* Catalog-level proof that the generated Beckhoff ESI model is complete
   enough for the emulator and master topology paths: every device can be
   converted to an SII image, and every non-infrastructure part number is
   accepted by the fleet-description parser. */
#include "tether/ethercat/BeckhoffFleet.hpp"
#include "tether/ethercat/BeckhoffEsiRuntime.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <string>

namespace esi = EtherCAT::Beckhoff::Esi;

TEST(BeckhoffEsiCatalog, CoversUpstreamSnapshot) {
    constexpr size_t count = sizeof(esi::kDevices) / sizeof(esi::kDevices[0]);
    constexpr size_t entries = sizeof(esi::kEntries) / sizeof(esi::kEntries[0]);
    EXPECT_GT(count, 600u);
    EXPECT_GT(entries, 17000u);
}

TEST(BeckhoffEsiCatalog, EveryDeviceBuildsAnSiiImage) {
    for (const auto& d : esi::kDevices) {
        ASSERT_NE(esi::findByPart(d.part), nullptr) << d.part;
        ASSERT_NE(esi::findByProduct(d.product_code), nullptr) << d.part;
        const auto img = esi::buildSiiImage(d, d.revision, 1, d.part);
        ASSERT_FALSE(img.empty()) << d.part;
        ASSERT_GE(img.size(), 128u) << d.part;
    }
}

TEST(BeckhoffEsiCatalog, FleetParserAcceptsEveryModulePart) {
    std::string text = "EK1100\n";
    size_t modules = 0;
    for (const auto& d : esi::kDevices) {
        /* EK parts are couplers/junction infrastructure.  The fleet file
           parser models them as segment boundaries rather than terminals. */
        if (d.part[0] == 'E' && d.part[1] == 'K') continue;
        text += d.part;
        text += '\n';
        ++modules;
    }
    std::string err;
    const auto infos =
        tether::ethercat::beckhoff::detail::fleetInfosFromText(text, &err);
    ASSERT_TRUE(err.empty()) << err;
    ASSERT_EQ(infos.size(), modules + 1);
}

TEST(BeckhoffEsiCatalog, RepresentativeExactLayouts) {
    const auto* el3104 = esi::findByPart("EL3104");
    ASSERT_NE(el3104, nullptr);
    ASSERT_NE(el3104->sm[3].type, 0);
    EXPECT_EQ(el3104->sm[3].length, 16u);

    const auto* el2809 = esi::findByPart("EL2809");
    ASSERT_NE(el2809, nullptr);
    EXPECT_EQ(el2809->sm[0].type, 3u);
    EXPECT_EQ(el2809->sm[1].type, 3u);
    EXPECT_EQ(el2809->sm[0].length, 1u);
    EXPECT_EQ(el2809->sm[1].length, 1u);

    const auto* elm = esi::findByPart("ELM7211-9019");
    ASSERT_NE(elm, nullptr);
    EXPECT_EQ(elm->sm[2].type, 3u);
    EXPECT_EQ(elm->sm[3].type, 4u);
    EXPECT_EQ(elm->sm[6].type, 3u);
    EXPECT_EQ(elm->sm[7].type, 4u);
}
