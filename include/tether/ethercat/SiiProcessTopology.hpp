/* SiiProcessTopology — scan-derived EtherCAT process-image topology.
 *
 * Reusable topology logic for slaves whose exact process image is described
 * by SII sync-manager and PDO categories: endpoint keys, multi-region byte
 * layout, bit-exact PDO entries, Beckhoff identity resolution, and semantic
 * channel offsets.  This code is deliberately independent of any PLC scan,
 * process-image, deploy-map, or pump executable concepts.
 *
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include "tether/ethercat/BeckhoffFleet.hpp"
#include "tether/ethercat/SlaveDiscoveryManager.hpp"

#include "tether/Beckhoff/AnalogInputTerminal.hpp"
#include "tether/Beckhoff/AnalogOutputTerminal.hpp"
#include "tether/Beckhoff/CombinedIoTerminal.hpp"
#include "tether/Beckhoff/CommTerminal.hpp"
#include "tether/Beckhoff/CompactDriveTerminal.hpp"
#include "tether/Beckhoff/DcMotorTerminal.hpp"
#include "tether/Beckhoff/InputTerminal.hpp"
#include "tether/Beckhoff/OutputTerminal.hpp"
#include "tether/Beckhoff/OversamplingTerminal.hpp"
#include "tether/Beckhoff/PositionInputTerminal.hpp"
#include "tether/Beckhoff/PowerMeterTerminal.hpp"
#include "tether/Beckhoff/PulseTrainTerminal.hpp"
#include "tether/Beckhoff/PwmTerminal.hpp"
#include "tether/Beckhoff/SafetyTerminal.hpp"
#include "tether/Beckhoff/StepperTerminal.hpp"
#include "tether/ethercat/BeckhoffEsiCatalog.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <map>
#include <fstream>
#include <sstream>
#include <optional>
#include <string>
#include <vector>

namespace tether::ethercat::topology {
namespace esi = EtherCAT::Beckhoff::Esi;


using tether::ethercat::beckhoff::FleetSlaveInfo;

struct PdoEntryMeta {
    bool     tx = false;
    uint16_t pdo_index = 0;
    uint16_t index = 0;
    uint8_t  subindex = 0;
    uint8_t  data_type = 0;
    uint8_t  bit_length = 0;
    uint32_t bit_offset = 0;   ///< bit offset within the direction's SM image
};

struct ProcessRegionMeta {
    uint8_t  channel = 0;
    uint16_t length = 0;
    uint16_t image_offset = 0;  ///< byte offset in the endpoint's concatenated image
};

struct SiiProcessSlaveInfo : FleetSlaveInfo {
    std::string part;
    bool siiLayout = false;
    std::vector<PdoEntryMeta> entries;
    std::vector<ProcessRegionMeta> txRegions;
    std::vector<ProcessRegionMeta> rxRegions;
};

inline const EtherCAT::Beckhoff::DeviceIdentity* lookupBeckhoffIdentity(
    uint32_t product) {
    using namespace EtherCAT::Beckhoff;
    auto scan = [&](const auto& arr) -> const DeviceIdentity* {
        for (const auto& d : arr)
            if (d.product_code == product) return &d;
        return nullptr;
    };
    if (const auto* d = scan(Devices::kInputTerminals)) return d;
    if (const auto* d = scan(Devices::kOutputTerminals)) return d;
    if (const auto* d = scan(Devices::kAnalogInputTerminals)) return d;
    if (const auto* d = scan(Devices::kAnalogOutputTerminals)) return d;
    if (const auto* d = scan(Devices::kCombinedIoTerminals)) return d;
    if (const auto* d = scan(Devices::kCommTerminals)) return d;
    if (const auto* d = scan(Devices::kPositionInputTerminals)) return d;
    if (const auto* d = scan(Devices::kOversamplingTerminals)) return d;
    if (const auto* d = scan(Devices::kSafetyTerminals)) return d;
    if (const auto* d = scan(Devices::kCompactDriveTerminals)) return d;
    if (const auto* d = scan(Devices::kStepperTerminals)) return d;
    if (const auto* d = scan(Devices::kPowerMeterTerminals)) return d;
    if (const auto* d = scan(Devices::kDcMotorTerminals)) return d;
    if (const auto* d = scan(Devices::kPwmTerminals)) return d;
    if (const auto* d = scan(Devices::kPulseTrainTerminals)) return d;
    return nullptr;
}

inline std::string lowerPart(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

inline bool looksLikePartToken(char c) {
    return std::isalnum(static_cast<unsigned char>(c)) != 0;
}

/** Extract a Beckhoff order part (EL3104, EJ1008, EP2318, EK1100, ...)
    from free-form SII strings such as "EL3104 4Ch. Ana. Input". */
inline std::string extractPartToken(const std::string& s) {
    for (size_t i = 0; i + 5 <= s.size(); ++i) {
        const unsigned char a = static_cast<unsigned char>(s[i]);
        const unsigned char b = static_cast<unsigned char>(s[i + 1]);
        if (!std::isupper(a) || !std::isupper(b)) continue;
        size_t j = i + 2;
        while (j < s.size() && std::isdigit(static_cast<unsigned char>(s[j]))) ++j;
        const size_t digits = j - (i + 2);
        if (digits >= 4 &&
            (j == s.size() || !looksLikePartToken(s[j]))) {
            return s.substr(i, j - i);
        }
    }
    return {};
}

inline std::string fallbackPart(uint32_t product) {
    char b[32];
    std::snprintf(b, sizeof b, "P%08X", product);
    return b;
}

inline std::string partForSlave(const EtherCAT::DiscoveredSlave& s) {
    /* An exact vendor/product/revision catalog hit is authoritative and does
       not depend on any SII string being present.  Order-option suffixes are
       stripped so endpoint keys keep the canonical family spelling. */
    if (s.vendor_id && s.product_code && s.revision_number) {
        if (const auto* d = tether::ethercat::beckhoff::detail::deviceForIdentity(
                *s.vendor_id, *s.product_code, *s.revision_number);
            d && d->part) {
            std::string part = d->part;
            const size_t dash = part.find('-');
            if (dash != std::string::npos) part.resize(dash);
            if (!part.empty()) return part;
        }
    }

    const uint32_t product = s.product_code.value_or(0);
    if (const auto* d = lookupBeckhoffIdentity(product); d && d->name)
        return d->name;
    if (s.order_code)
        if (const std::string p = extractPartToken(*s.order_code); !p.empty()) return p;
    if (s.device_name)
        if (const std::string p = extractPartToken(*s.device_name); !p.empty()) return p;
    return fallbackPart(product);
}

inline bool isCouplerSlave(const EtherCAT::DiscoveredSlave& s,
                           const std::string& part,
                           uint16_t tx, uint16_t rx) {
    if (s.product_code &&
        *s.product_code == tether::ethercat::beckhoff::ids::kEK1100Product)
        return true;
    /* EKxxxx devices with no process image are infrastructure couplers/
       junctions.  EKMxxxx power meters are deliberately not matched. */
    return tx == 0 && rx == 0 && part.size() >= 6 &&
           part[0] == 'E' && part[1] == 'K' &&
           std::isdigit(static_cast<unsigned char>(part[2]));
}

inline const EtherCAT::SII::SIISyncManager* firstProcessSm(
    const EtherCAT::DiscoveredSlave& s, uint8_t type, uint8_t* channel) {
#if TETHER_ENABLE_SII
    if (!s.sync_managers) return nullptr;
    for (size_t i = 0; i < s.sync_managers->size() && i < 4; ++i) {
        const auto& sm = (*s.sync_managers)[i];
        if (sm.sm_type == type && sm.isEnabled() && sm.length) {
            if (channel) *channel = static_cast<uint8_t>(i);
            return &sm;
        }
    }
#endif
    return nullptr;
}

inline std::vector<ProcessRegionMeta> processRegions(
    const EtherCAT::DiscoveredSlave& s, bool tx) {
    std::vector<ProcessRegionMeta> out;
#if TETHER_ENABLE_SII
    const uint8_t type = tx ? EtherCAT::SII::SM_TYPE_PROCESS_IN
                            : EtherCAT::SII::SM_TYPE_PROCESS_OUT;
    if (!s.sync_managers) return out;
    uint16_t imageOff = 0;
    const auto& pdos = tx ? s.tx_pdos : s.rx_pdos;
    for (size_t i = 0; i < s.sync_managers->size() && i < 8; ++i) {
        const auto& sm = (*s.sync_managers)[i];
        if (sm.sm_type != type || !sm.isEnabled()) continue;
        /* Bit-level terminals (EL2004 family) report SM length 0 in the
           SII — a pure bit device has no whole-byte size.  Derive the
           byte length from the PDO bit total or the region vanishes,
           processImageSize() returns 0 and the caller concludes "no
           process data" for a slave that very much has it. */
        uint16_t len = sm.length;
        if (len == 0 && pdos) {
            size_t bits = 0;
            for (const auto& pdo : *pdos)
                if (pdo.sync_manager == i) bits += pdo.totalBits();
            len = static_cast<uint16_t>((bits + 7) / 8);
        }
        if (!len) continue;
        out.push_back({static_cast<uint8_t>(i), len, imageOff});
        imageOff = static_cast<uint16_t>(imageOff + len);
    }
#endif
    return out;
}

inline uint16_t processImageSize(const EtherCAT::DiscoveredSlave& s,
                                 bool tx) {
    uint16_t total = 0;
    for (const auto& r : processRegions(s, tx))
        total = static_cast<uint16_t>(total + r.length);
    return total;
}


inline const EtherCAT::Beckhoff::DeviceIdentity* lookupBeckhoffIdentityByName(
    const std::string& name) {
    using namespace EtherCAT::Beckhoff;
    auto scan = [&](const auto& arr) -> const DeviceIdentity* {
        for (const auto& d : arr)
            if (d.name && name == d.name) return &d;
        return nullptr;
    };
    if (const auto* d = scan(Devices::kInputTerminals)) return d;
    if (const auto* d = scan(Devices::kOutputTerminals)) return d;
    if (const auto* d = scan(Devices::kAnalogInputTerminals)) return d;
    if (const auto* d = scan(Devices::kAnalogOutputTerminals)) return d;
    if (const auto* d = scan(Devices::kCombinedIoTerminals)) return d;
    if (const auto* d = scan(Devices::kCommTerminals)) return d;
    if (const auto* d = scan(Devices::kPositionInputTerminals)) return d;
    if (const auto* d = scan(Devices::kOversamplingTerminals)) return d;
    if (const auto* d = scan(Devices::kSafetyTerminals)) return d;
    if (const auto* d = scan(Devices::kCompactDriveTerminals)) return d;
    if (const auto* d = scan(Devices::kStepperTerminals)) return d;
    if (const auto* d = scan(Devices::kPowerMeterTerminals)) return d;
    if (const auto* d = scan(Devices::kDcMotorTerminals)) return d;
    if (const auto* d = scan(Devices::kPwmTerminals)) return d;
    if (const auto* d = scan(Devices::kPulseTrainTerminals)) return d;
    return nullptr;
}

/** Fleet-file parser accepting every terminal identity known to Tether's
    Beckhoff drivers, not just the eight legacy fixed-layout modules.
    Non-catalog entries carry identity but zero legacy byte sizes; they are
    valid only with the SII-derived bring-up path. */
inline std::vector<FleetSlaveInfo> fleetInfosFromTextAny(
    const std::string& text, std::string* err = nullptr) {
    namespace legacy = tether::ethercat::beckhoff::detail;
    auto fail = [&](const std::string& m) {
        if (err) *err = m;
        return std::vector<FleetSlaveInfo>{};
    };
    std::vector<FleetSlaveInfo> v;
    uint8_t coupler = 0;
    std::map<std::string, int> seen;
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line)) {
        const size_t h = line.find('#');
        if (h != std::string::npos) line.resize(h);
        std::istringstream ls(line);
        std::string word;
        if (!(ls >> word)) continue;
        std::string upper = word;
        for (char& c : upper) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        if (upper.size() >= 5 && upper[0] == 'E' && upper[1] == 'K' &&
            std::isdigit(static_cast<unsigned char>(upper[2]))) {
            ++coupler;
            FleetSlaveInfo ci;
            ci.chainIndex = v.size();
            ci.isCoupler = true;
            ci.coupler = coupler;
            ci.key = lowerPart(upper) + ".c" + std::to_string(coupler);
            ci.name = upper + " #" + std::to_string(coupler);
            ci.vendorId = tether::ethercat::beckhoff::ids::kVendor;
            if (upper == "EK1100")
                ci.productCode = tether::ethercat::beckhoff::ids::kEK1100Product;
            /* Other couplers are not in Tether's terminal-driver registries;
               product 0 acts as a wildcard in the fleet-file identity check. */
            v.push_back(std::move(ci));
            continue;
        }

        const auto* lt = legacy::fleetModuleType(upper);
        const auto* id = lookupBeckhoffIdentityByName(upper);
        const auto* ed = (!lt && !id) ? esi::findByPart(upper.c_str()) : nullptr;
        if (!lt && !id && !ed)
            return fail("fleet: unknown module type '" + word + "'");
        if (coupler == 0) coupler = 1;  // coupler-less chains are one segment
        const std::string part = lt ? lt->name : (id ? id->name : ed->part);
        const uint32_t product = lt ? lt->product :
            (id ? id->product_code : ed->product_code);
        const std::string baseLower = lowerPart(part) + ".c" + std::to_string(coupler);
        const int occ = ++seen[baseLower];
        FleetSlaveInfo mi;
        mi.chainIndex = v.size();
        mi.isCoupler = false;
        mi.coupler = coupler;
        mi.key = occ == 1 ? baseLower : baseLower + "." + std::to_string(occ);
        mi.name = part + std::string(" (segment ") + std::to_string(coupler) + ")";
        mi.vendorId = tether::ethercat::beckhoff::ids::kVendor;
        mi.productCode = product;
        if (lt) {
            mi.diSize = lt->diBytes();
            mi.doSize = lt->doBytes();
            mi.aiSize = static_cast<uint16_t>(lt->ai * 2);
            mi.aoSize = static_cast<uint16_t>(lt->ao * 2);
            mi.txSize = static_cast<uint16_t>(mi.diSize + mi.aiSize);
            mi.rxSize = static_cast<uint16_t>(mi.doSize + mi.aoSize);
            mi.diOff = 0;
            mi.aiOff = mi.diSize;
            mi.doOff = 0;
            mi.aoOff = mi.doSize;
        }
        v.push_back(std::move(mi));
    }
    if (v.empty()) return fail("fleet: empty description");
    return v;
}

inline std::vector<FleetSlaveInfo> fleetInfosFromFileAny(
    const std::string& path, std::string* err = nullptr) {
    std::ifstream f(path);
    if (!f) {
        if (err) *err = "fleet: cannot open " + path;
        return {};
    }
    std::stringstream ss;
    ss << f.rdbuf();
    return fleetInfosFromTextAny(ss.str(), err);
}

/** Bit-exact entry map for one direction.  Entries are laid out in SII
    PDO order without the legacy catalog's digital/analog regrouping. */
inline std::vector<PdoEntryMeta> pdoEntries(const EtherCAT::DiscoveredSlave& s,
                                            bool tx) {
#if TETHER_ENABLE_SII
    std::vector<PdoEntryMeta> out;
    const auto regions = processRegions(s, tx);
    if (regions.empty()) return out;
    const auto& pdos = tx ? s.tx_pdos : s.rx_pdos;
    if (!pdos) return out;

    /* The endpoint image concatenates process-data SM regions in channel
       order.  Entries keep their bit order inside each region; unmapped
       padding at the end of an SM is preserved because the next region
       starts at its SM-length boundary, not at the end of mapped bits. */
    for (const auto& region : regions) {
        uint32_t bit = static_cast<uint32_t>(region.image_offset) * 8;
        for (const auto& pdo : *pdos) {
            if (pdo.sync_manager != region.channel) continue;
            for (const auto& e : pdo.entries) {
                if (e.bit_length) {
                    out.push_back({tx, pdo.pdo_index, e.index, e.subindex,
                                   e.data_type, e.bit_length, bit});
                }
                bit += e.bit_length;
            }
        }
    }
    return out;
#else
    (void)s; (void)tx;
    return {};
#endif
}

/** Build endpoint topology directly from deep SII discovery.  Every slave
    with a parseable process-data SII is supported; no fleet-module catalog
    gate is applied. */
inline std::vector<SiiProcessSlaveInfo> processTopologyFromSii(
    const std::vector<EtherCAT::DiscoveredSlave>& found) {
    std::vector<SiiProcessSlaveInfo> out;
    out.reserve(found.size());
    unsigned couplers = 0;
    std::map<std::string, unsigned> occurrences;
    for (size_t i = 0; i < found.size(); ++i) {
        const auto& s = found[i];
        SiiProcessSlaveInfo inf;
        inf.chainIndex = i;
        inf.vendorId = s.vendor_id.value_or(0);
        inf.productCode = s.product_code.value_or(0);
        inf.txSize = processImageSize(s, true);
        inf.rxSize = processImageSize(s, false);
        inf.siiLayout = s.sync_managers.has_value();
        inf.txRegions = processRegions(s, true);
        inf.rxRegions = processRegions(s, false);
        inf.entries = pdoEntries(s, true);
        const auto rxEntries = pdoEntries(s, false);
        inf.entries.insert(inf.entries.end(), rxEntries.begin(), rxEntries.end());

        const std::string part = partForSlave(s);
        inf.part = part;
        inf.isCoupler = isCouplerSlave(s, part, inf.txSize, inf.rxSize);
        if (inf.isCoupler) {
            ++couplers;
            inf.coupler = static_cast<uint8_t>(couplers);
            inf.key = lowerPart(part) + ".c" + std::to_string(couplers);
            inf.name = part + " #" + std::to_string(couplers);
        } else {
            const unsigned group = couplers ? couplers : 1;
            inf.coupler = static_cast<uint8_t>(group);
            const std::string base = lowerPart(part) + ".c" + std::to_string(group);
            const unsigned occ = ++occurrences[base];
            inf.key = occ == 1 ? base : base + "." + std::to_string(occ);
            inf.name = part;
            if (s.device_name && *s.device_name != part)
                inf.name += " — " + *s.device_name;
        }
        /* The legacy fields are intentionally zero for SII layouts: using
           them would falsely claim packed DI/int16-AI semantics.  Entry
           metadata above is the authoritative shape. */
        out.push_back(std::move(inf));
    }
    return out;
}

/** Semantic channel byte offsets inside an endpoint image, using the
    generated ESI catalog's entry names.  Offsets are relative to the
    concatenated direction image (the .tx/.rx endpoint), not ESC RAM.
    Digital offsets are byte-group offsets; analog offsets are int16
    element offsets.  Empty means the legacy packed di/ai/do/ao fields
    should be used. */
inline void semanticChannelOffsets(const SiiProcessSlaveInfo& inf, bool tx,
                                   std::vector<uint16_t>& digitalBytes,
                                   std::vector<uint16_t>& analogBytes) {
    digitalBytes.clear();
    analogBytes.clear();
    const auto* dev = esi::findByProduct(inf.productCode);
    if (!dev) return;
    const auto& regions = tx ? inf.txRegions : inf.rxRegions;
    if (regions.empty()) return;

    std::vector<uint32_t> digitalBitPositions;
    for (const auto& region : regions) {
        uint32_t bit = static_cast<uint32_t>(region.image_offset) * 8;
        for (uint16_t ei = 0; ei < dev->entry_count; ++ei) {
            const auto& e = esi::kEntries[dev->first_entry + ei];
            if ((e.tx != 0) != tx || e.sm != region.channel) continue;
            const bool digital = e.bit_length == 1 &&
                std::strcmp(e.name, tx ? "Input" : "Output") == 0;
            const bool analog = e.bit_length == 16 &&
                (std::strcmp(e.name, tx ? "Value" : "Analog output") == 0 ||
                 (!tx && std::strcmp(e.name, "Output") == 0));
            if (digital) digitalBitPositions.push_back(bit);
            if (analog && (bit % 8) == 0)
                analogBytes.push_back(static_cast<uint16_t>(bit / 8));
            bit += e.bit_length;
        }
    }

    if (!digitalBitPositions.empty()) {
        const size_t groups = (digitalBitPositions.size() + 7) / 8;
        digitalBytes.assign(groups, 0);
        for (size_t g = 0; g < groups; ++g) {
            const uint32_t first = digitalBitPositions[g * 8];
            digitalBytes[g] = static_cast<uint16_t>(first / 8);
        }
    }
}

inline std::vector<SiiProcessSlaveInfo> processTopologyFromLegacy(
    const std::vector<FleetSlaveInfo>& legacy) {
    std::vector<SiiProcessSlaveInfo> out;
    out.reserve(legacy.size());
    for (const auto& inf : legacy) {
        SiiProcessSlaveInfo p;
        static_cast<FleetSlaveInfo&>(p) = inf;
        p.part = inf.isCoupler ? "EK1100" : inf.name.substr(0, inf.name.find(" ("));
        out.push_back(std::move(p));
    }
    return out;
}

/** True when every discovered slave exposed a parseable SII category
    section.  Empty category lists count as parseable (couplers may have
    no process-data SM), but a missing optional means the deep read failed. */
inline bool deepSiiUsable(const std::vector<EtherCAT::DiscoveredSlave>& found) {
    if (found.empty()) return false;
    bool anyProcessImage = false;
    for (const auto& s : found) {
        if (!s.vendor_id || !s.product_code || !s.sync_managers)
            return false;
        anyProcessImage = anyProcessImage ||
            processImageSize(s, true) || processImageSize(s, false);
    }
    /* The legacy emulator exposes identity but no SII category sections at
       all.  Treat "every category list parsed but empty" as unavailable so
       the fixed-layout emulator path remains usable. */
    return anyProcessImage;
}

} // namespace tether::ethercat::topology
