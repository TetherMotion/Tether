// SPDX-License-Identifier: MIT
/**
 * @file BeckhoffFleet.hpp
 * @brief Beckhoff EK/EL terminal fleet description — library data.
 *
 * Bus-domain catalog and topology language shared by masters
 * (tplc-ec-pump, ethercat_fleet_probe) and the emulated fleet
 * (examples/common/BeckhoffFleet.hpp):
 *
 *   - beckhoff product identities (vendor 0x00000002)
 *   - FleetSlaveInfo: one node's chain position, PDO byte layout
 *     (mirrors CiA401Slave's pdoLayout_), identity and endpoint key
 *   - fleetInfos(): the reference two-coupler fleet as plain data
 *   - detail::fleetInfosFromText/File: line-based fleet description —
 *     one node per line in EtherCAT chain order; `EK1100` opens a
 *     coupler segment, module lines attach to the current coupler.
 *     PDO endpoint keys auto-suffix (`el1014.c1`, `el1014.c1.2`, …)
 *   - detail::fleetTextFromScan/fleetModuleForProduct/
 *     fleetIsCouplerProduct: inverse mapping — discovered
 *     (vendor, product[, revision]) identities back onto fleet text,
 *     for bus autodiscovery (`tplc-ec-pump --scan` / `--fleet auto`)
 *   - detail::fleetTextFromInfos: canonical re-emit of resolved
 *     FleetSlaveInfos (stable artifact for .fleet files)
 *
 * Header-only; no EtherCAT slave/master dependencies — pure data and
 * text parsing so any consumer (master, pump, IDE tooling) can use it.
 */
#pragma once

#include "tether/ethercat/BeckhoffEsiCatalog.hpp"

#include <cctype>
#include <cstdint>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <cstring>
#include <vector>

namespace tether::ethercat::beckhoff {

/// Real Beckhoff identities used by the fleet.
namespace ids {
inline constexpr uint32_t kVendor = 0x00000002;
inline constexpr uint32_t kEK1100Product = 0x044C2C52;
inline constexpr uint32_t kEL1004Product = 0x03EC3052;
inline constexpr uint32_t kEL1014Product = 0x03F63052;
inline constexpr uint32_t kEL2004Product = 0x07D43052;
inline constexpr uint32_t kEL2008Product = 0x07D83052;
inline constexpr uint32_t kEL3104Product = 0x0C203052;
inline constexpr uint32_t kEL3114Product = 0x0C2A3052;
inline constexpr uint32_t kEL4104Product = 0x10083052;
inline constexpr uint32_t kEL4114Product = 0x10123052;
inline constexpr uint32_t kRevision      = 0x00010000;
} // namespace ids

/// Static description of one node on the bus/fleet.
struct FleetSlaveInfo {
    size_t      chainIndex = 0;   ///< position on the EtherCAT chain
    bool        isCoupler = false;
    uint8_t     coupler = 0;      ///< which coupler this node sits on (1 or 2)
    std::string key;              ///< short id, e.g. "ek1100.c1", "el1004.c2"
    std::string name;             ///< e.g. "EK1100 #1", "EL1004"
    uint32_t    vendorId = 0;
    uint32_t    productCode = 0;

    // PDO byte layout (mirrors CiA401Slave's pdoLayout_).
    // tx = TxPDO slave->master, rx = RxPDO master->slave.
    uint16_t txSize = 0, rxSize = 0;
    uint16_t diOff = 0, diSize = 0;   ///< digital inputs inside TxPDO
    uint16_t aiOff = 0, aiSize = 0;   ///< analog inputs (int16) inside TxPDO
    uint16_t doOff = 0, doSize = 0;   ///< digital outputs inside RxPDO
    uint16_t aoOff = 0, aoSize = 0;   ///< analog outputs (int16) inside RxPDO
};

/// The reference fleet topology as plain data (no slave objects):
/// two EK1100 couplers with EL1004/EL2004/EL3104/EL4104 behind each.
/// Masters and the emulated fleet share this so PDO file keys and
/// byte layouts stay in lockstep.
inline std::vector<FleetSlaveInfo> fleetInfos() {
    namespace b = ids;
    struct ModuleSpec {
        const char* key;      // short id suffix, e.g. "el1004.c1"
        const char* name;     // Beckhoff part name
        uint32_t    product;
        uint8_t     di, dout, ai, ao;   // real channel counts
    };
    static const ModuleSpec kModules[] = {
        {"el1004", "EL1004", b::kEL1004Product, 4, 0, 0, 0},
        {"el2004", "EL2004", b::kEL2004Product, 0, 4, 0, 0},
        {"el3104", "EL3104", b::kEL3104Product, 0, 0, 4, 0},
        {"el4104", "EL4104", b::kEL4104Product, 0, 0, 0, 4},
    };

    std::vector<FleetSlaveInfo> v;
    for (uint8_t c = 1; c <= 2; ++c) {
        FleetSlaveInfo ci;
        ci.chainIndex  = v.size();
        ci.isCoupler   = true;
        ci.coupler     = c;
        ci.key         = "ek1100.c" + std::to_string(c);
        ci.name        = "EK1100 #" + std::to_string(c);
        ci.vendorId    = b::kVendor;
        ci.productCode = b::kEK1100Product;
        v.push_back(std::move(ci));

        for (const auto& m : kModules) {
            FleetSlaveInfo mi;
            mi.chainIndex  = v.size();
            mi.isCoupler   = false;
            mi.coupler     = c;
            mi.key         = std::string(m.key) + ".c" + std::to_string(c);
            mi.name        = std::string(m.name) + " (EK1100 #" +
                             std::to_string(c) + ")";
            mi.vendorId    = b::kVendor;
            mi.productCode = m.product;
            mi.diSize      = static_cast<uint16_t>((m.di + 7) / 8);
            mi.doSize      = static_cast<uint16_t>((m.dout + 7) / 8);
            mi.aiSize      = static_cast<uint16_t>(m.ai * 2);
            mi.aoSize      = static_cast<uint16_t>(m.ao * 2);
            mi.txSize      = static_cast<uint16_t>(mi.diSize + mi.aiSize);
            mi.rxSize      = static_cast<uint16_t>(mi.doSize + mi.aoSize);
            mi.diOff       = 0;
            mi.aiOff       = mi.diSize;
            mi.doOff       = 0;
            mi.aoOff       = mi.doSize;
            v.push_back(std::move(mi));
        }
    }
    return v;
}

namespace detail {

/// Beckhoff module type → PDO channel layout.  di/do are real
/// channel counts (bits pack ceil(ch/8) into the PDO image); ai/ao
/// are int16 channel counts — mirrors what CiA401Slave produces.
struct FleetModuleType {
    const char* name;      ///< part number, e.g. "EL1014"
    uint32_t    product;   ///< Beckhoff product code
    uint8_t     di, dout;  ///< digital in/out channels
    uint8_t     ai, ao;    ///< analog in/out channels (int16 each)

    /// Digital-channel bytes inside the PDO image.
    constexpr uint8_t diBytes()  const { return (di   + 7) / 8; }
    constexpr uint8_t doBytes()  const { return (dout + 7) / 8; }
};

/// The module catalog shared by fleetInfosFromText and the WebUI's
/// terminal presets — keep channel counts/PDO sizes in lockstep.
inline const FleetModuleType* fleetModuleCatalog(size_t& n) {
    namespace b = ids;
    static const FleetModuleType kTypes[] = {
        {"EL1004", b::kEL1004Product, 4, 0, 0, 0},
        {"EL1014", b::kEL1014Product, 4, 0, 0, 0},
        {"EL2004", b::kEL2004Product, 0, 4, 0, 0},
        {"EL2008", b::kEL2008Product, 0, 8, 0, 0},   // 8 DO → 1 byte
        {"EL3104", b::kEL3104Product, 0, 0, 4, 0},
        {"EL3114", b::kEL3114Product, 0, 0, 4, 0},
        {"EL4104", b::kEL4104Product, 0, 0, 0, 4},
        {"EL4114", b::kEL4114Product, 0, 0, 0, 4},
    };
    n = sizeof(kTypes) / sizeof(kTypes[0]);
    return kTypes;
}

inline const FleetModuleType* fleetModuleType(const std::string& name) {
    size_t n = 0;
    const FleetModuleType* t = fleetModuleCatalog(n);
    for (size_t i = 0; i < n; ++i)
        if (name == t[i].name) return &t[i];
    return nullptr;
}

namespace esi = ::EtherCAT::Beckhoff::Esi;

/// Exact Beckhoff catalog device for a discovered vendor/product/revision
/// triple, or nullptr when the triple is not Beckhoff or is not catalogued.
/// Unlike findByProduct(), this never confuses revisions or order variants.
inline const esi::DeviceDef* deviceForIdentity(uint32_t vendor,
                                              uint32_t product,
                                              uint32_t revision) {
    if (vendor != ids::kVendor) return nullptr;
    for (const auto& d : esi::kDevices) {
        if (d.product_code == product && d.revision == revision) return &d;
    }
    return nullptr;
}

struct EsiChannelLayout {
    uint16_t txBytes = 0, rxBytes = 0;
    uint8_t di = 0, dout = 0, ai = 0, ao = 0;
};

inline EsiChannelLayout esiChannelLayout(const esi::DeviceDef& d) {
    EsiChannelLayout r;
    for (uint8_t ch = 0; ch < d.sm_count && ch < 8; ++ch) {
        if (d.sm[ch].type == 3) r.rxBytes += d.sm[ch].length;
        if (d.sm[ch].type == 4) r.txBytes += d.sm[ch].length;
    }
    for (uint16_t i = 0; i < d.entry_count; ++i) {
        const auto& e = esi::kEntries[d.first_entry + i];
        if (e.bit_length == 1 && std::strcmp(e.name, "Input") == 0 && e.tx) ++r.di;
        if (e.bit_length == 1 && std::strcmp(e.name, "Output") == 0 && !e.tx) ++r.dout;
        if (e.bit_length == 16 && std::strcmp(e.name, "Value") == 0 && e.tx) ++r.ai;
        if (e.bit_length == 16 && !e.tx &&
            (std::strcmp(e.name, "Analog output") == 0 ||
             std::strcmp(e.name, "Output") == 0 ||
             std::strcmp(e.name, "PWM output") == 0 ||
             std::strcmp(e.name, "Data Out") == 0)) ++r.ao;
    }
    return r;
}

inline std::string lowerStr(std::string s) {
    for (auto& c : s)
        c = (char)std::tolower((unsigned char)c);
    return s;
}

/**
 * @brief Fleet topology from a line-based description — one node per
 *        line in EtherCAT chain order; `EK1100` opens a new coupler
 *        segment, module lines attach to the current coupler.
 *
 *   EK1100
 *   EL1014
 *   EL1014
 *   EL2004
 *   EL3104
 *   EK1100
 *   EL1014
 *
 * PDO endpoint keys: the first module of a type on a coupler is
 * `<type>.c<N>` (e.g. `el1014.c1`); repeats get `.2`, `.3`, … so "a
 * bunch of EL1014" stays addressable.  `err` receives a message on
 * failure (unknown type, module before any coupler).
 */
inline std::vector<FleetSlaveInfo>
fleetInfosFromText(const std::string& text, std::string* err = nullptr) {
    auto fail = [&](const std::string& m) {
        if (err) *err = m;
        return std::vector<FleetSlaveInfo>{};
    };
    std::vector<FleetSlaveInfo> v;
    uint8_t coupler = 0;
    std::map<std::string, int> seen;   // "type.coupler" → occurrence
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line)) {
        size_t h = line.find('#');
        if (h != std::string::npos) line.resize(h);
        std::istringstream ls(line);
        std::string word;
        if (!(ls >> word)) continue;
        word = lowerStr(word);
        if (word == "ek1100") {
            ++coupler;
            FleetSlaveInfo ci;
            ci.chainIndex  = v.size();
            ci.isCoupler   = true;
            ci.coupler     = coupler;
            ci.key         = "ek1100.c" + std::to_string(coupler);
            ci.name        = "EK1100 #" + std::to_string(coupler);
            ci.vendorId    = ids::kVendor;
            ci.productCode = ids::kEK1100Product;
            v.push_back(std::move(ci));
            continue;
        }
        if (coupler == 0)
            return fail("fleet: module '" + word +
                        "' before any EK1100 coupler");
        std::string upper = word;
        for (auto& c : upper) c = (char)std::toupper((unsigned char)c);
        const FleetModuleType* t = fleetModuleType(upper);
        const esi::DeviceDef* ed = t ? esi::findByProduct(t->product)
                                     : esi::findByPart(upper.c_str());
        if (!ed)
            return fail("fleet: unknown module type '" + word + "'");
        const EsiChannelLayout lay = esiChannelLayout(*ed);
        const std::string part = ed->part;
        // Order-option suffixes (ELM7211-9019, EL3403-0333, ...) are
        // revision/order details of the same terminal family.  Runtime
        // endpoint keys use the canonical family name so the slave-side
        // control surface, pump endpoint files, and WebUI pdo= names all
        // spell the same key.
        const std::string keyPart = part.substr(0, part.find('-'));
        std::string base = keyPart + ".c" + std::to_string(coupler);
        std::string baseLower = lowerStr(base);
        int occ = ++seen[baseLower];
        FleetSlaveInfo mi;
        mi.chainIndex  = v.size();
        mi.isCoupler   = false;
        mi.coupler     = coupler;
        mi.key         = occ == 1 ? baseLower : baseLower + "." +
                                  std::to_string(occ);
        mi.name        = part + " (EK1100 #" +
                         std::to_string(coupler) + ")";
        mi.vendorId    = ids::kVendor;
        mi.productCode = ed->product_code;
        /* di/do/ai/ao sizes are the simple simulation channel abstraction
           used by the Tether-IO control surface.  tx/rx are the real
           ESI process-image byte spans and intentionally need not equal
           di+ai or do+ao (status, padding, CRC, and multi-SM holes are
           part of the real image). */
        mi.diSize      = static_cast<uint16_t>((lay.di + 7) / 8);
        mi.doSize      = static_cast<uint16_t>((lay.dout + 7) / 8);
        mi.aiSize      = static_cast<uint16_t>(lay.ai * 2);
        mi.aoSize      = static_cast<uint16_t>(lay.ao * 2);
        mi.txSize      = lay.txBytes;
        mi.rxSize      = lay.rxBytes;
        mi.diOff       = 0;
        mi.aiOff       = mi.diSize;
        mi.doOff       = 0;
        mi.aoOff       = mi.doSize;
        v.push_back(std::move(mi));
    }
    if (v.empty()) return fail("fleet: empty description");
    return v;
}

inline std::vector<FleetSlaveInfo>
fleetInfosFromFile(const std::string& path, std::string* err = nullptr) {
    std::ifstream f(path);
    if (!f) {
        if (err) *err = "fleet: cannot open " + path;
        return {};
    }
    std::stringstream ss;
    ss << f.rdbuf();
    return fleetInfosFromText(ss.str(), err);
}

/* ---- bus-scan helpers -------------------------------------------------
   Inverse of fleetInfosFromText: map discovered (vendor, product)
   identities back onto fleet-description lines so a master can build
   its topology from the bus itself (`tplc-ec-pump --scan` /
   `--fleet auto`) instead of a hand-written fleet file. */

/// One discovered slave's identity, reduced to what the catalog
/// resolves. `name` is the optional SII device name (display only);
/// `revision` enables the exact vendor/product/revision catalog match.
struct FleetScanSlave {
    uint32_t               vendor   = 0;
    uint32_t               product  = 0;
    std::string            name;
    std::optional<uint32_t> revision;
};

struct FleetScanResult {
    std::string                 text;     ///< EK1100/ELxxxx lines
    std::vector<FleetScanSlave> unknown;  ///< unresolved identities
    size_t                      couplers = 0;
    size_t                      modules  = 0;
};

/// Catalog module whose Beckhoff product code matches @p product,
/// or nullptr (EK1100 and non-catalog parts never match).
inline const esi::DeviceDef* fleetModuleForProduct(uint32_t product) {
    const auto* d = esi::findByProduct(product);
    return (d && d->entry_count != 0) ? d : nullptr;
}

/// True when @p product is the EK1100 coupler identity.
inline bool fleetIsCouplerProduct(uint32_t product) {
    return product == ids::kEK1100Product;
}

/**
 * @brief Fleet-description text for a discovered slave chain.
 *
 * EK1100 slaves emit `EK1100` lines (opening coupler segments);
 * catalog modules emit their part-number line; any other identity is
 * appended to `unknown` and contributes no line — callers must treat
 * a non-empty `unknown` as "cannot auto-configure this bus".
 */
inline FleetScanResult fleetTextFromScan(
    const std::vector<FleetScanSlave>& slaves) {
    FleetScanResult r;
    for (const auto& s : slaves) {
        if (s.vendor != ids::kVendor) {
            r.unknown.push_back(s);
            continue;
        }
        if (fleetIsCouplerProduct(s.product)) {
            r.text += "EK1100\n";
            ++r.couplers;
            continue;
        }

        /* Prefer the exact vendor/product/revision catalog entry when the
           scan carried a revision.  A catalogued non-module (entry_count 0)
           stays unresolved rather than falling through to a different
           revision's process image; only a completely unknown triple may
           use the legacy product-only lookup. */
        const esi::DeviceDef* module = nullptr;
        if (s.revision) {
            if (const auto* d = deviceForIdentity(s.vendor, s.product,
                                                  *s.revision)) {
                if (d->entry_count != 0) module = d;
            } else {
                module = fleetModuleForProduct(s.product);
            }
        } else {
            module = fleetModuleForProduct(s.product);
        }

        if (module) {
            r.text += module->part;
            r.text += '\n';
            ++r.modules;
            continue;
        }
        r.unknown.push_back(s);
    }
    return r;
}

/**
 * @brief Fleet-description text reconstructed from resolved
 *        FleetSlaveInfos (post-parse canonical form — safe to write
 *        back out as a fleet file or topology artifact).
 */
inline std::string fleetTextFromInfos(
    const std::vector<FleetSlaveInfo>& infos) {
    std::string out;
    for (const auto& i : infos) {
        if (i.isCoupler) {
            out += "EK1100\n";
            continue;
        }
        out += i.name.substr(0, i.name.find(" ("));
        out += '\n';
    }
    return out;
}

} // namespace detail

} // namespace tether::ethercat::beckhoff
