/* LogicalBusEndpoints — endpoint-binding generation for a configured
 * LogicalBusMaster.
 *
 * One canonical implementation of the endpoint-key scheme shared by
 * scan-derived topology consumers: couplers count segments (.c<n>),
 * each terminal key is the lowercased Beckhoff part plus its coupler
 * segment, and repeated types on one segment get a numeric occurrence
 * suffix ("el2004.c1", "el2004.c1.2", ...).  Device identities come
 * from the SII-process topology machinery (driver registries with
 * order-code/string fallback), not from a second hand-maintained table.
 *
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include "tether/ethercat/LogicalBusMaster.hpp"
#include "tether/ethercat/SiiProcessTopology.hpp"

#include <cctype>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace tether::ethercat {

/** One endpoint binding resolved against a configured logical bus. */
struct LogicalEndpointBinding {
    std::string key;        ///< endpoint key, e.g. "el2004.c1"
    bool        is_input = false;  ///< true = TxPDO (slave→master)
    uint32_t    offset = 0; ///< byte offset in the flat direction image
    uint32_t    length = 0; ///< byte length
    uint16_t    slave  = 0; ///< bus position
};

/** Generate endpoint bindings from a configured LogicalBusMaster's slave
    windows, keyed compatibly with the SII process topology scheme.  Slaves
    without process data (couplers, junctions) only advance the segment
    counter. */
inline std::vector<LogicalEndpointBinding> logicalBusEndpointBindings(
    const std::vector<EtherCAT::LogicalBusMaster::SlaveWindow>& windows,
    const std::vector<EtherCAT::DiscoveredSlave>& discovered) {
    std::vector<LogicalEndpointBinding> out;
    unsigned couplers = 0;
    std::map<std::string, unsigned> occurrences;
    for (size_t i = 0; i < windows.size(); ++i) {
        const auto& w = windows[i];
        std::string part;
        bool coupler = false;
        if (i < discovered.size()) {
            part = topology::partForSlave(discovered[i]);
            coupler = topology::isCouplerSlave(
                discovered[i], part,
                static_cast<uint16_t>(w.tx_length),
                static_cast<uint16_t>(w.rx_length));
        }
        if (part.empty()) {
            /* no discovery identity — fall back to the window's SII name */
            part = w.name;
            if (const auto sp = part.find(' '); sp != std::string::npos)
                part = part.substr(0, sp);
            coupler = part.size() >= 3 && part[0] == 'E' && part[1] == 'K' &&
                      std::isdigit(static_cast<unsigned char>(part[2])) &&
                      w.rx_length == 0 && w.tx_length == 0;
        }
        if (coupler) {
            ++couplers;
            continue;
        }
        if (w.rx_length == 0 && w.tx_length == 0) continue;
        if (couplers == 0) couplers = 1;  // coupler-less chains are one segment

        const std::string base =
            topology::lowerPart(part) + ".c" + std::to_string(couplers);
        const unsigned occ = ++occurrences[base];
        const std::string key =
            occ == 1 ? base : base + "." + std::to_string(occ);

        if (w.rx_length)
            out.push_back({key, false, w.rx_offset, w.rx_length, w.slave_index});
        if (w.tx_length)
            out.push_back({key, true, w.tx_offset, w.tx_length, w.slave_index});
    }
    return out;
}

} // namespace tether::ethercat
