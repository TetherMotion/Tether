// SPDX-License-Identifier: MIT
/**
 * @file PDOMappingWire.hpp
 * @brief Canonical CiA 301 PDO mapping-entry wire codec.
 *
 * PDO mapping entries are encoded as 0xIIIISSBB: object index,
 * subindex, and bit length.  Keep this small dependency-free codec separate
 * so both master-side mapping builders and low-level sync-manager helpers
 * share exactly one implementation.
 */

#pragma once

#include <cstdint>

namespace EtherCAT::PDO {

/**Encode index:subindex:bit-length as a CiA 301 PDO mapping value. */
constexpr uint32_t encodeMappingEntryValue(uint16_t index,
                                            uint8_t subindex,
                                            uint8_t bit_length) noexcept {
    return (static_cast<uint32_t>(index) << 16) |
           (static_cast<uint32_t>(subindex) << 8) |
           static_cast<uint32_t>(bit_length);
}

/**Decode a CiA 301 PDO mapping value into its numeric fields. */
constexpr void decodeMappingEntryValue(uint32_t value,
                                       uint16_t& index,
                                       uint8_t& subindex,
                                       uint8_t& bit_length) noexcept {
    index = static_cast<uint16_t>(value >> 16);
    subindex = static_cast<uint8_t>((value >> 8) & 0xFFu);
    bit_length = static_cast<uint8_t>(value & 0xFFu);
}

} // namespace EtherCAT::PDO
