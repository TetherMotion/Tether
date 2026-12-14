/**
 * @file EtherCATCommonTypesErrors.hpp
 * @brief EtherCAT types: Common Types & Errors
 *
 * Split out of Types.hpp.
 */

#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <functional>

namespace EtherCAT {

// ============================================================================
// Common Types & Errors
// ============================================================================

using EthHandle = void*;
using ErrorCode = int;
constexpr ErrorCode EC_SUCCESS = 0;
constexpr ErrorCode EC_FAILURE = -1;

/**
 * Positive link state of the wire-facing network interface.
 *
 * `Unknown` means the platform/transport cannot prove the carrier state
 * (for example a non-AF_PACKET socket or an unsupported driver).  Link
 * dependent transmission suppression must only engage on `Down`; Unknown
 * keeps the legacy best-effort transmit behavior.
 */
enum class WireLinkState : uint8_t {
    Unknown = 0,
    Up,
    Down,
};

} // namespace EtherCAT
