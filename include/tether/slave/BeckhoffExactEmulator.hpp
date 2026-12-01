// SPDX-License-Identifier: MIT
#pragma once

/**
 * @file BeckhoffExactEmulator.hpp
 * @brief Device semantics for bit-exact Beckhoff ESI process images.
 *
 * The generated ESI catalog describes where every process-data bit lives.
 * This layer interprets those entries as device behavior: encoder counters,
 * POS-style stepper/DC motor terminals, DS402 compact drives, serial byte
 * FIFOs, power measurements and TwinSAFE/FSoE connections.  It is used by
 * the emulated slave profile but intentionally has no dependency on the PLC
 * or on any particular transport.
 */

#include "tether/ethercat/BeckhoffEsiCatalog.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace EtherCAT::slave {

class BeckhoffExactEmulator {
public:
    enum class VariableType : uint8_t { Bool, I32, F32 };

    struct Variable {
        std::string key;
        std::string description;
        VariableType type = VariableType::I32;
        bool writable = false;
    };

    explicit BeckhoffExactEmulator(const Beckhoff::Esi::DeviceDef& device);
    ~BeckhoffExactEmulator();

    BeckhoffExactEmulator(BeckhoffExactEmulator&&) noexcept;
    BeckhoffExactEmulator& operator=(BeckhoffExactEmulator&&) noexcept;
    BeckhoffExactEmulator(const BeckhoffExactEmulator&) = delete;
    BeckhoffExactEmulator& operator=(const BeckhoffExactEmulator&) = delete;

    /**Consume the master-owned bytes in the exact ESC process RAM. */
    void processRx(const uint8_t* processRam);
    /**Advance the physical/channel simulation. */
    void simulate(uint64_t deltaNs);
    /**Publish slave-owned state into the exact ESC process RAM. */
    void updateTx(uint8_t* processRam);

    /**Externally controllable/readable simulation variables. */
    const std::vector<Variable>& variables() const;
    bool hasVariable(const std::string& key) const;
    double variable(const std::string& key) const;
    bool setVariable(const std::string& key, double value);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace EtherCAT::slave
