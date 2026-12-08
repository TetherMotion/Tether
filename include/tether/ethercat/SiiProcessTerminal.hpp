/* SiiProcessTerminal — generic SII-driven process-data terminal bring-up.
 *
 * Reusable raw byte-image terminal implementation: it trusts the slave's
 * SII description, programs every enabled process-data sync-manager region,
 * and registers the images for position- or logical-mode exchange without
 * interpreting any device-specific channel layout.  Interpretation is the
 * caller's topology/deploy concern.
 *
 * The class deliberately uses TerminalBase rather than duplicating mailbox,
 * PRE-OP, SM, SAFE-OP and OP sequencing.
 *
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include "tether/Beckhoff/TerminalBase.hpp"
#include "tether/ethercat/LogicalAddressManager.hpp"
#include "tether/ethercat/Master.hpp"
#include "tether/ethercat/Slave.hpp"
#include "tether/ethercat/SlaveDiscoveryManager.hpp"

namespace tether::ethercat {

class SiiProcessTerminal : public EtherCAT::Beckhoff::TerminalBase {
public:
    SiiProcessTerminal(EtherCAT::Master& master,
                       const EtherCAT::DiscoveredSlave& slave)
        : TerminalBase(master, slave,
              EtherCAT::Beckhoff::DeviceIdentity{
                  slave.vendor_id.value_or(0),
                  slave.product_code.value_or(0), 0, nullptr}) {}

    /** Configure mailbox + process-data SMs and register raw PDO images
        in the requested addressing mode. */
    EtherCAT::Beckhoff::Result<> prepare(EtherCAT::PDO::PDOAddressMode mode) {
        if (prepared_) return {};
        if (slave_index_ >= EtherCAT::PDO::kMaxPDOSlaves)
            return std::unexpected(EtherCAT::Beckhoff::Error::SlaveIndexOutOfRange);

        fetchDiscovery();
        if (!verifyIdentity())
            return std::unexpected(EtherCAT::Beckhoff::Error::WrongDevice);
        resolveSyncManagers();
        stageSyncManagers();
        configureMailboxOrDeclare();
        flushSyncManagers();
        if (auto r = enterPreOp(); !r) return r;
        return registerProcessData(mode);
    }

    EtherCAT::Beckhoff::Result<> preparePosition() {
        return prepare(EtherCAT::PDO::PDOAddressMode::Position);
    }

    EtherCAT::Beckhoff::Result<> prepareLogical() {
        return prepare(EtherCAT::PDO::PDOAddressMode::Logical);
    }

    /** Program one FMMU per enabled region (multi-region aware — unlike
        the single-region TerminalBase helper) and enter SAFE-OP.  Requires
        a built logical address map covering this slave. */
    EtherCAT::Beckhoff::Result<> mapLogicalAndEnterSafeOp() {
        auto& lam = master_->logicalAddressManagerForSlave(slave_index_);
        if (!lam.hasSlavePDOs(slave_index_)) {
            return std::unexpected(EtherCAT::Beckhoff::Error::LogicalMapMissing);
        }
        auto& fmmu = master_->slave(slave_index_).fmmuManager();
        auto& cfg  = fmmu.config();
        cfg.clear();
        cfg.slave_index = slave_index_;

        /* The slave's logical window is [rx regions][tx regions] in
           registration order — the LAM reports the base of each run.
           Multiple regions of one direction stack consecutively.     */
        uint32_t rx = lam.getRxPDOLogicalAddr(slave_index_);
        for (const auto& r : sm_outputs_) {
            if (!r.enabled || r.length == 0) continue;
            cfg.next_logical_addr = rx;
            if (!cfg.addOutput(r.phys_addr, r.length, r.channel))
                return std::unexpected(EtherCAT::Beckhoff::Error::FmmuConfigFailed);
            rx += r.length;
            if (!logical_addr_) logical_addr_ = lam.getRxPDOLogicalAddr(slave_index_);
        }
        uint32_t tx = lam.getTxPDOLogicalAddr(slave_index_);
        for (const auto& r : sm_inputs_) {
            if (!r.enabled || r.length == 0) continue;
            cfg.next_logical_addr = tx;
            if (!cfg.addInput(r.phys_addr, r.length, r.channel))
                return std::unexpected(EtherCAT::Beckhoff::Error::FmmuConfigFailed);
            tx += r.length;
            if (!logical_addr_) logical_addr_ = lam.getTxPDOLogicalAddr(slave_index_);
        }
        cfg.configured = true;
        if (!fmmu.writeToSlave())
            return std::unexpected(EtherCAT::Beckhoff::Error::FmmuConfigFailed);
        return enterSafeOp();
    }

    EtherCAT::Beckhoff::Result<> enterSafeOp() {
        return TerminalBase::enterSafeOp();
    }

    EtherCAT::Beckhoff::Result<> requestOp(int timeout_ms) {
        return TerminalBase::requestOp(timeout_ms);
    }

    uint16_t txSize() const { return sm_in_.enabled ? sm_in_.length : 0; }
    uint16_t rxSize() const { return sm_out_.enabled ? sm_out_.length : 0; }
    bool hasProcessData() const { return txSize() || rxSize(); }

    const std::vector<int>& inputEntries() const { return input_entries_; }
    const std::vector<int>& outputEntries() const { return output_entries_; }
    const std::vector<SmRegion>& smInputs() const { return sm_inputs_; }
    const std::vector<SmRegion>& smOutputs() const { return sm_outputs_; }
};

} // namespace tether::ethercat
