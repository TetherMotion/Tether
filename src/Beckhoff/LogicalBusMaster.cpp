/**
 * @file LogicalBusMaster.cpp
 * @brief Generic whole-bus logical-address process image master
 *
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0
 */

#include "tether/ethercat/LogicalBusMaster.hpp"

#include "tether/Beckhoff/TerminalBase.hpp"
#include "tether/ethercat/LogicalAddressManager.hpp"
#include "tether/ethercat/Master.hpp"
#include "tether/ethercat/PDOManager.hpp"
#include "tether/ethercat/Slave.hpp"
#include "logging/Logger.hpp"

#include <chrono>
#include <cstring>
#include <atomic>
#include <thread>

using EtherCAT::Beckhoff::TerminalBase;

static const char* TAG = "LogicalBusMaster";

namespace EtherCAT {

namespace {

/**Generic SII-driven terminal for logical-mode whole-bus exchange.
   Unlike the device-class drivers this terminal does not interpret its
   process image — it registers every enabled process-data SM region the
   SII describes and programs a matching FMMU per region. */
class GenericLogicalTerminal : public Beckhoff::TerminalBase {
public:
    GenericLogicalTerminal(Master& master, const DiscoveredSlave& slave)
        : TerminalBase(master, slave,
              Beckhoff::DeviceIdentity{
                  slave.vendor_id.value_or(0),
                  slave.product_code.value_or(0), 0, nullptr}) {}

    Beckhoff::Result<> prepare() {
        if (prepared_) return {};
        fetchDiscovery();
        if (!verifyIdentity())
            return std::unexpected(Beckhoff::Error::WrongDevice);
        resolveSyncManagers();
        stageSyncManagers();
        configureMailboxOrDeclare();
        flushSyncManagers();
        if (auto r = enterPreOp(); !r) return r;
        return registerProcessData(PDO::PDOAddressMode::Logical);
    }

    /**Program one FMMU per enabled region (multi-region aware — unlike
       the single-region TerminalBase helper) and enter SAFE-OP. */
    Beckhoff::Result<> mapLogicalAndEnterSafeOp() {
        auto& lam = master_->logicalAddressManagerForSlave(slave_index_);
        if (!lam.hasSlavePDOs(slave_index_)) {
            return std::unexpected(Beckhoff::Error::LogicalMapMissing);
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
                return std::unexpected(Beckhoff::Error::FmmuConfigFailed);
            rx += r.length;
            if (!logical_addr_) logical_addr_ = lam.getRxPDOLogicalAddr(slave_index_);
        }
        uint32_t tx = lam.getTxPDOLogicalAddr(slave_index_);
        for (const auto& r : sm_inputs_) {
            if (!r.enabled || r.length == 0) continue;
            cfg.next_logical_addr = tx;
            if (!cfg.addInput(r.phys_addr, r.length, r.channel))
                return std::unexpected(Beckhoff::Error::FmmuConfigFailed);
            tx += r.length;
            if (!logical_addr_) logical_addr_ = lam.getTxPDOLogicalAddr(slave_index_);
        }
        cfg.configured = true;
        if (!fmmu.writeToSlave())
            return std::unexpected(Beckhoff::Error::FmmuConfigFailed);
        return enterSafeOp();
    }

    Beckhoff::Result<> requestOpPublic(int timeout_ms) {
        return TerminalBase::requestOp(timeout_ms);
    }

    const std::vector<int>& inputEntries() const { return input_entries_; }
    const std::vector<int>& outputEntries() const { return output_entries_; }
    const std::vector<SmRegion>& smInputs() const { return sm_inputs_; }
    const std::vector<SmRegion>& smOutputs() const { return sm_outputs_; }
};

DiscoveryOptions deepOptions() {
    return {
        DiscoveryOption::VendorId,
        DiscoveryOption::ProductCode,
        DiscoveryOption::RevisionNumber,
        DiscoveryOption::SerialNumber,
        DiscoveryOption::DeviceNames,
        DiscoveryOption::SyncManagers,
        DiscoveryOption::TxPDOs,
        DiscoveryOption::RxPDOs,
        DiscoveryOption::MailboxConfig};
}

} // namespace

struct LogicalBusMaster::Impl {
    struct SlaveNode {
        std::unique_ptr<GenericLogicalTerminal> terminal;
        bool has_process_data = false;
    };
    std::vector<SlaveNode> nodes;
    /* flat staging images — the caller-visible synchronized copy */
    std::vector<uint8_t> out_image;
    std::vector<uint8_t> in_image;
};

LogicalBusMaster::LogicalBusMaster(Master& master)
    : impl_(std::make_unique<Impl>()), master_(master) {}

LogicalBusMaster::~LogicalBusMaster() = default;

bool LogicalBusMaster::configure() {
    if (configured_) return true;
    error_.clear();

    discovered_ = master_.discovery().discover(deepOptions());
    if (discovered_.empty()) {
        error_ = "no slaves discovered";
        return false;
    }

    impl_->nodes.clear();
    windows_.clear();
    total_rx_bytes_ = 0;
    total_tx_bytes_ = 0;

    /* phase 1: per-slave SII/SM/mailbox/PRE-OP + logical PDO registration */
    for (size_t i = 0; i < discovered_.size(); ++i) {
        Impl::SlaveNode node;
        auto t = std::make_unique<GenericLogicalTerminal>(master_, discovered_[i]);
        if (auto r = t->prepare(); !r) {
            error_ = "slave " + std::to_string(i) + " prepare failed";
            return false;
        }
        node.has_process_data =
            !t->outputEntries().empty() || !t->inputEntries().empty();
        node.terminal = std::move(t);
        impl_->nodes.push_back(std::move(node));
    }

    /* phase 2: build the shared logical address map once — every slave
       is covered by the default PDOManager/LAM here. */
    uint16_t count = master_.getDiscoveredSlaveCount();
    if (count < discovered_.size())
        count = static_cast<uint16_t>(discovered_.size());
    auto& lam = master_.logicalAddressManagerForSlave(0);
    if (!lam.buildAddressMap(master_.pdoForSlave(0).slaveConfigs(), count)) {
        error_ = "logical address map build failed";
        return false;
    }

    /* phase 3: per-slave FMMU programming + SAFE-OP */
    for (size_t i = 0; i < impl_->nodes.size(); ++i) {
        auto& node = impl_->nodes[i];
        if (!node.has_process_data) continue;
        if (auto r = node.terminal->mapLogicalAndEnterSafeOp(); !r) {
            error_ = "slave " + std::to_string(i) + " FMMU/SAFE-OP failed (err " +
                     std::to_string(static_cast<int>(r.error())) + ")";
            return false;
        }
    }

    /* phase 4: derive the flat image layout — bus order, each slave's
       regions concatenated in registration order */
    for (size_t i = 0; i < impl_->nodes.size(); ++i) {
        auto& node = impl_->nodes[i];
        const auto& s = discovered_[i];

        SlaveWindow w;
        w.slave_index = static_cast<uint16_t>(i);
        w.vendor   = s.vendor_id.value_or(0);
        w.product  = s.product_code.value_or(0);
        w.revision = s.revision_number.value_or(0);
        w.serial   = s.serial_number.value_or(0);
        w.name     = s.device_name.value_or("");
        w.rx_offset = total_rx_bytes_;
        w.tx_offset = total_tx_bytes_;
        for (const auto& r : node.terminal->smOutputs()) {
            if (r.enabled) w.rx_length += r.length;
        }
        for (const auto& r : node.terminal->smInputs()) {
            if (r.enabled) w.tx_length += r.length;
        }
        total_rx_bytes_ += w.rx_length;
        total_tx_bytes_ += w.tx_length;
        windows_.push_back(std::move(w));
    }
    impl_->out_image.assign(total_rx_bytes_, 0);
    impl_->in_image.assign(total_tx_bytes_, 0);

    configured_ = true;
    TETHER_LOGI(TAG, "bus configured: {} slave(s), {} rx bytes, {} tx bytes, "
                "single logical image", discovered_.size(),
                total_rx_bytes_, total_tx_bytes_);
    return true;
}

bool LogicalBusMaster::start(int timeout_ms) {
    if (!configured_) {
        error_ = "not configured";
        return false;
    }
    /* slaves in SAFE-OP cannot complete the OP transition without live
       PDO traffic on the wire — pump the image cyclically while the
       requests are outstanding, exactly like FleetMaster's bring-up
       exchange thread.  The traffic is all-zeros here: safe outputs. */
    std::atomic<bool> pumping{true};
    std::thread pumpThread([&]() {
        while (pumping.load(std::memory_order_relaxed)) {
            master_.pdoForSlave(0).exchangeAll();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    bool ok = true;
    for (size_t i = 0; i < impl_->nodes.size(); ++i) {
        auto& node = impl_->nodes[i];
        if (auto r = node.terminal->requestOpPublic(timeout_ms); !r) {
            /* couplers without process data still transition cleanly —
               treat their failure as fatal too: a slave stuck in
               PRE-OP+ERROR breaks the ring forwarding guarantee */
            error_ = "slave " + std::to_string(i) + " OP request failed";
            ok = false;
            break;
        }
        windows_[i].operational = true;
    }
    pumping.store(false, std::memory_order_relaxed);
    pumpThread.join();
    if (!ok) return false;
    TETHER_LOGI(TAG, "{} slave(s) in OP", impl_->nodes.size());
    return true;
}

bool LogicalBusMaster::exchange() {
    if (!configured_) return false;

    /* scatter the flat output image into entry storage — entries are
       registered in region order, so region lengths walk the slave's
       window consecutively */
    for (size_t i = 0; i < impl_->nodes.size(); ++i) {
        auto& node = impl_->nodes[i];
        const auto& w = windows_[i];
        if (w.rx_length == 0) continue;
        uint32_t pos = 0;
        size_t ri = 0;
        for (int e : node.terminal->outputEntries()) {
            const auto& sms = node.terminal->smOutputs();
            if (ri >= sms.size()) break;
            const uint16_t len = sms[ri].length;
            uint8_t* dst = master_.pdoForSlave(0).mapping().entryDataMut(
                static_cast<size_t>(e));
            if (dst && pos + len <= w.rx_length)
                memcpy(dst, impl_->out_image.data() + w.rx_offset + pos, len);
            pos += len;
            ++ri;
        }
    }

    auto& pdo = master_.pdoForSlave(0);
    const bool ok = pdo.exchangeAll();

    /* gather the input image from entry storage */
    for (size_t i = 0; i < impl_->nodes.size(); ++i) {
        auto& node = impl_->nodes[i];
        const auto& w = windows_[i];
        if (w.tx_length == 0) continue;
        uint32_t pos = 0;
        size_t ri = 0;
        for (int e : node.terminal->inputEntries()) {
            const auto& sms = node.terminal->smInputs();
            if (ri >= sms.size()) break;
            const uint16_t len = sms[ri].length;
            const uint8_t* src = master_.pdoForSlave(0).mapping().entryData(static_cast<size_t>(e));
            if (src && pos + len <= w.tx_length)
                memcpy(impl_->in_image.data() + w.tx_offset + pos, src, len);
            pos += len;
            ++ri;
        }
    }

    if (ok) cycles_++; else errors_++;
    return ok;
}

std::span<uint8_t> LogicalBusMaster::outputImage() {
    return impl_->out_image;
}
std::span<const uint8_t> LogicalBusMaster::inputImage() const {
    return impl_->in_image;
}

} // namespace EtherCAT
