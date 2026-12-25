/**
 * @file LogicalBusMaster.hpp
 * @brief Generic whole-bus logical-address process image master
 *
 * LogicalBusMaster brings every slave on the bus into OP with the
 * slave's own SII-described process layout mapped into one contiguous
 * logical address space, then exchanges the WHOLE image per cycle with
 * (typically) a single LRW datagram — one frame carries every slave's
 * inputs and outputs, so the process image is inherently consistent:
 * no torn multi-frame state across slaves.
 *
 * Unlike the device-class drivers (MultiOutputTerminal etc.) this master
 * is generic: it does not interpret channels, it transports raw process
 * images.  Interpretation (which byte is which endpoint) is the caller's
 * topology/deploy-map concern.  This makes it the right reusable engine
 * for soft-PLC style scan-aligned I/O pumping:
 *
 *   - The caller owns the pacing: exchange() is synchronous and
     externally driven — once per control iteration, if desired.
 *   - The caller copies between the flat logical image and its own
 *     memory under whatever consistency discipline it needs; the wire
 *     side is already atomic.
 *
 * Usage:
 *   LogicalBusMaster bus(master);
 *   if (!bus.configure())  // scan + SII resolution + logical map + FMMU
 *       ... error in bus.error()
 *   if (!bus.start())      // OP for all slaves
 *       ...
 *   // cyclic, externally paced:
 *   memcpy(bus.outputImage(), src, bus.outputImageSize());
 *   bus.exchange();
 *   memcpy(dst, bus.inputImage(), bus.inputImageSize());
 *
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0
 */

#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "tether/ethercat/SlaveDiscoveryManager.hpp"
#include "tether/ethercat/LogicalAddressManager.hpp"

namespace EtherCAT {

class Master;

class LogicalBusMaster {
public:
    /**One slave's placement in the flat logical process image. */
    struct SlaveWindow {
        uint16_t slave_index = 0;
        uint32_t vendor = 0, product = 0, revision = 0, serial = 0;
        std::string name;
        /* offsets are relative to the start of the flat output / input
           images returned by outputImage() / inputImage() */
        uint32_t rx_offset = 0, rx_length = 0;   /**< outputs (master→slave) */
        uint32_t tx_offset = 0, tx_length = 0;   /**< inputs  (slave→master) */
        bool operational = false;
    };

    explicit LogicalBusMaster(Master& master);
    ~LogicalBusMaster();

    LogicalBusMaster(const LogicalBusMaster&) = delete;
    LogicalBusMaster& operator=(const LogicalBusMaster&) = delete;

    /**
     * @brief Scan the bus deeply (SII identity, sync managers, PDOs),
     *        register every process-data region in logical mode, build
     *        the shared logical address map and program the FMMUs.
     *        Leaves slaves in SAFE-OP.  Idempotent-guarded: a second
     *        call after success is a no-op returning true.
     * @return true on success; error() has details otherwise.
     */
    bool configure();

    /**
     * @brief Request OP on every slave and wait for confirmation.
     *        Slaves without process data (couplers) are taken to OP as
     *        well — they forward frames in any state, but a consistent
     *        fleet-wide OP is what tooling expects.
     * @param timeout_ms per-slave OP confirmation budget
     */
    bool start(int timeout_ms = 4000);

    /**
     * @brief One whole-image exchange — externally paced.
     *
     * Copies the staged output image into the LRW write portion, emits
     * the exchange, and refreshes the input image from the response.
     * For images fitting one frame (the common case) this is a single
     * LRW datagram round-trip; larger images use contiguous slices.
     * @return true when the exchange succeeded (WKC-validated).
     */
    bool exchange();

    /**Flat output image (master→slave), concatenated in bus order. */
    std::span<uint8_t> outputImage();
    /**Flat input image (slave→master), concatenated in bus order. */
    std::span<const uint8_t> inputImage() const;
    uint32_t outputImageSize() const { return total_rx_bytes_; }
    uint32_t inputImageSize() const { return total_tx_bytes_; }

    /**Per-slave windows — bus order, process-data slaves only. */
    const std::vector<SlaveWindow>& slaves() const { return windows_; }
    /**All discovered slaves (including couplers), for topology surfacing. */
    const std::vector<DiscoveredSlave>& discovered() const { return discovered_; }

    /**Failure detail from the last configure()/start() call. */
    const std::string& error() const { return error_; }

    /**Exchange statistics. */
    uint64_t exchangeCycles() const { return cycles_; }
    uint64_t exchangeErrors() const { return errors_; }

    /**
     * @brief Exchange-health counters from the shared logical address
     *        manager — stall events, drained wire backlog, response
     *        timeouts, WKC errors and RTT samples.  Externally paced
     *        callers poll this for health surfacing; it is NOT a
     *        per-cycle snapshot contract (fields may tear under
     *        concurrent exchange).
     */
    LogicalAddressManager::Stats exchangeStats();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    Master& master_;

    std::vector<DiscoveredSlave> discovered_;
    std::vector<SlaveWindow> windows_;
    std::string error_;
    uint32_t total_rx_bytes_ = 0;
    uint32_t total_tx_bytes_ = 0;
    uint64_t cycles_ = 0;
    uint64_t errors_ = 0;
    bool configured_ = false;
};

} // namespace EtherCAT
