#pragma once

/**
 * @file Master.hpp
 * @brief EtherCAT Master — class-based API for multi-instance support
 *
 * @details
 * Master encapsulates all state required to run an independent
 * EtherCAT master instance.  Multiple masters can coexist in the same
 * process, each driving a separate Ethernet interface.
 *
 * ## Quick start
 * @code
 *   EtherCAT::Master master;
 *   master.start(networkIface, srcMac);
 *
 *   // Wait for slaves
 *   while (master.getDiscoveredSlaveCount() == 0) { }
 *
 *   // Use sub-managers
 *   master.pdo().init();
 *   master.dc().init(dcConfig);
 *   master.dc().start();
 * @endcode
 */

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <array>
#include <vector>
#include <unordered_map>
#include <unordered_set>

#include "logging/DeduplicatingLogger.hpp"

#include "tether/ethercat/DebugFlags.hpp"
#include "tether/ethercat/DebugGate.hpp"
#include "tether/ethercat/CyclicChannel.hpp"
#include "tether/ethercat/CyclicExecutive.hpp"
#include "tether/ethercat/AsyncCyclicLoop.hpp"
#include "tether/ethercat/ProcessImage.hpp"
#include "tether/ethercat/EtherCATTransport.hpp"
#include "tether/ethercat/SlaveIdentity.hpp"
#include "tether/ethercat/EtherCATConfig.hpp"
#include "tether/ethercat/SlaveAddress.hpp"
#include "tether/ethercat/MasterConfig.hpp"
#include "tether/ethercat/MasterBatch.hpp"
#if TETHER_ENABLE_SII
#include "tether/sii/SIIManager.hpp"
#endif
#include "tether/ethercat/SlaveDiscoveryManager.hpp"
#include "tether/ethercat/DC.hpp"
#include "tether/ethercat/Types.hpp"
#include "tether/ethercat/CyclicHealth.hpp"
#include "tether/ethercat/TransactionRouter.hpp"
#include "tether/ethercat/ESIFile.hpp"
#include "tether/platform/MessageQueue.hpp"
#include "tether/platform/EspCompat.hpp"
#include "tether/platform/PiMutex.hpp"

namespace EtherCAT {

class SlaveDiscoveryManager;  // forward declaration (see SlaveDiscoveryManager.hpp)


// Forward declarations for sub-managers
class IPDOTransport;
class PDOManager;
class LogicalAddressManager;
class DCManager;
class FoEManager;
class VoEManager;
class EoEManager;
class FaultDetector;
class IFaultTransport;
class SlaveStatusPoller;
class SlaveSupervisor;
class WatchdogController;
class MailboxRecovery;
class Slave;
class NonExistingSlave;

namespace SII {
    class SIIReader;
}

// Forward declarations for CoE/SDO namespace
namespace SDO {
    class ISDOTransport;
}
namespace CoE {
    class CoEManager;
}
namespace Raw {
    class CoeSDOChannel;
}

class IMotionControlLoop;
class CyclicDatapath;
class SlaveRegistry;
class ProxyForwarder;

class Master;

/**
 * Factory for the private Master::MasterSDOTransport adapter
 * (defined in src/ethercat/raw/MasterTransports.cpp).  Friended below so
 * it can name the private nested class.
 * @param master Master whose raw SDO path the adapter forwards to.
 * @return Transport usable with CoE::CoEManager / profile objects.
 */
std::unique_ptr<SDO::ISDOTransport> makeMasterSDOTransport(Master& master);

// ============================================================================
// Master
// ============================================================================

/**
 * @brief Owns all state for one EtherCAT master instance.
 *
 * Each instance manages its own network interface, packet routing,
 * slave discovery, and sub-manager objects (PDO, SDO, DC, …).
 * The class is **non-copyable** and non-movable: hold it by pointer or
 * as a stable member so the cyclic loop's captured `this` stays valid.
 *
 * ## Typical bring-up sequence
 *
 * @code
 *   EtherCAT::MasterConfig cfg;
 *   cfg.ifname = "eth0";
 *   EtherCAT::Master master(cfg);
 *
 *   master.start(iface, src_mac);              // 1. open the wire
 *   auto slaves = master.discovery().discover(); // 2. enumerate
 *   master.autoConfigureMailbox(0);            // 3. mailbox for SDO
 *   master.configureProcessDataSyncManagersFromSii(1); // 4. SM2/SM3
 *   master.pdo().addEntry(...);                // 5. map PDOs (SDO writes)
 *   master.startCyclicLoop();                  // 6. cyclic exchange
 *   master.requestSlaveApplicationLayerState(1, 0x08); // 7. OP
 * @endcode
 *
 * ## Choosing a loop model
 *
 * - `startCyclicLoop()` — free-running exchange at the configured cycle
 *   time; use for servo drives and anything with a fixed control period.
 * - `startAsyncLoop()` — send-on-change; use for I/O that only needs
 *   updates when the application writes new outputs.  The two models are
 *   mutually exclusive; starting one stops the other.
 *
 * ## Error handling
 *
 * Almost every method returns `bool`/`Error`; on failure inspect
 * `lastWkc()` (0 = slave did not answer) and `lastCoeSdoAbortCode()`
 * (definitive slave rejection vs. transport error).  Cyclic exchange
 * health is exposed through `cyclicHealth()`.
 */
class Master {
public:
    // Config / loop-option types now live in MasterConfig.hpp; the batch
    // transaction handle in MasterBatch.hpp.  Re-exported here so the old
    // nested names (Master::Config, Master::CyclicLoopConfig, …) still work.
    using Config                    = ::EtherCAT::MasterConfig;
    using RealtimeMotionLoopConfig  = ::EtherCAT::RealtimeMotionLoopConfig;
    using PollingMotionLoopConfig   = ::EtherCAT::PollingMotionLoopConfig;
    using CpuIsolationConfig        = ::EtherCAT::CpuIsolationConfig;
    using MemoryLockConfig          = ::EtherCAT::MemoryLockConfig;
    using ExchangePlacement         = ::EtherCAT::ExchangePlacement;
    using CyclicLoopConfig          = ::EtherCAT::CyclicLoopConfig;
    using AsyncLoopConfig           = ::EtherCAT::AsyncLoopConfig;
    using BatchTransaction          = ::EtherCAT::BatchTransaction;

    /** Enable or disable the mailbox fallback at runtime.
     *  @param enabled true to let the master fall back to conservative
     *         mailbox defaults when SII probing fails. */
    void setEnableMailboxFallback(bool enabled) { config_.enable_mailbox_fallback = enabled; }
    bool isMailboxFallbackEnabled() const { return config_.enable_mailbox_fallback; }

    /**
     * @brief Configure EtherCAT-over-UDP encapsulation (ETG.1000.3).
     *
     * Safe to call before start() — the transport reads the live config
     * through a pointer captured at construction.  No-op when built with
     * TETHER_ENABLE_UDP_ENCAPSULATION=0; verify with
     * isUdpEncapsulationEnabled().
     *
     * @param cfg UDP encapsulation settings (peer address, ports, VLAN).
     */
    void setUdpEncapsulation(const UdpEncapsulationConfig& cfg) {
#if TETHER_ENABLE_UDP_ENCAPSULATION
        config_.udp_encapsulation = cfg;
#else
        (void)cfg;
#endif
    }

    /** Override the PRE_OP retry timing (useful for tests that emulate slaves).
     *  @param max_attempts Outer retry rounds before the transition fails.
     *  @param inner_tries Register polls per round.
     *  @param inner_sleep_ms Delay between inner polls [ms].
     *  @param backoff_ms Delay between outer rounds [ms]. */
    void setPreopRetryConfig(uint16_t max_attempts, uint16_t inner_tries,
                             uint16_t inner_sleep_ms, uint16_t backoff_ms) {
        config_.preop_max_attempts   = max_attempts;
        config_.preop_inner_tries    = inner_tries;
        config_.preop_inner_sleep_ms = inner_sleep_ms;
        config_.preop_backoff_ms     = backoff_ms;
    }

    /** Override the BRD scan wall-clock budget for discoverSlaves()
     *  [ms].  Present slaves answer within milliseconds; this only
     *  bounds how long a dead link is probed.  Default 2000 — raise
     *  for slow-booting chains after power-on.
     *  @param ms scan budget in milliseconds (0 = single attempt) */
    void setDiscoveryTimeoutMs(uint32_t ms) {
        config_.discovery_timeout_ms = ms;
    }

    /** @return true if EtherCAT-over-UDP encapsulation is enabled. */
#if TETHER_ENABLE_UDP_ENCAPSULATION
    bool isUdpEncapsulationEnabled() const { return config_.udp_encapsulation.enabled; }
#else
    bool isUdpEncapsulationEnabled() const { return false; }
#endif

    /**
     * @brief Tell the cyclic datapath which wire encapsulation is active.
     *
     * Call before start()/startCyclicLoop() — CyclicDatapath::setup()
     * reads it once: `tx_vlan` is baked into the per-index header
     * templates (tagged cyclic sends go straight to the channel socket,
     * no router pass) and the VID range is composed into the socket
     * demux filters together with the fastpath-idx clause.
     *
     * @param encap Encapsulation description (VLAN tag, router stub, ...).
     */
    void setWireEncap(const EtherCAT::WireEncap& encap) {
        config_.wire_encap = encap;
    }
    const EtherCAT::WireEncap& wireEncap() const { return config_.wire_encap; }

    /**
     * @brief Hand the wire socket's raw fd to the cyclic datapath.
     *
     * Needed under VLAN encapsulation where iface_ is the router stub
     * without a native handle; on the direct path iface_.native_handle
     * is used instead and this may stay -1.  Call before startCyclicLoop().
     *
     * @param fd File descriptor of the socket carrying EtherCAT frames.
     */
    void setWireFd(int fd) { config_.wire_fd = fd; }

    // ---- External-source PDO forwarding (EtherCAT proxy) -------------------

    using ProxyForwardConfig = ::EtherCAT::ProxyForwardConfig;
    using ProxyForwardStats  = ::EtherCAT::ProxyForwardStats;

    /**
     * @brief Configure the external-source PDO forwarding path at runtime.
     *
     * When enabled, the datagram-index band
     * `[idx_base, idx_base+idx_count-1]` is reserved for a foreign EtherCAT
     * master reachable over `ifname`: packet sockets on the proxy
     * interface and the bus interface forward in-band PDO frames in both
     * directions, EtherCAT frames outside the band are ignored and
     * reported as errors, and the master's own index allocator plus the
     * wire-socket BPF stay disjoint from the band.  An optional
     * `ProxyPdoFilter` on the config further whitelists which logical
     * addresses the injected datagrams may read/write and which values
     * writes may carry — unset, only the PDO-command/index checks apply.
     *
     * Safe to call while running — the forwarder (re)starts and the wire
     * socket's BPF is rewritten in place.  Disabled (the default) nothing
     * changes: no sockets, no thread, identical frame handling.
     *
     * Requires a direct-EtherCAT AF_PACKET wire (not the UDP-encapsulated
     * or stub-interface paths).  The band must lie entirely below the
     * cyclic fastpath band (0x9C) and leave async indexes for the master.
     *
     * @param cfg Proxy configuration; cfg.enabled=false disables.
     * @return true when the configuration was accepted.
     */
    bool setProxyForwarding(const ProxyForwardConfig& cfg);
    /**Disable the proxy path (equivalent to setProxyForwarding({})). */
    void clearProxyForwarding() { setProxyForwarding(ProxyForwardConfig{}); }
    /**True while a forwarder is actively pumping frames. */
    bool isProxyForwardingEnabled() const;
    /**The configured (requested) proxy settings — enabled may be true
     * even when the forwarder failed to start; check
     * isProxyForwardingEnabled() for the live state. */
    ProxyForwardConfig proxyForwardingConfig() const {
        std::lock_guard<std::mutex> lk(proxy_mtx_);
        return config_.proxy;
    }
    /**Forwarder counters — all zero while disabled/not running. */
    ProxyForwardStats proxyForwardingStats() const;

    /**
     * @brief Generate the proxy access whitelist from the configured PDO
     *        map — one window per PDO region of every slave covered by
     *        the default and group LogicalAddressManagers.
     *
     * Called automatically at forwarder start when
     * ProxyForwardConfig::filter is unset; exposed so applications can
     * inspect the generated windows, amend them (extra rules, value
     * constraints), and hand the result back via `cfg.filter`.
     *
     * The result snapshots the map at call time — slaves (re)configured
     * afterwards require a proxy re-enable to regenerate.
     *
     * @param sel Which PDOs to include — empty selection covers all.
     */
    ProxyPdoFilter buildProxyPdoFilter(const ProxyPdoSelection& sel = {});

    /** Set a callback invoked when the master attempts the mailbox fallback for a slave.
     *  @param cb Called with the slave address whose mailbox fell back to defaults. */
    void setMailboxFallbackCallback(std::function<void(uint16_t)> cb) { mailbox_fallback_cb_ = std::move(cb); }

    /** Test helper: force conservative mailbox defaults for a slave (returns true if applied)
     *  @param slave_address Address of the slave to configure.
     *  @return true when the defaults were applied. */
    bool forceMailboxDefaults(SlaveAddress slave_address);

    /**
     * @brief Set an explicit mailbox override for a slave using values from XML/ESI.
     *
     * These values will be applied during discovery *instead* of attempting to
     * read the mailbox configuration from the device EEPROM. This is useful
     * when you want to enforce vendor-supplied ESI values without reading SII.
     *
     * @param slave_address Address of the slave to override.
     * @param wr_addr Mailbox write (master→slave) register address.
     * @param wr_len Mailbox write buffer length in bytes.
     * @param rd_addr Mailbox read (slave→master) register address.
     * @param rd_len Mailbox read buffer length in bytes.
     * @param proto Mailbox protocol (0 = AoE, 1 = EoE, 2 = CoE, ...).
     */
    void setMailboxOverride(SlaveAddress slave_address, uint16_t wr_addr, uint16_t wr_len,
                             uint16_t rd_addr, uint16_t rd_len, uint16_t proto);

    Master();
    explicit Master(const Config& config);
    ~Master();

    Master(const Master&)            = delete;
    Master& operator=(const Master&) = delete;
    Master(Master&&)                 = delete;
    Master& operator=(Master&&)      = delete;

    // ---- Lifecycle ---------------------------------------------------------

    /** Start master task using hardware-independent NetworkInterface.
     *  @param iface Wire interface (send/receive hooks) to use.
     *  @param src_mac 6-byte source MAC address for outgoing frames.
     *  @note Calling start() while the master is already running is a
     *        no-op (a warning is logged); call stop() first to restart. */
    void start(const NetworkInterface& iface, const uint8_t src_mac[6]);

    /** Stop the master task and shut down all sub-systems. */
    void stop();

    /** @return true while the master task is running. */
    bool isRunning() const;

    /** Request immediate cancellation of all blocking operations. */
    void requestCancel();

    /** @return true if cancellation has been requested. */
    bool isCancelRequested() const;

    /** Clear the cancellation flag (useful for re-starting). */
    void clearCancel();

    using MotionControlCallback = std::function<bool(double dt_seconds)>;



    void setMotionControlCallback(MotionControlCallback callback);
    bool startRealtimeMotionControlLoop();
    bool startRealtimeMotionControlLoop(const RealtimeMotionLoopConfig& config);
    bool startPollingMotionControlLoop();
    bool startPollingMotionControlLoop(const PollingMotionLoopConfig& config);
    void stopMotionControlLoop();
    bool isMotionControlLoopRunning() const;

    // ---- Queue-mode RT loop (Mode 2) ---------------------------------------
    // Starts an internal RT loop that calls pdo.queueCycle() each cycle.
    // Requires PDOManager to be configured in Queue mode.
    bool startQueueModeLoop();
    bool startQueueModeLoop(const RealtimeMotionLoopConfig& config);
    void stopQueueModeLoop();
    bool isQueueModeLoopRunning() const;

    // ---- Cyclic executive (deadline-driven fast loop) ---------------------
    //
    // Single cyclic thread that sleeps directly on an absolute deadline
    // (clock_nanosleep TIMER_ABSTIME on Linux — no timer-thread -> event ->
    // worker hop) and drives the phase pipeline:
    //   [inline DC] -> PreExchange -> LRW exchange -> PostExchange -> Motion
    //
    // Uses the reserved-index cyclic fast path for the PDO exchange when the
    // transport supports it (responses deposited into fixed slots — no
    // TransactionRouter round-trip).
    /**Which CPUs to claim for the RT threads (opt-in runtime isolation). */

    /**
     * Granular memory locking — each flag is an independent opt-out.
     * Locking is best-effort: failures are logged, never fatal.
     */

    /**
     * Where in the phase pipeline the exchange's collect half runs when
     * split_exchange is set.  Atomic keeps send+collect in one step.
     */


    /**
     * @brief RAII handle for a running cyclic loop.
     *
     * Returned by startCyclicLoopScoped(): engaged when the loop started,
     * empty on failure.  The destructor calls stopCyclicLoop() — the loop
     * cannot be left running by an early return or exception.  Move-only.
     */
    class CyclicLoopGuard {
    public:
        CyclicLoopGuard() = default;
        ~CyclicLoopGuard() { stop(); }
        CyclicLoopGuard(const CyclicLoopGuard&) = delete;
        CyclicLoopGuard& operator=(const CyclicLoopGuard&) = delete;
        CyclicLoopGuard(CyclicLoopGuard&& o) noexcept
            : master_(o.master_) { o.master_ = nullptr; }
        CyclicLoopGuard& operator=(CyclicLoopGuard&& o) noexcept {
            if (this != &o) {
                stop();
                master_ = o.master_;
                o.master_ = nullptr;
            }
            return *this;
        }
        /**true while the guard owns a running loop. */
        explicit operator bool() const { return master_ != nullptr; }
        /**Stop early; safe to call explicitly (destructor then no-ops). */
        void stop() {
            if (master_) { master_->stopCyclicLoop(); master_ = nullptr; }
        }
    private:
        friend class Master;
        explicit CyclicLoopGuard(Master* m) : master_(m) {}
        Master* master_ = nullptr;
    };

    /**
     * @brief Async RT loop — send-on-change for externally-clocked RxPDO
     *        producers.
     *
     * Unlike the cyclic loop there is no free-running exchange deadline:
     * the producer calls processImage().commitOutputs() then
     * triggerSend(), and the loop wires that edge to cyclicSend().  TxPDO
     * collection is either per-send (CollectMode::OnSend) or on its own
     * tick (CollectMode::Periodic).  Mutually exclusive with the cyclic
     * loop — starting one stops the other.
     */

    /**
     * Process image — valid once the cyclic loop is running with an
     * image_mode other than Buffered.  Safe to cache the reference;
     * epoch() changes on re-configuration.
     * @return Mutable process image shared with the cyclic loop.
     */
    ProcessImage&       processImage();
    const ProcessImage& processImage() const;
    bool startCyclicLoop() { return startCyclicLoop(CyclicLoopConfig{}); }
    bool startCyclicLoop(const CyclicLoopConfig& config);
    /**
     * @brief RAII variant — returns an engaged CyclicLoopGuard on success
     *        (loop stops when it goes out of scope), empty guard on failure.
     * @param config Cycle time, image mode and exchange placement.
     * @return Engaged guard while the loop runs; empty guard on failure.
     */
    [[nodiscard]] CyclicLoopGuard startCyclicLoopScoped(
        const CyclicLoopConfig& config) {
        return startCyclicLoop(config) ? CyclicLoopGuard(this)
                                       : CyclicLoopGuard{};
    }
    void stopCyclicLoop();
    bool isCyclicLoopRunning() const;
    CyclicExecutive::Stats getCyclicLoopStats() const;

    /**
     * @brief Protocol-level cyclic health snapshot.
     *
     * One authoritative view of whether cyclic traffic is actually making
     * it around the bus — deliberately NOT derived from kernel packet-drop
     * counters, which cannot distinguish intentional BPF filtering or
     * correctly discarded stray replies from real wire loss:
     *
     *   - wire_loss      — datagrams that did not return before their
     *                      cycle deadline (packet didn't circulate)
     *   - wkc_errors     — replies that returned with a bad working
     *                      counter (slave dropped out of OP, FMMU hole)
     *   - rx_bank_drops  — frames that PASSED the socket filter but found
     *                      no free receive bank (real local exhaustion)
     *   - unrouted_datagrams / rx_queue_overflow — stray replies with no
     *                      waiter, correctly discarded: informational,
     *                      never a fault by themselves
     *
     * image_slices[] carries per-slice expected-vs-last WKC and the last
     * collect outcome; pdo_slice_health does the same for user-defined
     * PDO slices.
     */
    using CyclicHealth = ::EtherCAT::CyclicHealth;
    CyclicHealth cyclicHealth() const;

    /**
     * @brief Shared realtime latency histogram pair (opt-in).
     *
     * Two log2-scaled nanosecond histograms instrumenting the cyclic fast
     * path:
     *   - tx_thread_jitter — cyclic-thread wake lateness per cycle
     *     (woke − deadline), the dominant component of TX timing jitter;
     *   - tx_to_rx_delay — same-packet send→kernel-RX-stamp round trip of
     *     each in-generation cyclic LRW datagram.  EtherCAT slaves forward
     *     frames in hardware, so this is an imperfect but useful proxy for
     *     host kernel TX + NIC + RX-path latency (it includes neither the
     *     RX thread's scheduling latency past the kernel stamp nor the
     *     slave processing time, which is sub-µs per slave).
     *
     * Recording is enabled via rtHistograms().setEnabled(true) — when
     * disabled the instrumented sites cost one atomic load each.  Export
     * with rtHistograms().writeCsv(path) and visualize with
     * tools/plot_rt_histograms.py.
     */
    Tether::Utils::RtHistogramPair& rtHistograms() { return rt_histograms_; }
    const Tether::Utils::RtHistogramPair& rtHistograms() const {
        return rt_histograms_;
    }

    /**
     * @brief Quiesce the wire exchange for mid-loop mapping mutation.
     *
     * Slave recovery re-registers PDO entries while a cyclic or async
     * loop iterates the mapping.  This suspends the exchange/collect
     * tasks and blocks until the loop thread has passed a quiesce point
     * (no send or collect in flight), or the timeout elapses.  Returns
     * true when the exchange is safely suspended — or immediately when
     * no loop is running.  On timeout the suspension is released and
     * false is returned (the caller may still proceed — the mapping
     * epoch guard degrades a collision to a skipped cycle).
     *
     * NOT reentrant — every suspend must be paired with exactly one
     * resumeCyclicExchange().  Suspension does not survive a loop
     * restart (start clears the flag).
     *
     * @param timeout_us Maximum time to wait for the loop thread to reach a
     *        quiesce point [us].
     * @return true when the exchange is suspended (or no loop is running).
     */
    bool suspendCyclicExchange(uint32_t timeout_us = 20'000);
    void resumeCyclicExchange();
    /**
     * True while the exchange is suspended by suspendCyclicExchange().
     * @return true between a successful suspend and its resume.
     */
    bool cyclicExchangeSuspended() const;

    /**
     * Async send-on-change loop — see AsyncLoopConfig.  Explicitly
     * separate from startCyclicLoop: the user chooses the loop model.
     * @return true when the async loop started.
     */
    bool startAsyncLoop() { return startAsyncLoop(AsyncLoopConfig{}); }
    bool startAsyncLoop(const AsyncLoopConfig& config);
    void stopAsyncLoop();
    bool isAsyncLoopRunning() const;
    AsyncCyclicLoop::Stats getAsyncLoopStats() const;

    // ---- Frame handling ----------------------------------------------------

    /** Route a received Ethernet frame to the internal parser.
     *  @param frame Raw Ethernet frame bytes.
     *  @param length Frame length in bytes. */
    void handleRxFrame(const uint8_t* frame, size_t length);

    /**
     * @brief Drain up to @p max_frames already-received wire frames through
     *        normal datagram routing (post-stall recovery).
     *
     * Uses the interface's direct-receive path (`iface_.receive`); returns
     * 0 when no receive hook is wired (e.g. VLAN-routed encapsulation).
     * Intended to flush the kernel socket backlog after a host stall so a
     * stale echo cannot satisfy a new request on a reused datagram index.
     *
     * Linux fast path: when `iface_.native_handle` is a socket fd,
     * `recvmmsg()` dequeues a whole batch per syscall instead of one
     * frame per recv — a stall backlog of hundreds of frames empties
     * without paying a syscall each on the cyclic thread.
     *
     * @param max_frames Upper bound on frames drained in one call.
     * @return Number of frames actually drained (0 when no hook is wired).
     */
    int drainWire(int max_frames);

    /**
     * @brief Human-readable diagnosis of the TX path for send-failure
     *        escalation: link/carrier state, pending socket error and
     *        NIC drop counters around the TX socket.
     *
     * Called by the LAM's non-RT diagnostic worker — safe to sleep,
     * perform ioctls and read sysfs.  Empty string = no diagnosis
     * available (non-Linux, or no resolvable TX fd).
     *
     * @return Multi-line diagnosis text; empty when unavailable.
     */
    std::string txFailureDiagnostics();

    /**
     * @return errno of the most recent failed TX send attempt (0 = none so far).
     * The kernel's own verdict: ENOBUFS = TX ring wedged / carrier lost,
     * ENETDOWN = interface down, ENODEV = interface gone.
     */
    int lastTxErrno() const {
        return last_tx_errno_.load(std::memory_order_relaxed);
    }

    /**
     * @return true while transmission is paused because the non-RT link
     * monitor positively detects the wire carrier as down.
     *
     * RT-safe: one cached atomic load.  The monitor thread performs the
     * ioctl/sysfs probing; unknown/indeterminate link state never pauses,
     * and a paused master resumes only on a positive link-up reading.
     */
    bool wireTxPaused() const {
        return wire_tx_paused_.load(std::memory_order_relaxed);
    }

    /**
     * @brief Drop every pending TransactionRouter response waiter.
     *
     * Post-stall cleanup: waiters wake into their timeout path and late
     * echoes become unrouted strays instead of mis-satisfying new requests.
     */
    void purgePendingResponses();

    // ---- Discovery ---------------------------------------------------------

    /**
     * @brief Access the slave discovery manager.
     *
     * The manager is owned by the master and created lazily on first access.
     * It provides synchronous and asynchronous discovery of slaves on the
     * bus, with selectable options for what information to read per slave.
     *
     * @code
     *   // Discover everything (blocking)
     *   auto slaves = master.discovery().discover();
     *
     *   // Discover only vendor and product IDs
     *   auto slaves = master.discovery().discover({
     *       DiscoveryOption::VendorId, DiscoveryOption::ProductCode});
     *
     *   // Discover one slave
     *   auto slave = master.discovery().discoverOne(3);
     *
     *   // Async discovery
     *   auto future = master.discovery().discoverAsync();
     *   auto slaves = future.get();
     * @endcode
     *
     * @return Reference to the master's SlaveDiscoveryManager
     */
    SlaveDiscoveryManager& discovery();

    /** @brief Number of slaves discovered by the last BRD scan.
     *  @return Slave count recorded by discovery(). */
    uint16_t getDiscoveredSlaveCount() const;

    /**
     * @brief Fast BRD scan returning the number of slaves on the bus.
     *
     * This only sends a broadcast-read AL_STATUS datagram and counts the
     * working counter.  It does not read any slave attributes (vendor/product
     * ID, SII, etc.) and does not create Slave objects, so it is much faster
     * than discovery().discover() or discoverSlaves().
     *
     * @return Number of slaves answering the BRD scan.
     */
    uint16_t discoverSlaveCount();

    /** @brief Quick check: at least one slave is present on the bus.
     *  @return true when a BRD scan counts >= 1 slave. */
    bool hasAnySlaves();

    /** @brief Quick check: at least @p n slaves are present on the bus.
     *  @param n Minimum expected slave count.
     *  @return true when at least @p n slaves answer. */
    bool hasAtLeastNSlaves(uint16_t n);

    /** @brief Quick check: exactly @p n slaves are present on the bus.
     *  @param n Expected slave count.
     *  @return true when exactly @p n slaves answer. */
    bool hasExactlyNSlaves(uint16_t n);

    // ---- Slave access -------------------------------------------------------

    /**
     * @brief Access a slave by index.
     *
     * Returns a reference to the Slave at the given bus position.
     * If `slave_index >= getDiscoveredSlaveCount()`, returns a reference to
     * a NonExistingSlave sentinel that logs CRITICAL errors on every call.
     *
     * @param slave_index  Zero-based slave position on the bus
     * @return Reference to the slave (or NonExistingSlave if out of range)
     *
     * @code
     *   master.slave(0).configureMailbox();
     *   master.slave(0).transitionToPreOp();
     *   master.slave(0).transitionTo(SlaveState::SAFE_OP);
     * @endcode
     */
    Slave& slave(uint16_t slave_index);

    // ---- Slave names --------------------------------------------------------

    /**
     * @brief Assign a human-readable name to a slave.
     *
     * The name is used in log messages instead of the bare index.
     * If the index is out of range, a warning is logged and the call is ignored.
     *
     * @param idx   Slave index (0-based)
     * @param name  Human-readable name (e.g. "X-Axis", "Extruder-1")
     */
    void setSlaveName(uint16_t idx, std::string name);

    /**
     * @brief Get the human-readable name assigned to a slave.
     * @param idx Slave index (0-based).
     * @return The name, or an empty string_view if no name is set.
     */
    std::string_view slaveName(uint16_t idx) const;

    /**
     * @brief Build a log prefix for a slave.
     *
     * Returns "Slave <name> (#<index>)" if a name is set,
     * or "Slave <index>" if no name is set.
     *
     * @param idx Slave index (0-based).
     * @return Prefix string for log lines about that slave.
     */
    std::string slaveLogPrefix(uint16_t idx) const;

    /**
     * @brief Initialise the slave vector after discovery.
     *
     * Called automatically when the master discovers slaves.  Can also be
     * called manually for testing.
     *
     * @param count  Number of slaves on the bus
     */
    void initSlaves(uint16_t count);

    // ---- SII EEPROM access -------------------------------------------------

#if TETHER_ENABLE_SII
    /**
     * @brief Access the per-slave SII manager for a discovered slave.
     *
     * The SII manager is created during `initSlaves()` and is owned by the
     * `Slave` object. Accessing it before discovery is safe: it returns a
     * manager that will fail reads until the slave has been discovered.
     *
     * @code
     *   #if TETHER_ENABLE_SII
     *   uint16_t vendor = 0;
     *   if (master.slave(0).sii().readWord(0x0008, vendor)) { ... }
     *   #endif
     * @endcode
     * @param slave_index  Discovered slave index.
     * @return the slave's SII manager.
     */
    SII::SIIManager& sii(uint16_t slave_index);

    /**
     * @brief Default timeout (ms) used for per-slave SII bus reads.
     * @return timeout in milliseconds.
     */
    uint32_t siiTimeoutMs() const { return sii_timeout_ms_; }

    /**
     * @brief Set the default timeout for per-slave SII bus reads.
     * @param timeout_ms  New timeout in milliseconds.
     */
    void setSiiTimeoutMs(uint32_t timeout_ms) { sii_timeout_ms_ = timeout_ms; }
#endif

    // ---- AL state management -----------------------------------------------

    bool requestSlaveApplicationLayerState(SlaveAddress slave_address, uint8_t state_code);
    bool readSlaveApplicationLayerState(SlaveAddress slave_address, uint8_t& state_code);
    bool transitionSlaveToPreOperational(SlaveAddress slave_address);

    /**
     * @brief Configure SM2/SM3 (process data SMs) from SII EEPROM data
     * 
     * Reads the Sync Manager category from the slave's SII EEPROM and
     * populates g_slave_configs[slave_index].sm[2] and sm[3] with the
     * correct physical addresses, control bytes, and types. Then writes
     * them to the slave's SM registers.
     * 
     * This MUST be called after PDO mapping (SDO writes) and before
     * requesting SAFE_OP, because the slave validates SM2/SM3 configuration
     * during the PRE_OP → SAFE_OP transition.
     * 
     * @param slave_address Address of the slave to configure
     * @return true if SM2/SM3 were configured and written successfully
     */
    bool configureProcessDataSyncManagersFromSii(SlaveAddress slave_address);

    /**
     * @brief Configure SM2/SM3 (process data SMs) from an ESI file
     *
     * Same as configureProcessDataSyncManagersFromSii() but reads
     * sync-manager settings from the ESI XML file instead of SII EEPROM.
     * The slave's SII identity is used to match the correct device entry
     * in the ESI file; if no match is found, the first device is used.
     *
     * @param esi           ESI file with parsed device info
     * @param slave_address Slave address
     * @return true if SM2/SM3 were configured and written successfully
     */
    bool configureProcessDataSyncManagersFromESI(const ESIFile& esi, SlaveAddress slave_address);

    // ---- Transport primitives ----------------------------------------------

    bool sendRawFrame(const void* buf, size_t len);

    bool sendDatagram(Command cmd, uint8_t idx,
                      SlaveAddress slave_address, RegisterAddress register_address,
                      const void* data, uint16_t datalen,
                      bool roundtrip);

    bool sendSingleDatagram(Command cmd, uint8_t idx,
                            uint16_t adp, uint16_t ado,
                            const void* data, uint16_t datalen,
                            bool roundtrip);

    /**
     * Pack multiple datagrams into one or more Ethernet frames and send immediately.
     * Auto-splits across frames if total exceeds 1514 bytes.
     * @param specs Array of datagram specifications
     * @param count Number of specs
     * @return Number of frames sent, or 0 on failure
     */
    size_t sendMultiDatagram(const MultiDatagramSpec* specs, size_t count);

    bool writeRegister(SlaveAddress slave_address, RegisterAddress register_address,
                       const void* data, uint16_t len,
                       unsigned int timeout_ms = 200);

    bool writeRegister(SlaveAddress slave_address, uint16_t register_address,
                       const void* data, uint16_t len,
                       unsigned int timeout_ms = 200) {
        return writeRegister(slave_address, RegisterAddress(register_address), data, len, timeout_ms);
    }

    bool writeRegister(SlaveAddress slave_address, RegisterAddress register_address,
                       uint16_t value);

    bool writeRegister(SlaveAddress slave_address, uint16_t register_address,
                       uint16_t value) {
        return writeRegister(slave_address, RegisterAddress(register_address), value);
    }

    template<typename T>
    bool writeRegister(SlaveAddress slave_address, RegisterAddress register_address,
                       const T& value, unsigned int timeout_ms = 200) {
        static_assert(std::is_trivially_copyable_v<T>, "Register writes require trivially copyable types");
        return writeRegister(slave_address, register_address, &value, static_cast<uint16_t>(sizeof(T)), timeout_ms);
    }

    template<typename T>
    bool writeRegister(SlaveAddress slave_address, uint16_t register_address,
                       const T& value, unsigned int timeout_ms = 200) {
        return writeRegister(slave_address, RegisterAddress(register_address), value, timeout_ms);
    }

    bool readRegister(SlaveAddress slave_address, RegisterAddress register_address,
                      void* out, uint16_t len,
                      unsigned int timeout_ms = 200);

    bool readRegister(SlaveAddress slave_address, uint16_t register_address,
                      void* out, uint16_t len,
                      unsigned int timeout_ms = 200) {
        return readRegister(slave_address, RegisterAddress(register_address), out, len, timeout_ms);
    }

    template<typename T>
    bool readRegister(SlaveAddress slave_address, RegisterAddress register_address,
                      T& out, unsigned int timeout_ms = 200) {
        static_assert(std::is_trivially_copyable_v<T>, "Register reads require trivially copyable types");
        return readRegister(slave_address, register_address, &out, static_cast<uint16_t>(sizeof(T)), timeout_ms);
    }

    template<typename T>
    bool readRegister(SlaveAddress slave_address, uint16_t register_address,
                      T& out, unsigned int timeout_ms = 200) {
        return readRegister(slave_address, RegisterAddress(register_address), out, timeout_ms);
    }

    bool waitForResponseIdx(uint8_t idx, unsigned int timeout_ms,
                            RxDatagram& out);

    bool waitForResponseAdo(uint16_t ado, Command cmd,
                            unsigned int timeout_ms,
                            RxDatagram& out);

    // ---- Batch (multi-datagram) APIs ---------------------------------------

    /**
     * @brief Async handle for a batch read or write transaction.
     *
     * Returned by readRegistersBatch() / writeRegistersBatch().
     * Call getResult() to retrieve individual results or waitAll() for all.
     * Unclaimed slots are cleaned up on destruction.
     */

    /**
     * @brief Read multiple physical addresses in one frame (async).
     *
     * Packs N APRD/FPRD datagrams into one Ethernet frame (auto-splits if
     * exceeding 1514 bytes) and sends immediately.  Returns a BatchTransaction
     * for async result retrieval.
     *
     * @param slave_addresses  Array of slave addresses (physical or logical)
     * @param register_addresses Array of register addresses
     * @param lengths          Array of expected read lengths
     * @param count            Number of reads
     * @return Batch transaction handle
     */
    BatchTransaction readRegistersBatch(
        const SlaveAddress* slave_addresses,
        const uint16_t* register_addresses,
        const uint16_t* lengths,
        size_t count);

    /**
     * @brief Write multiple physical addresses in one frame (async).
     *
     * Packs N APWR/FPWR datagrams into one Ethernet frame (auto-splits if
     * exceeding 1514 bytes) and sends immediately.  Returns a BatchTransaction
     * for async result retrieval.
     *
     * @param slave_addresses  Array of slave addresses
     * @param register_addresses Array of register addresses
     * @param data              Array of data pointers
     * @param lengths           Array of write lengths
     * @param count             Number of writes
     * @return Batch transaction handle
     */
    BatchTransaction writeRegistersBatch(
        const SlaveAddress* slave_addresses,
        const uint16_t* register_addresses,
        const void* const* data,
        const uint16_t* lengths,
        size_t count);

    /**
     * @brief Return the Working Counter of the last register read/write.
     *
     * Useful for callers that need to distinguish WKC==0 (slave did not
     * respond) from other transport failures.
     *
     * @return Working counter of the last register operation.
     */
    uint16_t lastWkc() const { return last_wkc_; }

    /**
     * @brief Send AL_CONTROL state requests as a combined frame:
     *        APWR(AL_CONTROL) immediately followed by APRD(AL_STATUS).
     *
     * Firmware-driven ESCs (e.g. AS715N) only process pending register
     * work while servicing frame traffic and answer writes with WKC=0,
     * so the piggybacked read both "kicks" the slave's state machine
     * and confirms the request's effect in a single round-trip.
     * Default: off.
     *
     * @param enabled true to append the status read to AL_CONTROL writes.
     */
    void setAlControlStatusKick(bool enabled) {
        al_control_status_kick_ = enabled;
    }
    bool alControlStatusKick() const { return al_control_status_kick_; }

    // ---- Index allocation --------------------------------------------------

    static constexpr uint8_t kFireAndForgetIdx = 0xFE;

    uint8_t allocIdx();
    void    resetIdx();

    // ---- Watchdog ----------------------------------------------------------

    bool configureWatchdogs(SlaveAddress slave_address,
                            uint16_t pdi_timeout_100us,
                            uint16_t pdata_timeout_100us);
    bool disableWatchdogs(SlaveAddress slave_address);
    bool readWatchdogStatus(SlaveAddress slave_address,
                            uint8_t& wd_status,
                            uint8_t& pdi_cnt,
                            uint8_t& pdata_cnt);

    // ---- Source MAC --------------------------------------------------------

    const uint8_t* getSrcMac() const;

    // ---- SII / EEPROM ------------------------------------------------------

    bool siiReadString(uint16_t slave_index, uint16_t string_number,
                       char* out, size_t out_cap);

    /**
     * @brief Log a concise discovered-slave summary for each slave
     * 
     * This convenience helper reads SII/identity information for every
     * discovered slave and prints a short diagnostic summary. It is
     * useful for examples and diagnostics.
     *
     * @param tag Log tag prefixed to each summary line.
     */
    void logDiscoveredSlavesSummary(const char* tag = "EtherCAT");

    bool configureMailboxFromSii(uint16_t slave_index,
                                 uint16_t* out_wr_addr, uint16_t* out_wr_len,
                                 uint16_t* out_rd_addr, uint16_t* out_rd_len,
                                 uint16_t* out_mbx_proto);

    /**
     * @brief Automatically configure mailbox from SII for a slave
     * 
     * This is a high-level convenience method that:
     * 1. Reads mailbox configuration from SII EEPROM
     * 2. Applies it to the master's mailbox override
     * 3. Configures the SDO subsystem with the mailbox parameters
     * 4. Falls back to sane defaults if SII read fails
     * 
     * @param slave_address Address of the slave to configure
     * @param log_level Log level for diagnostics (Debug, Info, etc.)
     *                  Use LogLevel::Debug for verbose output
     * @return true if mailbox was configured successfully, false on critical failure
     * 
     * @note This should be called AFTER slave discovery but BEFORE attempting
     *       any SDO operations. Typical usage is right after the master starts
     *       and slaves are discovered.
     * 
     * Example:
     * @code
     *   master.start(iface, mac);
     *   // Wait for discovery...
     *   master.autoConfigureMailbox(0, Tether::Platform::LogLevel::Debug); // Verbose logging
     * @endcode
     */
    bool autoConfigureMailbox(SlaveAddress slave_address, Tether::Platform::LogLevel log_level = Tether::Platform::LogLevel::Info);

    /**
     * @brief Automatically configure mailbox from an ESI file for a slave
     *
     * Same as autoConfigureMailbox(SlaveAddress, LogLevel) but reads
     * mailbox configuration from the ESI XML file instead of SII EEPROM.
     * The slave's SII identity is used to match the correct device entry
     * in the ESI file; if no match is found, the first device is used.
     *
     * @param esi           ESI file with parsed device info
     * @param slave_address Slave address (physical or logical)
     * @param log_level     Log level for diagnostics
     * @return true if mailbox was configured successfully
     */
    bool autoConfigureMailbox(const ESIFile& esi, SlaveAddress slave_address,
                              Tether::Platform::LogLevel log_level = Tether::Platform::LogLevel::Info);

    /**
     * @brief Drain any stale data from the slave-to-master mailbox (SM1).
     *
     * Reads the SM1 status register and, if it indicates unread data, reads the
     * configured SM1 address to clear the ESC buffer toggle.  Repeats until SM1
     * is no longer full or the drain limit is reached.
     *
     * This should be called once after mailbox auto-configuration (or manual
     * configuration) and before the first SDO exchange.  It is also safe to call
     * as a diagnostic recovery step.
     *
     * @param slave_index    Slave index (0-based)
     * @param max_drain      Maximum back-to-back reads to perform (default 16)
     * @return true if the drain completed (SM1 empty or successfully drained);
     *         false if mailbox is not configured or SM1 status could not be read
     */
    bool drainSlaveMailbox(uint16_t slave_index, unsigned int max_drain = 16);

    /**
     * @brief Hardware-reset the slave-to-master mailbox (SM1) by cycling its
     *        activate register.
     *
     * This is a last-resort recovery for an ESC that reports SM1 full but
     * rejects master read datagrams (WKC == 0). Disabling and re-enabling SM1
     * flushes the internal buffer state and clears stuck full flags.
     *
     * @param slave_index    Slave index (0-based)
     * @return true if SM1 status reads back clear after the reset
     */
    bool resetSlaveMailboxSM1(uint16_t slave_index);

    /**
     * @brief Hardware-reset the master-to-slave mailbox (SM0) by cycling its
     *        activate register.
     *
     * This clears a stuck SM0 that was left full by a failed SDO request (the
     * master wrote the request but the slave never read it — e.g. because the
     * slave was not in PRE_OP).  Disabling and re-enabling SM0 flushes the
     * internal write buffer and clears the mailbox-full flag, allowing the
     * next SDO request to be written.
     *
     * @param slave_index    Slave index (0-based)
     * @return true if SM0 status reads back clear after the reset
     */
    bool resetSlaveMailboxSM0(uint16_t slave_index);

    /**
     * @brief Verify a slave's SII identity against expected values.
     *
     * Reads the slave's identity from SII EEPROM and compares each
     * present field in @p expected.  Nullopt fields are ignored.
     *
     * @param slave_index    Slave index (0-based)
     * @param expected       Expected identity values
     * @param exit_on_error  If true, stop the master and call std::exit(1) on mismatch
     * @param tag            ESP-style log tag
     * @return true if all checked fields match, false otherwise
     */
    bool verifySlaveIdentity(uint16_t slave_index,
                             const Identity::SlaveIdentity& expected,
                             bool exit_on_error = false,
                             const char* tag = "EtherCAT");

    // ---- Debug flags -------------------------------------------------------

    /** @brief Access the master's debug flags (read/write).
     *  @return Mutable flag set consulted by the logging paths. */
    EtherCATMasterDebugFlags& debugFlags() { return debug_flags_; }
    const EtherCATMasterDebugFlags& debugFlags() const { return debug_flags_; }

    /**
     * @brief Recompute and push per-slave debug flags to all slaves and CoE managers.
     *
     * Call this after modifying the master debug flags, or after slave
     * discovery changes the slave count.
     */
    void updateDebugFlags();

    /** @brief Convenience: is a named debug flag enabled for a slave?
     *  @param name Flag name (see EtherCATMasterDebugFlags).
     *  @param slave_index Slave index the flag is evaluated for.
     *  @return true when the flag is enabled for that slave. */
    bool isDebugEnabled(const std::string& name, uint16_t slave_index) const {
        return debug_flags_.isEnabled(name, slave_index);
    }

    /** @brief Access the master's debug gate (for conditional debugging).
     *  @return Gate that callers use to guard expensive debug formatting. */
    DebugGate& debugGate() { return *debug_gate_; }
    const DebugGate& debugGate() const { return *debug_gate_; }

    /**
     * @brief Enable/disable automatic mailbox-counter resync on the raw SDO path.
     *
     * When a slave rejects an SDO request with the ETG.1000.6 "syntax error
     * in mailbox message" counter-mismatch error, the raw layer probes the
     * 1..7 counter space until the slave accepts a request, then continues
     * the transaction transparently.  Slaves that reset their mailbox
     * counters on INIT->PRE_OP never emit this error and are unaffected;
     * slaves that retain counter state across restarts (e.g. Synapticon
     * SOMANET) require it to recover without a power cycle.
     *
     * @param en true to enable the probe-and-resync behavior.
     *
     * Default: enabled.  Disable to restore the previous behaviour (fail
     * the transaction on counter mismatch; the SM0/SM1 reset fallbacks in
     * waitSm0NotFull()/drainStale() still apply).
     */
    void setMailboxCounterResyncEnabled(bool en) {
        mbx_counter_resync_enabled_.store(en, std::memory_order_relaxed);
    }
    bool mailboxCounterResyncEnabled() const {
        return mbx_counter_resync_enabled_.load(std::memory_order_relaxed);
    }

    // ---- CoE / SDO low-level -----------------------------------------------

    bool coeSdoUpload(uint16_t adp, uint8_t* inout_mbx_cnt,
                      uint16_t mbx_wr_addr, uint16_t mbx_wr_len,
                      uint16_t mbx_rd_addr, uint16_t mbx_rd_len,
                      uint16_t index, uint8_t sub,
                      uint8_t* out, size_t out_cap, size_t* out_len,
                      bool diag_enabled = false,
                      unsigned int poll_interval_ms = 5,
                      unsigned int transaction_timeout_ms = 1000);

    bool coeSdoDownload(uint16_t adp, uint8_t* inout_mbx_cnt,
                        uint16_t mbx_wr_addr, uint16_t mbx_wr_len,
                        uint16_t mbx_rd_addr, uint16_t mbx_rd_len,
                        uint16_t index, uint8_t sub,
                        const uint8_t* data, size_t data_len,
                        bool diag_enabled = false,
                        unsigned int poll_interval_ms = 5,
                        unsigned int transaction_timeout_ms = 1000);

    /**
     * @brief Return the CoE SDO abort code reported by the slave on the most
     * recent coeSdoUpload/coeSdoDownload call. 0 means no abort (success or
     * a non-abort failure such as a transport/timeout error). Read this
     * immediately after a call returns false to distinguish a definitive
     * slave rejection (e.g. 0x06070010 length mismatch) from a transport
     * issue.
     * @return CoE abort code of the most recent SDO call (0 = none).
     */
    uint32_t lastCoeSdoAbortCode() const;

    // ---- Utilities (stateless) ---------------------------------------------

    static constexpr PhysicalAddress physicalAddressForSlaveIndex(uint16_t slave_index) {
        return PhysicalAddress(slave_index);
    }

    static uint16_t adpForSlaveIndex(uint16_t slave_index) {
        return physicalAddressForSlaveIndex(slave_index).raw();
    }

    static constexpr SlaveAddress slaveAddressFromADP(uint16_t adp) {
        return SlaveAddress((adp == 0x0000) ? 0 : static_cast<uint16_t>(0u - adp));
    }

    static const char* getECStateName(uint8_t state);

    static bool resolvePhysicalSlaveIndex(SlaveAddress slave_address, uint16_t& slave_index_out);

    // ---- Sub-managers ------------------------------------------------------

    PDOManager&     pdo();
    LogicalAddressManager& logicalAddressManager();
    ::EtherCAT::CoE::CoEManager& sdoManager(uint16_t slave_index);
    DCManager&      dc();
    FoEManager&     foe();
    VoEManager&     voe();
    EoEManager&     eoe();
    FaultDetector&     faults();
    SlaveStatusPoller&  statusPoller();
    SlaveSupervisor&    slaveSupervisor();

    // ---- Per-slave PDO manager routing -----------------------------------
    //
    // When using multiple PDOManager / LogicalAddressManager instances
    // (e.g. one per slave or group of slaves), these functions return
    // the manager that covers a given slave.  By default all slaves
    // are covered by the default pdo() / logicalAddressManager().
    //
    // Use createPdoGroup() to create an additional PDOManager + LAM
    // pair with its own logical address space and assign specific
    // slaves to it.

    /**
     * Returns the PDOManager that covers the given slave.
     * By default this is the default pdo(); after createPdoGroup() it
     * may be a group-specific manager.
     * @param slave_index Slave index (0-based).
     * @return Manager owning that slave's PDO mapping.
     */
    PDOManager&     pdoForSlave(uint16_t slave_index);

    /**
     * Returns the LogicalAddressManager that covers the given slave.
     * By default this is the default logicalAddressManager(); after
     * createPdoGroup() it may be a group-specific LAM.
     * @param slave_index Slave index (0-based).
     * @return Manager owning that slave's logical address space.
     */
    LogicalAddressManager& logicalAddressManagerForSlave(uint16_t slave_index);

    /**
     * Create a new PDOManager + LogicalAddressManager pair with its
     * own logical address space, and assign the given slaves to it.
     *
     * @param slave_indices  Slaves to assign to this group
     * @param base_logical_addr  Base logical address for this group's
     *                           LRW datagrams (must not overlap with
     *                           other groups; default 0x10000)
     * @return Reference to the new PDOManager
     */
    PDOManager&     createPdoGroup(const std::vector<uint16_t>& slave_indices,
                                   uint32_t base_logical_addr = 0x10000);

    /**
     * Access the list of additional PDO groups (for iteration by the
     * DC real-time loop or custom exchange loops).
     */
    struct PdoGroup {
        std::unique_ptr<IPDOTransport>         transport;
        std::unique_ptr<PDOManager>            pdo;
        std::unique_ptr<LogicalAddressManager> lam;
    };
    const std::vector<PdoGroup>& pdoGroups() const { return pdo_groups_; }
    std::vector<PdoGroup>&       pdoGroups()       { return pdo_groups_; }
private:
    // Mailbox override storage — guarded by a mutex and sized to kMaxPDOSlaves
    struct MailboxOverrideInternal {
        bool enabled{false};
        uint16_t wr_addr{0};
        uint16_t wr_len{0};
        uint16_t rd_addr{0};
        uint16_t rd_len{0};
        uint16_t proto{0};
    };

    std::mutex m_mailbox_override_mutex_;
    std::vector<MailboxOverrideInternal> m_mailbox_overrides_;

public:
    // Public destructor/cleanup follows...
    ConditionalPacketRouter& packetRouter();

    // ---- Internal queue access (used by sub-managers) -----------------------

    Tether::Platform::MessageQueue<RxDatagram>* rxQueue();
    Tether::Platform::MessageQueue<RxDatagram>* txpdoRxQueue();

    // ---- Test hooks --------------------------------------------------------

    using AprdTestCb = std::function<bool(uint16_t adp, uint16_t ado,
                                          void* out, uint16_t len,
                                          unsigned int timeout_ms)>;
    using ApwrTestCb = std::function<bool(uint16_t adp, uint16_t ado,
                                          const void* data, uint16_t len,
                                          unsigned int timeout_ms)>;

    void setAprdTestCallback(AprdTestCb cb);
    void setApwrTestCallback(ApwrTestCb cb);
    void pushAprdResponse(bool success, uint16_t adp, uint16_t ado,
                          const void* data, uint16_t len);
    void clearAprdResponses();

    const NetworkInterface* networkInterface() const;

    /**
     * @brief Test helper: check if a one-time fault diagnosis was issued for a slave
     * 
     * Used by unit tests to verify that `fault_diagnose()` was called when
     * AL_STATUS error conditions were observed.
     *
     * @param slave_index Slave index (0-based).
     * @return true when a fault diagnosis was issued for that slave.
     */
    bool wasFaultDiagnosed(uint16_t slave_index) const;

    // ---- Statistics --------------------------------------------------------

#if TETHER_ENABLE_ETHERCAT_STATS
    struct Stats {
        uint32_t tx_retry_count  = 0;
        uint32_t tx_fail_count   = 0;
        uint32_t rx_frame_count  = 0;
        uint32_t rx_queue_sent   = 0;
        uint32_t rx_flushed      = 0;
        uint32_t flush_calls     = 0;
    };
    Stats getStats() const;
#endif

    // ---- Pre-registration API (used by MasterPDOTransport) -----------------
    // Pre-register a response waiter slot before sending to avoid the
    // send-then-register race when multiple datagrams share one frame.
    size_t    preRegisterResponseWaiter(uint8_t idx, uint8_t* buffer,
                                        size_t buffer_size);
    WaitResult waitForPreRegistered(size_t slot, uint32_t timeout_ms);

    // ---- Cyclic fast path (used by MasterPDOTransport) --------------------
    // Reserved idx band [kFastSlotBaseIdx, kFastSlotEndIdx] (100 wire
    // indices): responses are deposited into fixed slots by the RX
    // parser and consumed by the cyclic thread without touching the
    // TransactionRouter.  The rotating pool (positions 0..kNumCyclicSlots-1
    // mapped via cyclicPoolWireIdx()) is reserved for cyclic requests
    // that may stay in flight across cycles; position kCyclicDcPoolPos
    // maps to the dedicated DC-timepoint index 0xFF.
    bool     supportsCyclicFastPath() const { return static_cast<bool>(iface_.send); }
    uint64_t cyclicSlotToken(uint8_t slot) const;
    /**
     * Generation bit of the last datagram sent on @p slot — the echo
     * distinguishes a fresh response from a stale deposit that outlived
     * its cycle's timeout (stale-deposit ABA guard).
     * @param slot Cyclic slot index.
     * @return Generation bit of the last datagram sent on @p slot.
     */
    uint8_t  cyclicSlotGen(uint8_t slot) const;
    bool     sendCyclicDatagram(Command cmd, uint8_t slot,
                                uint16_t adp, uint16_t ado,
                                const void* data, uint16_t datalen,
                                bool roundtrip);
    /**
     * @brief Commit a frame already composed into a txAcquire() buffer
     *        (Rotating image mode — the LAM wrote the header at
     *        frame_base, the application wrote the payload at
     *        frame_base+kCyclicFramePayloadOff).
     *
     * @param frame_len Total frame length in bytes (header + payload).
     * @return true when the frame was handed to the wire.
     */
    bool     sendCyclicFrame(uint32_t frame_len);
    /**
     * Wire-offset of the first datagram's payload in a cyclic frame
     * (eth 14 + ecat-hdr 2 + dg-hdr 10).
     */
    static constexpr uint32_t kCyclicFramePayloadOff = 26;
    /**
     * Acquire the channel's next TX frame (Rotating mode).
     * @return Pointer to the frame buffer, or nullptr when none is free.
     */
    uint8_t* acquireCyclicTxFrame();

    bool     waitCyclicSlot(uint8_t slot, uint64_t token,
                            uint32_t timeout_ns, RxDatagram& out);
    /**
     * View-returning variant — payload points into the slot's inline
     * buffer (copy path) or into channel ring/bank memory (view path).
     * @param slot Cyclic slot index to wait on.
     * @param token Sequence token the deposit must be newer than.
     * @param timeout_ns Deadline in nanoseconds.
     * @param out Receives the deposited datagram view on success.
     * @return true when a fresh deposit arrived before the deadline.
     */
    bool     waitCyclicSlotView(uint8_t slot, uint64_t token,
                                uint32_t timeout_ns, CyclicSlotView& out);
    /**
     * @brief Multi-slot wait — single-wake variant for sliced exchanges.
     *
     * Waits until every slot in @p slot_mask has a deposit newer than its
     * token (one ppoll registration for the whole mask — a per-slot loop
     * pays a syscall per slice).
     *
     * @param slot_mask  Bitmask over slots [0, kNumCyclicSlots)
     * @param tokens     Per-slot seq tokens, indexed by slot number
     * @param timeout_ns Shared deadline budget across the whole mask
     * @param views      Output array, indexed by slot number — filled
     *                   only for arrived slots
     * @return The subset of @p slot_mask that arrived before the
     *         deadline; success iff the return == slot_mask.
     */
    uint32_t waitCyclicSlotMask(uint32_t slot_mask, const uint64_t* tokens,
                                uint32_t timeout_ns, CyclicSlotView* views);
    /**
     * Compose [eth][ecat][dg-hdr] into an acquired frame buffer
     * (Rotating image mode).
     * @param frame Frame buffer from acquireCyclicTxFrame().
     * @param cmd EtherCAT command (usually LRW).
     * @param slot Cyclic slot index baked into the header.
     * @param adp Auto-increment position (0 for logical addressing).
     * @param ado Auto-increment offset / logical address.
     * @param datalen Payload length in bytes.
     * @param roundtrip true to request the reply in the same frame.
     */
    void     composeCyclicHeader(uint8_t* frame, Command cmd, uint8_t slot,
                                 uint16_t adp, uint16_t ado, uint16_t datalen,
                                 bool roundtrip);
    /**
     * Byte offset of the first datagram's payload in a composed cyclic
     * frame — 26 untagged, 30 when a TX VLAN tag is baked into headers.
     * @return Payload offset in bytes.
     */
    uint32_t cyclicPayloadOffset() const;
    /**
     * Channel accessor for the process image / transport adapter.
     * @return Active cyclic channel, or nullptr when none is configured.
     */
    ICyclicChannel* cyclicChannel() const;

    /**
     * @brief Send one frame carrying several fastpath-band datagrams.
     *
     * All datagrams ride the same Ethernet frame (M-bit chaining) — used
     * by the pooled LRW exchange to append the 64-bit counter trailer
     * and to read the DC timepoint of the configured slave in the same
     * frame as the PDO data.  Every `idx` must satisfy isSlotIdx().
     *
     * @param dgs Datagram descriptors to chain into one frame.
     * @param count Number of descriptors in @p dgs.
     * @return true when the frame was sent.
     */
    bool     sendCyclicPoolFrame(const CyclicDgramSpec* dgs, size_t count);
    /**
     * @brief Wait for deposits on an arbitrary list of rotating-pool
     *        positions — one wake re-scans the whole list.
     *
     * @param positions  Pool positions (0..kCyclicDcPoolPos)
     * @param tokens     Per-position seq tokens at send time
     * @param count      List length (≤ kCyclicDcPoolPos + 1)
     * @param timeout_ns Shared deadline budget
     * @param views      Output — filled for arrived positions only
     * @param arrived    Output — set per arrived position
     * @return Number of arrived positions.
     */
    uint8_t  waitCyclicPool(const uint8_t* positions,
                            const uint64_t* tokens,
                            uint8_t count, uint32_t timeout_ns,
                            CyclicSlotView* views, bool* arrived);

    // ---- PDO-slice fast path ------------------------------------------
    // Dedicated idx pool [kSliceSlotBaseIdx, +kNumSliceSlots): user-defined
    // PDO slices exchange on their own slots — a different pipeline from
    // the cyclic image slots, demultiplexed by the same socket filter.
    uint64_t sliceSlotToken(uint8_t slice) const;
    uint8_t  sliceSlotGen(uint8_t slice) const;
    /**
     * Claim/release a slice slot on the shared datapath pool — used by
     * LogicalAddressManager::replanSlices() so that PDO groups (each
     * with its own LAM) never collide on the same wire idx.
     * @return slot index in [0, kNumSliceSlots), or -1 if exhausted.
     */
    int      acquireSliceSlot();
    void     releaseSliceSlot(uint8_t slice);
    bool     sendSliceDatagram(Command cmd, uint8_t slice_slot,
                               uint16_t adp, uint16_t ado,
                               const void* data, uint16_t datalen,
                               bool roundtrip);
    bool     waitSliceSlotView(uint8_t slice, uint64_t token,
                               uint32_t timeout_ns, CyclicSlotView& out);
    /**
     * @brief Multi-slot wait over slice slots — one wake for a whole
     *        multi-run slice exchange.  Same semantics as
     *        waitCyclicSlotMask() over the slice index space
     *        [0, kNumSliceSlots).
     *
     * @param slice_mask Bitmask over slice slots to wait for.
     * @param tokens Per-slot seq tokens, indexed by slice number.
     * @param timeout_ns Shared deadline budget for the whole mask.
     * @param views Output array indexed by slice number.
     * @return Subset of @p slice_mask that arrived before the deadline.
     */
    uint32_t waitSliceSlotMask(uint32_t slice_mask, const uint64_t* tokens,
                               uint32_t timeout_ns, CyclicSlotView* views);

    // ---- Frame capacity ----------------------------------------------------

#if TETHER_ENABLE_UDP_ENCAPSULATION
    /**@return max EtherCAT payload bytes per frame, accounting for UDP overhead. */
    size_t maxEtherCATPayloadPerFrame() const;
#else
    /**@return max EtherCAT payload bytes per frame. */
    size_t maxEtherCATPayloadPerFrame() const {
        if (!transport_) return 1498;
        return transport_->maxEtherCATPayloadPerFrame();
    }
#endif

private:
    friend class SlaveDiscoveryManager;
    /**
     * Test seam — lets tests inject a cyclic channel and drive the
     * private dispatch path without a live AF_PACKET socket.
     */
    friend struct MasterCyclicTestAccess;
    /**The cyclic datapath reaches back for iface_/router/cancel state. */
    friend class CyclicDatapath;

    // ---- Internal helpers --------------------------------------------------
    bool setPreopAndConfirm(uint16_t slave_index);

    /**
     * @brief Perform a BRD scan to discover slaves and initialise internal state.
     *
     * Called by SlaveDiscoveryManager::discover(). Not part of the public API.
     * Performs the broadcast read scan, calls initSlaves(), and initialises
     * fault detection, status poller, and supervisor.
     *
     * @return true if at least one slave was discovered
     */
    bool discoverSlaves();

    void ensureRxQueues();
    void flushRxQueue();
    /**Start/stop the non-RT wire-carrier monitor feeding wire_tx_paused_. */
    void startWireLinkMonitor();
    void stopWireLinkMonitor();
    void parseEtherCATFrame(const uint8_t* frame, size_t length);
    /**
     * Deposit a fastpath response (cyclic slot OR PDO-slice idx) into
     * its fixed slot — `idx` is the wire datagram index [0xE0..0xFD].
     */
    void depositCyclicSlot(uint8_t idx, Command cmd,
                           uint16_t adp, uint16_t ado,
                           const uint8_t* payload, uint16_t datalen,
                           uint16_t wkc, uint8_t gen);
    /**
     * View-mode deposit: payload points into channel-owned memory held by
     * `cookie`.  The previous held cookie (if any) is released.
     * `stamp_ns` carries the frame's kernel timestamp (0 → deposit-time).
     * `gen` is the echoed send-generation bit (lenFlags res-bit 13).
     */
    void publishCyclicSlotView(uint8_t idx, Command cmd,
                               uint16_t adp, uint16_t ado,
                               const uint8_t* payload, uint16_t datalen,
                               uint16_t wkc, uint32_t cookie,
                               uint64_t stamp_ns = 0, uint8_t gen = 0);
    /**
     * Route a frame received on the cyclic channel: pure-cyclic frames
     * publish slot views, mixed/async frames go to the parser.
     */
    void dispatchChannelFrame(const CyclicFrameView& view);

    // ---- EtherCAT-over-UDP encapsulation ----------------------------------
#if TETHER_ENABLE_UDP_ENCAPSULATION
    /**Compute the IPv4 header checksum (ones-complement sum over 20-byte header). */
    static uint16_t computeIpChecksum(const uint8_t* ip_header);
    /**
     * Transform a direct Ethernet/EtherCAT frame into Ethernet/IPv4/UDP/EtherCAT.
     * @param in_frame  Pointer to the original frame (Ethernet + EtherCAT, EtherType 0x88A4).
     * @param in_len    Length of the original frame.
     * @param out_buf   Output buffer (must be at least in_len + kUdpEncapOverhead bytes).
     * @param out_cap   Capacity of out_buf.
     * @param[out] out_len  Actual length of the encapsulated frame.
     * @return true on success, false if the frame is too short or output buffer too small.
     */
    bool encapsulateFrame(const uint8_t* in_frame, size_t in_len,
                          uint8_t* out_buf, size_t out_cap, size_t* out_len) const;
    /**Send a frame via iface_.send(), applying UDP encapsulation if enabled. */
    bool sendWithEncapsulation(const uint8_t* frame, size_t len);
#else
    /**Without UDP encapsulation, sendWithEncapsulation delegates to transport_. */
    bool sendWithEncapsulation(const uint8_t* frame, size_t len) {
        if (wireTxPaused()) {
#ifdef ENETDOWN
            errno = ENETDOWN;
#else
            errno = EIO;
#endif
            return false;
        }
        if (!transport_) return iface_.send ? iface_.send(frame, len) : false;
        return transport_->send(frame, len);
    }
#endif

    // ---- Data members ------------------------------------------------------

    Config config_;

    // Network
    NetworkInterface iface_{};
    uint8_t src_mac_[6] = {};

    // Frame transport (UDP encapsulation + raw sending)
    std::unique_ptr<EtherCATTransport> transport_;

#ifdef __linux__
    /**
     * Frames pulled per recvmmsg() call in drainWireBatch — shared with
     * CyclicDatapath::setup(), which pre-sizes/pins drain_buf_ so the
     * first drain on the cyclic path never allocates or faults.
     */
    static constexpr size_t kDrainBatchFrames = 32;
    /**
     * Batched backlog dequeue for drainWire() — see drainWireBatch().
     * Returns frames drained, or -1 when the fd cannot be drained this
     * way (caller falls back to the per-frame receive path).
     */
    int drainWireBatch(int fd, int max_frames);
    /**
     * Receive scratch for drainWireBatch — sized lazily on first use
     * (recovery path, not per-cycle).  kDrainBatchFrames × kMaxJumboFrameSize.
     */
    std::vector<uint8_t> drain_buf_;
#endif

    // Queues
    std::unique_ptr<Tether::Platform::MessageQueue<RxDatagram>> rx_queue_;
    std::unique_ptr<Tether::Platform::MessageQueue<RxDatagram>> txpdo_rx_queue_;

    // Packet router (TransactionRouter — race-free, idx-indexed)
    TransactionRouter packet_router_;

    // Index allocator
    std::atomic<uint8_t> next_idx_{0};

    // ---- Cyclic fast path ----
    // All cyclic wire state (response slots, channel, process image, send
    // generation, exchange suspension) lives on CyclicDatapath — see
    // src/ethercat/raw/CyclicDatapath.hpp.  Master keeps forwarders so the
    // public/test surface is unchanged.
    std::unique_ptr<CyclicDatapath> datapath_;

    // ---- External-source PDO forwarding (EtherCAT proxy) ----
    // See Master_proxy.cpp.  proxy_mtx_ serialises enable/disable races
    // with start()/stop(); proxy_idx_band_ feeds allocIdx() — packed
    // (hi<<8)|lo with kProxyBandEmpty (lo > hi) disabling the check.
    static constexpr uint16_t kProxyBandEmpty = 0x00FF;
    mutable std::mutex proxy_mtx_;
    std::unique_ptr<ProxyForwarder> proxy_forwarder_;
    std::atomic<uint16_t> proxy_idx_band_{kProxyBandEmpty};
    void applyProxyConfigLocked();   // requires proxy_mtx_
    void applyProxyConfig();         // locks, then applies
    void stopProxyForwarder();       // locks, stops, clears the band
    /**Rewrite the wire socket's BPF — `active` = forwarder actually
     * running, so a failed start restores the no-proxy program. */
    void attachProxyWireFilter(bool active);
    int  proxyWireFd() const;        // config_.wire_fd or native handle

    std::unique_ptr<CyclicExecutive> cyclic_loop_;
    /**Async send-on-change loop — mutually exclusive with cyclic_loop_. */
    std::unique_ptr<AsyncCyclicLoop> async_loop_;

    /**Shared realtime latency histograms — see rtHistograms(). */
    Tether::Utils::RtHistogramPair rt_histograms_;

    /**
     * CPU claims held while the cyclic loop runs (CpuIsolationConfig);
     * -1 = no claim.  Released by stopCyclicLoop() / ~Master().
     */
    int cyclic_cpu_claim_ = -1;
    int dc_cpu_claim_     = -1;
    /**CPU claim held while the async loop runs; -1 = none. */
    int async_cpu_claim_  = -1;

    /**
     * Shared datapath bring-up/teardown used by startCyclicLoop() and
     * startAsyncLoop(): cyclic channel, process image, strict-WKC, and
     * the lockable image/slot sections.
     */
    void setupCyclicDatapath(CyclicWireMode wire_mode, ImageMode image_mode,
                             const std::string& shm_name, uint32_t rx_spin_ns,
                             uint32_t slot_spin_ns,
                             CyclicLoopConfig::SlotWaitFallback slot_fallback,
                             bool strict_wkc, const MemoryLockConfig& memlock);
    void teardownCyclicDatapath();

#if TETHER_ENABLE_UDP_ENCAPSULATION
    // IP identification counter for UDP encapsulation
    mutable std::atomic<uint16_t> ip_id_counter_{0};
#endif

    // Master state
    std::atomic<bool>     running_{false};
    std::atomic<bool>     cancel_requested_{false};
    std::atomic<bool>     cancel_warn_logged_{false};  // log cancellation only once

    // Cached wire-carrier pause state.  Written only by the non-RT
    // monitor thread; read on the RT send path as one atomic load.
    std::atomic<bool>     wire_tx_paused_{false};
    std::atomic<bool>     wire_link_monitor_stop_{false};
    std::thread           wire_link_monitor_thread_;
    // (discovered slave count lives on slaves_ — SlaveRegistry::discovered_count)
    MotionControlCallback motion_control_callback_;
    std::unique_ptr<IMotionControlLoop> motion_control_loop_;

    // Last working counter from a real bus transaction
    std::atomic<uint16_t> last_wkc_{0};

    // Piggyback an APRD(AL_STATUS) after every AL_CONTROL write in one
    // frame (see setAlControlStatusKick).
    std::atomic<bool> al_control_status_kick_{false};

    // Test hooks
    AprdTestCb aprd_cb_;
    ApwrTestCb apwr_cb_;
    struct AprdResponse {
        bool     success{true};
        uint16_t adp{0};
        uint16_t ado{0};
        std::vector<uint8_t> data;
    };
    std::deque<AprdResponse> aprd_responses_;

    // Optional test callback invoked when mailbox fallback is triggered
    std::function<void(uint16_t)> mailbox_fallback_cb_;


    // Statistics
#if TETHER_ENABLE_ETHERCAT_STATS
    std::atomic<uint32_t> tx_retry_count_{0};
    std::atomic<uint32_t> tx_fail_count_{0};
    std::atomic<uint32_t> rx_frame_count_{0};
    std::atomic<uint32_t> rx_queue_sent_{0};
    std::atomic<uint32_t> total_flushed_{0};
    std::atomic<uint32_t> flush_calls_{0};
#endif
    /**
     * errno of the last failed send — always tracked (cheap), drives
     * IPDOTransport::lastSendErrno() and the TX diagnostics report.
     */
    std::atomic<int> last_tx_errno_{0};

    // Log dedup / rate limiting
    Tether::Logging::DeduplicatingLogger send_fail_log_{
        "NetworkInterface::send failed after retries",
        Tether::Logging::DedupLogConfig{2, 10'000, true, Tether::Platform::LogLevel::Info}
    };

    // RX-path stray-traffic counters (per-instance; formerly function-local
    // statics shared across all Master instances).  Neither counts real
    // loss: unrouted datagrams have no registered waiter by definition, so
    // discarding them is correct — see cyclicHealth().
    std::atomic<uint64_t> unrouted_datagrams_{0};
    std::atomic<uint64_t> rx_queue_overflow_{0};

    // Diagnostics: one-time per-slave fault diagnostic tracker
    mutable std::mutex m_diag_mutex_;
    std::unordered_set<uint16_t> m_diagnosed_slaves_;

    // Instance-based SDO manager (new approach)
    class MasterSDOTransport;
    friend std::unique_ptr<::EtherCAT::SDO::ISDOTransport>
        makeMasterSDOTransport(Master&);
    std::unique_ptr<::EtherCAT::SDO::ISDOTransport> sdo_transport_;
    std::vector<std::unique_ptr<::EtherCAT::CoE::CoEManager>> sdo_managers_;
    mutable std::mutex sdo_managers_mutex_;

    // CoE SDO mailbox channel (refactored from free functions)
    std::unique_ptr<::EtherCAT::Raw::CoeSDOChannel> coe_sdo_channel_;

    // Slave discovery manager (created lazily by discovery())
    std::unique_ptr<SlaveDiscoveryManager> discovery_manager_;

    // Sub-managers (legacy wrappers)
    std::unique_ptr<IPDOTransport> pdo_transport_;
    std::unique_ptr<PDOManager>    pdo_;
    std::unique_ptr<LogicalAddressManager> logical_addr_mgr_;
    std::unique_ptr<DCManager>     dc_;
    std::unique_ptr<FoEManager>    foe_;
    std::unique_ptr<VoEManager>    voe_;
    std::unique_ptr<EoEManager>    eoe_;
    std::unique_ptr<IFaultTransport>    fault_transport_;
    std::unique_ptr<FaultDetector>      faults_;
    std::unique_ptr<SlaveStatusPoller>  status_poller_;
    std::unique_ptr<SlaveSupervisor>    slave_supervisor_;

    // Watchdog register access (WD_DIV / PDI / PDATA + status block)
    std::unique_ptr<WatchdogController> watchdog_;

    // Mailbox drain + SM activate-cycle recovery
    std::unique_ptr<MailboxRecovery> mailbox_recovery_;

    // Additional PDO groups (for multi-PDOManager setups).
    // Each group owns its own PDOManager + LAM + transport, and covers
    // a set of slaves.  The default group (pdo_ / logical_addr_mgr_)
    // covers all slaves not assigned to a specific group.
    std::vector<PdoGroup>          pdo_groups_;
    std::array<int, ECAT_PDO_MAX_SLAVES> pdo_group_idx_for_slave_; /**< -1 = default group, else index into pdo_groups_ */

    // Per-slave state machines, names, invalid-index sentinel, and the
    // discovered-slave count — owned by SlaveRegistry
    // (src/ethercat/raw/SlaveRegistry.hpp).
    std::unique_ptr<SlaveRegistry> slaves_;

    // Debug flags (master-level with per-slave filtering)
    EtherCATMasterDebugFlags debug_flags_;

    // Automatic mailbox-counter resync on the raw SDO path (default on).
    std::atomic<bool> mbx_counter_resync_enabled_{true};

    // Debug gate (conditional debug activation)
    std::unique_ptr<DebugGate> debug_gate_;

    // Default timeout for per-slave SII bus operations (ms).
    uint32_t sii_timeout_ms_ = 500;

    // Mutex protecting the underlying network send. The TransactionRouter
    // is already per-slot concurrent, but the raw Ethernet/UDP send path is
    // not guaranteed to be thread-safe, so all sends are serialised here.
    // The mutex is held only for the actual transmit; callers wait on their
    // own slot condition variable in parallel after releasing it.
    // Priority-inheriting on Linux: an RT sender blocked behind a non-RT
    // transmit lends its priority to the holder.
    mutable Tether::Platform::PiMutex send_mutex_;
};

// ============================================================================
// PDOManager
// ============================================================================

} // namespace EtherCAT
