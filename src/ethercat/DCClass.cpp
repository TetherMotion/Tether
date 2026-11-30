/**
 * @file DCClass.cpp
 * @brief Implementation of class-based EtherCAT Distributed Clock synchronization
 *
 * All network I/O goes through IDCTransport — no direct Raw:: or global
 * dependency.  The realtime loop is delegated to RealtimeLoop.
 */

#include "tether/ethercat/DCClass.hpp"
#include "tether/ethercat/RealtimeLoop.hpp"

#include <cstring>
#include <algorithm>

namespace EtherCAT {

static const char* TAG = "DC sync";

// DC register enums moved to the public header `include/tether/ethercat/DCClass.hpp`.

// ============================================================================
// Byte-order helpers (little-endian ↔ host, identity on x86/ESP32)
// ============================================================================
// ============================================================================
// Byte-order helpers (little-endian ↔ host, identity on x86/ESP32)
// ============================================================================

static inline uint32_t host_to_le32(uint32_t val) { return val; }
static inline uint32_t le32_to_host(uint32_t val) { return val; }

// ============================================================================
// Constructor / Destructor
// ============================================================================

// NoopDCTransport is defined in the public header (EtherCATDC.hpp) and held
// as a private base of NoDistributedClockConfigured (base-from-member idiom),
// so no process-global sentinel instance is required here.

// ============================================================================
// NoDistributedClockConfigured (sentinel)
// ============================================================================

NoDistributedClockConfigured::NoDistributedClockConfigured()
    : NoopDCTransport()
    , EtherCATDC(static_cast<NoopDCTransport&>(*this), 1, nullptr)
{
    // Keep the base class in Disabled state; do not initialize.
}

void NoDistributedClockConfigured::logCritical(const char* method) const {
    TETHER_LOGE(TAG, "CRITICAL: {}() called on uninitialized Distributed Clock. Call dc().init() first.", method);
}

bool NoDistributedClockConfigured::start() { logCritical("start"); return false; }
bool NoDistributedClockConfigured::start(std::function<bool()> ) { logCritical("start"); return false; }
bool NoDistributedClockConfigured::init() { logCritical("init"); return false; }
void NoDistributedClockConfigured::stop() { logCritical("stop"); }

DCState NoDistributedClockConfigured::getState() const { logCritical("getState"); return DCState::Disabled; }
DCLoopStats NoDistributedClockConfigured::getStats() const { logCritical("getStats"); return DCLoopStats{}; }

void NoDistributedClockConfigured::forceSync() { logCritical("forceSync"); }
void NoDistributedClockConfigured::setPDOEnabled(bool) { logCritical("setPDOEnabled"); }
bool NoDistributedClockConfigured::isPDOEnabled() const { logCritical("isPDOEnabled"); return false; }

bool NoDistributedClockConfigured::isSlaveSupported(uint16_t) const { logCritical("isSlaveSupported"); return false; }
int64_t NoDistributedClockConfigured::getSlaveOffset(uint16_t) const { logCritical("getSlaveOffset"); return 0; }

void NoDistributedClockConfigured::readSyncConfig(uint16_t) { logCritical("readSyncConfig"); }
bool NoDistributedClockConfigured::reconfigureSync(uint16_t) { logCritical("reconfigureSync"); return false; }
bool NoDistributedClockConfigured::synchronizeSlaveClock(uint16_t) { logCritical("synchronizeSlaveClock"); return false; }

uint64_t NoDistributedClockConfigured::getMasterTimeNs() { logCritical("getMasterTimeNs"); return 0; }

bool NoDistributedClockConfigured::readRegister(uint16_t, DCRegisters, void*, uint16_t, unsigned int) { logCritical("readRegister"); return false; }
bool NoDistributedClockConfigured::writeRegister(uint16_t, DCRegisters, const void*, uint16_t, unsigned int) { logCritical("writeRegister"); return false; }

bool NoDistributedClockConfigured::sendSyncFrame() { logCritical("sendSyncFrame"); return false; }

EtherCATDC::EtherCATDC(IDCTransport& transport,
                       uint16_t slave_count,
                       const DCConfig* config)
    : config_(config ? *config : DCConfig::defaults())
    , slave_count_(std::min(slave_count, static_cast<uint16_t>(kMaxDCSlaves)))
    , transport_(transport)
{
    if (slave_count_ == 0) {
        TETHER_LOGE(TAG, "Invalid parameters: slaves={}", slave_count_);
        state_.store(DCState::Error, std::memory_order_release);
        return;
    }

    std::memset(slaves_, 0, sizeof(slaves_));
}

EtherCATDC::~EtherCATDC() {
    stop();
}

/// No-op PDO exchange (used when no callback is provided)
static bool ExchangeNoop_impl() { return true; }

// ============================================================================
// Public API
// ============================================================================

bool EtherCATDC::start() {
    return start(nullptr);
}

bool EtherCATDC::start(std::function<bool()> pdo_exchange_fn) {
    const DCState current_state = state_.load(std::memory_order_acquire);

    if (current_state == DCState::Error) {
        TETHER_LOGE(TAG, "Cannot start: DC in error state");
        return false;
    }

    if (current_state == DCState::Disabled && !initialized_.load(std::memory_order_acquire)) {
        TETHER_LOGW(TAG, "Cannot start: DC not initialized");
        return false;
    }

    if (realtime_loop_ && realtime_loop_->isRunning()) {
        TETHER_LOGW(TAG, "DC already running");
        return false;
    }

    // Store PDO exchange callback for potential restart
    pdo_exchange_fn_ = std::move(pdo_exchange_fn);

    // Build the realtime loop with DC sync and (optional) PDO exchange callbacks.
    // Use the factory method so jitter thresholds are auto-derived from the
    // actual cycle/sync periods rather than hardcoded defaults.
    RealtimeLoop::Config loop_cfg =
        RealtimeLoop::Config::defaults(config_.cycle_period_us,
                                                config_.sync_interval_cycles);

    auto sync_fn = [this]() { return sendSyncFrame(); };
    auto time_fn = [this]() { return getMasterTimeNs(); };

    realtime_loop_ = std::make_unique<RealtimeLoop>(
        pdo_exchange_fn_ ? pdo_exchange_fn_ : RealtimeLoop::ExchangeFunc(ExchangeNoop_impl),
        sync_fn, time_fn, loop_cfg);
    realtime_loop_->setShutdownDebug(shutdown_debug_);

    if (!realtime_loop_->start()) {
        TETHER_LOGE(TAG, "Failed to start realtime loop");
        realtime_loop_.reset();
        return false;
    }

    state_.store(DCState::Running, std::memory_order_release);

    TETHER_LOGI(TAG, "DC realtime loop started (period={} us)", config_.cycle_period_us);
    return true;
}

void EtherCATDC::stop() {
    // Only log if we actually had a loop to stop.  This makes stop()
    // idempotent — it's called from:
    //   1. Explicit stopDistributedClocks() in the application
    //   2. DCManager::~DCManager() destructor
    //   3. EtherCATDC::~EtherCATDC() destructor
    // Without this guard, each call logs "DC realtime loop stopped".
    const bool had_loop = (realtime_loop_ != nullptr);

    if (realtime_loop_) {
        // Snapshot loop stats before destroying the loop
        auto loop_stats = realtime_loop_->getStats();
        {
            std::lock_guard<std::mutex> lock(stats_mutex_);
            stats_.cycle_count     = loop_stats.cycle_count;
            stats_.sync_count      = loop_stats.sync_count;
            stats_.pdo_error_count = loop_stats.pdo_error_count;
            stats_.max_jitter_us   = loop_stats.max_jitter_us;
            stats_.avg_jitter_us   = loop_stats.avg_jitter_us;
        }

        realtime_loop_->stop();
        realtime_loop_.reset();
    }

    // Transition to Disabled. The 'initialized_' flag remains set so
    // callers can call start() again without re-initializing.
    state_.store(DCState::Disabled, std::memory_order_release);

    if (had_loop && shutdown_debug_) {
        TETHER_LOGI(TAG, "DC realtime loop stopped");
    }
}

DCLoopStats EtherCATDC::getStats() const {
    DCLoopStats result{};

    if (realtime_loop_) {
        // Live stats from running loop
        auto loop_stats = realtime_loop_->getStats();
        result.cycle_count     = loop_stats.cycle_count;
        result.sync_count      = loop_stats.sync_count;
        result.pdo_error_count = loop_stats.pdo_error_count;
        result.max_jitter_us   = loop_stats.max_jitter_us;
        result.avg_jitter_us   = loop_stats.avg_jitter_us;
    }

    // DC-specific stats (includes saved loop stats after stop)
    std::lock_guard<std::mutex> lock(stats_mutex_);
    if (!realtime_loop_) {
        // Loop stopped — use saved snapshot
        result.cycle_count     = stats_.cycle_count;
        result.sync_count      = stats_.sync_count;
        result.pdo_error_count = stats_.pdo_error_count;
        result.max_jitter_us   = stats_.max_jitter_us;
        result.avg_jitter_us   = stats_.avg_jitter_us;
    }
    result.last_drift_ns      = stats_.last_drift_ns;
    result.last_master_time_ns = stats_.last_master_time_ns;
    return result;
}

void EtherCATDC::forceSync() {
    sendSyncFrame();
}

void EtherCATDC::setPDOEnabled(bool enable) {
    if (realtime_loop_) realtime_loop_->setPDOEnabled(enable);
}

bool EtherCATDC::isPDOEnabled() const {
    return realtime_loop_ ? realtime_loop_->isPDOEnabled() : false;
}

bool EtherCATDC::isSlaveSupported(uint16_t slave_index) const {
    if (slave_index >= slave_count_) {
        return false;
    }
    return slaves_[slave_index].dc_supported;
}

int64_t EtherCATDC::getSlaveOffset(uint16_t slave_index) const {
    if (slave_index >= slave_count_) {
        return 0;
    }
    return slaves_[slave_index].offset_to_master_ns;
}

uint64_t EtherCATDC::getMasterTimeNs() {
    return transport_.getMasterTimeNs();
}

// ============================================================================
// Internal Implementation
// ============================================================================

bool EtherCATDC::init() {
    if (state_.load(std::memory_order_acquire) == DCState::Error) {
        initialized_.store(false, std::memory_order_release);
        return false;
    }

    const bool ok = initialize();
    initialized_.store(ok, std::memory_order_release);

    // init() probes/configures slaves but should leave the instance
    // in Disabled state until start() is called.
    if (state_.load(std::memory_order_acquire) != DCState::Error) {
        state_.store(DCState::Disabled, std::memory_order_release);
    }

    return ok;
}

bool EtherCATDC::initialize() {
    state_.store(DCState::Initializing, std::memory_order_release);
    
    if (dc_debug_) {
        TETHER_LOGI(TAG, "Reading DC capabilities from {} slaves...", slave_count_);
    }

    uint16_t dc_capable_count = 0;
    for (uint16_t i = 0; i < slave_count_; i++) {
        // Check if this slave is in the sync_disabled_slaves filter.
        // Filtered slaves get NO DC configuration at all — their DCSyncAct
        // register is cleared to 0x00 and they are not marked dc_active,
        // so no time sync datagrams or SYNC signals are sent to them.
        // This is needed for slaves like the RP20 that report AL status
        // 0x001A (Synchronization error) when the DC unit is enabled.
        bool sync_disabled = false;
        for (uint16_t idx : config_.sync_disabled_slaves) {
            if (idx == i) { sync_disabled = true; break; }
        }

        if (sync_disabled) {
            // Explicitly disable DC on this slave
            uint8_t zero = 0x00;
            transport_.writeRegister(i, toUInt16(DCRegisters::DCSyncAct),
                                      &zero, sizeof(zero), 200);
            slaves_[i].dc_supported = false;
            slaves_[i].dc_active = false;
            if (dc_debug_) {
                TETHER_LOGI(TAG, "Slave[{}]: DC completely disabled by filter", i);
            }
            continue;
        }

        if (readSlaveCapabilities(i)) {
            dc_capable_count++;
        } else {
            TETHER_LOGW(TAG, "Slave[{}]: DC capability read failed or not supported", i);
        }
    }

    if (dc_debug_) {
        TETHER_LOGI(TAG, "Found {} DC-capable slaves out of {} total",
                 dc_capable_count, slave_count_);
    }

    if (dc_capable_count == 0) {
        TETHER_LOGW(TAG, "No DC-capable slaves found, DC sync disabled");
        state_.store(DCState::Disabled, std::memory_order_release);
        return false;
    }

    // Select the DC reference clock: the first DC-capable slave in the
    // chain. All other slaves are synchronized to the same time base;
    // the reference slave is also the address target for the broadcast
    // sync datagram (it is reached first by every frame).
    reference_slave_ = -1;
    for (uint16_t i = 0; i < slave_count_; i++) {
        if (slaves_[i].dc_supported) { reference_slave_ = static_cast<int16_t>(i); break; }
    }

    // Measure propagation delays from the ESC receive-time registers and
    // program each slave's System Time Transmission Delay (0x0928).
    if (!measurePropagationDelays()) {
        TETHER_LOGW(TAG, "Propagation delay measurement failed, using fallback estimates");
    }
    for (uint16_t i = 0; i < slave_count_; i++) {
        if (!slaves_[i].dc_supported) continue;
        writeSystemTimeDelay(i, slaves_[i].propagation_delay_ns);
    }

    // Program each slave's System Time Offset (0x0920) so that all DC
    // system times equal the master clock.
    for (uint16_t i = 0; i < slave_count_; i++) {
        if (!slaves_[i].dc_supported) continue;
        if (!programSystemTimeOffset(i)) {
            TETHER_LOGW(TAG, "Slave[{}]: failed to write time offset", i);
        }
    }

    // Configure SYNC signals last: the start time is programmed before
    // the sync unit is activated (see configureSyncSignals).
    for (uint16_t i = 0; i < slave_count_; i++) {
        if (!slaves_[i].dc_supported) continue;
        if (dc_debug_) {
            TETHER_LOGI(TAG, "Slave[{}]: offset={} ns, delay={} ns",
                     i, (long long)slaves_[i].offset_to_master_ns,
                     slaves_[i].propagation_delay_ns);
        }
        if (!configureSyncSignals(i)) {
            TETHER_LOGW(TAG, "Slave[{}]: SYNC configuration failed", i);
        }
    }

    // Initialization succeeded; remain stopped until start() is called.
    state_.store(DCState::Disabled, std::memory_order_release);
    return true;
}


// ============================================================================
// Protocol Implementation - Instance Methods
// ============================================================================

bool EtherCATDC::readSlaveCapabilities(uint16_t slave_index) {
    if (slave_index >= slave_count_) {
        return false;
    }

    SlaveTimeInfo& info = slaves_[slave_index];

    if (dc_debug_) {
        TETHER_LOGI(TAG, "Slave[{}]: Reading DC System Time (reg=0x0910)...", slave_index);
    }
    
    uint8_t sysTime[8] = {0};
    if (!transport_.readRegister(slave_index, toUInt16(DCRegisters::DCSysTime), sysTime, sizeof(sysTime), 200)) {
        TETHER_LOGW(TAG, "Slave[{}]: DC System Time read FAILED", slave_index);
        return false;
    }

    uint64_t sys_time = 0;
    for (int i = 7; i >= 0; i--) {
        sys_time = (sys_time << 8) | sysTime[i];
    }

    info.system_time_ns = sys_time;
    info.dc_supported = (sys_time != 0);

    return info.dc_supported;
}

// ============================================================================
// Propagation-delay measurement and topology reconstruction
// ============================================================================
//
// A single broadcast write to the Receive Time register block (0x0900)
// makes every ESC latch the local receive time of each of its ports for
// that same frame. The latched snapshots are read back per slave and
// used to reconstruct the physical topology and per-link delays:
//
// - The port with the smallest non-zero receive time is the entry port
//   (facing the master). Every other port that saw the frame is a
//   downstream port: the frame returned through it after visiting the
//   attached child subtree.
// - Each downstream port of a slave is claimed by exactly one direct
//   child. Because position indices follow frame order, a child's parent
//   is always the nearest preceding slave that still has an unclaimed
//   downstream port. Children attach in ascending port order.
// - For slave i attached to parent p via parent port pp:
//     dt3 = rt[p][pp] - rt[p][prev(p,pp)]   round-trip through i's subtree
//     dt1 = max rt[i] - rt[i][entry]       time spent inside i's subtree
//     dt2 = rt[p][prev] - rt[p][entry(p)]  time consumed by earlier
//                                          sibling subtrees of p
//     delay(i) = delay(p) + dt2 + (dt3 - dt1) / 2
//   where prev(p,pp) is the port visited just before pp on p (the entry
//   port for a first child). All differences use wrapping int32 math.
//
// Slaves whose receive-time registers cannot be read keep the topology
// intact: they are assumed to forward on a single implicit downstream
// port and contribute a small fixed estimate.

namespace {

/// Fallback per-link delay when registers cannot be measured (ns).
constexpr uint32_t kFallbackLinkDelayNs = 150;

/// Wrapping 32-bit time difference (receive-time registers are 32-bit).
inline int32_t rt_diff(uint32_t a, uint32_t b) {
    return static_cast<int32_t>(a - b);
}

} // namespace

bool EtherCATDC::measurePropagationDelays() {
    if (reference_slave_ < 0) {
        return false;
    }
    topology_ = DCTopology{};
    topology_.reference = reference_slave_;

    // Latch all port receive times at the same instant across the chain.
    const uint8_t latch[4] = {0, 0, 0, 0};
    transport_.sendSyncDatagram(static_cast<uint16_t>(reference_slave_),
                              toUInt16(DCRegisters::DCRecvTimes),
                              latch, sizeof(latch));

    // ---- Phase 1: read latched port times, find entry/active ports ----
    for (uint16_t i = 0; i < slave_count_; i++) {
        DCPortInfo& pi = topology_.ports[i];
        DCLinkInfo& li = topology_.links[i];

        uint32_t rt[4] = {0, 0, 0, 0};
        if (transport_.readRegister(i, toUInt16(DCRegisters::DCRecvTimes),
                                    rt, sizeof(rt), 200)) {
            for (int p = 0; p < 4; p++) {
                pi.recv_time_ns[p] = rt[p];
                if (rt[p] != 0) pi.active_port_mask |= static_cast<uint8_t>(1u << p);
            }
        }
        li.timing_valid = (pi.active_port_mask != 0);
        if (!li.timing_valid) {
            TETHER_LOGW(TAG, "Slave[{}]: receive times unreadable, "
                        "assuming single downstream port", i);
        }

        // Entry port = active port with the earliest receive time.
        int entry = -1;
        for (int p = 0; p < 4; p++) {
            if (!(pi.active_port_mask & (1u << p))) continue;
            if (entry < 0 || rt_diff(rt[p], rt[entry]) < 0) entry = p;
        }
        pi.entry_port = static_cast<int8_t>(entry >= 0 ? entry : 0);
    }

    // Downstream ports of slave s: active ports other than the entry
    // port. Their visit order is the ascending order of the latched
    // receive times (the frame returns through them one subtree after
    // another). Slaves with unreadable timing get one implicit port so
    // a linear chain behind them stays connected.
    auto downstream_ports = [this](uint16_t s, int* out) -> int {
        const DCPortInfo& pi = topology_.ports[s];
        if (!topology_.links[s].timing_valid) {
            out[0] = 1; // virtual port
            return 1;
        }
        int n = 0;
        for (int p = 0; p < 4; p++) {
            if (p == pi.entry_port) continue;
            if (pi.active_port_mask & (1u << p)) out[n++] = p;
        }
        // sort by latched receive time (insertion sort, n <= 3)
        for (int a = 1; a < n; a++) {
            const int port = out[a];
            int b = a;
            while (b > 0 && rt_diff(pi.recv_time_ns[port],
                                    pi.recv_time_ns[out[b - 1]]) < 0) {
                out[b] = out[b - 1];
                --b;
            }
            out[b] = port;
        }
        return n;
    };

    // ---- Phase 2: assign parents --------------------------------------
    // claimed[s] = how many downstream ports of s are already taken.
    uint8_t claimed[kMaxDCSlaves] = {};
    for (uint16_t i = 1; i < slave_count_; i++) {
        int16_t parent = -1;
        for (int16_t j = static_cast<int16_t>(i) - 1; j >= 0; j--) {
            int ports[3];
            const int n = downstream_ports(static_cast<uint16_t>(j), ports);
            if (claimed[j] < n) {
                parent = j;
                topology_.links[i].parent_port =
                    static_cast<int8_t>(ports[claimed[j]]);
                claimed[j]++;
                break;
            }
        }
        topology_.links[i].parent = parent;
        if (parent < 0) {
            TETHER_LOGW(TAG, "Slave[{}]: no parent port found, "
                        "topology broken", i);
        }
    }

    // ---- Phase 3: per-link and accumulated delays ---------------------
    for (uint16_t i = 0; i < slave_count_; i++) {
        DCLinkInfo& li = topology_.links[i];
        const DCPortInfo& pi = topology_.ports[i];

        // Time the latch frame spent inside this slave's subtree
        // (entry port -> return through the last downstream port).
        if (li.timing_valid) {
            uint32_t rt_max = pi.recv_time_ns[pi.entry_port];
            for (int p = 0; p < 4; p++) {
                if ((pi.active_port_mask & (1u << p)) &&
                    rt_diff(pi.recv_time_ns[p], rt_max) > 0) {
                    rt_max = pi.recv_time_ns[p];
                }
            }
            li.subtree_time_ns = static_cast<uint32_t>(
                std::max<int32_t>(0, rt_diff(rt_max, pi.recv_time_ns[pi.entry_port])));
        }

        const int16_t parent = li.parent;
        const uint32_t parent_delay =
            (parent >= 0) ? topology_.links[parent].total_delay_ns : 0;

        if (parent < 0) {
            li.total_delay_ns = 0;
        } else if (!li.timing_valid ||
                   !topology_.links[parent].timing_valid) {
            li.link_delay_ns = kFallbackLinkDelayNs;
            li.total_delay_ns = parent_delay + kFallbackLinkDelayNs;
        } else {
            const DCPortInfo& pp = topology_.ports[parent];
            const int pport = li.parent_port;

            // Port visited just before pport on the parent: the active
            // port with the largest receive time below rt[pport].
            int prev = pp.entry_port;
            for (int p = 0; p < 4; p++) {
                if (p == pport || !(pp.active_port_mask & (1u << p))) continue;
                if (rt_diff(pp.recv_time_ns[p], pp.recv_time_ns[pport]) < 0 &&
                    rt_diff(pp.recv_time_ns[p], pp.recv_time_ns[prev]) > 0) {
                    prev = p;
                }
            }

            const int32_t dt3 = rt_diff(pp.recv_time_ns[pport],
                                        pp.recv_time_ns[prev]);
            const int32_t dt1 = static_cast<int32_t>(li.subtree_time_ns);
            const int32_t dt2 = (prev != pp.entry_port)
                ? rt_diff(pp.recv_time_ns[prev], pp.recv_time_ns[pp.entry_port])
                : 0;

            int32_t wire = (dt3 - dt1) / 2;
            if (wire < 0) wire = 0;
            li.link_delay_ns = static_cast<uint32_t>(wire);
            li.total_delay_ns = parent_delay +
                static_cast<uint32_t>(std::max<int32_t>(0, dt2)) +
                li.link_delay_ns;
        }

        if (dc_debug_) {
            TETHER_LOGI(TAG, "Slave[{}]: parent={} port={} entry={} "
                        "link={} ns subtree={} ns total={} ns",
                     i, li.parent, li.parent_port, pi.entry_port,
                     li.link_delay_ns, li.subtree_time_ns, li.total_delay_ns);
        }
    }

    // ---- Phase 4: normalize to the reference clock ---------------------
    // 0x0928 holds the transmission delay from the DC reference clock to
    // the slave. Delays computed above are relative to the first slave;
    // rebase them on the reference. Slaves upstream of the reference get
    // 0 (they see the frame earlier; unsigned register, residual bias is
    // absorbed by the ESC drift compensation).
    const uint32_t ref_delay = topology_.links[reference_slave_].total_delay_ns;
    for (uint16_t i = 0; i < slave_count_; i++) {
        const int32_t rel = rt_diff(topology_.links[i].total_delay_ns, ref_delay);
        topology_.links[i].total_delay_ns =
            static_cast<uint32_t>(std::max<int32_t>(0, rel));
        slaves_[i].propagation_delay_ns = topology_.links[i].total_delay_ns;
    }
    return true;
}

bool EtherCATDC::writeSystemTimeDelay(uint16_t slave_index, uint32_t delay_ns) {
    if (slave_index >= slave_count_) {
        return false;
    }
    uint32_t delay_le = host_to_le32(delay_ns);
    return transport_.writeRegister(slave_index, toUInt16(DCRegisters::DCSysTxTime),
                                    &delay_le, sizeof(delay_le), 200);
}

// Program 0x0920 so the slave's system time equals the master clock.
// The value read from 0x0910 already includes whatever offset is
// currently programmed, so the old 0x0920 offset must be subtracted
// first — otherwise a stale offset from a previous run produces a wrong
// new offset (and a saturated System Time Difference register).
bool EtherCATDC::programSystemTimeOffset(uint16_t slave_index) {
    if (slave_index >= slave_count_) {
        return false;
    }

    uint8_t sys_bytes[8] = {0};
    if (!transport_.readRegister(slave_index, toUInt16(DCRegisters::DCSysTime),
                                 sys_bytes, sizeof(sys_bytes), 200)) {
        return false;
    }
    uint64_t sys_time = 0;
    for (int j = 7; j >= 0; j--) {
        sys_time = (sys_time << 8) | sys_bytes[j];
    }

    int64_t old_offset = 0;
    uint8_t off_bytes[8] = {0};
    if (transport_.readRegister(slave_index, toUInt16(DCRegisters::DCSysOffset),
                                off_bytes, sizeof(off_bytes), 200)) {
        uint64_t off_u = 0;
        for (int j = 7; j >= 0; j--) {
            off_u = (off_u << 8) | off_bytes[j];
        }
        old_offset = static_cast<int64_t>(off_u);
    }

    // local time = system time - old offset; new offset = master - local
    const int64_t local_time = static_cast<int64_t>(sys_time) - old_offset;
    const uint64_t master_time = getMasterTimeNs();
    const int64_t new_offset = static_cast<int64_t>(master_time) - local_time;

    slaves_[slave_index].offset_to_master_ns = local_time - static_cast<int64_t>(master_time);
    slaves_[slave_index].system_time_ns = sys_time;

    return writeSystemTimeOffset(slave_index, new_offset);
}

bool EtherCATDC::writeSystemTimeOffset(uint16_t slave_index, int64_t offset) {
    if (slave_index >= slave_count_) {
        return false;
    }

    uint8_t offset_bytes[8];
    uint64_t offset_u = static_cast<uint64_t>(offset);
    for (int i = 0; i < 8; i++) {
        offset_bytes[i] = static_cast<uint8_t>(offset_u & 0xFF);
        offset_u >>= 8;
    }

    return transport_.writeRegister(slave_index, toUInt16(DCRegisters::DCSysOffset),
                                     offset_bytes, sizeof(offset_bytes), 200);
}

// --------------------------------------------------------------------
// Convenience wrapper: read a DC register using the scoped enum
// --------------------------------------------------------------------
bool EtherCATDC::readRegister(uint16_t slave_index, DCRegisters reg, void* data, uint16_t size,
                              unsigned int timeout_ms) {
    if (slave_index >= slave_count_) return false;
    return transport_.readRegister(slave_index, toUInt16(reg), data, size, timeout_ms);
}

// --------------------------------------------------------------------
// Convenience wrapper: write a DC register using the scoped enum
// --------------------------------------------------------------------
bool EtherCATDC::writeRegister(uint16_t slave_index, DCRegisters reg, const void* data, uint16_t size,
                               unsigned int timeout_ms) {
    if (slave_index >= slave_count_) return false;
    return transport_.writeRegister(slave_index, toUInt16(reg), data, size, timeout_ms);
}


// Effective SYNC0 cycle time for a slave: per-slave override when present,
// otherwise the global sync0_cycle_time_ns.
static uint32_t sync0CycleFor(const EtherCAT::DCConfig& cfg, uint16_t slave_index)
{
    const auto it = cfg.sync0_cycle_time_ns_overrides.find(slave_index);
    return it != cfg.sync0_cycle_time_ns_overrides.end()
               ? it->second
               : cfg.sync0_cycle_time_ns;
}

// Program the SYNC0 start time of a single slave. Called BEFORE the
// sync unit is activated so the ESC never generates SYNC pulses from a
// stale start time, and so configuring one slave never rewrites the
// start times of previously configured slaves.
bool EtherCATDC::updateSyncStartTime(uint16_t slave_index) {
    if (slave_index >= slave_count_ || !slaves_[slave_index].dc_supported) {
        return false;
    }

    const uint32_t sync0_cycle_ns = sync0CycleFor(config_, slave_index);

    // Read the slave's current local DC System Time
    uint8_t sysTime[8] = {0};
    if (!transport_.readRegister(slave_index, toUInt16(DCRegisters::DCSysTime),
                                 sysTime, sizeof(sysTime), 200)) {
        TETHER_LOGW(TAG, "Slave[{}]: Failed to read DC SysTime", slave_index);
        return false;
    }

    uint64_t slave_time = 0;
    for (int j = 7; j >= 0; j--) {
        slave_time = (slave_time << 8) | sysTime[j];
    }

    // Set start time = current slave time + 10 cycle times (well in the future)
    uint64_t start_time = slave_time + static_cast<uint64_t>(sync0_cycle_ns) * 10;

    // Align to cycle boundary
    if (sync0_cycle_ns > 0) {
        start_time = ((start_time / sync0_cycle_ns) + 1)
                     * sync0_cycle_ns;
    }

    // Apply SYNC0 shift (offset from cycle boundary)
    if (config_.sync0_shift_ns > 0) {
        start_time += static_cast<uint64_t>(config_.sync0_shift_ns);
    }

    uint8_t start_bytes[8];
    uint64_t st = start_time;
    for (int j = 0; j < 8; j++) {
        start_bytes[j] = static_cast<uint8_t>(st & 0xFF);
        st >>= 8;
    }

    if (!transport_.writeRegister(slave_index, toUInt16(DCRegisters::DCStart0),
                                   start_bytes, sizeof(start_bytes), 200)) {
        TETHER_LOGW(TAG, "Slave[{}]: Failed to write SYNC0 start time", slave_index);
        return false;
    }

    slaves_[slave_index].sync0_start_time_ns = start_time;

    if (dc_debug_) {
        TETHER_LOGI(TAG, "Slave[{}]: SYNC0 start={} (delta={} ns)",
                 slave_index, (unsigned long long)start_time,
                 (unsigned long long)(start_time - slave_time));
    }
    return true;
}

bool EtherCATDC::configureSyncSignals(uint16_t slave_index) {
    if (slave_index >= slave_count_) {
        return false;
    }

    // Build sync activation register value from config flags
    uint8_t sync_act = DC_SYNCACT_ENA | DC_SYNCACT_AUTO_ACT;
    const uint32_t sync0_cycle_ns = sync0CycleFor(config_, slave_index);
    if (config_.enable_sync0 && sync0_cycle_ns > 0) {
        sync_act |= DC_SYNCACT_SYNC0_ENA;
        // Write SYNC0 cycle time (per-slave override when configured)
        uint32_t cycle0_le = host_to_le32(sync0_cycle_ns);
        transport_.writeRegister(slave_index, toUInt16(DCRegisters::DCCycle0),
                                  &cycle0_le, sizeof(cycle0_le), 200);
    }

    if (config_.enable_sync1 && config_.sync1_cycle_time_ns > 0) {
        sync_act |= DC_SYNCACT_SYNC1_ENA;
        // Write SYNC1 cycle time
        uint32_t cycle1_le = host_to_le32(config_.sync1_cycle_time_ns);
        transport_.writeRegister(slave_index, toUInt16(DCRegisters::DCCycle1),
                                  &cycle1_le, sizeof(cycle1_le), 200);
    }

    // Program the SYNC start time while the sync unit is still disabled.
    updateSyncStartTime(slave_index);

    // Activate SYNC last, with the configured signals and Auto-Activation
    // bit set — cyclic operation begins when system time reaches the
    // programmed start time.
    transport_.writeRegister(slave_index, toUInt16(DCRegisters::DCSyncAct),
                              &sync_act, sizeof(sync_act), 200);

    slaves_[slave_index].dc_active = true;

    return true;
}

bool EtherCATDC::sendSyncFrame() {
    if (reference_slave_ < 0) {
        return false;
    }
    const uint64_t master_ns = getMasterTimeNs();
    // A single broadcast (BWR) datagram reaches every slave in one pass.
    // Each DC slave compares the transmitted time plus its programmed
    // transmission delay (0x0928) against its local system time; the
    // resulting System Time Difference (0x092C) drives the ESC's own
    // drift compensation. Sending separate per-slave datagrams with one
    // host timestamp would ignore each slave's position in the chain
    // and the frame's propagation through it.
    return transport_.sendSyncDatagram(static_cast<uint16_t>(reference_slave_),
                                       toUInt16(DCRegisters::DCSysTime),
                                       &master_ns, sizeof(master_ns));
}

void EtherCATDC::readSyncConfig(uint16_t slave_index) {
    if (slave_index >= slave_count_) {
        return;
    }
    
    uint32_t sync0_cycle_le = 0;
    if (transport_.readRegister(slave_index, toUInt16(DCRegisters::DCCycle0),
                                 &sync0_cycle_le, sizeof(sync0_cycle_le), 200)) {
        uint32_t sync0_ns = le32_to_host(sync0_cycle_le);
        if (dc_debug_) {
            TETHER_LOGI(TAG, "Slave[{}] SYNC0 cycle: {} ns", slave_index, (unsigned long)sync0_ns);
        }
    }
}

bool EtherCATDC::reconfigureSync(uint16_t slave_index) {
    return configureSyncSignals(slave_index);
}

bool EtherCATDC::synchronizeSlaveClock(uint16_t slave_index) {
    if (slave_index >= slave_count_ || !slaves_[slave_index].dc_supported) {
        return false;
    }

    if (!programSystemTimeOffset(slave_index)) {
        TETHER_LOGW(TAG, "Slave[{}]: system-time offset re-sync failed", slave_index);
        return false;
    }

    // Re-arm SYNC0 against the corrected time base — any start time
    // programmed while the slave carried a stale offset targets the
    // wrong epoch.
    if (slaves_[slave_index].dc_active) {
        updateSyncStartTime(slave_index);
    }

    TETHER_LOGI(TAG, "Slave[{}]: system-time offset re-synced "
                "(offset_to_master={} ns)", slave_index,
                static_cast<long long>(slaves_[slave_index].offset_to_master_ns));
    return true;
}

} // namespace EtherCAT
