#pragma once

/**
 * @file ServoTestService.hpp
 * @brief machine.servo.* IO surface for the servo testbench
 *        (ServoMagigianPlan §2.9).
 *
 * Owns a TestExecutor + RunStore pair over an IServoRig and registers the
 * full function/signal catalog: capabilities, tests.list, axes.get/
 * configure, validate, arm/start/pause/resume/abort, override.set,
 * torquelimit.set, status, runs.list, run.info/export/delete/pin/compare,
 * storage.get/configure, and the machine.servo.trace live signal.
 *
 * Wire encoding is the tagged-struct layout declared by ServoProfile.hpp;
 * payloads are hand-encoded (same convention as MachineService).
 *
 * Threading: function callbacks run on the session/IO thread; tick() is
 * the executor's cyclic entry — drive it from the server's control loop
 * or let setTickerHz() spawn a dedicated thread (simulation/demo use).
 */

#include "tether/io/EventJournal.hpp"
#include "tether/io/Function.hpp"
#include "tether/io/MachineControl.hpp"
#include "tether/io/Registry.hpp"
#include "tether/io/RingStreamSource.hpp"
#include "tether/io/SchemaCatalog.hpp"
#include "tether/io/ServoProfile.hpp"
#include "tether/motion/AxisScaling.hpp"
#include "tether/servo/Rig.hpp"
#include "tether/servo/RunStore.hpp"
#include "tether/servo/TestExecutor.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>

namespace tether::io::servo {

class ServoTestService {
public:
    /**
     * @param rig      Axis/drive abstraction (must outlive the service).
     * @param store    Persistent run store (must outlive the service).
     * @param envelope Machine scaling + hard limits; mutable via
     *                 machine.servo.axes.configure.
     * @param tickDtSec Nominal executor tick [s] (default 1 ms).
     */
    ServoTestService(tether::servo::IServoRig& rig,
                     tether::servo::RunStore& store,
                     tether::motion::MachineEnvelope envelope,
                     double tickDtSec = 0.001);
    ~ServoTestService();
    ServoTestService(const ServoTestService&) = delete;
    ServoTestService& operator=(const ServoTestService&) = delete;

    /// Direct executor access (tests, host integration).
    tether::servo::TestExecutor& executor() { return exec_; }
    const tether::servo::TestExecutor& executor() const { return exec_; }
    tether::servo::RunStore& store() { return store_; }

    /**
     * Live-trace ring source for io::Server::Config::ringSources. Rows are
     * [u64 timestamp][varint len][raw RunSample] — the RunSample payload is
     * byte-identical to .bin file rows (format symmetry, plan §2.8.1).
     * Inactive (produce() short-circuits) until a session binds it.
     */
    io::IRingStreamSource* traceRingSource() { return &traceRing_; }

    /**
     * Register every machine.servo.* function + the trace signal.
     * Requires the servo schema nodes to be installed in `catalog`
     * (appendServoSchemas + resolveSchemaDigests before catalog.install).
     */
    bool install(Registry& registry, const SchemaCatalog& catalog);

    // ---- cyclic context -------------------------------------------------

    /** Forward one executor tick. Safe to call from any thread. */
    void tick(double dtSeconds, uint64_t nowUs);

    /**
     * Drive tick() from an internal thread at `hz` (0 disables — the
     * default; the host then calls tick() itself). Intended for the
     * simulated/example server; a real EtherCAT rig should tick from the
     * master cycle instead.
     */
    void setTickerHz(double hz);

    // -- optional integrations (ServoMagigianPlan §2.9 hardening) ---------

    /**
     * Attach the shared machine ControlAuthority. When set, every
     * motion-affecting function (axes.configure, validate, arm, start,
     * pause, resume, abort, override.set, torquelimit.set) requires the
     * calling session to hold the lease scope (default "machine").
     * Pass nullptr to disable lease enforcement (unit tests, embedded).
     */
    void setAuthority(tether::io::machine::ControlAuthority* authority);

    /**
     * Attach the shared OperationTracker. When set, arm() opens an
     * operation entry and tick() drives its progress/terminal state so
     * the machine.operation.* views work unchanged.
     */
    void setOperations(tether::io::machine::OperationTracker* operations);

    /** Attach the shared EventJournal for servo audit events. */
    void setAuditJournal(tether::io::EventJournal* journal);

    /** Lease scope checked by requireLease (default "machine"). */
    void setLeaseScope(std::string scope) { leaseScope_ = std::move(scope); }

    /**
     * Override the microsecond clock used for rate limiting, audit
     * journal timestamps and the internal ticker's tick timestamp.
     * Defaults to steady_clock. Tests inject a fake clock so rate
     * limits advance deterministically with simulated time.
     */
    void setNowFn(std::function<uint64_t()> fn) { nowFn_ = std::move(fn); }

    /**
     * Call when a session disconnects: finishes the active operation entry
     * if it was owned by that session. Lease release is the shared
     * ControlAuthority's job (releaseAll) — the host calls both.
     */
    void onSessionDisconnect(const std::string& sessionId);

private:
    // -- handlers ---------------------------------------------------------
    io::FunctionCallResult handleCapabilities(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleTestsList(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleSequencesList(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleAxesGet(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleAxesConfigure(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleValidate(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleArm(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleStart(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handlePause(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleResume(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleAbort(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleOverrideSet(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleTorqueLimitSet(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleStatus(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleRunsList(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleRunInfo(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleRunExport(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleRunDelete(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleRunPin(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleRunCompare(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleStorageGet(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleStorageConfigure(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleTuneAnalyze(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleHeatmapBuild(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);

    // -- helpers ----------------------------------------------------------
    bool requireRole(const io::FunctionInvokeContext& ctx,
                     tether::io::machine::Role minRole,
                     io::FunctionCallResult& result) const;
    /** Lease check — no-op when no ControlAuthority is attached. */
    bool requireLease(const io::FunctionInvokeContext& ctx,
                      io::FunctionCallResult& result) const;
    /** Per-function minimum-interval throttle for mutating calls. */
    bool allowRate(const char* fnName, uint64_t minIntervalUs,
                   io::FunctionCallResult& result);
    void journal(const char* eventType, io::EventSeverity severity,
                 const std::string& description);
    /** Mirror executor state into the OperationTracker entry. */
    void syncOperation();
    io::FunctionCallResult controlResult(bool ok, const std::string& message,
                                         double appliedValue = 0.0) const;
    std::vector<uint8_t> encodeTraceArray() const;

    /// Push one recorded sample into the trace ring (executor observer).
    void pushTraceRow(const tether::servo::RunSample& sample);

    tether::servo::IServoRig& rig_;
    tether::servo::RunStore& store_;
    tether::servo::TestExecutor exec_;
    tether::motion::MachineEnvelope envelope_;

    // Optional shared services (all may be nullptr).
    tether::io::machine::ControlAuthority* authority_ = nullptr;
    tether::io::machine::OperationTracker* operations_ = nullptr;
    tether::io::EventJournal* auditJournal_ = nullptr;
    std::string leaseScope_ = "machine";
    std::string activeOpId_;

    mutable std::mutex mtx_;       ///< guards envelope_
    std::mutex rateMtx_;           ///< guards lastCallUs_
    std::unordered_map<std::string, uint64_t> lastCallUs_;
    std::atomic<bool> tickerRun_{false};
    std::thread ticker_;
    double tickerDtSec_ = 0.001;
    std::function<uint64_t()> nowFn_ = [] {
        return static_cast<uint64_t>(std::chrono::duration_cast<
            std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
    };

    /// Live-trace ring: raw RunSample rows for ring-bound streaming.
    static constexpr size_t kTraceRingBytes = 128 * 1024;
    io::VarRingStreamSource<0> traceRing_{kTraceRingBytes};
};

} // namespace tether::io::servo
