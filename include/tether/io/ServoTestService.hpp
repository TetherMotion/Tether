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

#include "tether/io/Function.hpp"
#include "tether/io/Registry.hpp"
#include "tether/io/SchemaCatalog.hpp"
#include "tether/io/ServoProfile.hpp"
#include "tether/motion/AxisScaling.hpp"
#include "tether/servo/Rig.hpp"
#include "tether/servo/RunStore.hpp"
#include "tether/servo/TestExecutor.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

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

private:
    // -- handlers ---------------------------------------------------------
    io::FunctionCallResult handleCapabilities(
        const std::vector<io::FunctionArgument>& args,
        const io::FunctionInvokeContext& ctx);
    io::FunctionCallResult handleTestsList(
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

    // -- helpers ----------------------------------------------------------
    bool requireRole(const io::FunctionInvokeContext& ctx,
                     tether::io::machine::Role minRole,
                     io::FunctionCallResult& result) const;
    io::FunctionCallResult controlResult(bool ok, const std::string& message,
                                         double appliedValue = 0.0) const;
    std::vector<uint8_t> encodeTraceArray() const;

    tether::servo::IServoRig& rig_;
    tether::servo::RunStore& store_;
    tether::servo::TestExecutor exec_;
    tether::motion::MachineEnvelope envelope_;

    mutable std::mutex mtx_;       ///< guards envelope_
    std::atomic<bool> tickerRun_{false};
    std::thread ticker_;
    double tickerDtSec_ = 0.001;
};

} // namespace tether::io::servo
