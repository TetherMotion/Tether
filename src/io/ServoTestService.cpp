// SPDX-License-Identifier: Apache-2.0 OR MPL-2.0
/**
 * @file ServoTestService.cpp
 * @brief machine.servo.* IO surface implementation (ServoMagigianPlan §2.9).
 *
 * Tagged-struct wire codec uses the shared io/detail/TaggedWire.hpp helpers;
 * the schema contract lives in ServoProfile.hpp. All callbacks run on the
 * session/IO thread — never inside the executor tick.
 */

#include "tether/io/ServoTestService.hpp"
#include "tether/io/detail/TaggedWire.hpp"

#include "tether/livetune/PerformanceHeatmap.hpp"
#include "tether/livetune/ServoTestCatalog.hpp"
#include "tether/livetune/SystemIdentifier.hpp"
#include "tether/servo/RunMetrics.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace tether::io::servo {
namespace {

// ---------------------------------------------------------------------------
// Tagged-struct wire codec — shared helpers live in io/detail/TaggedWire.hpp
// (same layout as machine.cia402.v1 payloads).
// ---------------------------------------------------------------------------

using io::detail::encodeArray;
using io::detail::encodeTagged;
using io::detail::fieldBytes;
using io::detail::fieldScalar;
using io::detail::getBool;
using io::detail::getScalar;
using io::detail::getString;
using io::detail::parseTagged;
using FieldList = io::detail::FieldList;

/// NUL-terminated string truncated to the schema's maxBytes bound.
std::vector<uint8_t> strBytes(std::string_view value, size_t maxLen = 500) {
    if (value.size() > maxLen) value = value.substr(0, maxLen);
    std::vector<uint8_t> bytes(value.begin(), value.end());
    bytes.push_back(0);
    return bytes;
}

/// Upper bound on one run.export chunk payload [bytes]; keeps the tagged
/// response comfortably below the 1 MiB IO message limit.
constexpr size_t kMaxExportChunkBytes = 512 * 1024;

// Varint reader shared by the decoders below.
struct Reader {
    const std::vector<uint8_t>& b;
    size_t pos = 0;
    std::optional<uint64_t> varint() {
        uint64_t v = 0;
        for (unsigned i = 0; i < 10; ++i) {
            if (pos >= b.size()) return std::nullopt;
            const uint8_t byte = b[pos++];
            if (i == 9 && byte > 1) return std::nullopt;
            v |= static_cast<uint64_t>(byte & 0x7F) << (i * 7U);
            if ((byte & 0x80) == 0) return v;
        }
        return std::nullopt;
    }
    std::optional<std::vector<uint8_t>> take(size_t n) {
        if (n > b.size() - pos) return std::nullopt;
        std::vector<uint8_t> out(b.begin() + static_cast<ptrdiff_t>(pos),
                                 b.begin() + static_cast<ptrdiff_t>(pos + n));
        pos += n;
        return out;
    }
};

/** Split an encodeArray() payload into its raw element byte strings. */
bool decodeArrayElements(const std::vector<uint8_t>& bytes,
                         std::vector<std::vector<uint8_t>>& elements,
                         size_t maxCount = 4096) {
    Reader r{bytes};
    const auto count = r.varint();
    if (!count || *count > maxCount) return false;
    elements.clear();
    elements.reserve(*count);
    for (uint64_t i = 0; i < *count; ++i) {
        const auto len = r.varint();
        if (!len || *len > bytes.size() - r.pos) return false;
        auto e = r.take(static_cast<size_t>(*len));
        if (!e) return false;
        elements.push_back(std::move(*e));
    }
    return r.pos == bytes.size();
}

bool getF64(const std::vector<uint8_t>& bytes, double& value) {
    uint64_t bits = 0;
    if (!getScalar(bytes, bits)) return false;
    value = std::bit_cast<double>(bits);
    return true;
}

const std::vector<uint8_t>* field(const std::map<uint32_t, std::vector<uint8_t>>& f,
                                 uint32_t key) {
    const auto it = f.find(key);
    return it == f.end() ? nullptr : &it->second;
}

template <typename T>
std::vector<uint8_t> encodeScalarArray(const std::vector<T>& values) {
    std::vector<std::vector<uint8_t>> elems;
    elems.reserve(values.size());
    for (const auto& v : values) elems.push_back(fieldScalar(v));
    return encodeArray(elems);
}

std::vector<uint8_t> encodeF64Array(const std::vector<double>& values) {
    std::vector<std::vector<uint8_t>> elems;
    elems.reserve(values.size());
    for (double v : values) elems.push_back(fieldScalar(v));
    return encodeArray(elems);
}

std::vector<uint8_t> encodeStringArray(const std::vector<std::string>& values,
                                       size_t maxLen = 120) {
    std::vector<std::vector<uint8_t>> elems;
    elems.reserve(values.size());
    for (const auto& v : values) elems.push_back(strBytes(v, maxLen));
    return encodeArray(elems);
}

// ---------------------------------------------------------------------------
// Enum → wire names
// ---------------------------------------------------------------------------

const char* execStateName(tether::servo::ExecState s) {
    using S = tether::servo::ExecState;
    switch (s) {
        case S::Idle:        return "idle";
        case S::Armed:       return "armed";
        case S::Running:     return "running";
        case S::PausedUser:  return "paused_user";
        case S::StallFrozen: return "stall_frozen";
        case S::Completing:  return "completing";
        case S::Completed:   return "completed";
        case S::Aborted:     return "aborted";
        case S::Faulted:     return "faulted";
    }
    return "unknown";
}

const char* execEndStateName(tether::servo::ExecEndState s) {
    using E = tether::servo::ExecEndState;
    switch (s) {
        case E::None:          return "none";
        case E::Completed:     return "completed";
        case E::AbortedUser:   return "aborted_user";
        case E::AbortedStall:  return "aborted_stall";
        case E::AbortedLag:    return "aborted_lag";
        case E::Faulted:       return "faulted";
        case E::Interrupted:   return "interrupted";
    }
    return "unknown";
}

const char* testKindName(LiveTune::TestKind kind) {
    if (const auto* spec = LiveTune::findTestSpec(kind))
        return spec->name.c_str();
    return "unknown";
}

// ---------------------------------------------------------------------------
// Struct encoders (tagged layout == ServoProfile.hpp field order)
// ---------------------------------------------------------------------------

std::vector<uint8_t> encodeScaling(const tether::motion::AxisScalingConfig& c) {
    return encodeTagged({
        {1, fieldScalar(c.mmPerRevolution)},
        {2, fieldScalar(c.countsPerRevolution)},
        {3, fieldScalar(c.gearRatio)},
        {4, fieldScalar(c.direction)},
        {5, fieldScalar(c.countsPerMm())},
    });
}

std::vector<uint8_t> encodeLimits(const tether::motion::AxisLimits& l) {
    return encodeTagged({
        {1,  fieldScalar(l.minPositionMm)},
        {2,  fieldScalar(l.maxPositionMm)},
        {3,  fieldScalar(l.maxVelocityMmPerSec)},
        {4,  fieldScalar(l.maxAccelerationMmPerSec2)},
        {5,  fieldScalar(l.maxTorquePercent)},
        {6,  fieldScalar(l.followingErrorAbortMm)},
        {7,  fieldScalar(l.stallTorqueFraction)},
        {8,  fieldScalar(l.stallVelocityEpsMmPerSec)},
        {9,  fieldScalar(l.stallPauseAfterMs)},
        {10, fieldScalar(l.stallAbortAfterMs)},
    });
}

std::vector<uint8_t> encodeFeedback(const tether::servo::AxisFeedback& fb) {
    return encodeTagged({
        {1, fieldScalar(fb.positionMm)},
        {2, fieldScalar(fb.velocityMmPerSec)},
        {3, fieldScalar(fb.torquePercent)},
        {4, fieldScalar(fb.enabled)},
        {5, fieldScalar(fb.faulted)},
        {6, fieldScalar(fb.statuswordRaw)},
    });
}

std::vector<uint8_t> encodeTestConfig(const LiveTune::TestConfig& cfg) {
    std::vector<uint8_t> axes, observe;
    for (uint8_t a : cfg.axes) axes.push_back(static_cast<uint8_t>(a));
    for (uint8_t a : cfg.observeAxes) observe.push_back(static_cast<uint8_t>(a));
    std::vector<std::vector<uint8_t>> centerElems, paramElems;
    for (double c : cfg.centerMm) centerElems.push_back(fieldScalar(c));
    for (const auto& [k, v] : cfg.params) {
        paramElems.push_back(encodeTagged({
            {1, strBytes(k, 60)},
            {2, fieldScalar(v)},
        }));
    }
    return encodeTagged({
        {1, strBytes(testKindName(cfg.kind), 60)},
        {2, encodeScalarArray(axes)},
        {3, encodeScalarArray(observe)},
        {4, encodeArray(centerElems)},
        {5, encodeArray(paramElems)},
        {6, fieldScalar(cfg.durationSec)},
        {7, fieldScalar(cfg.sampleRateHz)},
    });
}

std::vector<uint8_t> encodeValidationReport(
    const tether::servo::ValidationReport& r) {
    std::vector<std::string> violations = r.violations;
    return encodeTagged({
        {1, fieldScalar(r.ok)},
        {2, encodeStringArray(violations)},
        {3, fieldScalar(r.peakVelMmPerSec)},
        {4, fieldScalar(r.peakAccelMmPerSec2)},
        {5, fieldScalar(r.durationSec)},
        {6, fieldScalar(static_cast<uint64_t>(r.estSamples))},
    });
}

std::vector<uint8_t> encodeExecStatus(const tether::servo::ExecStatus& s) {
    std::vector<uint8_t> stalled, frozen;
    std::vector<double> torque;
    for (size_t i = 0; i < tether::servo::kMaxServoAxes; ++i) {
        stalled.push_back(static_cast<uint8_t>(s.stalled[i] ? 1 : 0));
        frozen.push_back(static_cast<uint8_t>(s.frozen[i] ? 1 : 0));
        torque.push_back(s.torqueLimitPercent[i]);
    }
    return encodeTagged({
        {1,  strBytes(execStateName(s.state), 30)},
        {2,  fieldScalar(s.runId)},
        {3,  fieldScalar(s.tauSec)},
        {4,  fieldScalar(s.durationSec)},
        {5,  fieldScalar(s.speedOverride)},
        {6,  encodeScalarArray(stalled)},
        {7,  encodeScalarArray(frozen)},
        {8,  encodeF64Array(torque)},
        {9,  strBytes(s.endReason, 120)},
        {10, fieldScalar(static_cast<uint64_t>(s.sampleCount))},
    });
}

std::vector<uint8_t> encodeControlResult(bool ok, uint64_t runId,
                                         tether::servo::ExecState state,
                                         const std::string& message,
                                         double appliedValue) {
    return encodeTagged({
        {1, fieldScalar(ok)},
        {2, fieldScalar(runId)},
        {3, strBytes(execStateName(state), 30)},
        {4, strBytes(message, 500)},
        {5, fieldScalar(appliedValue)},
    });
}

std::vector<uint8_t> encodeRunListEntry(const tether::servo::RunListEntry& e) {
    return encodeTagged({
        {1,  fieldScalar(e.runId)},
        {2,  fieldScalar(e.startedUs)},
        {3,  fieldScalar(e.endedUs)},
        {4,  strBytes(execEndStateName(e.endState), 30)},
        {5,  strBytes(e.testName, 120)},
        {6,  fieldScalar(e.axisCount)},
        {7,  fieldScalar(static_cast<uint64_t>(e.sampleCount))},
        {8,  fieldScalar(e.totalBytes)},
        {9,  fieldScalar(e.pinned)},
        {10, fieldScalar(e.partial)},
    });
}

void encodeMetricPairArrays(
    const tether::servo::MetricsResult& m,
    std::vector<std::vector<uint8_t>>& scalarElems,
    std::vector<std::vector<uint8_t>>& textElems) {
    scalarElems.clear();
    textElems.clear();
    for (const auto& [k, v] : m.scalars) {
        scalarElems.push_back(encodeTagged({
            {1, strBytes(k, 120)},
            {2, fieldScalar(v)},
        }));
    }
    for (const auto& [k, v] : m.texts) {
        textElems.push_back(encodeTagged({
            {1, strBytes(k, 120)},
            {2, strBytes(v, 500)},
        }));
    }
}

std::vector<uint8_t> encodeRunInfo(const tether::servo::RunRecord& rec,
                                   size_t sampleCount) {
    const auto& h = rec.header;
    std::vector<std::vector<uint8_t>> scalarElems, textElems, eventElems;
    encodeMetricPairArrays(rec.metrics, scalarElems, textElems);
    for (const auto& e : rec.events) {
        eventElems.push_back(encodeTagged({
            {1, fieldScalar(e.timestampUs)},
            {2, strBytes(e.kind, 60)},
            {3, strBytes(e.detail, 500)},
        }));
    }
    std::vector<double> torque(h.torqueLimitPercentPerAxis.begin(),
                               h.torqueLimitPercentPerAxis.end());
    return encodeTagged({
        {1,  fieldScalar(h.runId)},
        {2,  fieldScalar(h.startedUs)},
        {3,  fieldScalar(h.endedUs)},
        {4,  strBytes(execEndStateName(h.endState), 30)},
        {5,  fieldScalar(h.pinned)},
        {6,  fieldScalar(h.partial)},
        {7,  fieldScalar(rec.sealed)},
        {8,  encodeTestConfig(h.config)},
        {9,  fieldScalar(h.speedOverrideFinal)},
        {10, encodeF64Array(torque)},
        {11, fieldScalar(static_cast<uint64_t>(sampleCount))},
        {12, encodeArray(scalarElems)},
        {13, encodeArray(textElems)},
        {14, encodeArray(eventElems)},
    });
}

// ---------------------------------------------------------------------------
// Struct decoders
// ---------------------------------------------------------------------------

/** Decode a fixed-size scalar-array field (U8 elements etc.). */
template <typename T>
bool decodeScalarArrayField(const std::vector<uint8_t>& bytes,
                            std::vector<T>& out, size_t maxCount = 1024) {
    std::vector<std::vector<uint8_t>> elems;
    if (!decodeArrayElements(bytes, elems, maxCount)) return false;
    out.clear();
    out.reserve(elems.size());
    for (const auto& e : elems) {
        T v{};
        if (!getScalar(e, v)) return false;
        out.push_back(v);
    }
    return true;
}

/** Decode an F64 array field (elements are 8-byte bit patterns). */
bool decodeF64ArrayField(const std::vector<uint8_t>& bytes,
                         std::vector<double>& out, size_t maxCount = 1024) {
    std::vector<std::vector<uint8_t>> elems;
    if (!decodeArrayElements(bytes, elems, maxCount)) return false;
    out.clear();
    out.reserve(elems.size());
    for (const auto& e : elems) {
        double v = 0.0;
        if (!getF64(e, v)) return false;
        out.push_back(v);
    }
    return true;
}

bool decodeStringArrayField(const std::vector<uint8_t>& bytes,
                            std::vector<std::string>& out,
                            size_t maxCount = 1024, size_t maxLen = 500) {
    std::vector<std::vector<uint8_t>> elems;
    if (!decodeArrayElements(bytes, elems, maxCount)) return false;
    out.clear();
    out.reserve(elems.size());
    for (const auto& e : elems) {
        std::string v;
        if (!getString(e, v, maxLen)) return false;
        out.push_back(std::move(v));
    }
    return true;
}

/**
 * Decode a TestConfigV1 tagged struct.
 * @return false on malformed input; `error` receives the reason.
 */
bool decodeTestConfig(const std::vector<uint8_t>& bytes,
                      LiveTune::TestConfig& cfg, std::string& error) {
    std::map<uint32_t, std::vector<uint8_t>> f;
    if (!parseTagged(bytes, f)) { error = "TestConfigV1 payload is malformed"; return false; }

    std::string kindName;
    if (const auto* v = field(f, 1); !v || !getString(*v, kindName, 60)) {
        error = "kind is missing or invalid"; return false;
    }
    const auto* spec = [&]() -> const LiveTune::TestSpec* {
        for (const auto& s : LiveTune::servoTestCatalog())
            if (s.name == kindName) return &s;
        return nullptr;
    }();
    if (!spec) { error = "unknown test kind: " + kindName; return false; }
    cfg.kind = spec->kind;

    std::vector<uint8_t> axes, observe;
    if (const auto* v = field(f, 2); !v ||
        !decodeScalarArrayField(*v, axes, 16)) {
        error = "axes is missing or invalid"; return false;
    }
    if (const auto* v = field(f, 3); v &&
        !decodeScalarArrayField(*v, observe, 16)) {
        error = "observe_axes is invalid"; return false;
    }
    cfg.axes.assign(axes.begin(), axes.end());
    cfg.observeAxes.assign(observe.begin(), observe.end());

    if (const auto* v = field(f, 4)) {
        std::vector<double> center;
        if (!decodeF64ArrayField(*v, center, 8) || center.size() != 3) {
            error = "center_mm must have exactly 3 elements"; return false;
        }
        cfg.centerMm = {center[0], center[1], center[2]};
    }

    if (const auto* v = field(f, 5)) {
        std::vector<std::vector<uint8_t>> elems;
        if (!decodeArrayElements(*v, elems, 64)) {
            error = "params is malformed"; return false;
        }
        cfg.params.clear();
        for (const auto& e : elems) {
            std::map<uint32_t, std::vector<uint8_t>> pf;
            if (!parseTagged(e, pf)) { error = "param entry malformed"; return false; }
            const auto* k = field(pf, 1);
            const auto* val = field(pf, 2);
            std::string key;
            double value = 0.0;
            if (!k || !val || !getString(*k, key, 60) || !getF64(*val, value)) {
                error = "param entry missing key/value"; return false;
            }
            cfg.params[key] = value;
        }
    }

    if (const auto* v = field(f, 6)) {
        if (!getF64(*v, cfg.durationSec)) { error = "duration_sec invalid"; return false; }
    }
    if (const auto* v = field(f, 7)) {
        if (!getF64(*v, cfg.sampleRateHz)) { error = "sample_rate_hz invalid"; return false; }
    }
    return true;
}

/** Decode AxesConfigureRequestV1 {axis, scaling?, limits?}. */
bool decodeAxesConfigureRequest(
    const std::vector<uint8_t>& bytes, uint8_t& axis,
    std::optional<tether::motion::AxisScalingConfig>& scaling,
    std::optional<tether::motion::AxisLimits>& limits,
    std::string& error) {
    std::map<uint32_t, std::vector<uint8_t>> f;
    if (!parseTagged(bytes, f)) { error = "request payload is malformed"; return false; }
    const auto* a = field(f, 1);
    if (!a) { error = "axis is missing"; return false; }
    uint8_t axisV = 0;
    if (!getScalar(*a, axisV)) { error = "axis is invalid"; return false; }
    axis = axisV;

    scaling.reset();
    limits.reset();
    if (const auto* v = field(f, 2)) {
        std::map<uint32_t, std::vector<uint8_t>> sf;
        if (!parseTagged(*v, sf)) { error = "scaling payload malformed"; return false; }
        tether::motion::AxisScalingConfig c;
        double d;
        if (const auto* p = field(sf, 1); p && getF64(*p, d)) c.mmPerRevolution = d;
        if (const auto* p = field(sf, 2); p && getF64(*p, d)) c.countsPerRevolution = d;
        if (const auto* p = field(sf, 3); p && getF64(*p, d)) c.gearRatio = d;
        if (const auto* p = field(sf, 4); p) {
            int32_t dir = 0;
            if (!getScalar(*p, dir) || (dir != 1 && dir != -1)) {
                error = "scaling.direction must be +1 or -1"; return false;
            }
            c.direction = dir;
        }
        // counts_per_mm (field 5) is derived — never taken from the wire.
        scaling = c;
    }
    if (const auto* v = field(f, 3)) {
        std::map<uint32_t, std::vector<uint8_t>> lf;
        if (!parseTagged(*v, lf)) { error = "limits payload malformed"; return false; }
        tether::motion::AxisLimits l;
        double d;
        auto get = [&](uint32_t key, double& out) {
            const auto* p = field(lf, key);
            return p && getF64(*p, out);
        };
        if (!get(1, l.minPositionMm) || !get(2, l.maxPositionMm) ||
            !get(3, l.maxVelocityMmPerSec) ||
            !get(4, l.maxAccelerationMmPerSec2) ||
            !get(5, l.maxTorquePercent) ||
            !get(6, l.followingErrorAbortMm) ||
            !get(7, l.stallTorqueFraction) ||
            !get(8, l.stallVelocityEpsMmPerSec) ||
            !get(9, l.stallPauseAfterMs) ||
            !get(10, l.stallAbortAfterMs)) {
            error = "limits payload is incomplete"; return false;
        }
        limits = l;
    }
    if (!scaling && !limits) { error = "nothing to configure"; return false; }
    return true;
}

std::vector<uint8_t> encodeStorageStatusPayload(
    const tether::servo::RunStore& store) {
    const auto policy = store.policy();
    uint64_t usedBytes = 0;
    size_t runCount = 0;
    for (const auto& e : store.list()) {
        usedBytes += e.totalBytes;
        ++runCount;
    }
    return encodeTagged({
        {1, strBytes(store.dataDir().string(), 500)},
        {2, encodeTagged({
            {1, fieldScalar(static_cast<uint64_t>(policy.maxRuns))},
            {2, fieldScalar(policy.maxTotalBytes)},
            {3, fieldScalar(static_cast<uint32_t>(policy.maxAgeDays))},
            {4, fieldScalar(usedBytes)},
            {5, fieldScalar(static_cast<uint64_t>(runCount))},
        })},
        {3, fieldScalar(usedBytes)},
        {4, fieldScalar(static_cast<uint64_t>(runCount))},
    });
}

} // namespace

// ---------------------------------------------------------------------------
// ServoTestService
// ---------------------------------------------------------------------------

ServoTestService::ServoTestService(tether::servo::IServoRig& rig,
                                   tether::servo::RunStore& store,
                                   tether::motion::MachineEnvelope envelope,
                                   double tickDtSec)
    : rig_(rig), store_(store), exec_(rig, store, envelope, tickDtSec),
      envelope_(std::move(envelope)), tickerDtSec_(tickDtSec) {}

ServoTestService::~ServoTestService() {
    tickerRun_ = false;
    if (ticker_.joinable()) ticker_.join();
}

void ServoTestService::setAuthority(
    tether::io::machine::ControlAuthority* authority) {
    authority_ = authority;
}

void ServoTestService::setOperations(
    tether::io::machine::OperationTracker* operations) {
    operations_ = operations;
}

void ServoTestService::setAuditJournal(tether::io::EventJournal* journal) {
    auditJournal_ = journal;
}

void ServoTestService::tick(double dtSeconds, uint64_t now) {
    exec_.tick(dtSeconds, now);
    syncOperation();
}

void ServoTestService::setTickerHz(double hz) {
    tickerRun_ = false;
    if (ticker_.joinable()) ticker_.join();
    if (hz <= 0.0) return;
    tickerRun_ = true;
    const double dt = 1.0 / hz;
    ticker_ = std::thread([this, dt] {
        while (tickerRun_.load(std::memory_order_relaxed)) {
            tick(dt, nowFn_());
            std::this_thread::sleep_for(
                std::chrono::duration<double>(dt));
        }
    });
}

// ---------------------------------------------------------------------------
// Role gate
// ---------------------------------------------------------------------------

bool ServoTestService::requireRole(
    const io::FunctionInvokeContext& ctx, tether::io::machine::Role minRole,
    io::FunctionCallResult& result) const {
    using machine::Role;
    if (!ctx.identity.authenticated ||
        static_cast<int>(ctx.identity.role) < static_cast<int>(minRole)) {
        result.errorMessage = "servo control requires an authenticated "
            "session with sufficient role";
        return false;
    }
    return true;
}

bool ServoTestService::requireLease(
    const io::FunctionInvokeContext& ctx, io::FunctionCallResult& result) const {
    if (!authority_) return true;  // enforcement only when attached
    if (!ctx.identity.authenticated || ctx.identity.sessionId.empty()) {
        result.errorMessage = "servo control requires an authenticated session";
        return false;
    }
    const auto lease = authority_->current(leaseScope_);
    if (!lease || lease->ownerSession != ctx.identity.sessionId) {
        result.errorMessage = "servo control requires the \"" + leaseScope_ +
            "\" authority lease held by this session";
        return false;
    }
    return true;
}

bool ServoTestService::allowRate(const char* fnName, uint64_t minIntervalUs,
                                 io::FunctionCallResult& result) {
    const uint64_t now = nowFn_();
    std::lock_guard<std::mutex> lk(rateMtx_);
    auto& last = lastCallUs_[fnName];
    if (last != 0 && now - last < minIntervalUs) {
        result.errorMessage = std::string(fnName) +
            " rate limited: minimum interval not elapsed";
        return false;
    }
    last = now;
    return true;
}

void ServoTestService::journal(const char* eventType,
                               io::EventSeverity severity,
                               const std::string& description) {
    if (!auditJournal_) return;
    try {
        auditJournal_->append({0, nowFn_(), 0, eventType, "machine.servo",
                               severity, 0, description});
    } catch (...) {
        // Journal failure must never break a control call.
    }
}

void ServoTestService::onSessionDisconnect(const std::string& sessionId) {
    if (!operations_ || activeOpId_.empty()) return;
    const auto op = operations_->get(activeOpId_);
    if (op && op->ownerSession == sessionId) {
        operations_->finish(activeOpId_, machine::OperationState::Cancelled,
                            "session disconnected");
        activeOpId_.clear();
    }
}

void ServoTestService::syncOperation() {
    if (!operations_ || activeOpId_.empty()) return;
    const auto status = exec_.status();
    using machine::OperationState;
    switch (status.state) {
        case tether::servo::ExecState::Running:
        case tether::servo::ExecState::Armed:
        case tether::servo::ExecState::PausedUser:
        case tether::servo::ExecState::StallFrozen:
        case tether::servo::ExecState::Completing: {
            if (status.durationSec > 0.0) {
                const uint8_t progress = static_cast<uint8_t>(std::clamp(
                    status.tauSec / status.durationSec * 100.0, 0.0, 99.0));
                operations_->update(activeOpId_, progress,
                                    "tau " + std::to_string(status.tauSec).substr(0, 8));
            }
            break;
        }
        case tether::servo::ExecState::Completed:
            operations_->finish(activeOpId_, OperationState::Completed,
                                "run " + std::to_string(status.runId) + " completed");
            activeOpId_.clear();
            break;
        case tether::servo::ExecState::Aborted:
            operations_->finish(activeOpId_, OperationState::Cancelled,
                                status.endReason.empty() ? "aborted" : status.endReason);
            activeOpId_.clear();
            break;
        case tether::servo::ExecState::Faulted:
            operations_->finish(activeOpId_, OperationState::Failed,
                                status.endReason.empty() ? "faulted" : status.endReason);
            activeOpId_.clear();
            break;
        case tether::servo::ExecState::Idle:
            break;
    }
}

io::FunctionCallResult ServoTestService::controlResult(
    bool ok, const std::string& message, double appliedValue) const {
    io::FunctionCallResult r;
    const auto s = exec_.status();
    r.returnValue = encodeControlResult(ok, s.runId, s.state, message,
                                        appliedValue);
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

// ---------------------------------------------------------------------------
// install()
// ---------------------------------------------------------------------------

namespace {

constexpr uint64_t kFnBase = 0x5345525600000000ULL; // "SERV"
constexpr uint64_t kTraceSignalId = 0x53455256000000FFULL;
constexpr uint16_t kMaxValue = 65535;
/// Polled machine.servo.trace payload: latest N raw RunSample rows.
constexpr size_t kTracePolledSamples = 64;

struct Ctx {
    ServoTestService* svc;
};

io::FunctionCallResult fail(const char* msg) {
    io::FunctionCallResult r;
    r.errorMessage = msg;
    return r;
}

io::FunctionParameter u64Param(uint32_t key, const char* name,
                               const char* desc, bool optional = false,
                               std::vector<uint8_t> def = {}) {
    io::FunctionParameter p;
    p.key = key;
    p.name = name;
    p.description = desc;
    p.type = io::ValueType::U64;
    p.optional = optional;
    if (optional) {
        p.hasDefault = true;
        p.defaultValue = std::move(def);
    }
    return p;
}

io::FunctionParameter structParam(uint32_t key, const char* name,
                                  const char* desc, SchemaRef ref,
                                  SchemaSlot slot) {
    io::FunctionParameter p;
    p.key = key;
    p.name = name;
    p.description = desc;
    p.type = io::ValueType::Struct;
    p.schema = ref;
    p.schemaSlot = slot;
    p.maxValueSize = 16384;
    return p;
}

io::FunctionReturn structReturn(const char* name, const char* desc,
                                SchemaRef ref, SchemaSlot slot,
                                uint32_t maxValueSize = 65535) {
    io::FunctionReturn r;
    r.present = true;
    r.name = name;
    r.description = desc;
    r.type = io::ValueType::Struct;
    r.schema = ref;
    r.schemaSlot = slot;
    r.maxValueSize = maxValueSize;
    return r;
}

io::FunctionReturn arrayReturn(const char* name, const char* desc,
                               SchemaRef ref, SchemaSlot slot) {
    io::FunctionReturn r;
    r.present = true;
    r.name = name;
    r.description = desc;
    r.type = io::ValueType::Array;
    r.schema = ref;
    r.schemaSlot = slot;
    r.maxValueSize = 65535;
    return r;
}

} // namespace

bool ServoTestService::install(Registry& registry, const SchemaCatalog& catalog) {
    const auto graph = catalog.graph();
    if (!graph) return false;

    // Resolve schema ref+slot for a ServoSchemaId; fails when the node was
    // not installed into the catalog.
    const auto refFor = [&](ServoSchemaId id, SchemaRef& ref,
                            SchemaSlot& slot) -> bool {
        const SchemaKey key = servoSchemaKey(id);
        const auto* node = graph->find(key);
        if (!node) return false;
        ref = SchemaRef{key, computeSchemaDigest(*node)};
        const auto s = catalog.slotForKey(key);
        if (!s) return false;
        slot = *s;
        return true;
    };

    SchemaRef capabilitiesRef, testSpecArrRef, sequenceArrRef, axesResultRef,
        axesConfigureReqRef, axesConfigureResRef, validationRef,
        execStatusRef, controlResultRef, runListRef, runInfoRef,
        runExportRef, storageStatusRef, compareRequestRef,
        compareResultRef, tuneReportRef, heatmapRequestRef, heatmapGridRef;
    SchemaSlot capabilitiesSlot = 0, testSpecArrSlot = 0, sequenceArrSlot = 0,
        axesResultSlot = 0,
        axesConfigureReqSlot = 0, axesConfigureResSlot = 0,
        validationSlot = 0, execStatusSlot = 0, controlResultSlot = 0,
        runListSlot = 0, runInfoSlot = 0, runExportSlot = 0,
        storageStatusSlot = 0, compareRequestSlot = 0,
        compareResultSlot = 0, tuneReportSlot = 0,
        heatmapRequestSlot = 0, heatmapGridSlot = 0;

    const bool schemasOk =
        refFor(ServoSchemaId::Capabilities, capabilitiesRef, capabilitiesSlot) &&
        refFor(ServoSchemaId::TestSpecArray, testSpecArrRef, testSpecArrSlot) &&
        refFor(ServoSchemaId::SequenceArray, sequenceArrRef, sequenceArrSlot) &&
        refFor(ServoSchemaId::AxesResult, axesResultRef, axesResultSlot) &&
        refFor(ServoSchemaId::AxesConfigureRequest, axesConfigureReqRef, axesConfigureReqSlot) &&
        refFor(ServoSchemaId::AxesConfigureResult, axesConfigureResRef, axesConfigureResSlot) &&
        refFor(ServoSchemaId::ValidationReport, validationRef, validationSlot) &&
        refFor(ServoSchemaId::ExecStatus, execStatusRef, execStatusSlot) &&
        refFor(ServoSchemaId::ControlResult, controlResultRef, controlResultSlot) &&
        refFor(ServoSchemaId::RunList, runListRef, runListSlot) &&
        refFor(ServoSchemaId::RunInfo, runInfoRef, runInfoSlot) &&
        refFor(ServoSchemaId::RunExport, runExportRef, runExportSlot) &&
        refFor(ServoSchemaId::StorageStatus, storageStatusRef, storageStatusSlot) &&
        refFor(ServoSchemaId::CompareRequest, compareRequestRef, compareRequestSlot) &&
        refFor(ServoSchemaId::CompareResult, compareResultRef, compareResultSlot) &&
        refFor(ServoSchemaId::TuneReport, tuneReportRef, tuneReportSlot) &&
        refFor(ServoSchemaId::HeatmapRequest, heatmapRequestRef, heatmapRequestSlot) &&
        refFor(ServoSchemaId::HeatmapGrid, heatmapGridRef, heatmapGridSlot);
    if (!schemasOk) return false;

    // Live-trace ring: one variable-length field carrying raw RunSample
    // bytes — byte-identical to .bin rows (format symmetry, plan §2.8.1).
    constexpr size_t kSampleBytes = sizeof(tether::servo::RunSample);
    traceRing_.setSchema({kTraceSignalId}, {0});
    exec_.setSampleObserver([this](const tether::servo::RunSample& s) {
        pushTraceRow(s);
    });

    uint64_t fnId = kFnBase;
    const auto nextId = [&fnId]() { return ++fnId; };

    const auto addFn = [&](io::FunctionEntry&& fn) -> bool {
        return registry.addFunction(std::move(fn));
    };
    const auto bind = [](ServoTestService* svc, auto method) {
        return [svc, method](const std::vector<io::FunctionArgument>& a,
                             const io::FunctionInvokeContext& c) {
            return (svc->*method)(a, c);
        };
    };

    // -- machine.servo.capabilities -------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.capabilities";
        fn.description = "Servo testbench discovery: axis count, schema version, test kinds";
        fn.group = "machine.servo";
        fn.returnValue = structReturn("capabilities", "CapabilitiesV1",
                                      capabilitiesRef, capabilitiesSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.CapabilitiesV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleCapabilities);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.tests.list ----------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.tests.list";
        fn.description = "Full servo test catalog for UI form generation";
        fn.group = "machine.servo";
        fn.returnValue = arrayReturn("tests", "TestSpecArrayV1",
                                     testSpecArrRef, testSpecArrSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.TestSpecArrayV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleTestsList);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.sequences.list --------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.sequences.list";
        fn.description = "Preset test sequences (ordered TestConfig steps)";
        fn.group = "machine.servo";
        fn.returnValue = arrayReturn("sequences", "SequenceArrayV1",
                                     sequenceArrRef, sequenceArrSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.SequenceArrayV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleSequencesList);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.axes.get ------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.axes.get";
        fn.description = "Per-axis scaling, limits, and live feedback";
        fn.group = "machine.servo";
        fn.returnValue = structReturn("axes", "AxesResultV1",
                                      axesResultRef, axesResultSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.AxesResultV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleAxesGet);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.axes.configure -------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.axes.configure";
        fn.description = "Update gear-ratio scaling and/or hard limits for one axis";
        fn.group = "machine.servo";
        fn.parameters.push_back(structParam(1, "request", "AxesConfigureRequestV1",
                                            axesConfigureReqRef, axesConfigureReqSlot));
        fn.returnValue = structReturn("result", "AxesConfigureResultV1",
                                      axesConfigureResRef, axesConfigureResSlot);
        fn.metadata = {{"access.role", "technician"},
                       {"access.danger", "machine-config"},
                       {"schema.name", "tether.servo.AxesConfigureResultV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleAxesConfigure);
        if (!addFn(std::move(fn))) return false;
    }
    // Shared TestConfigV1 ref for validate + arm.
    SchemaRef testConfigRef;
    SchemaSlot testConfigSlot = 0;
    if (!refFor(ServoSchemaId::TestConfig, testConfigRef, testConfigSlot))
        return false;
    // -- machine.servo.validate -------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.validate";
        fn.description = "Dry-run a TestConfig: trajectory feasibility + predicted peaks";
        fn.group = "machine.servo";
        fn.parameters.push_back(structParam(1, "config", "TestConfigV1",
                                            testConfigRef, testConfigSlot));
        fn.returnValue = structReturn("report", "ValidationReportV1",
                                      validationRef, validationSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.ValidationReportV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleValidate);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.arm --------------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.arm";
        fn.description = "Validate + arm a servo test (latches config, creates run record)";
        fn.group = "machine.servo";
        fn.parameters.push_back(structParam(1, "config", "TestConfigV1",
                                            testConfigRef, testConfigSlot));
        fn.returnValue = structReturn("result", "ControlResultV1",
                                      controlResultRef, controlResultSlot);
        fn.metadata = {{"access.role", "technician"},
                       {"access.danger", "machine-motion"},
                       {"schema.name", "tether.servo.ControlResultV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleArm);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.start / pause / resume / abort -----------------------
    const auto addControlFn = [&](const char* name, const char* desc,
                                  auto method, const char* role,
                                  const char* danger = nullptr,
                                  bool withReason = false) -> bool {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = name;
        fn.description = desc;
        fn.group = "machine.servo";
        fn.returnValue = structReturn("result", "ControlResultV1",
                                      controlResultRef, controlResultSlot);
        fn.metadata = {{"access.role", role},
                       {"schema.name", "tether.servo.ControlResultV1"}};
        if (danger) fn.metadata["access.danger"] = danger;
        if (withReason) {
            io::FunctionParameter reason;
            reason.key = 1;
            reason.name = "reason";
            reason.description = "Abort reason detail (optional)";
            reason.type = io::ValueType::String;
            reason.optional = true;
            reason.hasDefault = true;
            reason.defaultValue = {0};
            reason.maxValueSize = 256;
            fn.parameters.push_back(std::move(reason));
        }
        fn.contextualCallback = bind(this, method);
        return addFn(std::move(fn));
    };
    if (!addControlFn("machine.servo.start", "Start the armed servo test",
                      &ServoTestService::handleStart, "technician",
                      "machine-motion") ||
        !addControlFn("machine.servo.pause", "Pause the running test (tau frozen)",
                      &ServoTestService::handlePause, "technician") ||
        !addControlFn("machine.servo.resume", "Resume a paused test",
                      &ServoTestService::handleResume, "technician") ||
        !addControlFn("machine.servo.abort", "Abort the active test; always restores torque limits",
                      &ServoTestService::handleAbort, "operator",
                      "machine-motion", true))
        return false;
    // -- machine.servo.override.set -----------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.override.set";
        fn.description = "Live speed override factor, clamped to [0.01, 2.0]";
        fn.group = "machine.servo";
        io::FunctionParameter p;
        p.key = 1; p.name = "factor"; p.description = "Speed factor";
        p.type = io::ValueType::F64;
        fn.parameters.push_back(std::move(p));
        fn.returnValue = structReturn("result", "ControlResultV1",
                                      controlResultRef, controlResultSlot);
        fn.metadata = {{"access.role", "technician"},
                       {"schema.name", "tether.servo.ControlResultV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleOverrideSet);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.torquelimit.set --------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.torquelimit.set";
        fn.description = "Live per-axis torque limit %, clamped by AxisLimits::maxTorquePercent";
        fn.group = "machine.servo";
        io::FunctionParameter axis, pct;
        axis.key = 1; axis.name = "axis"; axis.description = "Axis index";
        axis.type = io::ValueType::U8;
        pct.key = 2; pct.name = "percent"; pct.description = "Torque limit % of rated";
        pct.type = io::ValueType::F64;
        fn.parameters.push_back(std::move(axis));
        fn.parameters.push_back(std::move(pct));
        fn.returnValue = structReturn("result", "ControlResultV1",
                                      controlResultRef, controlResultSlot);
        fn.metadata = {{"access.role", "technician"},
                       {"schema.name", "tether.servo.ControlResultV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleTorqueLimitSet);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.status -----------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.status";
        fn.description = "Live executor snapshot: state, tau, stalls, torque limits";
        fn.group = "machine.servo";
        fn.returnValue = structReturn("status", "ExecStatusV1",
                                      execStatusRef, execStatusSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.ExecStatusV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleStatus);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.runs.list ---------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.runs.list";
        fn.description = "Persisted run listing, newest first";
        fn.group = "machine.servo";
        fn.returnValue = structReturn("runs", "RunListV1",
                                      runListRef, runListSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.RunListV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleRunsList);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.run.info ----------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.run.info";
        fn.description = "Full run record minus sample rows (header, config, metrics, events)";
        fn.group = "machine.servo";
        fn.parameters.push_back(u64Param(1, "run_id", "Run identifier"));
        fn.returnValue = structReturn("info", "RunInfoV1",
                                      runInfoRef, runInfoSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.RunInfoV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleRunInfo);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.run.export ---------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.run.export";
        fn.description = "Chunked export of fixed-stride run samples (raw RunSample rows)";
        fn.group = "machine.servo";
        fn.parameters.push_back(u64Param(1, "run_id", "Run identifier"));
        fn.parameters.push_back(u64Param(2, "cursor", "Row offset to resume from",
                                         true, fieldScalar<uint64_t>(0)));
        fn.parameters.push_back(u64Param(3, "max_bytes", "Chunk byte budget",
                                         true, fieldScalar<uint64_t>(262144)));
        // Chunk payload is capped at kMaxExportChunkBytes in the handler;
        // the return cap leaves headroom for the tagged envelope.
        fn.returnValue = structReturn("chunk", "RunExportV1",
                                      runExportRef, runExportSlot,
                                      static_cast<uint32_t>(
                                          kMaxExportChunkBytes + 4096));
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.RunExportV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleRunExport);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.run.delete ----------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.run.delete";
        fn.description = "Delete a persisted run (files + index entry)";
        fn.group = "machine.servo";
        fn.parameters.push_back(u64Param(1, "run_id", "Run identifier"));
        fn.returnValue = structReturn("result", "ControlResultV1",
                                      controlResultRef, controlResultSlot);
        fn.metadata = {{"access.role", "technician"},
                       {"schema.name", "tether.servo.ControlResultV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleRunDelete);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.run.pin ---------------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.run.pin";
        fn.description = "Pin/unpin a run — pinned runs are exempt from retention eviction";
        fn.group = "machine.servo";
        fn.parameters.push_back(u64Param(1, "run_id", "Run identifier"));
        io::FunctionParameter pinned;
        pinned.key = 2; pinned.name = "pinned"; pinned.description = "Pin flag";
        pinned.type = io::ValueType::Bool;
        fn.parameters.push_back(std::move(pinned));
        fn.returnValue = structReturn("result", "ControlResultV1",
                                      controlResultRef, controlResultSlot);
        fn.metadata = {{"access.role", "operator"},
                       {"schema.name", "tether.servo.ControlResultV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleRunPin);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.run.compare ------------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.run.compare";
        fn.description = "Server-side metric comparison across runs";
        fn.group = "machine.servo";
        fn.parameters.push_back(structParam(1, "request", "CompareRequestV1",
                                            compareRequestRef, compareRequestSlot));
        fn.returnValue = structReturn("result", "CompareResultV1",
                                      compareResultRef, compareResultSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.CompareResultV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleRunCompare);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.storage.get -------------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.storage.get";
        fn.description = "Run-store status: data dir, retention policy, usage";
        fn.group = "machine.servo";
        fn.returnValue = structReturn("status", "StorageStatusV1",
                                      storageStatusRef, storageStatusSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.StorageStatusV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleStorageGet);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.storage.configure -------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.storage.configure";
        fn.description = "Update run-store retention policy (0/absent keeps current)";
        fn.group = "machine.servo";
        fn.parameters.push_back(u64Param(1, "max_runs", "Max retained runs", true,
                                         fieldScalar<uint64_t>(0)));
        fn.parameters.push_back(u64Param(2, "max_total_bytes", "Byte budget", true,
                                         fieldScalar<uint64_t>(0)));
        fn.parameters.push_back(u64Param(3, "max_age_days", "Age limit days", true,
                                         fieldScalar<uint64_t>(0)));
        fn.returnValue = structReturn("status", "StorageStatusV1",
                                      storageStatusRef, storageStatusSlot);
        fn.metadata = {{"access.role", "technician"},
                       {"access.danger", "machine-config"},
                       {"schema.name", "tether.servo.StorageStatusV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleStorageConfigure);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.tune.analyze -------------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.tune.analyze";
        fn.description =
            "System identification over one axis of a sealed run "
            "(delay, friction fit, tracking assessment, dynamics)";
        fn.group = "machine.servo";
        fn.parameters.push_back(u64Param(1, "run_id", "Run identifier"));
        fn.parameters.push_back(u64Param(2, "axis", "Machine axis index"));
        fn.returnValue = structReturn("report", "TuneReportV1",
                                      tuneReportRef, tuneReportSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.TuneReportV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleTuneAnalyze);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.heatmap.build ----------------------------------------------
    {
        io::FunctionEntry fn;
        fn.id = nextId();
        fn.name = "machine.servo.heatmap.build";
        fn.description =
            "Aggregate sealed-run samples into a 2-D workspace performance "
            "grid (tracking error / achieved speed) over XY, XZ, or YZ";
        fn.group = "machine.servo";
        fn.parameters.push_back(structParam(1, "request", "HeatmapRequestV1",
                                            heatmapRequestRef, heatmapRequestSlot));
        fn.returnValue = structReturn("grid", "HeatmapGridV1",
                                      heatmapGridRef, heatmapGridSlot);
        fn.metadata = {{"access.role", "observer"},
                       {"schema.name", "tether.servo.HeatmapGridV1"}};
        fn.contextualCallback = bind(this, &ServoTestService::handleHeatmapBuild);
        if (!addFn(std::move(fn))) return false;
    }
    // -- machine.servo.trace (live signal + ring stream) --------------------
    // Polled value: concatenated raw RunSample rows (fixed stride
    // sizeof(RunSample), oldest → newest, capped at kTracePolledSamples).
    // Ring-bound streams deliver one RunSample per row — identical bytes.
    {
        io::SignalEntry signal;
        signal.id = kTraceSignalId;
        signal.name = "machine.servo.trace";
        signal.description = "Live servo trace: raw RunSample rows (ideal vs actual)";
        signal.group = "machine.servo";
        signal.valueType = io::ValueType::Binary;
        signal.maxValueSize = static_cast<uint16_t>(
            kTracePolledSamples * kSampleBytes);
        signal.metadata = {{"access.role", "observer"},
                           {"schema.name", "tether.servo.RunSampleStreamV1"}};
        signal.varReadFn = [this](void* dest, size_t capacity) {
            const auto bytes = encodeTraceArray();
            if (bytes.size() > capacity) return size_t{0};
            std::memcpy(dest, bytes.data(), bytes.size());
            return bytes.size();
        };
        if (!registry.addSignal(std::move(signal))) return false;
    }
    // -- machine.servo.status (polled ExecStatus snapshot, ~5-10 Hz) ---------
    {
        io::SignalEntry signal;
        signal.id = 0x53455256000000FEULL;
        signal.name = "machine.servo.status";
        signal.description = "Live servo executor status: state, tau, stalls, torque limits";
        signal.group = "machine.servo";
        signal.valueType = io::ValueType::Struct;
        signal.schema = execStatusRef;
        signal.schemaSlot = execStatusSlot;
        signal.maxValueSize = 4096;
        signal.metadata = {{"access.role", "observer"},
                           {"schema.name", "tether.servo.ExecStatusV1"}};
        signal.varReadFn = [this](void* dest, size_t capacity) {
            const auto bytes = encodeExecStatus(exec_.status());
            if (bytes.size() > capacity) return size_t{0};
            std::memcpy(dest, bytes.data(), bytes.size());
            return bytes.size();
        };
        if (!registry.addSignal(std::move(signal))) return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Handlers
// ---------------------------------------------------------------------------

io::FunctionCallResult ServoTestService::handleCapabilities(
    const std::vector<io::FunctionArgument>&, const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    std::vector<std::string> axisNames, kindNames;
    for (size_t i = 0; i < rig_.axisCount(); ++i) axisNames.push_back(rig_.axisName(i));
    for (const auto& spec : LiveTune::servoTestCatalog())
        kindNames.push_back(spec.name);
    r.returnValue = encodeTagged({
        {1, fieldScalar(static_cast<uint8_t>(rig_.axisCount()))},
        {2, fieldScalar<uint32_t>(kServoProfileVersion)},
        {3, encodeStringArray(axisNames)},
        {4, encodeStringArray(kindNames)},
        {5, strBytes(store_.dataDir().string(), 500)},
    });
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleTestsList(
    const std::vector<io::FunctionArgument>&, const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    std::vector<std::vector<uint8_t>> elems;
    for (const auto& spec : LiveTune::servoTestCatalog()) {
        std::vector<std::vector<uint8_t>> paramElems;
        for (const auto& p : spec.params) {
            paramElems.push_back(encodeTagged({
                {1, strBytes(p.key, 60)},
                {2, strBytes(p.label, 60)},
                {3, strBytes(p.unit, 30)},
                {4, fieldScalar(p.minValue)},
                {5, fieldScalar(p.maxValue)},
                {6, fieldScalar(p.defaultValue)},
                {7, fieldScalar(p.integerOnly)},
            }));
        }
        elems.push_back(encodeTagged({
            {1,  strBytes(spec.name, 60)},
            {2,  strBytes(spec.name, 60)},
            {3,  strBytes(spec.title, 120)},
            {4,  strBytes(spec.description, 500)},
            {5,  fieldScalar(spec.minAxes)},
            {6,  fieldScalar(spec.maxAxes)},
            {7,  fieldScalar(spec.coordinated)},
            {8,  encodeArray(paramElems)},
            {9,  encodeStringArray(spec.recommendedPlots)},
            {10, encodeStringArray(spec.recommendedMetrics)},
        }));
    }
    r.returnValue = encodeArray(elems);
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleSequencesList(
    const std::vector<io::FunctionArgument>&, const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    // name → kind lookup for sequence steps (they reference catalog names).
    std::map<std::string, LiveTune::TestKind> kindByName;
    for (const auto& spec : LiveTune::servoTestCatalog())
        kindByName[spec.name] = spec.kind;

    const size_t axisCount = rig_.axisCount();
    std::vector<std::vector<uint8_t>> elems;
    for (const auto& seq : LiveTune::servoSequences()) {
        std::vector<std::vector<uint8_t>> stepElems;
        for (const auto& s : seq.steps) {
            const auto kit = kindByName.find(s.kind);
            if (kit == kindByName.end()) continue;
            bool axesFit = true;
            for (uint8_t a : s.axes)
                if (a >= axisCount) axesFit = false;
            if (!axesFit) continue;  // e.g. helix/{0,2} on a 2-axis rig

            LiveTune::TestConfig cfg;
            cfg.kind = kit->second;
            cfg.axes.assign(s.axes.begin(), s.axes.end());
            cfg.params = s.params;
            cfg.durationSec = s.durationSec;
            cfg.centerMm = s.centerMm;
            stepElems.push_back(encodeTestConfig(cfg));
        }
        if (stepElems.empty()) continue;
        elems.push_back(encodeTagged({
            {1, strBytes(seq.name, 120)},
            {2, strBytes(seq.description, 500)},
            {3, encodeArray(stepElems)},
        }));
    }
    r.returnValue = encodeArray(elems);
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleAxesGet(
    const std::vector<io::FunctionArgument>&, const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    std::vector<std::vector<uint8_t>> axisElems;
    const size_t n = rig_.axisCount();
    for (size_t i = 0; i < n; ++i) {
        tether::motion::AxisLimits lim;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            if (i < envelope_.limits.size()) lim = envelope_.limits[i];
        }
        axisElems.push_back(encodeTagged({
            {1, strBytes(rig_.axisName(i), 60)},
            {2, encodeScaling(rig_.scaling(i).config())},
            {3, encodeLimits(lim)},
            {4, encodeFeedback(rig_.readFeedback(i))},
        }));
    }
    r.returnValue = encodeTagged({{1, encodeArray(axisElems)}});
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleAxesConfigure(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Technician, r)) return r;
    if (!requireLease(ctx, r)) return r;
    if (!allowRate("machine.servo.axes.configure", 200'000, r)) return r;
    if (args.size() != 1) return fail("axes.configure requires one request struct");

    uint8_t axis = 0;
    std::optional<tether::motion::AxisScalingConfig> scaling;
    std::optional<tether::motion::AxisLimits> limits;
    std::string error;
    if (!decodeAxesConfigureRequest(args[0].value, axis, scaling, limits, error))
        return fail(error.c_str());
    if (axis >= rig_.axisCount()) return fail("axis index out of range");

    std::vector<std::string> errors;
    bool applied = true;

    if (scaling) {
        if (auto err = rig_.reconfigureScaling(axis, *scaling)) {
            errors.push_back(*err);
            applied = false;
        }
    }
    if (limits) {
        // Validate against the full envelope before committing.
        tether::motion::MachineEnvelope next;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            next = envelope_;
        }
        if (axis >= next.limits.size()) {
            next.limits.resize(axis + 1);
        }
        next.limits[axis] = *limits;
        if (auto envErr = next.validate(rig_.axisCount())) {
            errors.push_back(*envErr);
            applied = false;
        } else {
            std::lock_guard<std::mutex> lk(mtx_);
            envelope_ = next;
            exec_.updateEnvelope(envelope_);
        }
    }
    if (scaling && applied) {
        // Scaling lives in the rig; mirror into the envelope so future
        // run headers snapshot the applied config.
        std::lock_guard<std::mutex> lk(mtx_);
        if (axis < envelope_.scaling.size())
            envelope_.scaling[axis] = *scaling;
        else
            envelope_.scaling.resize(axis + 1, *scaling);
        exec_.updateEnvelope(envelope_);
    }

    r.returnValue = encodeTagged({
        {1, fieldScalar(applied)},
        {2, encodeStringArray(errors)},
    });
    r.success = true;
    r.error = io::ErrorCode::None;
    journal(applied ? "servo.axes.configure" : "servo.axes.configure.failed",
            applied ? io::EventSeverity::Info : io::EventSeverity::Warning,
            "axis " + std::to_string(axis) +
                (applied ? " scaling/limits applied"
                         : " configure rejected: " +
                               (errors.empty() ? std::string("unknown") : errors.front())));
    return r;
}

io::FunctionCallResult ServoTestService::handleValidate(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireLease(ctx, r)) return r;
    if (!allowRate("machine.servo.validate", 50'000, r)) return r;
    if (args.size() != 1) return fail("validate requires one TestConfigV1 struct");
    LiveTune::TestConfig cfg;
    std::string error;
    if (!decodeTestConfig(args[0].value, cfg, error)) return fail(error.c_str());
    const auto report = exec_.validate(cfg);
    r.returnValue = encodeValidationReport(report);
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleArm(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Technician, r)) return r;
    if (!requireLease(ctx, r)) return r;
    if (!allowRate("machine.servo.arm", 100'000, r)) return r;
    if (args.size() != 1) return fail("arm requires one TestConfigV1 struct");
    LiveTune::TestConfig cfg;
    std::string error;
    if (!decodeTestConfig(args[0].value, cfg, error)) return fail(error.c_str());
    if (auto err = exec_.arm(cfg))
        return controlResult(false, *err);

    const auto status = exec_.status();
    if (operations_) {
        // A previous op should already be terminal; close it defensively.
        if (!activeOpId_.empty())
            operations_->finish(activeOpId_, machine::OperationState::Cancelled,
                                "superseded by new arm");
        activeOpId_ = operations_->begin(
            "servo-" + std::to_string(status.runId), ctx.identity.sessionId,
            machine::Action::MoveToPosition,
            std::string("servo:") + testKindName(cfg.kind));
    }
    journal("servo.arm", io::EventSeverity::Info,
            "armed " + std::string(testKindName(cfg.kind)) +
                " as run " + std::to_string(status.runId));
    return controlResult(true, "armed", 0.0);
}

io::FunctionCallResult ServoTestService::handleStart(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Technician, r)) return r;
    if (!requireLease(ctx, r)) return r;
    if (!allowRate("machine.servo.start", 100'000, r)) return r;
    if (!args.empty()) return fail("start takes no arguments");
    if (auto err = exec_.start()) return controlResult(false, *err);
    journal("servo.start", io::EventSeverity::Info, "servo test started");
    return controlResult(true, "started", 0.0);
}

io::FunctionCallResult ServoTestService::handlePause(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Technician, r)) return r;
    if (!requireLease(ctx, r)) return r;
    if (!args.empty()) return fail("pause takes no arguments");
    exec_.pause();
    journal("servo.pause", io::EventSeverity::Info, "servo test paused");
    return controlResult(true, "paused", 0.0);
}

io::FunctionCallResult ServoTestService::handleResume(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Technician, r)) return r;
    if (!requireLease(ctx, r)) return r;
    if (!args.empty()) return fail("resume takes no arguments");
    exec_.resume();
    journal("servo.resume", io::EventSeverity::Info, "servo test resumed");
    return controlResult(true, "resumed", 0.0);
}

io::FunctionCallResult ServoTestService::handleAbort(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    // Abort is a safety call: operator-or-above, never rate-limited.
    if (!requireRole(ctx, tether::io::machine::Role::Operator, r)) return r;
    if (!requireLease(ctx, r)) return r;
    if (args.size() > 1) return fail("abort takes at most one reason argument");
    std::string reason;
    if (!args.empty() && !getString(args[0].value, reason, 250))
        return fail("abort reason must be a string");
    exec_.abort(tether::servo::AbortReason::User, reason);
    journal("servo.abort", io::EventSeverity::Warning,
            "servo test aborted by " + ctx.identity.actor +
                (reason.empty() ? "" : ": " + reason));
    return controlResult(true, "abort requested", 0.0);
}

io::FunctionCallResult ServoTestService::handleOverrideSet(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Technician, r)) return r;
    if (!requireLease(ctx, r)) return r;
    if (!allowRate("machine.servo.override.set", 20'000, r)) return r;
    if (args.size() != 1) return fail("override.set requires a factor");
    double factor = 0.0;
    if (!getF64(args[0].value, factor)) return fail("factor must be f64");
    exec_.setSpeedOverride(factor);
    return controlResult(true, "override applied",
                         std::clamp(factor, 0.01, 2.0));
}

io::FunctionCallResult ServoTestService::handleTorqueLimitSet(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Technician, r)) return r;
    if (!requireLease(ctx, r)) return r;
    if (!allowRate("machine.servo.torquelimit.set", 50'000, r)) return r;
    if (args.size() != 2) return fail("torquelimit.set requires axis + percent");
    uint8_t axis = 0;
    double percent = 0.0;
    if (!getScalar(args[0].value, axis) || !getF64(args[1].value, percent))
        return fail("axis must be u8, percent must be f64");
    if (axis >= rig_.axisCount()) return fail("axis index out of range");
    exec_.setTorqueLimitPercent(axis, percent);
    const auto s = exec_.status();
    journal("servo.torquelimit.set", io::EventSeverity::Info,
            "axis " + std::to_string(axis) + " torque limit -> " +
                std::to_string(s.torqueLimitPercent[axis]) + "%");
    return controlResult(true, "torque limit applied",
                         s.torqueLimitPercent[axis]);
}

io::FunctionCallResult ServoTestService::handleStatus(
    const std::vector<io::FunctionArgument>&, const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    r.returnValue = encodeExecStatus(exec_.status());
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleRunsList(
    const std::vector<io::FunctionArgument>&, const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    std::vector<std::vector<uint8_t>> elems;
    for (const auto& e : store_.list()) elems.push_back(encodeRunListEntry(e));
    r.returnValue = encodeTagged({{1, encodeArray(elems)}});
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleRunInfo(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    if (args.size() != 1) return fail("run.info requires a run_id");
    uint64_t runId = 0;
    if (!getScalar(args[0].value, runId)) return fail("run_id must be u64");
    auto rec = store_.get(runId);
    if (!rec) return fail("run not found");
    r.returnValue = encodeRunInfo(*rec, store_.sampleCount(runId));
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleRunExport(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    if (args.empty() || args.size() > 3) return fail("run.export needs run_id[, cursor[, max_bytes]]");
    uint64_t runId = 0, cursor = 0, maxBytes = 262144;
    if (!getScalar(args[0].value, runId)) return fail("run_id must be u64");
    if (args.size() > 1 && !getScalar(args[1].value, cursor))
        return fail("cursor must be u64");
    if (args.size() > 2 && !getScalar(args[2].value, maxBytes))
        return fail("max_bytes must be u64");

    const size_t rowSize = sizeof(tether::servo::RunSample);
    // Bound the chunk so the tagged response stays well under the 1 MiB
    // message limit regardless of the client's max_bytes request.
    const uint64_t budget = std::min<uint64_t>(maxBytes, kMaxExportChunkBytes);
    size_t maxRows = std::max<size_t>(1, budget / rowSize);
    maxRows = std::min<size_t>(maxRows, 8192);
    std::vector<tether::servo::RunSample> rows;
    size_t totalRows = 0;
    if (!store_.exportSamples(runId,
                              static_cast<size_t>(std::min<uint64_t>(cursor, UINT32_MAX)),
                              maxRows, rows, totalRows))
        return fail("run not found or export failed");

    std::vector<uint8_t> chunk;
    chunk.reserve(rows.size() * rowSize);
    for (const auto& s : rows) {
        const auto* p = reinterpret_cast<const uint8_t*>(&s);
        chunk.insert(chunk.end(), p, p + rowSize);
    }
    const uint64_t nextCursor = cursor + rows.size();
    const bool done = nextCursor >= totalRows || rows.empty();
    r.returnValue = encodeTagged({
        {1, fieldBytes(chunk)},
        {2, fieldScalar(nextCursor)},
        {3, fieldScalar(static_cast<uint64_t>(totalRows))},
        {4, fieldScalar(done)},
    });
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleRunDelete(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Technician, r)) return r;
    if (args.size() != 1) return fail("run.delete requires a run_id");
    uint64_t runId = 0;
    if (!getScalar(args[0].value, runId)) return fail("run_id must be u64");
    if (!store_.remove(runId)) return fail("run not found");
    journal("servo.run.delete", io::EventSeverity::Warning,
            "run " + std::to_string(runId) + " deleted by " + ctx.identity.actor);
    return controlResult(true, "run deleted", 0.0);
}

io::FunctionCallResult ServoTestService::handleRunPin(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Operator, r)) return r;
    if (args.size() != 2) return fail("run.pin requires run_id + pinned");
    uint64_t runId = 0;
    bool pinned = false;
    if (!getScalar(args[0].value, runId) || !getBool(args[1].value, pinned))
        return fail("run_id must be u64, pinned must be bool");
    if (!store_.setPinned(runId, pinned)) return fail("run not found");
    return controlResult(true, pinned ? "pinned" : "unpinned",
                         pinned ? 1.0 : 0.0);
}

io::FunctionCallResult ServoTestService::handleRunCompare(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    if (args.size() != 1) return fail("run.compare requires a CompareRequestV1 struct");
    std::map<uint32_t, std::vector<uint8_t>> f;
    if (!parseTagged(args[0].value, f)) return fail("request payload is malformed");
    const auto* idsField = field(f, 1);
    if (!idsField) return fail("run_ids is missing");
    std::vector<uint64_t> runIds;
    {
        std::vector<std::vector<uint8_t>> elems;
        if (!decodeArrayElements(*idsField, elems, 16))
            return fail("run_ids is malformed");
        for (const auto& e : elems) {
            uint64_t id = 0;
            if (!getScalar(e, id)) return fail("run_ids contains non-u64");
            runIds.push_back(id);
        }
    }
    if (runIds.size() < 2) return fail("run.compare needs at least 2 runs");

    // Gather metric scalars per run; union of keys in sorted order.
    std::vector<tether::servo::MetricsResult> metrics;
    std::set<std::string> keySet;
    std::vector<uint64_t> validIds;
    for (uint64_t id : runIds) {
        auto rec = store_.get(id);
        if (!rec) continue;
        validIds.push_back(id);
        metrics.push_back(rec->metrics);
        for (const auto& [k, v] : rec->metrics.scalars) keySet.insert(k);
    }
    if (validIds.size() < 2) return fail("fewer than 2 valid runs");

    const std::vector<std::string> keys(keySet.begin(), keySet.end());
    std::vector<std::vector<uint8_t>> rowElems;
    for (size_t i = 0; i < validIds.size(); ++i) {
        std::vector<double> values;
        values.reserve(keys.size());
        for (const auto& k : keys) {
            const auto it = metrics[i].scalars.find(k);
            values.push_back(it != metrics[i].scalars.end() ? it->second
                                                            : std::numeric_limits<double>::quiet_NaN());
        }
        rowElems.push_back(encodeTagged({
            {1, fieldScalar(validIds[i])},
            {2, encodeF64Array(values)},
        }));
    }
    r.returnValue = encodeTagged({
        {1, encodeStringArray(keys, 120)},
        {2, encodeScalarArray(validIds)},
        {3, encodeArray(rowElems)},
    });
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleStorageGet(
    const std::vector<io::FunctionArgument>&, const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    r.returnValue = encodeStorageStatusPayload(store_);
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleStorageConfigure(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext& ctx) {
    io::FunctionCallResult r;
    if (!requireRole(ctx, tether::io::machine::Role::Technician, r)) return r;
    if (args.size() > 3) return fail("storage.configure takes at most 3 args");
    auto policy = store_.policy();
    auto getU64 = [](const io::FunctionArgument& a, uint64_t& v) {
        return getScalar(a.value, v);
    };
    uint64_t v = 0;
    if (args.size() > 0 && getU64(args[0], v) && v != 0) policy.maxRuns = static_cast<size_t>(v);
    if (args.size() > 1 && getU64(args[1], v) && v != 0) policy.maxTotalBytes = v;
    if (args.size() > 2 && getU64(args[2], v) && v != 0) policy.maxAgeDays = static_cast<uint32_t>(v);
    store_.setPolicy(policy);
    journal("servo.storage.configure", io::EventSeverity::Info,
            "retention policy updated: maxRuns=" +
                std::to_string(policy.maxRuns) +
                " maxBytes=" + std::to_string(policy.maxTotalBytes) +
                " maxAgeDays=" + std::to_string(policy.maxAgeDays));
    r.returnValue = encodeStorageStatusPayload(store_);
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

io::FunctionCallResult ServoTestService::handleTuneAnalyze(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    if (args.size() != 2) return fail("tune.analyze requires run_id + axis");
    uint64_t runId = 0, axis = 0;
    if (!getScalar(args[0].value, runId) || !getScalar(args[1].value, axis))
        return fail("run_id and axis must be u64");
    if (axis >= tether::servo::kMaxServoAxes)
        return fail("axis out of range");

    auto rec = store_.get(runId);
    if (!rec) return fail("run not found");
    const auto& samples = rec->samples;
    if (samples.size() < 16) return fail("run has too few samples");

    // Bound the identification input — stride-decimate long runs.
    constexpr size_t kMaxIdSamples = 32768;
    const size_t stride =
        samples.size() > kMaxIdSamples ? samples.size() / kMaxIdSamples + 1 : 1;

    LiveTune::SystemIdentifier ident;
    size_t used = 0;
    bool anyData = false;
    for (size_t i = 0; i < samples.size(); i += stride) {
        const auto& s = samples[i];
        if (!std::isfinite(s.idealPosMm[axis]) ||
            !std::isfinite(s.actualPosMm[axis]))
            continue;
        anyData = true;
        LiveTune::IdentificationSample is;
        is.timestamp = s.tauSec;
        is.commanded = s.idealPosMm[axis];
        is.actual = s.actualPosMm[axis];
        is.velocity = std::isfinite(s.actualVelMmPerSec[axis])
                          ? s.actualVelMmPerSec[axis]
                          : 0.0;
        is.torque = std::isfinite(s.torquePercent[axis])
                        ? s.torquePercent[axis]
                        : 0.0;
        ident.addSample(is);
        ++used;
    }
    if (!anyData) return fail("no position data for that axis");
    if (ident.sampleCount() < 16) return fail("insufficient samples for identification");

    tether::servo::MetricsResult m;
    auto put = [&m](const char* k, double v) { m.scalars[k] = v; };
    auto putS = [&m](const char* k, const std::string& v) { m.texts[k] = v; };

    // ---- delay (cross-correlation on commanded vs actual) ----
    {
        const auto d = ident.identifyDelay();
        put("tune.delay.transportSec", d.transportDelay);
        put("tune.delay.confidence", d.delayConfidence);
        put("tune.delay.riseTimeSec", d.riseTime);
        put("tune.delay.settlingTimeSec", d.settlingTime);
        put("tune.delay.overshootPct", d.overshoot);
        put("tune.delay.crossCorrelation", d.crossCorrelation);
        put("tune.delay.valid", d.isValid() ? 1.0 : 0.0);
    }
    // ---- friction fit (torque% is the force proxy — display-only) ----
    {
        const auto f = ident.identifyFriction();
        const auto& b = f.bestModel;
        putS("tune.friction.model", b.modelName());
        put("tune.friction.coulomb", b.coulombForce);
        put("tune.friction.viscous", b.viscousCoeff);
        put("tune.friction.stribeckVelocity", b.stribeckVelocity);
        put("tune.friction.rSquared", b.rSquared);
        put("tune.friction.residualRMS", b.residualRMS);
        put("tune.friction.asymmetryRatio", f.asymmetryRatio);
        put("tune.friction.symmetric", f.isSymmetric ? 1.0 : 0.0);
        put("tune.friction.valid", f.isValid() ? 1.0 : 0.0);
    }
    // ---- tracking assessment (scores + advice) ----
    {
        const auto t = ident.analyzeTracking();
        put("tune.tracking.overallScore", t.overallScore);
        put("tune.tracking.stabilityScore", t.stabilityScore);
        put("tune.tracking.responseScore", t.responseScore);
        put("tune.tracking.accuracyScore", t.accuracyScore);
        put("tune.tracking.steadyStateErrorMm", t.steadyStateError);
        put("tune.tracking.riseTimeSec", t.riseTime);
        put("tune.tracking.settlingTimeSec", t.settlingTime);
        put("tune.tracking.overshootPct", t.overshoot);
        put("tune.tracking.dampingRatio", t.dampingRatio);
        put("tune.tracking.naturalFrequencyHz", t.naturalFrequency);
        put("tune.tracking.suggestedKp", t.suggestedKp);
        put("tune.tracking.suggestedKi", t.suggestedKi);
        put("tune.tracking.suggestedKd", t.suggestedKd);
        if (!t.tuningAdvice.empty()) putS("tune.tracking.advice", t.tuningAdvice);
        if (!t.issues.empty()) {
            std::string joined;
            for (const auto& s : t.issues) { if (!joined.empty()) joined += "; "; joined += s; }
            putS("tune.tracking.issues", joined);
        }
        if (!t.recommendations.empty()) {
            std::string joined;
            for (const auto& s : t.recommendations) { if (!joined.empty()) joined += "; "; joined += s; }
            putS("tune.tracking.recommendations", joined);
        }
    }
    // ---- dynamics / frequency response ----
    {
        const auto d = ident.identifyDynamics();
        put("tune.dynamics.systemOrder", static_cast<double>(d.systemOrder));
        put("tune.dynamics.gain", d.gain);
        put("tune.dynamics.timeConstantSec", d.timeConstant);
        put("tune.dynamics.naturalFrequencyHz", d.naturalFrequency);
        put("tune.dynamics.dampingRatio", d.dampingRatio);
        put("tune.dynamics.bandwidthHz", d.bandwidthHz);
        put("tune.dynamics.phaseMarginDeg", d.phaseMarginDeg);
        put("tune.dynamics.gainMarginDb", d.gainMarginDb);
        put("tune.dynamics.valid", d.isValid() ? 1.0 : 0.0);
        put("tune.samplesUsed", static_cast<double>(used));
    }

    std::vector<std::vector<uint8_t>> scalarElems, textElems;
    encodeMetricPairArrays(m, scalarElems, textElems);
    r.returnValue = encodeTagged({
        {1, fieldScalar(runId)},
        {2, fieldScalar(axis)},
        {3, encodeArray(scalarElems)},
        {4, encodeArray(textElems)},
    });
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

void ServoTestService::pushTraceRow(const tether::servo::RunSample& sample) {
    // Row: [u64 producer ts][varint len][raw RunSample] — the varint-framed
    // field is copied verbatim by the session's VarCopy projection, so the
    // wire field is byte-identical to the polled Binary encoding and the
    // RunSample payload is byte-identical to .bin file rows.
    traceRing_.produce(256, [&](io::RingRowWriter& w) {
        w.timestamp(sample.timestampUs);
        w.putVar(&sample, sizeof(sample));
    });
}

std::vector<uint8_t> ServoTestService::encodeTraceArray() const {
    // Latest kTracePolledSamples recorded samples as one raw blob —
    // fixed-stride RunSample rows, oldest → newest.
    auto samples = exec_.traceSamples();
    if (samples.size() > kTracePolledSamples)
        samples.erase(samples.begin(),
                      samples.end() - kTracePolledSamples);
    std::vector<uint8_t> out;
    out.reserve(samples.size() * sizeof(tether::servo::RunSample));
    for (const auto& s : samples) {
        const auto* p = reinterpret_cast<const uint8_t*>(&s);
        out.insert(out.end(), p, p + sizeof(s));
    }
    return out;
}

io::FunctionCallResult ServoTestService::handleHeatmapBuild(
    const std::vector<io::FunctionArgument>& args,
    const io::FunctionInvokeContext&) {
    io::FunctionCallResult r;
    if (args.size() != 1) return fail("heatmap.build requires a HeatmapRequestV1 struct");
    std::map<uint32_t, std::vector<uint8_t>> f;
    if (!parseTagged(args[0].value, f)) return fail("request payload is malformed");

    // ---- decode request -------------------------------------------------
    std::vector<uint64_t> runIds;
    {
        const auto* idsField = field(f, 1);
        if (idsField) {
            std::vector<std::vector<uint8_t>> elems;
            if (!decodeArrayElements(*idsField, elems, 64))
                return fail("run_ids is malformed");
            for (const auto& e : elems) {
                uint64_t id = 0;
                if (!getScalar(e, id)) return fail("run_ids contains non-u64");
                runIds.push_back(id);
            }
        }
    }
    uint64_t plane = 0, metric = 0, maxSamples = 0;
    double resolutionMm = 0.0;
    const auto* fPlane = field(f, 2);
    const auto* fMetric = field(f, 3);
    const auto* fRes = field(f, 4);
    const auto* fMax = field(f, 5);
    if (!fPlane || !fMetric || !fRes ||
        !getScalar(*fPlane, plane) || !getScalar(*fMetric, metric) ||
        !getF64(*fRes, resolutionMm) ||
        (fMax && !getScalar(*fMax, maxSamples)))
        return fail("plane/metric/resolution_mm are required");
    if (plane > 2) return fail("plane must be 0 (XY), 1 (XZ), or 2 (YZ)");
    if (metric > 2) return fail("metric must be 0..2");
    if (runIds.empty()) {
        // Empty = all retained runs, newest first, capped for work bound.
        for (const auto& e : store_.list()) {
            if (runIds.size() >= 32) break;
            runIds.push_back(e.runId);
        }
    }
    if (runIds.empty()) return fail("no runs to aggregate");

    const auto planeOf = [](uint64_t p) {
        return p == 0   ? LiveTune::Heatmap2D::Plane::XY
             : p == 1   ? LiveTune::Heatmap2D::Plane::XZ
                        : LiveTune::Heatmap2D::Plane::YZ;
    };
    const auto [uAxis, vAxis] = [&]() {
        switch (planeOf(plane)) {
            case LiveTune::Heatmap2D::Plane::XZ: return std::pair{0, 2};
            case LiveTune::Heatmap2D::Plane::YZ: return std::pair{1, 2};
            default: return std::pair{0, 1};
        }
    }();

    // ---- load records + per-run stride ----------------------------------
    struct RunData {
        std::vector<tether::servo::RunSample> samples;
        size_t axisCount = 1;
    };
    std::vector<RunData> runs;
    runs.reserve(runIds.size());
    for (uint64_t id : runIds) {
        auto rec = store_.get(id);
        if (!rec || rec->samples.empty()) continue;
        RunData rd;
        rd.axisCount = std::clamp<size_t>(
            rec->header.config.axes.size(), 1, tether::servo::kMaxServoAxes);
        const size_t cap = maxSamples ? size_t(maxSamples) : 50000;
        const size_t stride =
            rec->samples.size() > cap ? rec->samples.size() / cap + 1 : 1;
        rd.samples.reserve(rec->samples.size() / stride + 1);
        for (size_t i = 0; i < rec->samples.size(); i += stride)
            rd.samples.push_back(rec->samples[i]);
        runs.push_back(std::move(rd));
    }
    if (runs.empty()) return fail("no usable samples in selected runs");

    // ---- pass 1: observed position bounds on the plane -------------------
    // A plane axis with no finite data at all collapses to a degenerate
    // strip (single-axis machines still get a useful 1-D error-vs-pos
    // profile on XY/XZ); the u axis must have data or there is nothing
    // to show.
    double minU = std::numeric_limits<double>::infinity();
    double maxU = -std::numeric_limits<double>::infinity();
    double minV = std::numeric_limits<double>::infinity();
    double maxV = -std::numeric_limits<double>::infinity();
    bool sawU = false, sawV = false;
    for (const auto& rd : runs) {
        for (const auto& s : rd.samples) {
            const double u = s.actualPosMm[uAxis];
            const double v = s.actualPosMm[vAxis];
            if (std::isfinite(u)) {
                sawU = true;
                minU = std::min(minU, u); maxU = std::max(maxU, u);
            }
            if (std::isfinite(v)) {
                sawV = true;
                minV = std::min(minV, v); maxV = std::max(maxV, v);
            }
        }
    }
    if (!sawU) return fail("no usable position samples on the u axis");
    if (!sawV) { minV = -0.5; maxV = 0.5; }

    // Auto resolution: ~48 cells across the larger span when unspecified.
    const double spanU = maxU - minU, spanV = maxV - minV;
    const double maxSpan = std::max({spanU, spanV, 1.0});
    double res = resolutionMm > 0 ? resolutionMm : maxSpan / 48.0;
    res = std::clamp(res, 0.1, 1000.0);
    // Cap the grid at ~256 cells/axis — applied after the clamp so a huge
    // observed span can't overflow the allocation.
    res = std::max(res, maxSpan / 256.0);

    // Pad by one cell (or 5% of span) so edge samples aren't clipped —
    // and so a degenerate single-value axis still spans >= 1 cell
    // (Heatmap2D cannot grid a zero-extent range).
    const double padU = std::max(res, spanU * 0.05);
    const double padV = std::max(res, spanV * 0.05);
    minU -= padU; maxU += padU;
    minV -= padV; maxV += padV;
    // Re-floor resolution against the padded span so cells/axis stays
    // ≤ ~257 and values never exceed the F64GridArrayV1 cap (70000).
    res = std::max({res, (maxU - minU) / 256.0, (maxV - minV) / 256.0});

    LiveTune::HeatmapConfig hc;
    hc.minBounds = {0.0, 0.0, 0.0};
    hc.maxBounds = {0.0, 0.0, 0.0};
    hc.resolution2D = res;
    hc.minSamplesForValidity = 3;
    // Bounds live on the real machine axes — Heatmap2D's getPlaneAxes()
    // indexes minBounds/maxBounds by axis number.
    hc.minBounds[uAxis] = minU; hc.maxBounds[uAxis] = maxU;
    hc.minBounds[vAxis] = minV; hc.maxBounds[vAxis] = maxV;
    LiveTune::Heatmap2D hm(planeOf(plane), hc);

    // ---- pass 2: aggregate ----------------------------------------------
    uint64_t samplesUsed = 0;
    constexpr uint64_t kMaxFedSamples = 1000'000;
    for (const auto& rd : runs) {
        for (const auto& s : rd.samples) {
            if (samplesUsed >= kMaxFedSamples) break;
            const double u = s.actualPosMm[uAxis];
            if (!std::isfinite(u)) continue;
            const double vRaw = s.actualPosMm[vAxis];
            const double v = sawV && std::isfinite(vRaw) ? vRaw : 0.0;
            std::array<double, 3> pos = s.actualPosMm;
            pos[vAxis] = v;  // collapsed plane axis → degenerate strip
            double lag = 0.0, speed2 = 0.0;
            bool any = false;
            for (size_t a = 0; a < rd.axisCount; ++a) {
                if (std::isfinite(s.lagMm[a])) {
                    lag = std::max(lag, std::abs(s.lagMm[a]));
                    any = true;
                }
                if (std::isfinite(s.actualVelMmPerSec[a]))
                    speed2 += s.actualVelMmPerSec[a] * s.actualVelMmPerSec[a];
            }
            if (!any) continue;
            hm.addSample3D(pos, std::sqrt(speed2), 0.0, lag, 1.0);
            ++samplesUsed;
        }
        if (samplesUsed >= kMaxFedSamples) break;
    }
    if (samplesUsed == 0) return fail("no usable samples in selected runs");

    // ---- emit row-major grid, NaN-masking thin cells ---------------------
    const auto cells = hm.getAllCells();
    std::vector<double> values;
    values.reserve(cells.size());
    uint64_t cellsValid = 0;
    const size_t nCols = static_cast<size_t>(std::ceil(
        (hc.maxBounds[uAxis] - hc.minBounds[uAxis]) / hc.resolution2D));
    const size_t nRows = static_cast<size_t>(std::ceil(
        (hc.maxBounds[vAxis] - hc.minBounds[vAxis]) / hc.resolution2D));
    for (const auto& c : cells) {
        const double val =
            metric == 0 ? c.metrics.meanTrackingError
            : metric == 1 ? c.metrics.maxTrackingError
                          : c.metrics.maxAchievedVelocity;
        const bool ok = c.metrics.sampleCount >= hc.minSamplesForValidity;
        if (ok) ++cellsValid;
        values.push_back(ok ? val : std::numeric_limits<double>::quiet_NaN());
    }

    r.returnValue = encodeTagged({
        {1,  fieldScalar(plane)},
        {2,  fieldScalar(metric)},
        {3,  fieldScalar<uint64_t>(nRows)},
        {4,  fieldScalar<uint64_t>(nCols)},
        {5,  fieldScalar(minU)},
        {6,  fieldScalar(maxU)},
        {7,  fieldScalar(minV)},
        {8,  fieldScalar(maxV)},
        {9,  encodeF64Array(values)},
        {10, fieldScalar(samplesUsed)},
        {11, fieldScalar(cellsValid)},
        {12, fieldScalar<uint64_t>(runs.size())},
    });
    r.success = true;
    r.error = io::ErrorCode::None;
    return r;
}

} // namespace tether::io::servo
