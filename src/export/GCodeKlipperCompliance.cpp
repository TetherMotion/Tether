/**
 * @file GCodeKlipperCompliance.cpp
 * @brief Per-primitive extrusion-ratio accel/velocity modulation (#55).
 */

#include "tether/export/GCodeKlipperCompliance.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <sstream>

namespace GCodeExport {

namespace {

constexpr double kXyEpsilon = 1e-12;

std::string formatCap(double value)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6g", value);
    return buf;
}

} // namespace

double extrusionRatio(const ExportedPrimitive& primitive)
{
    if (primitive.auxBegin.empty() || primitive.auxEnd.empty())
        return 0.0;
    const double length = primitive.lengthMm();
    if (length <= 0.0)
        return 0.0;
    return (primitive.auxEnd[0] - primitive.auxBegin[0]) / length;
}

KlipperMoveClass classifyKlipperMove(const ExportedPrimitive& primitive)
{
    const double rE = extrusionRatio(primitive);
    if (rE == 0.0)
        return KlipperMoveClass::Travel;
    // Upstream: extrude-only class whenever X and Y displacement are
    // both zero — including Z-only+E moves.
    double dx = 0.0, dy = 0.0;
    if (primitive.begin.dim() > 0 && primitive.end.dim() > 0)
        dx = primitive.end.unchecked(0) - primitive.begin.unchecked(0);
    if (primitive.begin.dim() > 1 && primitive.end.dim() > 1)
        dy = primitive.end.unchecked(1) - primitive.begin.unchecked(1);
    if (std::abs(dx) < kXyEpsilon && std::abs(dy) < kXyEpsilon)
        return KlipperMoveClass::ExtrudeOnly;
    return rE < 0.0 ? KlipperMoveClass::WipeRetract : KlipperMoveClass::Print;
}

KlipperComplianceResult applyKlipperComplianceModulation(
    ExportProgram& program, const KlipperComplianceOptions& options)
{
    KlipperComplianceResult result;
    if (program.auxChannelNames.empty())
        return result; // geometry-only: nothing to enforce
    if (options.machineMaxAccelMmPerSec2 <= 0.0 ||
        options.extruderAccelLimitMmPerSec2 <= 0.0 ||
        options.bandRatio <= 1.0 || options.paAmplification <= 0.0) {
        result.error = {ExportErrorCode::InvalidOptions,
                        "invalid compliance option values"};
        return result;
    }

    const double machineAccel = options.machineMaxAccelMmPerSec2;
    const double alpha = options.paAmplification;

    // ---- per-primitive caps ------------------------------------------
    std::vector<double> caps(program.primitives.size(), machineAccel);
    bool anyCapped = false;
    for (std::size_t i = 0; i < program.primitives.size(); ++i) {
        ExportedPrimitive& p = program.primitives[i];
        const KlipperMoveClass cls = classifyKlipperMove(p);
        if (cls == KlipperMoveClass::Travel ||
            cls == KlipperMoveClass::ExtrudeOnly)
            continue;
        const double rE = std::abs(extrusionRatio(p));
        // Wipe retractions never see pressure advance upstream — α=1.
        const double effAlpha =
            cls == KlipperMoveClass::WipeRetract ? 1.0 : alpha;

        // Accel cap: a_move ≤ aE_lim/(|r_e|·α), quantized down into
        // geometric bands.
        double cap = options.extruderAccelLimitMmPerSec2 / (rE * effAlpha);
        if (cap < options.minAccelCapMmPerSec2) {
            cap = options.minAccelCapMmPerSec2;
            std::ostringstream oss;
            oss << "primitive " << i << " requires accel cap below the "
                << "configured floor (r_e=" << rE << ") — clamped to "
                << options.minAccelCapMmPerSec2
                << " mm/s^2, compliance not guaranteed";
            result.warnings.push_back(oss.str());
        }
        cap = std::min(cap, machineAccel);
        // Quantize down into geometric bands — but only strictly below
        // the machine band: the uncapped state must remain exactly the
        // machine accel, or every primitive would be pointlessly
        // modulated into the next-lower band.
        double quantized = cap;
        if (cap < machineAccel) {
            quantized =
                std::pow(options.bandRatio,
                         std::floor(std::log(cap) /
                                    std::log(options.bandRatio)));
        }
        caps[i] = quantized;
        if (quantized < machineAccel) {
            ++result.cappedPrimitiveCount;
            anyCapped = true;
        }

        // Velocity cap: F ≤ vE_lim/|r_e| (melt-flow), applied directly
        // to the assigned feed. α does not apply to the velocity
        // amplitude — PA's velocity amplification is a transient accel-
        // phase phenomenon, and the cap targets sustained melt flow.
        if (options.extruderVelocityLimitMmPerSec > 0.0 &&
            p.feedMmPerMin > 0.0) {
            const double vCapMmPerSec =
                options.extruderVelocityLimitMmPerSec / rE;
            const double fCapMmPerMin = vCapMmPerSec * 60.0;
            if (p.feedMmPerMin > fCapMmPerMin) {
                p.feedMmPerMin = fCapMmPerMin;
                ++result.velocityCappedPrimitiveCount;
            }
        }
    }
    if (!anyCapped)
        return result; // no capped regions — no modulation noise at all

    // ---- group consecutive same-band primitives ----------------------
    // Emit SET_VELOCITY_LIMIT ACCEL=<cap> at every band transition,
    // including transitions back to the uncapped machine band — the
    // transition emission doubles as the restoration.
    struct BandRun {
        double cap;
        std::size_t firstIndex;
    };
    std::vector<BandRun> runs;
    for (std::size_t i = 0; i < program.primitives.size(); ++i) {
        if (runs.empty() || caps[i] != runs.back().cap)
            runs.push_back({caps[i], i});
    }

    // Ordering among zero-length events at identical source positions:
    // append after all pre-existing events so user semantics win ties.
    std::size_t order = 0;
    for (const auto& cmd : program.commands)
        order = std::max(order, cmd.inputOrder);
    for (const auto& ev : program.auxEvents)
        order = std::max(order, ev.inputOrder);
    for (const auto& d : program.dwells)
        order = std::max(order, d.inputOrder);
    ++order;

    // Emit at every band transition. The first band is always emitted
    // (even when it is the uncapped machine band): execution then does
    // not depend on the target's startup accel state, and transitions
    // back to uncapped double as the restoration.
    std::size_t emitted = 0;
    std::optional<double> emittedState;
    for (const BandRun& run : runs) {
        if (emittedState && *emittedState == run.cap)
            continue;
        const ExportedPrimitive& first = program.primitives[run.firstIndex];
        ExportedCommand cmd;
        cmd.sourceS = first.sourceS0;
        cmd.inputOrder = order++;
        std::ostringstream oss;
        oss << "SET_VELOCITY_LIMIT ACCEL=" << formatCap(run.cap);
        if (options.emitComments) {
            oss << (run.cap < machineAccel
                        ? " ; tether-export: extruder accel compliance band"
                        : " ; tether-export: accel restore");
        }
        cmd.text = oss.str();
        program.commands.push_back(std::move(cmd));
        emittedState = run.cap;
        ++emitted;
    }

    result.emittedCommandCount = emitted;
    return result;
}

} // namespace GCodeExport
