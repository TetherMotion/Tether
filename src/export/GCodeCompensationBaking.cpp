/**
 * @file GCodeCompensationBaking.cpp
 * @brief Compensation baking into exported E coordinates (#57).
 */

#include "tether/export/GCodeCompensationBaking.hpp"

#include "tether/export/GCodeAuxSegmentation.hpp"
#include "tether/export/GCodeKlipperCompliance.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace GCodeExport {

namespace {

/// Distance covered in one trapezoid phase with linear velocity change.
double phaseDistance(double v0, double v1, double t)
{
    return 0.5 * (v0 + v1) * t;
}

} // namespace

double trapezoidVelocityAtDistance(const PredictedMoveOut& move,
                                   double lengthMm, double xMm)
{
    if (xMm <= 0.0)
        return move.startV;
    if (xMm >= lengthMm)
        return move.endV;

    // --- accel phase ---
    const double xa = phaseDistance(move.startV, move.cruiseV, move.accelT);
    if (xMm < xa && move.accelT > 0.0) {
        const double rate = (move.cruiseV - move.startV) / move.accelT;
        if (std::abs(rate) < 1e-12)
            return move.startV;
        // x = startV·t + ½·rate·t² → positive root
        const double disc =
            move.startV * move.startV + 2.0 * rate * xMm;
        if (disc <= 0.0)
            return move.startV;
        const double t = (-move.startV + std::sqrt(disc)) / rate;
        return move.startV + rate * t;
    }

    // --- cruise phase ---
    const double xc = xa + phaseDistance(move.cruiseV, move.cruiseV,
                                         move.cruiseT);
    if (xMm < xc)
        return move.cruiseV;

    // --- decel phase ---
    if (move.decelT <= 0.0)
        return move.endV;
    const double xIntoDecel = xMm - xc;
    const double rate = (move.endV - move.cruiseV) / move.decelT;
    if (std::abs(rate) < 1e-12)
        return move.cruiseV;
    const double disc = move.cruiseV * move.cruiseV + 2.0 * rate * xIntoDecel;
    if (disc <= 0.0)
        return move.endV;
    const double t = (-move.cruiseV + std::sqrt(disc)) / rate;
    return move.cruiseV + rate * t;
}

namespace {

/// Piecewise-linear lookup over the ORIGINAL nominal aux endpoints —
/// preserved across iterations because baking mutates primitive state.
struct NominalAuxLookup {
    struct Breakpoint {
        double s0, s1, e0, e1;
    };
    std::vector<Breakpoint> pieces;

    static NominalAuxLookup capture(const ExportProgram& program)
    {
        NominalAuxLookup lut;
        for (const auto& p : program.primitives) {
            if (p.auxBegin.empty() || p.auxEnd.empty())
                continue;
            lut.pieces.push_back(
                {p.sourceS0, p.sourceS1, p.auxBegin[0], p.auxEnd[0]});
        }
        return lut;
    }

    /// Nominal cumulative E at source position s. Outside coverage,
    /// clamps to the nearest endpoint value.
    double valueAt(double s) const
    {
        if (pieces.empty())
            return 0.0;
        if (s <= pieces.front().s0)
            return pieces.front().e0;
        if (s >= pieces.back().s1)
            return pieces.back().e1;
        // linear scan is acceptable for v1 iteration counts; pieces are
        // few compared to sample counts.
        for (const auto& bp : pieces) {
            if (s >= bp.s0 && s <= bp.s1) {
                const double span = bp.s1 - bp.s0;
                if (span <= 0.0)
                    return bp.e1;
                const double lambda = (s - bp.s0) / span;
                return bp.e0 + lambda * (bp.e1 - bp.e0);
            }
        }
        // gap between pieces (shouldn't happen post-compression)
        return pieces.back().e1;
    }

    double nominalRatio(const ExportedPrimitive& p) const
    {
        const double length = p.lengthMm();
        if (length <= 0.0)
            return 0.0;
        return (valueAt(p.sourceS1) - valueAt(p.sourceS0)) / length;
    }
};

} // namespace

CompensationBakingResult bakeCompensation(
    ExportProgram& program, IExecutionPrediction& prediction,
    ICompensationLaw& law, const CompensationBakingOptions& options)
{
    CompensationBakingResult result;
    if (program.auxChannelNames.empty())
        return result;
    if (program.primitives.empty())
        return result;

    const NominalAuxLookup nominal = NominalAuxLookup::capture(program);

    std::vector<double> caps(program.primitives.size(),
                             options.machineMaxAccelMmPerSec2);
    std::vector<double> prevCaps;

    AuxSegmentationOptions segOptions; // defaults — documented knobs

    for (std::size_t iter = 0; iter < options.maxIterations; ++iter) {
        // ---- 1. build prediction input from current state -----------
        std::vector<PredictionMoveIn> moves;
        moves.reserve(program.primitives.size());
        for (std::size_t i = 0; i < program.primitives.size(); ++i) {
            const ExportedPrimitive& p = program.primitives[i];
            PredictionMoveIn in;
            in.begin = p.begin;
            in.end = p.end;
            in.lengthMm = p.lengthMm();
            in.feedrateMmPerS = p.feedMmPerMin / 60.0;
            in.accelCapMmPerSec2 =
                i < caps.size() ? caps[i]
                                : options.machineMaxAccelMmPerSec2;
            // Ratio from the NOMINAL channel for classification — the
            // bake preserves the sign structure approximately; nominal
            // is the robust classification source.
            const double rNom = nominal.nominalRatio(p);
            in.extrusionRatio = rNom;
            in.extrusionDeltaMm = nominal.valueAt(p.sourceS1) -
                                  nominal.valueAt(p.sourceS0);
            double dx = 0.0, dy = 0.0;
            if (p.begin.dim() > 0)
                dx = p.end.unchecked(0) - p.begin.unchecked(0);
            if (p.begin.dim() > 1)
                dy = p.end.unchecked(1) - p.begin.unchecked(1);
            in.extrudeOnly =
                std::abs(dx) < 1e-12 && std::abs(dy) < 1e-12 &&
                rNom != 0.0;
            in.isTravel = rNom == 0.0;
            moves.push_back(in);
        }

        // ---- 2. predict execution ------------------------------------
        const std::vector<PredictedMoveOut> predicted =
            prediction.plan(moves);
        if (predicted.size() != moves.size()) {
            result.error = {ExportErrorCode::InvalidOptions,
                            "execution prediction returned wrong move "
                            "count"};
            return result;
        }

        // ---- 2b. non-causal law precomputation ----------------------
        // Convolutional laws precompute over the whole predicted
        // profile — including the future, which is known offline.
        // Positions/velocities are sampled on a uniform grid fine
        // enough for overlap-add style windowing.
        {
            std::vector<double> gridS, gridV;
            for (std::size_t i = 0; i < program.primitives.size(); ++i) {
                const auto& p = program.primitives[i];
                const double span = p.sourceS1 - p.sourceS0;
                const double length = p.lengthMm();
                if (span <= 0.0 || length <= 0.0)
                    continue;
                const int n = std::clamp(
                    static_cast<int>(std::ceil(length * 8.0)), 4, 256);
                for (int k = 0; k <= n; ++k) {
                    const double lambda =
                        static_cast<double>(k) / n;
                    const double s = p.sourceS0 + lambda * span;
                    gridS.push_back(s);
                    gridV.push_back(trapezoidVelocityAtDistance(
                        predicted[i], length, lambda * length));
                }
            }
            law.prepareProfile(gridS, gridV);
        }

        // ---- 3. bake endpoints ---------------------------------------
        // Per-position baked demand oracle: nominal E plus compensation
        // evaluated against the predicted velocity at s.
        const auto bakedEofS = [&](double s) -> double {
            // locate covering primitive in the CURRENT list
            std::size_t idx = program.primitives.size();
            for (std::size_t i = 0; i < program.primitives.size(); ++i) {
                const auto& p = program.primitives[i];
                if (s >= p.sourceS0 && s <= p.sourceS1) {
                    idx = i;
                    break;
                }
            }
            if (idx >= program.primitives.size())
                return nominal.valueAt(s);
            const auto& p = program.primitives[idx];
            const double span = p.sourceS1 - p.sourceS0;
            const double length = p.lengthMm();
            double v = predicted[idx].endV;
            if (span > 0.0 && length > 0.0) {
                const double lambda = (s - p.sourceS0) / span;
                v = trapezoidVelocityAtDistance(predicted[idx], length,
                                                lambda * length);
            }
            const double rNom = nominal.nominalRatio(p);
            const double comp =
                (rNom == 0.0 && !options.allowTravelBleed)
                    ? 0.0
                    : law.compensationAt(s, v, rNom);
            return nominal.valueAt(s) + comp;
        };

        double peak = 0.0;
        // Peak tracking must observe interior samples too — endpoints
        // are often standstill positions with zero compensation.
        const auto bakedTracked = [&](double s) {
            const double nom = nominal.valueAt(s);
            const double baked = bakedEofS(s);
            peak = std::max(peak, std::abs(baked - nom));
            return baked;
        };
        for (std::size_t i = 0; i < program.primitives.size(); ++i) {
            ExportedPrimitive& p = program.primitives[i];
            if (p.auxBegin.empty() || p.auxEnd.empty())
                continue;
            p.auxBegin[0] = bakedTracked(p.sourceS0);
            p.auxEnd[0] = bakedTracked(p.sourceS1);
        }
        // ---- 4. segment the baked channel ----------------------------
        AuxSegmentationResult seg =
            segmentAuxChannel(program, bakedTracked, segOptions);
        if (!seg.error.message.empty()) {
            result.error = seg.error;
            return result;
        }
        for (const auto& w : seg.warnings)
            result.warnings.push_back(w);
        // Peak assignment after segmentation: interior sample
        // evaluations during deviation measurement count too.
        result.peakCompensationMm = peak;

        // ---- 5. caps from baked ratios -------------------------------
        std::vector<double> newCaps(program.primitives.size(),
                                    options.machineMaxAccelMmPerSec2);
        for (std::size_t i = 0; i < program.primitives.size(); ++i) {
            const ExportedPrimitive& p = program.primitives[i];
            const KlipperMoveClass cls = classifyKlipperMove(p);
            if (cls == KlipperMoveClass::Travel ||
                cls == KlipperMoveClass::ExtrudeOnly)
                continue;
            const double rE = std::abs(extrusionRatio(p));
            if (rE <= 0.0)
                continue;
            // α = 1 always: target PA is disabled in the baked export.
            double cap = options.extruderAccelLimitMmPerSec2 / rE;
            cap = std::max(cap, options.minAccelCapMmPerSec2);
            cap = std::min(cap, options.machineMaxAccelMmPerSec2);
            if (cap < options.machineMaxAccelMmPerSec2) {
                cap = std::pow(options.bandRatio,
                               std::floor(std::log(cap) /
                                          std::log(options.bandRatio)));
            }
            newCaps[i] = cap;
        }

        // ---- 6. convergence ------------------------------------------
        result.iterations = iter + 1;
        bool converged = prevCaps.size() == newCaps.size();
        if (converged) {
            for (std::size_t i = 0; i < newCaps.size(); ++i) {
                const double scale = std::max(newCaps[i], prevCaps[i]);
                if (std::abs(newCaps[i] - prevCaps[i]) >
                    options.convergenceTolerance * scale) {
                    converged = false;
                    break;
                }
            }
        }
        caps = std::move(newCaps);
        if (converged) {
            result.converged = true;
            break;
        }
        prevCaps = caps;
    }

    if (!result.converged && result.iterations >= options.maxIterations) {
        result.warnings.push_back(
            "compensation baking fixed point did not converge within "
            "the iteration cap — falling back to element-wise strictest "
            "caps seen (conservative)");
        if (prevCaps.size() == caps.size()) {
            for (std::size_t i = 0; i < caps.size(); ++i)
                caps[i] = std::min(caps[i], prevCaps[i]);
        }
    }
    result.finalAccelCapsMmPerSec2 = std::move(caps);
    return result;
}

} // namespace GCodeExport
