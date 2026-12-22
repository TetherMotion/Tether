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

double trapezoidTimeAtDistance(const PredictedMoveOut& move,
                               double lengthMm, double xMm)
{
    if (xMm <= 0.0)
        return 0.0;
    (void)lengthMm;
    const double xa = phaseDistance(move.startV, move.cruiseV, move.accelT);
    if (xMm < xa && move.accelT > 0.0) {
        const double rate = (move.cruiseV - move.startV) / move.accelT;
        if (std::abs(rate) < 1e-12)
            return move.startV > 0.0 ? xMm / move.startV : 0.0;
        const double disc =
            move.startV * move.startV + 2.0 * rate * xMm;
        if (disc <= 0.0)
            return 0.0;
        return (-move.startV + std::sqrt(disc)) / rate;
    }
    double t = move.accelT;
    double x = xa;
    const double xc = phaseDistance(move.cruiseV, move.cruiseV,
                                    move.cruiseT);
    if (xMm < x + xc)
        return t + (move.cruiseV > 0.0 ? (xMm - x) / move.cruiseV : 0.0);
    t += move.cruiseT;
    x += xc;
    if (move.decelT <= 0.0)
        return t;
    const double xInto = xMm - x;
    const double rate = (move.endV - move.cruiseV) / move.decelT;
    if (std::abs(rate) < 1e-12)
        return t + (move.cruiseV > 0.0 ? xInto / move.cruiseV : 0.0);
    const double disc = move.cruiseV * move.cruiseV + 2.0 * rate * xInto;
    if (disc <= 0.0)
        return t + move.decelT;
    return t + (-move.cruiseV + std::sqrt(disc)) / rate;
}

double trapezoidDistanceAtTime(const PredictedMoveOut& move, double tSec)
{
    if (tSec <= 0.0)
        return 0.0;
    if (tSec < move.accelT) {
        const double rate = move.accelT > 0.0
                                ? (move.cruiseV - move.startV) / move.accelT
                                : 0.0;
        return move.startV * tSec + 0.5 * rate * tSec * tSec;
    }
    double x = phaseDistance(move.startV, move.cruiseV, move.accelT);
    double t = move.accelT;
    if (tSec < t + move.cruiseT)
        return x + move.cruiseV * (tSec - t);
    x += phaseDistance(move.cruiseV, move.cruiseV, move.cruiseT);
    t += move.cruiseT;
    const double td = tSec - t;
    const double rate = move.decelT > 0.0
                            ? (move.endV - move.cruiseV) / move.decelT
                            : 0.0;
    return x + move.cruiseV * td + 0.5 * rate * td * td;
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
        // Frame-aware: evaluate both endpoints in the piece's own frame
        // — at retraction discontinuities the naive difference includes
        // the jump carried by the aux event, inflating the ratio by
        // orders of magnitude (measured 0.045 → 0.2325 in the wipe
        // corpus probe).
        const double mid = 0.5 * (p.sourceS0 + p.sourceS1);
        return (valueAtInPieceFrame(p.sourceS1, mid) -
                valueAtInPieceFrame(p.sourceS0, mid)) /
               length;
    }

    /// Frame-aware evaluation: the hint piece's midpoint determines
    /// which original piece's frame to evaluate in. Retraction
    /// discontinuities are jumps carried by zero-length aux events —
    /// samples within one piece must never mix frames across them.
    double valueAtInPieceFrame(double s, double hintS) const
    {
        if (pieces.empty())
            return 0.0;
        // find original piece containing the hint (interior membership)
        const Breakpoint* frame = nullptr;
        for (const auto& bp : pieces) {
            if (hintS >= bp.s0 && hintS <= bp.s1) {
                frame = &bp;
                break;
            }
        }
        if (!frame)
            return valueAt(s);
        const double span = frame->s1 - frame->s0;
        if (span <= 0.0)
            return frame->e1;
        const double lambda =
            std::clamp((s - frame->s0) / span, 0.0, 1.0);
        return frame->e0 + lambda * (frame->e1 - frame->e0);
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

    AuxSegmentationOptions segOptions;
    segOptions.auxToleranceMm = options.auxToleranceMm;
    segOptions.minSegmentLengthMm = options.minSegmentLengthMm;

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

        // ---- 2a. time-domain compensation smoothing ------------------
        // Compensation is a time-domain phenomenon exported through the
        // position parametrization. Without smoothing, ratio gates
        // (print↔wipe transitions) create spatial discontinuities that
        // fragment segmentation and spike ratios beyond machine
        // validity — upstream Klipper solves the identical problem by
        // triangular smooth-time convolution, reproduced here.
        std::vector<double> moveStartT(program.primitives.size(), 0.0);
        {
            double tAcc = 0.0;
            for (std::size_t i = 0; i < predicted.size(); ++i) {
                moveStartT[i] = tAcc;
                tAcc += predicted[i].duration();
            }
        }
        const double totalT =
            moveStartT.empty()
                ? 0.0
                : moveStartT.back() + predicted.back().duration();

        const bool smoothing =
            options.smoothTimeSeconds > 0.0 && totalT > 0.0;
        std::vector<double> compGrid;
        double gridDt = 0.0;
        if (smoothing) {
            const double tau = options.smoothTimeSeconds;
            gridDt = std::min(tau / 6.0, totalT / 64.0);
            gridDt = std::max(gridDt, totalT / 200000.0);
            const std::size_t n =
                static_cast<std::size_t>(std::ceil(totalT / gridDt)) + 1;
            std::vector<double> raw(n, 0.0);
            // cumulative-time lookup via binary search
            const auto moveIndexAtTime = [&](double t) -> std::size_t {
                auto it = std::upper_bound(moveStartT.begin(),
                                           moveStartT.end(), t);
                if (it == moveStartT.begin())
                    return 0;
                return static_cast<std::size_t>(
                    std::min<std::ptrdiff_t>(
                        std::distance(moveStartT.begin(), it) - 1,
                        static_cast<std::ptrdiff_t>(
                            program.primitives.size() - 1)));
            };
            for (std::size_t k = 0; k < n; ++k) {
                const double t = k * gridDt;
                const std::size_t idx = moveIndexAtTime(t);
                const auto& p = program.primitives[idx];
                const double length = p.lengthMm();
                if (length <= 0.0)
                    continue;
                const double x = trapezoidDistanceAtTime(
                    predicted[idx], t - moveStartT[idx]);
                const double v = trapezoidVelocityAtDistance(
                    predicted[idx], length, x);
                const double rNom = nominal.nominalRatio(p);
                const double span = p.sourceS1 - p.sourceS0;
                const double sApprox =
                    p.sourceS0 +
                    (span > 0.0 ? (x / length) * span : 0.0);
                raw[k] = (rNom == 0.0 && !options.allowTravelBleed)
                             ? 0.0
                             : law.compensationAt(sApprox, v, rNom);
            }
            // triangular convolution, support ±tau, zero padding —
            // physically comp is zero outside the print stream
            const std::size_t halfw = std::max<std::size_t>(
                1, static_cast<std::size_t>(std::ceil(tau / gridDt)));
            double wsum = 0.0;
            std::vector<double> kernel(2 * halfw + 1);
            for (std::size_t j = 0; j <= 2 * halfw; ++j) {
                const double frac =
                    1.0 - std::abs(static_cast<double>(j) -
                                   static_cast<double>(halfw)) /
                              static_cast<double>(halfw + 1);
                kernel[j] = frac;
                wsum += frac;
            }
            for (auto& w : kernel)
                w /= wsum;
            compGrid.assign(n, 0.0);
            for (std::size_t i = 0; i < n; ++i) {
                double acc = 0.0;
                for (std::size_t j = 0; j < kernel.size(); ++j) {
                    const long src = static_cast<long>(i) +
                                     static_cast<long>(j) -
                                     static_cast<long>(halfw);
                    if (src >= 0 && src < static_cast<long>(n))
                        acc += kernel[j] * raw[src];
                }
                compGrid[i] = acc;
            }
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
        // evaluated against the predicted velocity at s. Piece-aware:
        // the hint piece fixes the nominal frame at retraction
        // discontinuities (the jump belongs to the aux event, never to
        /// adjacent segments).
        const auto bakedEofS = [&](double s,
                                   const ExportedPrimitive& hint) -> double {
            // locate covering primitive in the CURRENT list — the hint
            // wins when s lies within its span: boundary endpoints are
            // evaluated in their own piece's kinematic frame (execution
            // velocity is continuous, so this is consistent for real
            // predictions and correct-by-construction for stub ones).
            std::size_t idx = program.primitives.size();
            auto matches = [](const ExportedPrimitive& cand, double ss) {
                return ss >= cand.sourceS0 - 1e-12 &&
                       ss <= cand.sourceS1 + 1e-12;
            };
            for (std::size_t i = 0; i < program.primitives.size(); ++i) {
                const auto& cand = program.primitives[i];
                if (matches(cand, s) &&
                    std::abs(cand.sourceS0 - hint.sourceS0) < 1e-12 &&
                    std::abs(cand.sourceS1 - hint.sourceS1) < 1e-12) {
                    idx = i;
                    break;
                }
            }
            if (idx >= program.primitives.size()) {
                for (std::size_t i = 0; i < program.primitives.size();
                     ++i) {
                    const auto& p = program.primitives[i];
                    if (s >= p.sourceS0 && s <= p.sourceS1) {
                        idx = i;
                        break;
                    }
                }
            }
            const double hintMid = 0.5 * (hint.sourceS0 + hint.sourceS1);
            if (idx >= program.primitives.size())
                return nominal.valueAtInPieceFrame(s, hintMid);
            const auto& p = program.primitives[idx];
            const double span = p.sourceS1 - p.sourceS0;
            const double length = p.lengthMm();
            double lambda = 1.0;
            double v = predicted[idx].endV;
            if (span > 0.0 && length > 0.0) {
                lambda = (s - p.sourceS0) / span;
                v = trapezoidVelocityAtDistance(predicted[idx], length,
                                                lambda * length);
            }
            const double rNom = nominal.nominalRatio(p);
            double comp;
            if (smoothing) {
                const double tPos =
                    moveStartT[idx] + trapezoidTimeAtDistance(
                                            predicted[idx], length,
                                            lambda * length);
                const double gridPos = tPos / gridDt;
                const std::size_t k0 =
                    static_cast<std::size_t>(std::max(0.0, gridPos));
                if (k0 + 1 < compGrid.size()) {
                    const double frac = gridPos - k0;
                    comp = compGrid[k0] * (1.0 - frac) +
                           compGrid[k0 + 1] * frac;
                } else {
                    comp = compGrid.empty() ? 0.0 : compGrid.back();
                }
            } else {
                comp = (rNom == 0.0 && !options.allowTravelBleed)
                           ? 0.0
                           : law.compensationAt(s, v, rNom);
            }
            return nominal.valueAtInPieceFrame(s, hintMid) + comp;
        };

        double peak = 0.0;
        // Peak tracking must observe interior samples too — endpoints
        // are often standstill positions with zero compensation.
        const auto bakedTracked = [&](double s,
                                      const ExportedPrimitive& hint) {
            const double hintMid =
                0.5 * (hint.sourceS0 + hint.sourceS1);
            const double nom = nominal.valueAtInPieceFrame(s, hintMid);
            const double baked = bakedEofS(s, hint);
            peak = std::max(peak, std::abs(baked - nom));
            return baked;
        };
        for (std::size_t i = 0; i < program.primitives.size(); ++i) {
            ExportedPrimitive& p = program.primitives[i];
            if (p.auxBegin.empty() || p.auxEnd.empty())
                continue;
            p.auxBegin[0] = bakedTracked(p.sourceS0, p);
            p.auxEnd[0] = bakedTracked(p.sourceS1, p);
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
        result.worstFinalDeviationMm = seg.worstFinalDeviationMm;
        result.deviationToleranceMm = segOptions.auxToleranceMm;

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
