/**
 * @file GCodeCompensationBaking.hpp
 * @brief Compensation baking into exported E coordinates plus the
 *        firmware-agnostic execution-prediction interface (#57).
 *
 * @details
 * Bakes extrusion compensation — any model: linear PA, power-law,
 * Cross-WLF, LPV/LTI deconvolution — directly into exported E
 * coordinates, correct for the velocity profile the target firmware
 * will *actually* realize. Since G-code encodes E as a function of
 * position (not velocity or time), the bake must use exact execution
 * prediction; Klipper-class planners are deterministic, so prediction
 * is exact rather than statistical.
 *
 * Architecture:
 * - IExecutionPrediction: implemented by target-firmware emulations
 *   (the TetherKlipper oracle). The export stays firmware-agnostic.
 * - ICompensationLaw: law-agnostic compensation source. Instantaneous
 *   laws evaluate pointwise; convolutional/non-causal laws precompute
 *   over the whole predicted profile in prepareProfile — non-causality
 *   (pre-ringing) is expressible because the future is known offline.
 * - bakeCompensation(): the fixed-point driver — caps depend on ratios,
 *   ratios on the bake, the bake on the velocity profile, the profile
 *   on the caps. Bounded iteration, conservative resolution.
 */
#pragma once

#include "GCodePrimitive.hpp"

#include <cstddef>
#include <functional>
#include <memory>
#include <vector>

namespace GCodeExport {

// ===========================================================================
// Execution prediction (implemented by target-firmware emulations)
// ===========================================================================

/** @brief One move to predict, in export order. */
struct PredictionMoveIn {
    /// Absolute begin/end positions — junction velocities depend on the
    /// direction change between consecutive moves, so exact prediction
    /// needs the geometry, not just lengths.
    tether::motion::RVec begin;
    tether::motion::RVec end;
    /// Distance of the move in mm (Cartesian, matching the primitive).
    double lengthMm = 0.0;
    /// Requested feedrate in mm/s (post velocity-cap).
    double feedrateMmPerS = 0.0;
    /// Move accel cap in mm/s² (modulation input — the fixed-point
    /// coupling). std::numeric_limits<double>::infinity() means the
    /// machine default applies.
    double accelCapMmPerSec2 = 0.0;
    /// Extrusion ratio of the move (filament-mm per mm) — sign
    /// preserved. Predictions need it for extruder-limit classification
    /// (extrude-only, wipe) and junction rules.
    double extrusionRatio = 0.0;
    /// Absolute E displacement of the move in filament-mm. Needed
    /// separately because extrude-only moves have zero Cartesian length
    /// — their ratio is undefined but their E motion is real and
    /// affects lookahead/junctions.
    double extrusionDeltaMm = 0.0;
    /// True when the move has no X/Y displacement (extrude-only class).
    bool extrudeOnly = false;
    /// True for travel moves (no extrusion).
    bool isTravel = false;
};

/** @brief Resolved trapezoid of one predicted move. */
struct PredictedMoveOut {
    double startV = 0.0;
    double cruiseV = 0.0;
    double endV = 0.0;
    double accelT = 0.0;
    double cruiseT = 0.0;
    double decelT = 0.0;
    double accel = 0.0; ///< magnitude, mm/s²
    double duration() const { return accelT + cruiseT + decelT; }
};

/**
 * @brief Velocity at distance @p xMm into a resolved trapezoid move of
 *        length @p lengthMm. Exact trapezoid algebra (quadratic
 *        inversion per phase); clamps at the endpoints. Exposed for
 *        testing.
 */
double trapezoidVelocityAtDistance(const PredictedMoveOut& move,
                                   double lengthMm, double xMm);

/**
 * @brief Time at distance @p xMm into a resolved trapezoid (seconds
 *        relative to move start). Exact per-phase inversion. Exposed
 *        for testing.
 */
double trapezoidTimeAtDistance(const PredictedMoveOut& move,
                               double lengthMm, double xMm);

/**
 * @brief Distance covered at time @p tSec into a resolved trapezoid.
 *        Exact per-phase integration. Exposed for testing.
 */
double trapezoidDistanceAtTime(const PredictedMoveOut& move,
                               double tSec);

/**
 * @brief Firmware-agnostic execution prediction interface.
 *
 * Implementations resolve a stream of moves the way the target
 * firmware's deterministic planner would — including lookahead,
 * junction velocity limits, extruder classification and runtime
 * accel-cap capture semantics.
 */
class IExecutionPrediction {
public:
    virtual ~IExecutionPrediction() = default;

    /**
     * @brief Resolve a complete move stream.
     * @param moves Moves in export order. `accelCapMmPerSec2` is the
     *        modulation input — implementations must capture it per
     *        move exactly like the target firmware captures runtime
     *        limit changes.
     * @return One resolution per input move, same order.
     */
    virtual std::vector<PredictedMoveOut> plan(
        const std::vector<PredictionMoveIn>& moves) = 0;
};

// ===========================================================================
// Compensation law (law-agnostic)
// ===========================================================================

/**
 * @brief Compensation source interface.
 *
 * Instantaneous laws (linear PA, power-law, Cross-WLF algebraic)
 * implement `compensationAt` pointwise. Convolutional or otherwise
 * non-causal laws (LPV/LTI deconvolution) additionally implement
 * `prepareProfile`, caching position-indexed results that
 * `compensationAt` then returns — the whole future of the execution is
 * known at export time, so non-causal compensation is expressible.
 */
class ICompensationLaw {
public:
    virtual ~ICompensationLaw() = default;

    /**
     * @brief Compensation offset in filament-mm at one position.
     * @param sourceS Source arc-length position (mm).
     * @param velocityMmPerS Predicted move velocity (mm/s).
     * @param rNominalMmPerMm Nominal extrusion ratio (filament-mm per
     *        path-mm); zero on travel.
     */
    virtual double compensationAt(double sourceS, double velocityMmPerS,
                                  double rNominalMmPerMm) const = 0;

    /**
     * @brief Profile precomputation hook for non-causal laws.
     *        Positions/velocities cover the contiguous extrusion region
     *        being baked. Default no-op for instantaneous laws.
     */
    virtual void prepareProfile(
        const std::vector<double>& /*positionsMm*/,
        const std::vector<double>& /*velocitiesMmPerS*/)
    {
    }
};

/**
 * @brief Linear pressure-advance reference law:
 *        comp = kPA · rNominal · v for positive ratios. Naturally zero
 *        at standstill, so continuity at retraction boundaries is
 *        automatic. Negative-ratio moves (wipe-retraction) carry no
 *        compensation — matching upstream `can_pressure_advance`
 *        gating and the physics (pressure is released, not built,
 *        during retraction).
 */
class LinearPressureAdvanceLaw final : public ICompensationLaw {
public:
    explicit LinearPressureAdvanceLaw(double kPaSeconds)
        : kPa_(kPaSeconds)
    {
    }
    double compensationAt(double, double v, double rNominal) const override
    {
        if (rNominal <= 0.0)
            return 0.0;
        return kPa_ * rNominal * v;
    }

private:
    double kPa_;
};

// ===========================================================================
// Baking pass
// ===========================================================================

/** @brief Baking pass configuration. */
struct CompensationBakingOptions {
    /// Fixed-point iteration cap. Caps are monotone-conservative under
    /// re-prediction; non-convergence falls back to the strictest caps
    /// seen (documented conservative resolution).
    std::size_t maxIterations = 3;
    /// Relative cap-change tolerance for fixed-point convergence.
    double convergenceTolerance = 1e-3;
    /// Machine limits needed for cap computation (same algebra as the
    /// compliance modulation pass).
    double machineMaxAccelMmPerSec2 = 3000.0;
    double extruderAccelLimitMmPerSec2 = 1000.0;
    /// Quantized cap band ratio (conservative rounding down).
    double bandRatio = 1.5;
    /// Minimum accel cap floor.
    double minAccelCapMmPerSec2 = 100.0;
    /// Allow compensation bleed into travel segments adjacent to
    /// extrusion (non-causal pre-extrusion). Never bleeds across
    /// retraction boundaries regardless.
    bool allowTravelBleed = false;
    /// Time-domain triangular smoothing of the compensation signal
    /// (seconds), matching upstream Klipper's pressure-advance
    /// smooth-time semantics. Compensation is a time-domain phenomenon
    /// exported through the position parametrization — without
    /// smoothing, ratio gates (wipe transitions) create spatial
    /// discontinuities that fragment segmentation and spike ratios
    /// beyond machine validity. 0 disables (exact analytic tests only).
    double smoothTimeSeconds = 0.04;
    /// Aux-channel segmentation regularization (#56): certified
    /// piecewise-linear deviation tolerance and the minimum segment
    /// length floor (the fidelity/cost trade-off knob).
    double auxToleranceMm = 0.005;
    double minSegmentLengthMm = 0.25;
};

/** @brief Baking pass result. */
struct CompensationBakingResult {
    ExportError error;
    std::vector<std::string> warnings;
    std::size_t iterations = 0;
    bool converged = false;
    /// Per-final-primitive accel caps after the fixed point — the input
    /// to the modulation command emission (#55).
    std::vector<double> finalAccelCapsMmPerSec2;
    /// Peak |compensation| magnitude applied (diagnostic).
    double peakCompensationMm = 0.0;
    /// Compensation-fidelity certificate from the final aux-channel
    /// segmentation pass (#56): worst piecewise-linear deviation of the
    /// baked E channel vs the exact demand curve, and the tolerance it
    /// was certified against. The baked artifact deviates from intended
    /// compensation demand by at most worstFinalDeviationMm everywhere.
    double worstFinalDeviationMm = 0.0;
    double deviationToleranceMm = 0.0;
};

/**
 * @brief Bake compensation into a program's aux(E) channel.
 *
 * On entry, primitives carry NOMINAL cumulative aux endpoints (from
 * assignAuxiliaryValues) and assigned feeds. On exit, aux endpoints are
 * baked and the fixed-point accel caps are available in the result.
 * The aux segmentation pass (#56) runs inside the loop; the modulation
 * command emission (#55) runs afterwards with the final ratios.
 *
 * @param program Program to modify in-place.
 * @param prediction Target execution prediction (oracle).
 * @param law Compensation law; nullptr/zero law makes the bake an
 *        identity regression no-op.
 * @param options Pass configuration.
 */
CompensationBakingResult bakeCompensation(
    ExportProgram& program, IExecutionPrediction& prediction,
    ICompensationLaw& law, const CompensationBakingOptions& options);

} // namespace GCodeExport
