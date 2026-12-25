/**
 * @file GCodeAuxSegmentation.hpp
 * @brief Adaptive aux(E)-channel segmentation with deviation
 *        certification (#56).
 *
 * @details
 * When compensation is baked into exported E coordinates, the true
 * demand E_true(s) is nonlinear in arc length within long primitives
 * (velocity — and therefore compensation — varies along accel/decel
 * zones). Klipper interpolates E linearly along each move, so faithful
 * representation requires piecewise-linear-in-s approximation within a
 * certifiable tolerance. Cruise zones need no subdivision (constant
 * velocity → constant compensation → linear E); subdivision
 * concentrates exactly where compression wants long primitives.
 *
 * The pass recursively splits primitives at deviation extrema until
 * every primitive's piecewise-linear deviation is within
 * `auxToleranceMm`, bounded below by `minSegmentLengthMm` — the
 * regularization knob: finer segmentation reproduces the demand slope
 * more exactly (higher peak |r_e| near move starts, tighter accel
 * caps), coarser segmentation smooths it spatially (the spatial analog
 * of Klipper's pressure_advance_smooth_time in time).
 *
 * Certificates are sampling-based: deviation is measured exactly at
 * sample positions (density scales with primitive length), with the
 * demand function treated as an opaque oracle. Sub-primitives remain
 * exact subsets of the parent geometry (line subsegments collinear,
 * arc subsegments cocircular), so geometric compression certificates
 * are unaffected. Hard semantic boundaries are inherently respected —
 * the pass only subdivides existing primitives interior-wise.
 */
#pragma once

#include "GCodePrimitive.hpp"

#include <cstddef>
#include <functional>
#include <vector>

namespace GCodeExport {

/** @brief Segmentation pass configuration. */
struct AuxSegmentationOptions {
    /// Certified piecewise-linear deviation tolerance (filament mm).
    double auxToleranceMm = 0.005;
    /// Minimum resulting segment length — the fidelity/cost
    /// regularization knob. Primitives that cannot reach tolerance
    /// above this length produce warnings, not infinite subdivision.
    double minSegmentLengthMm = 0.25;
    /// Deviation measurement density (samples per mm of primitive
    /// length, clamped to [16, 512] per primitive).
    double samplesPerMm = 32.0;
    /// Subdivision depth cap (defense in depth; normally unreachable —
    /// each split lands exactly on the demand curve).
    std::size_t maxDepth = 12;
};

/** @brief Segmentation pass result. */
struct AuxSegmentationResult {
    ExportError error;
    std::vector<std::string> warnings;
    std::size_t addedPrimitiveCount = 0;
    /// Worst piecewise-linear deviation over all final primitives,
    /// measured pre-split (diagnostic) and post-split (certificate).
    double worstOriginalDeviationMm = 0.0;
    double worstFinalDeviationMm = 0.0;
};

/**
 * @brief Measure the piecewise-linear deviation of one primitive:
 *        max over interior samples of |E_true(s) − lerp(s)| where the
 *        linear interpolation spans (s0,E_true(s0))–(s1,E_true(s1)).
 *        Also reports the argmax position. Exposed for testing.
 */
struct AuxDeviationMeasure {
    double deviationMm = 0.0;
    double witnessS = 0.0;
};
/// Oracle signature: demand at source position s, evaluated in the
/// frame of the given piece. Piece-aware evaluation matters at
/// retraction discontinuities: absolute aux coordinates jump there
/// (the jump is carried by the zero-length aux event), so endpoint
/// evaluations must use the piece's own frame — deviation measurement
/// is shift-invariant within a piece, but cross-frame endpoint mixing
/// is not.
using AuxDemandOracle =
    std::function<double(double, const ExportedPrimitive&)>;

AuxDeviationMeasure measureAuxDeviation(
    const ExportedPrimitive& primitive,
    const AuxDemandOracle& trueEofS,
    int sampleCount);

/// Convenience overload for piece-independent demand functions.
inline AuxDeviationMeasure measureAuxDeviation(
    const ExportedPrimitive& primitive,
    const std::function<double(double)>& trueEofS,
    int sampleCount)
{
    return measureAuxDeviation(
        primitive,
        [&](double s, const ExportedPrimitive&) { return trueEofS(s); },
        sampleCount);
}

/**
 * @brief Split a primitive at source position @p sSplit. Lines split
 *        linearly; arcs split angularly in canonical plane coordinates.
 *        The E channel boundary value must be supplied (it is exact on
 *        the demand curve by construction). Exposed for testing.
 */
std::pair<ExportedPrimitive, ExportedPrimitive> splitPrimitiveAt(
    const ExportedPrimitive& primitive, double sSplit, double eSplit);

/**
 * @brief Adaptively segment a program's primitives so the piecewise-
 *        linear aux approximation stays within tolerance.
 *
 * @param program Program to modify in-place (post-compression).
 * @param trueEofS Baked cumulative demand E at source arc length —
 *        absolute coordinates matching the primitives' aux endpoints.
 * @param options Pass configuration.
 * @return Result with statistics, warnings, and the worst-case
 *         certified deviation.
 */
AuxSegmentationResult segmentAuxChannel(
    ExportProgram& program,
    const AuxDemandOracle& trueEofS,
    const AuxSegmentationOptions& options);

/// Convenience overload for piece-independent demand functions
/// (synthetic tests, streams without retraction discontinuities).
inline AuxSegmentationResult segmentAuxChannel(
    ExportProgram& program,
    const std::function<double(double)>& trueEofS,
    const AuxSegmentationOptions& options)
{
    return segmentAuxChannel(
        program,
        [&](double s, const ExportedPrimitive&) { return trueEofS(s); },
        options);
}

} // namespace GCodeExport
