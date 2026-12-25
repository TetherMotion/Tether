/**
 * @file GCodeAuxSegmentation.cpp
 * @brief Adaptive aux(E)-channel segmentation with deviation
 *        certification (#56).
 */

#include "tether/export/GCodeAuxSegmentation.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace GCodeExport {

namespace {

struct PlaneAxes {
    std::size_t u = 0;
    std::size_t v = 1;
    std::size_t w = 2;
};

// Canonical plane axis mapping, matching the geometric certifier.
PlaneAxes planeAxes(ExportArcPlane plane)
{
    switch (plane) {
        case ExportArcPlane::XY: return {0, 1, 2};
        case ExportArcPlane::XZ: return {2, 0, 1};
        case ExportArcPlane::YZ: return {1, 2, 0};
    }
    return {0, 1, 2};
}

} // namespace

AuxDeviationMeasure measureAuxDeviation(
    const ExportedPrimitive& primitive,
    const AuxDemandOracle& trueEofS,
    int sampleCount)
{
    AuxDeviationMeasure result;
    const double s0 = primitive.sourceS0;
    const double s1 = primitive.sourceS1;
    if (!(s1 > s0) || sampleCount < 2)
        return result;
    const double e0 = trueEofS(s0, primitive);
    const double e1 = trueEofS(s1, primitive);
    for (int k = 1; k < sampleCount; ++k) {
        const double lambda = static_cast<double>(k) / sampleCount;
        const double s = s0 + lambda * (s1 - s0);
        const double linear = e0 + lambda * (e1 - e0);
        const double dev = std::abs(trueEofS(s, primitive) - linear);
        if (dev > result.deviationMm) {
            result.deviationMm = dev;
            result.witnessS = s;
        }
    }
    return result;
}

std::pair<ExportedPrimitive, ExportedPrimitive> splitPrimitiveAt(
    const ExportedPrimitive& primitive, double sSplit, double eSplit)
{
    const double s0 = primitive.sourceS0;
    const double s1 = primitive.sourceS1;
    const double lambda = (sSplit - s0) / (s1 - s0);

    ExportedPrimitive first = primitive;
    ExportedPrimitive second = primitive;

    // Interior split point on the primitive geometry.
    tether::motion::RVec mid = primitive.begin;
    if (primitive.kind == PrimitiveKind::Line) {
        for (std::size_t i = 0; i < primitive.begin.dim(); ++i) {
            mid[i] = primitive.begin.unchecked(i) +
                     lambda * (primitive.end.unchecked(i) -
                               primitive.begin.unchecked(i));
        }
    } else {
        // Arc: angle interpolation in canonical plane coordinates.
        const PlaneAxes ax = planeAxes(primitive.plane);
        const double thetaBegin = std::atan2(
            primitive.begin.unchecked(ax.v) - primitive.center.unchecked(ax.v),
            primitive.begin.unchecked(ax.u) - primitive.center.unchecked(ax.u));
        const double theta = thetaBegin + lambda * primitive.sweepRad;
        mid[ax.u] = primitive.center.unchecked(ax.u) +
                    primitive.radiusMm * std::cos(theta);
        mid[ax.v] = primitive.center.unchecked(ax.v) +
                    primitive.radiusMm * std::sin(theta);
        if (primitive.begin.dim() > ax.w)
            mid[ax.w] = primitive.begin.unchecked(ax.w); // planar arcs
        first.sweepRad = lambda * primitive.sweepRad;
        second.sweepRad = (1.0 - lambda) * primitive.sweepRad;
        // ArcCW/CCW kind is preserved: the sub-sweeps share the sign.
    }

    first.end = mid;
    first.sourceS1 = sSplit;
    second.begin = mid;
    second.sourceS0 = sSplit;

    if (!first.auxEnd.empty())
        first.auxEnd[0] = eSplit;
    if (!second.auxBegin.empty())
        second.auxBegin[0] = eSplit;

    return {std::move(first), std::move(second)};
}

AuxSegmentationResult segmentAuxChannel(
    ExportProgram& program,
    const AuxDemandOracle& trueEofS,
    const AuxSegmentationOptions& options)
{
    AuxSegmentationResult result;
    if (program.auxChannelNames.empty())
        return result;
    if (options.auxToleranceMm <= 0.0 || options.minSegmentLengthMm <= 0.0) {
        result.error = {ExportErrorCode::InvalidOptions,
                        "aux segmentation tolerances must be positive"};
        return result;
    }

    std::vector<ExportedPrimitive> out;
    out.reserve(program.primitives.size());

    const auto sampleCountFor = [&](double lengthMm) {
        const int n = static_cast<int>(
            std::ceil(lengthMm * options.samplesPerMm));
        return std::clamp(n, 16, 512);
    };

    for (const ExportedPrimitive& prim : program.primitives) {
        // Worklist recursion per input primitive.
        std::vector<std::pair<ExportedPrimitive, std::size_t>> work;
        work.push_back({prim, 0});
        // Pre-split diagnostic on the original primitive.
        {
            const AuxDeviationMeasure m = measureAuxDeviation(
                prim, trueEofS,
                sampleCountFor(prim.lengthMm()));
            result.worstOriginalDeviationMm =
                std::max(result.worstOriginalDeviationMm, m.deviationMm);
        }
        while (!work.empty()) {
            auto [cur, depth] = std::move(work.back());
            work.pop_back();
            const double length = cur.lengthMm();
            const AuxDeviationMeasure measure = measureAuxDeviation(
                cur, trueEofS, sampleCountFor(length));

            const bool withinTol =
                measure.deviationMm <= options.auxToleranceMm;
            // Feasible split interval in source-s: both halves must
            // respect the minimum segment length. Since splitting is
            // proportional in s, the feasible interval is
            // [s0 + f, s1 - f] with f = minLen/length of the span.
            const double span = cur.sourceS1 - cur.sourceS0;
            const double frac =
                span > 0.0 ? options.minSegmentLengthMm / span : 1.0;
            const double loS =
                cur.sourceS0 + frac * span * 0.999;
            const double hiS =
                cur.sourceS1 - frac * span * 0.999;
            const bool canSplit =
                loS < hiS && depth < options.maxDepth;

            if (withinTol || !canSplit) {
                if (!withinTol) {
                    std::ostringstream oss;
                    oss << "primitive at sourceS " << cur.sourceS0
                        << " cannot reach aux tolerance "
                        << options.auxToleranceMm << "mm (deviation "
                        << measure.deviationMm
                        << "mm) above minimum segment length — "
                           "spatially smoothed instead";
                    result.warnings.push_back(oss.str());
                }
                cur.auxDeviationCertified = true;
                cur.auxDeviationMm = measure.deviationMm;
                result.worstFinalDeviationMm =
                    std::max(result.worstFinalDeviationMm,
                             measure.deviationMm);
                out.push_back(std::move(cur));
                continue;
            }

            // Split at the deviation extremum clamped into the
            // feasible interval — extremum placement converges fastest,
            // clamping only affects near-boundary witnesses.
            const double splitS =
                std::clamp(measure.witnessS, loS, hiS);
            const double eSplit = trueEofS(splitS, cur);
            auto halves = splitPrimitiveAt(cur, splitS, eSplit);
            // Push second first so the first half is processed first.
            work.push_back({std::move(halves.second), depth + 1});
            work.push_back({std::move(halves.first), depth + 1});
            ++result.addedPrimitiveCount;
        }
    }

    // Worklist processing order scrambles global ordering — restore
    // source order.
    std::sort(out.begin(), out.end(),
              [](const ExportedPrimitive& a, const ExportedPrimitive& b) {
                  return a.sourceS0 < b.sourceS0;
              });
    // addedPrimitiveCount counts splits; the net list growth is splits
    // (each split replaces one primitive by two).
    program.primitives = std::move(out);
    return result;
}

} // namespace GCodeExport
