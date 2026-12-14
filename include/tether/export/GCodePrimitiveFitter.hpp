/**
 * @file GCodePrimitiveFitter.hpp
 * @brief Deterministic line/arc fitting for candidate intervals.
 *
 * @details
 * Fitting is constructive: every candidate is handed to
 * `PrimitiveDeviationCertifier`, which is authoritative. A fit miss is never
 * an infeasibility proof (see GCODE-EXPORT-PLAN.md §8).
 */
#pragma once

#include "GCodeCompressionTypes.hpp"
#include "GCodeDeviationCertifier.hpp"
#include "GCodePathInterval.hpp"
#include "GCodePrimitive.hpp"

#include <string>
#include <vector>

namespace GCodeExport {

/** @brief Result of one fitting attempt. */
struct FitResult {
    bool success = false;
    ExportedPrimitive primitive;
    std::string failureReason;
};

/** @brief Deterministic line/arc fitter. */
class PrimitiveFitter {
public:
    /**
     * @brief Construct from compression options.
     * @param options Validated compression options.
     */
    explicit PrimitiveFitter(const CompressionOptions& options);

    /**
     * @brief Fit a line primitive over an interval.
     * @param interval Source interval.
     * @return Fit result (success only when the certificate accepts).
     */
    FitResult fitLine(const PathIntervalView& interval) const;

    /**
     * @brief Fit a planar circular arc primitive over an interval.
     * @param interval Source interval.
     * @param plane Requested canonical plane.
     * @param counterClockwise Requested canonical orientation.
     * @return Fit result.
     */
    FitResult fitArc(const PathIntervalView& interval, ExportArcPlane plane,
                     bool counterClockwise) const;

    /**
     * @brief Necessary-condition probe for fixed-end arc feasibility.
     *
     * Returns true when the joint vertex-annulus feasible set over the
     * given interior vertices is non-empty for the requested plane — a
     * necessary (not sufficient) condition for any fixed-end arc of that
     * plane to be certifiable. Used by the compressor's conservative
     * reach-bound pruning; a false result proves no arc of this plane can
     * cover the interval. Orientation-independent (annulus is symmetric).
     *
     * @param begin Interval begin position (measured axes apply).
     * @param end Interval end position.
     * @param plane Requested canonical plane.
     * @param interiorVertices Positions strictly inside the interval, in
     *        traversal order. Pass the full set for an exact probe or any
     *        subset for a conservative (weaker) probe.
     * @return false only when infeasibility is proven.
     */
    bool arcVertexAnnulusFeasible(const tether::motion::RVec& begin,
                                  const tether::motion::RVec& end,
                                  ExportArcPlane plane,
                                  const std::vector<tether::motion::RVec>&
                                      interiorVertices) const;

private:
    FitResult fitExactInputFullCircle(const PathIntervalView& interval,
                                      ExportArcPlane plane,
                                      bool counterClockwise) const;

    CompressionOptions options_;
    PrimitiveDeviationCertifier certifier_;
};

} // namespace GCodeExport
