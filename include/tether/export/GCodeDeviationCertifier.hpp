/**
 * @file GCodeDeviationCertifier.hpp
 * @brief Analytical deviation certificates for line/arc output primitives.
 *
 * @details
 * Every accepted candidate is certified by exact Bernstein-polynomial
 * algebra and certified root isolation, never by dense sampling. The
 * certificates bound the symmetric Hausdorff deviation between the source
 * `PiecewiseNurbsPath` interval and the candidate primitive.
 *
 * Proof of the reverse Hausdorff direction for lines: the primitive
 * endpoints equal the source endpoints, `q(C(u))` is continuous and goes
 * from 0 at the start to L at the end, so every projection coordinate in
 * [0,L] is attained. Any output point at projection q0 therefore has a
 * source point with the same projection, whose perpendicular error is
 * bounded by the forward certificate.
 *
 * For planar arcs: angular position is continuous and monotone with no
 * hidden extra turns, endpoint angles cover exactly the primitive sweep,
 * every source angle lies inside the output sweep, and radial error bounds
 * the distance at the corresponding angle.
 *
 * Numerical policy: the root isolation is analytical; the small
 * multiplicative/additive padding documented in §7.1 is the floating-point
 * safety policy, consistent with the rest of the double-precision geometry
 * stack.
 */
#pragma once

#include "GCodeCompressionTypes.hpp"
#include "GCodePathInterval.hpp"
#include "GCodePrimitive.hpp"

namespace GCodeExport {

/** @brief Analytical line/arc deviation certifier. */
class PrimitiveDeviationCertifier {
public:
    /**
     * @brief Construct from compression options.
     * @param options Validated compression options.
     */
    explicit PrimitiveDeviationCertifier(const CompressionOptions& options);

    /**
     * @brief Certify a line primitive against a source interval.
     * @param interval Source interval.
     * @param begin Candidate line start point.
     * @param end Candidate line end point.
     * @return Certificate (feasible only when within the reserved tolerance).
     */
    DeviationCertificate certifyLine(const PathIntervalView& interval,
                                     const tether::motion::RVec& begin,
                                     const tether::motion::RVec& end) const;

    /**
     * @brief Certify a planar circular arc primitive.
     * @param interval Source interval.
     * @param plane Canonical arc plane.
     * @param center Absolute arc center.
     * @param radiusMm Arc radius (> 0).
     * @param signedSweepRad Canonical signed sweep (positive = CCW).
     * @return Certificate.
     */
    DeviationCertificate certifyArc(const PathIntervalView& interval,
                                    ExportArcPlane plane,
                                    const tether::motion::RVec& center,
                                    double radiusMm,
                                    double signedSweepRad) const;

private:
    CompressionOptions options_;
};

} // namespace GCodeExport
