/**
 * @file HausdorffCertifier.hpp
 * @brief Both-direction certified Hausdorff bound: curve ↔ source polyline
 *
 * @details
 * Extracted verbatim from the former `PathRecompressor.cpp` anonymous
 * namespace. Every span fitter uses this class to prove its candidate curve
 * stays within the caller's tolerance of the source polyline, in **both**
 * Hausdorff directions:
 *
 * - **Direction 1 (vertices → curve).** The residual |C(t_i) − v_i| is
 *   itself an upper bound on the vertex's distance to the curve, so the
 *   expensive `pointCurveDistance` (Bernstein root isolation, no missed
 *   roots) only runs as a last-chance rescue when the residual already
 *   exceeds the tolerance.
 * - **Direction 2 (curve → polyline).** Uniform samples are taken on the
 *   curve and their distance to the polyline is measured inside a ±8-segment
 *   monotone window (a windowed minimum is ≥ the true distance, hence
 *   conservative). Unsampled gaps are closed by the convex-hull speed bound
 *   of the derivative control points: on an interval [ua, ub],
 *   dist(C(u)) ≤ max(da, db) + 0.5·(ub−ua)·max|C'|. Intervals are bisected
 *   only while that bound can still hide a violation; the evaluation budget
 *   is 8192 samples.
 *
 * Thread-safety: the certifier is stateless and may be shared across
 * threads. The `curve` argument must be thread-local — `NurbsCurve`
 * memoizes arc lengths in mutable caches (see NurbsCurve.hpp).
 */
#pragma once

#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/geometry/Vector.hpp"

#include <cstddef>
#include <limits>
#include <vector>

namespace tether::motion::recompress {

/** Outcome of a certification run. */
struct CertificationResult {
    bool ok = false;                    ///< true iff deviation ≤ tolerance
    double deviation = std::numeric_limits<double>::infinity();
                                        ///< certified two-sided bound
    std::size_t splitHint = 0;          ///< source-vertex index near worst spot
};

class HausdorffCertifier {
public:
    /**
     * @brief Certify `curve` against the source polyline (vts, params).
     *
     * @param curve     Candidate curve (thread-local; see thread-safety note).
     * @param vts       Source polyline vertices (the span's vertex chain).
     * @param params    Normalized monotone chord parameters, same size as vts.
     * @param tolerance Allowed two-sided deviation.
     * @return Certification result including the worst deviation and a
     *         split hint (source-vertex index near the worst violation).
     *
     * @pre `vts.size() >= 2` and `params.size() == vts.size()` with
     *      `params` non-decreasing over [0,1].
     */
    CertificationResult certify(const NurbsCurve& curve,
                                const std::vector<RVec>& vts,
                                const std::vector<double>& params,
                                double tolerance) const;
};

} // namespace tether::motion::recompress
