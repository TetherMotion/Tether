/**
 * @file CircularArcFitter.hpp
 * @brief Turn tessellated circular arcs into exact rational quadratic NURBS
 *
 * @details
 * Slicers emit holes, fillets, rounded corners and curved perimeters as long
 * chains of tiny `G1` chords. A generic B-spline fit approximates such a
 * chain; this fitter recovers the **exact** circle instead, as a rational
 * quadratic NURBS (`NurbsCurve::fromArc`). That is both smaller and
 * geometrically better (no residual curvature ripple), and downstream
 * velocity planning sees a true constant-curvature arc.
 *
 * ### Algorithm
 *
 * **Step 0 — planarity and size.** Reject spans whose out-of-plane (Z)
 * spread exceeds `planeZTolerance` (helical arcs are future work) and spans
 * with fewer than `minVertices` vertices.
 *
 * **Step 1 — bisector-parameterized circle fit.** Let `A`/`B` be the span
 * endpoints, `M = (A+B)/2`, `L = |B−A|`, `n` the unit normal of `AB`. Any
 * circle through `A` and `B` has its center on the perpendicular bisector:
 * `C(t) = M + t·n` with radius `r(t) = sqrt((L/2)² + t²)`. The single free
 * parameter `t` is chosen to minimize the maximum radial residual
 * `f(t) = max_i | |v_i − C(t)| − r(t) |` over the interior vertices.
 * Minimization is a coarse bracket scan (64 samples over `[−4·scale,
 * 4·scale]`, `scale = max(L, max_i |v_i − M|)`) followed by golden-section
 * refinement around the best sample. The bracket is scale-relative rather
 * than `L`-relative so near-closed sweeps (where `L → 0` but the radius does
 * not) still bracket correctly.
 *
 * **Step 2 — residual certificate.** Accept only if
 * `f(t*) + maxSagitta ≤ tolerance`, where
 * `maxSagitta = max over consecutive vertex pairs of chord²/(8r)` bounds the
 * true arc's deviation from each chord *between* vertices — that covers
 * Hausdorff direction 2 analytically. The numerical certifier still runs
 * afterwards (belt and braces; it also produces the reported deviation).
 *
 * **Step 3 — sweep disambiguation.** Both bisector sides give a valid
 * circle; the traversal direction must match the polyline's winding (sum of
 * signed turn angles at the interior vertices). Of the two candidate sweeps
 * (`(0, 2π]` and `[−2π, 0)`), the one closer to the winding is taken; if its
 * sign disagrees with the winding the fit is rejected.
 *
 * **Step 4 — arc construction.** `NurbsCurve::fromArc` with the default
 * `maxSpanSweep = 2π/3` (sweeps above that become several exact spans inside
 * one curve piece). A tangent check rejects arcs whose end tangents deviate
 * from the polyline's end tangents by more than `tangentDeviationDeg` —
 * protects velocity junctions downstream.
 *
 * **Step 5 — greedy growing for multi-arc spans.** Fillet chains and
 * rounded rectangles are several tangent-continuous arcs. Starting at vertex
 * `s`, the largest `e` whose window `[s..e]` still passes is found by
 * bisection (the window quality is monotone in `e` for genuine arc data),
 * the arc is emitted, and the scan continues from `e` (shared endpoint ⇒ G0
 * chaining by construction). If even the minimum window `[s..s+3]` fails,
 * the fitter declines with a split hint. If a non-empty tail remains with
 * fewer than `minVertices` vertices after at least one arc was emitted, the
 * whole span is declined (`"tail-too-short"`) — the refiner's split
 * machinery handles that better than emitting a rump arc.
 *
 * **Step 6 — closed loops.** `start ≈ end` (perimeters, holes): there is no
 * chord, so a Kasa least-squares circle fit is used, and the loop is emitted
 * as **two** semicircular pieces rather than one full-circle piece
 * (downstream consumers — Klipper `gcode_arcs`, Tether's own arc handling —
 * have edge cases with single full-circle commands; two halves are
 * universally safe and cost one extra piece).
 *
 * **Step 7 — certification.** Every emitted piece is certified against the
 * sub-polyline it replaces, with the window's chord parameters renormalized
 * to `[0,1]`.
 */
#pragma once

#include "tether/motion_planner/geometry/recompress/SpanFitter.hpp"

#include <cstddef>

namespace tether::motion::recompress {

/**Tunables for CircularArcFitter. */
struct CircularArcFitConfig {
    double maxRadiusMm = 1e6;         ///< larger radii are lines — decline
    double minRadiusMm = 0.05;        ///< smaller radii are noise — decline
    double planeZTolerance = 1e-6;    ///< |z spread| above → not planar
    double tangentDeviationDeg = 5.0; ///< max arc-end tangent deviation
    std::size_t minVertices = 4;      ///< fewer cannot constrain a circle
    /**
     * Minimum |sweep| of an *emitted* arc (radians, default ≈ 8.6°).
     *
     * Quality guard: any smooth curve is locally circular, so without a floor
     * the fitter would happily shred a sine wave into hundreds of sub-degree
     * arcs (certified, but far worse than a handful of cubics). Real
     * slicer-arc features — holes, fillets, rounded corners — span tens of
     * degrees. Below the floor the fitter declines and the B-spline pass
     * handles the span.
     */
    double minSweepRad = 0.15;
    std::size_t maxGrowBatch = 512;   ///< cap on window growth (vertices);
                                      ///< longer circular runs become
                                      ///< adjacent arcs — cost guard only
};

class CircularArcFitter final : public ISpanFitter {
public:
    explicit CircularArcFitter(CircularArcFitConfig cfg = {})
        : cfg_(cfg) {}

    FitOutcome tryFit(const SpanInput& span, double tolerance,
                      const HausdorffCertifier& certifier) const override;
    std::string_view name() const override { return "circular-arc"; }

    std::size_t minVertices() const override { return cfg_.minVertices; }

    const CircularArcFitConfig& config() const noexcept { return cfg_; }

private:
    CircularArcFitConfig cfg_;
};

} // namespace tether::motion::recompress
