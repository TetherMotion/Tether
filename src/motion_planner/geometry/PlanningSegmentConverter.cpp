/**
 * @file PlanningSegmentConverter.cpp
 * @brief Convert GCode::PlanningSegment[] → PiecewiseNurbsPath
 */

#include "tether/motion_planner/geometry/PlanningSegmentConverter.hpp"
#include "tether/motion_planner/geometry/recompress/CircularArcFitter.hpp"
#include "tether/motion_planner/geometry/recompress/CollinearCollapseFitter.hpp"
#include "tether/motion_planner/geometry/recompress/LeastSquaresBSplineFitter.hpp"
#include "tether/motion_planner/geometry/recompress/RecompressionPipeline.hpp"
#include "tether/motion_planner/blend/OutsideCircleBlender.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <string_view>

namespace tether::motion {

using GCode::PlanningSegment;
using GCode::InterpolationPlane;

namespace {

constexpr double kPi = M_PI;
constexpr double kTwoPi = 2.0 * M_PI;

/**Uppercase a command word for policy lookup. */
std::string toUpperAscii(std::string_view s) {
    std::string out(s);
    for (auto& c : out)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

/**
 * @brief Lift a planar arc NURBS into a helical arc.
 *
 * A true helix is not a NURBS curve, so the perpendicular component is
 * applied by offsetting each control point along the out-of-plane axis by
 * `delta * f`, where `f` is the control point's angular fraction of the
 * total sweep (computed from its direction relative to the arc center —
 * for a symmetric rational arc span the middle control point lies exactly
 * on the bisector ray). The planar projection stays an exact circle
 * (control-point in-plane coordinates and weights are untouched), the
 * endpoints match exactly, and the perpendicular ramp deviates from a
 * true linear-in-angle helix only within each ≤π span.
 */
NurbsCurve liftArcToHelix(const NurbsCurve& arc, const RVec& center,
                          int u, int v, int w,
                          double startAngle, double sweep,
                          double startW, double delta)
{
    auto cps = arc.controlPoints();
    for (std::size_t i = 0; i < cps.size(); ++i) {
        double f;
        if (i == 0) {
            f = 0.0;
        } else if (i + 1 == cps.size()) {
            f = 1.0;
        } else {
            double dth = std::atan2(cps[i][v] - center[v],
                                    cps[i][u] - center[u]) - startAngle;
            if (sweep > 0.0) {
                while (dth < -1e-9) dth += kTwoPi;
            } else {
                while (dth > 1e-9) dth -= kTwoPi;
            }
            f = std::clamp(dth / sweep, 0.0, 1.0);
        }
        cps[i][w] = startW + delta * f;
    }
    return NurbsCurve(std::move(cps), arc.weights(), arc.knots(),
                      arc.degree());
}

/**
 * @brief Build a Bézier/NURBS piece from a spline PlanningSegment.
 *
 * CubicSpline carries 4 control points (degree-3 Bézier),
 * QuadraticSpline 3 (degree-2), NURBS segments carry their own
 * knots/weights. Uniform-weight clamped knot vector is synthesised for
 * the Bézier cases.
 */
NurbsCurve splineNurbsFromSegment(const PlanningSegment& seg)
{
    std::vector<RVec> cps;
    cps.reserve(seg.controlPoints.size());
    for (const auto& p : seg.controlPoints)
        cps.push_back(RVec{p[0], p[1], p[2]});

    if (seg.motionType == GCode::SegmentMotionType::NURBS &&
        !seg.knots.empty() &&
        seg.weights.size() == cps.size() &&
        seg.knots.size() > cps.size() + 1) {
        const int degree =
            static_cast<int>(seg.knots.size() - cps.size() - 1);
        return NurbsCurve(std::move(cps), seg.weights, seg.knots, degree);
    }

    const int degree = static_cast<int>(cps.size()) - 1;
    std::vector<double> weights(cps.size(), 1.0);
    std::vector<double> knots(2 * (degree + 1), 0.0);
    std::fill(knots.begin() + degree + 1, knots.end(), 1.0);
    return NurbsCurve(std::move(cps), std::move(weights),
                      std::move(knots), degree);
}

/**
 * @brief Build and run the recompression pipeline for the converter.
 *
 * Two configurations:
 * - `useArcFitting` (default): the standard 3-pass slicer pipeline —
 *   collinear → exact circular arcs → B-splines.
 * - otherwise: the legacy single B-spline pass.
 *
 * Both use the same geometric boundary composite (degree, discontinuity,
 * corner angle) plus the caller's semantic hard breaks.
 */
recompress::PipelineResult runRecompressionPipeline(
    const PiecewiseNurbsPath& path, const SegmentRecompressOptions& opts,
    const std::vector<std::size_t>& hardBreaks)
{
    using namespace recompress;

    PipelineConfig cfg;
    cfg.maxThreads = opts.maxThreads;
    cfg.boundaries = {
        std::make_shared<DegreeBoundary>(),
        std::make_shared<DiscontinuityBoundary>(opts.tolerance * 0.1),
        std::make_shared<CornerAngleBoundary>(opts.cornerAngleDeg),
    };
    cfg.hardBreakPieces = hardBreaks;

    PassConfig collinear;
    collinear.name = "collinear";
    collinear.tolerance = opts.tolerance;
    collinear.fitterChain = {std::make_shared<CollinearCollapseFitter>()};
    collinear.refine = {2, 2};

    if (!opts.useArcFitting) {
        PassConfig legacy;
        legacy.name = "bspline-legacy";
        legacy.tolerance = opts.tolerance;
        legacy.fitterChain = {
            std::make_shared<CollinearCollapseFitter>(),
            std::make_shared<LeastSquaresBSplineFitter>(
                BSplineFitConfig{opts.degree, opts.maxControlPoints, 0}),
        };
        legacy.refine = {10, 3};
        cfg.passes = {legacy};
    } else {
        PassConfig arcs;
        arcs.name = "arcs";
        arcs.tolerance = opts.tolerance;
        arcs.fitterChain = {std::make_shared<CircularArcFitter>()};
        arcs.refine = {4, 3};

        PassConfig bsplines;
        bsplines.name = "bsplines";
        bsplines.tolerance = opts.tolerance;
        bsplines.fitterChain = {
            std::make_shared<CollinearCollapseFitter>(),
            std::make_shared<LeastSquaresBSplineFitter>(
                BSplineFitConfig{opts.degree, opts.maxControlPoints, 0}),
        };
        bsplines.refine = {10, 3};
        cfg.passes = {collinear, arcs, bsplines};
    }

    RecompressionPipeline pipeline;
    return pipeline.run(path, cfg);
}

} // namespace

PlanningSegmentNurbsResult piecewiseNurbsFromSegments(
    const std::vector<PlanningSegment>& segments,
    const SegmentRecompressOptions& opts,
    const std::vector<GCode::PlanningCommand>* passthroughCommands)
{
    std::vector<NurbsCurve> curves;
    std::vector<float> deviations;
    std::vector<float> extruderSpeeds;
    std::vector<double> feedRates;
    std::vector<DwellPoint> dwellPoints;
    std::vector<std::size_t> sourceSegmentIndices;
    std::vector<std::size_t> dwellSourceSegmentIndices;
    std::vector<ZeroLengthAuxMotion> zeroLengthAuxMotions;
    std::vector<PassthroughCommand> passthroughOut;
    // Parallel to passthroughOut: source-piece index each command is
    // anchored at — a recompression hard break, like dwellBreakPieces.
    std::vector<std::size_t> passthroughBreakPieces;
    curves.reserve(segments.size());

    // Order passthrough commands by (segment index, source line) — the
    // builder emits them in line order already, but afterSegmentIndex is
    // the authoritative anchor.
    std::vector<GCode::PlanningCommand> cmds;
    if (passthroughCommands) cmds = *passthroughCommands;
    std::stable_sort(cmds.begin(), cmds.end(),
        [](const GCode::PlanningCommand& a,
           const GCode::PlanningCommand& b) {
            if (a.afterSegmentIndex != b.afterSegmentIndex)
                return a.afterSegmentIndex < b.afterSegmentIndex;
            return a.lineNumber < b.lineNumber;
        });
    std::size_t cmdPos = 0;

    // Track cumulative arc length to record dwell positions.
    double cumulativeArcLength = 0.0;
    // Piece indices at which a dwell occurs (boundary before the piece) —
    // recompression must not merge across them.
    std::vector<std::size_t> dwellBreakPieces;

    // Emit every command anchored at or before input segment `segIndex`
    // at the CURRENT cumulative arc length — i.e. exactly where the
    // source line sat between the surrounding motion segments.
    auto flushCommands = [&](std::size_t segIndex) {
        while (cmdPos < cmds.size() &&
               cmds[cmdPos].afterSegmentIndex <= segIndex) {
            PassthroughCommand pc;
            pc.arcLength = cumulativeArcLength;
            pc.sourceOrder = cmds[cmdPos].lineNumber;
            pc.text = cmds[cmdPos].text;
            pc.parsed = cmds[cmdPos].parsed;
            passthroughOut.push_back(std::move(pc));
            passthroughBreakPieces.push_back(curves.size());
            ++cmdPos;
        }
    };

    for (std::size_t segIndex = 0; segIndex < segments.size(); ++segIndex) {
        flushCommands(segIndex);
        const auto& seg = segments[segIndex];
        // Extract 3D start/end positions (XYZ only)
        RVec start{seg.start[0], seg.start[1], seg.start[2]};
        RVec end{seg.end[0], seg.end[1], seg.end[2]};

        // Dwell segments (G4): record the position and duration, then skip.
        // The dwell occurs at the current cumulative arc length (the
        // boundary between the previous and next NURBS pieces).
        if (seg.motionType == GCode::SegmentMotionType::Dwell) {
            DwellPoint dp;
            dp.arcLength = cumulativeArcLength;
            dp.duration = seg.segmentTime;  // G4 dwell time in seconds
            dwellPoints.push_back(dp);
            dwellSourceSegmentIndices.push_back(segIndex);
            dwellBreakPieces.push_back(curves.size());
            continue;
        }

        // Skip zero-length or near-zero-length segments. An arc whose
        // chord vanishes is a full circle (start == end): keep it — its
        // sweep (±2π) and radius carry the real geometry.
        double dx = end[0] - start[0];
        double dy = end[1] - start[1];
        double dz = end[2] - start[2];
        double len = std::sqrt(dx*dx + dy*dy + dz*dz);
        const bool validArc = seg.isArc() &&
            seg.arcRadius > 1e-9 && std::abs(seg.arcSweep) > 1e-9;
        if (len < 1e-6 && !validArc) {
            if (seg.extrusionDelta != 0.0) {
                ZeroLengthAuxMotion aux;
                aux.arcLength = cumulativeArcLength;
                aux.sourceSegmentIndex = segIndex;
                aux.extrusionDelta = seg.extrusionDelta;
                aux.feedRateMmPerMin = seg.feedRate;
                zeroLengthAuxMotions.push_back(aux);
            }
            continue;
        }

        // Per-piece attributes (stored in repurposed velocity fields)
        float segDeviation = static_cast<float>(seg.entryVelocity);
        float segExtruderSpeed = static_cast<float>(seg.exitVelocity);
        // Feed rate: convert from mm/min to mm/s. Rapid moves (G0) use
        // a large value so they are not limiting (the machine max velocity
        // will cap them). A feedRate of 0 means "not specified" → no limit.
        double segFeedRate = 0.0;
        if (seg.feedRate > 0.0) {
            segFeedRate = seg.isRapid
                ? std::numeric_limits<double>::infinity()
                : seg.feedRate / 60.0;
        }

        if (validArc) {
            // Build arc NURBS
            RVec center{seg.center[0], seg.center[1], seg.center[2]};

            // In-plane axes (u,v) and perpendicular (w). The interpreter
            // expresses startAngle/sweep in (u,v) plane coordinates,
            // matching the fromArc convention
            //   p(θ) = c + r·(cosθ·û + sinθ·v̂).
            int u = 0, v = 1, w = 2;
            GCode::InterpolationStrategy::getPlaneAxes(seg.plane, u, v, w);
            RVec axis1{0.0, 0.0, 0.0}, axis2{0.0, 0.0, 0.0};
            axis1[u] = 1.0;
            axis2[v] = 1.0;

            double radius = seg.arcRadius;
            double sweep = seg.arcSweep;

            // Inconsistent arc: the commanded end does not lie on the
            // commanded circle (|end-c| ≠ r), so no arc can satisfy
            // radius, center AND endpoint at once. Rebuild the circle
            // through start+end with the same radius, choosing the
            // candidate center/sweep closest to the commanded arc —
            // this keeps the endpoint exact (the next segment starts
            // there) instead of landing at the end angle on the wrong
            // radius.
            const double dEnd = std::hypot(end[u] - center[u],
                                           end[v] - center[v]);
            const double chord2d = std::hypot(end[u] - start[u],
                                              end[v] - start[v]);
            if (std::abs(dEnd - radius) >
                    std::max(1e-6, 1e-4 * radius) && chord2d > 1e-9) {
                const double half = 0.5 * chord2d;
                if (radius < half - 1e-9) {
                    // Chord longer than the diameter: no circle exists —
                    // force the line fallback below.
                    sweep = 0.0;
                } else {
                    const double du = (end[u] - start[u]) / chord2d;
                    const double dv = (end[v] - start[v]) / chord2d;
                    const double mu = 0.5 * (start[u] + end[u]);
                    const double mv = 0.5 * (start[v] + end[v]);
                    const double h =
                        std::sqrt(radius * radius - half * half);
                    const double c1u = mu - dv * h, c1v = mv + du * h;
                    const double c2u = mu + dv * h, c2v = mv - du * h;
                    // Signed sweep each candidate produces (same sign
                    // convention as the commanded arc).
                    const auto sweepFor = [&](double cu, double cv) {
                        double sw = std::atan2(end[v] - cv, end[u] - cu) -
                                    std::atan2(start[v] - cv,
                                               start[u] - cu);
                        if (sweep < 0.0) {
                            while (sw > 0.0) sw -= kTwoPi;
                        } else {
                            while (sw < 0.0) sw += kTwoPi;
                        }
                        return sw;
                    };
                    const double s1 = sweepFor(c1u, c1v);
                    const double s2 = sweepFor(c2u, c2v);
                    // Prefer the candidate whose arc best matches the
                    // commanded sweep; break ties toward the center
                    // nearest the commanded one.
                    const double e1 = std::abs(std::abs(s1) -
                                             std::abs(sweep));
                    const double e2 = std::abs(std::abs(s2) -
                                             std::abs(sweep));
                    if (e1 < e2 - 1e-9 ||
                        (std::abs(e1 - e2) <= 1e-9 &&
                         std::hypot(c1u - center[u], c1v - center[v]) <=
                         std::hypot(c2u - center[u], c2v - center[v]))) {
                        center[u] = c1u;
                        center[v] = c1v;
                        sweep = s1;
                    } else {
                        center[u] = c2u;
                        center[v] = c2v;
                        sweep = s2;
                    }
                }
            }

            const double startAngle = std::atan2(
                start[v] - center[v],
                start[u] - center[u]);
            // Helical lead along the perpendicular axis. Helical arcs
            // get ~30° spans: liftArcToHelix is exact at control points,
            // so finer spans tighten the linear-in-angle ramp (~16x
            // smaller deviation than the default 120° spans).
            const double helixDelta = end[w] - start[w];
            const double maxSpan =
                std::abs(helixDelta) > 1e-12 ? kPi / 6.0 : kTwoPi / 3.0;

            try {
                auto curve = sweep != 0.0
                    ? NurbsCurve::fromArc(center, radius, axis1, axis2,
                                          startAngle, sweep, maxSpan)
                    : NurbsCurve::fromLine(start, end);
                if (sweep != 0.0 && std::abs(helixDelta) > 1e-12) {
                    curve = liftArcToHelix(curve, center, u, v, w,
                                           startAngle, sweep,
                                           start[w], helixDelta);
                }
                curves.push_back(std::move(curve));
                sourceSegmentIndices.push_back(segIndex);
                deviations.push_back(segDeviation);
                extruderSpeeds.push_back(segExtruderSpeed);
                feedRates.push_back(segFeedRate);
                cumulativeArcLength += curves.back().length();
            } catch (...) {
                // Fall back to line if arc construction fails
                try {
                    curves.push_back(NurbsCurve::fromLine(start, end));
                    sourceSegmentIndices.push_back(segIndex);
                    deviations.push_back(segDeviation);
                    extruderSpeeds.push_back(segExtruderSpeed);
                    feedRates.push_back(segFeedRate);
                    cumulativeArcLength += len;
                } catch (...) {
                    // Skip degenerate segments
                }
            }
        } else if (seg.isSpline() && seg.controlPoints.size() >= 2) {
            // G5/G5.1/G5.2 splines — exact Bézier/NURBS pieces.
            try {
                curves.push_back(splineNurbsFromSegment(seg));
                sourceSegmentIndices.push_back(segIndex);
                deviations.push_back(segDeviation);
                extruderSpeeds.push_back(segExtruderSpeed);
                feedRates.push_back(segFeedRate);
                cumulativeArcLength += curves.back().length();
            } catch (...) {
                // Fall back to the chord on malformed spline data
                try {
                    curves.push_back(NurbsCurve::fromLine(start, end));
                    sourceSegmentIndices.push_back(segIndex);
                    deviations.push_back(segDeviation);
                    extruderSpeeds.push_back(segExtruderSpeed);
                    feedRates.push_back(segFeedRate);
                    cumulativeArcLength += len;
                } catch (...) {
                    // Skip degenerate segments
                }
            }
        } else {
            // Linear or rapid — build line NURBS
            try {
                curves.push_back(NurbsCurve::fromLine(start, end));
                sourceSegmentIndices.push_back(segIndex);
                deviations.push_back(segDeviation);
                extruderSpeeds.push_back(segExtruderSpeed);
                feedRates.push_back(segFeedRate);
                cumulativeArcLength += len;
            } catch (...) {
                // Skip degenerate segments
            }
        }
    }

    // Commands anchored past the last segment (e.g. trailing comments or
    // end-G-code lines) land at the path end.
    flushCommands(segments.size());

    // ── Outside circle blend (negative G64 P) ──
    // When any segment has a negative blendTolerance (G64 P < 0), apply
    // the outside circle blend: place a circle of radius |P| at each
    // corner vertex, find the intersection with the exact path, and
    // replace the corner with the major (outside) arc.
    double blendRadius = 0.0;
    for (const auto& seg : segments) {
        if (seg.blendTolerance < 0.0) {
            blendRadius = std::abs(seg.blendTolerance);
            break;
        }
    }

    if (blendRadius > 0.0 && !curves.empty()) {
        OutsideCircleBlendConfig blendConfig;
        blendConfig.radius = blendRadius;
        PiecewiseNurbsPath originalPath(std::move(curves));
        auto blendResult = OutsideCircleBlender::blend(originalPath, blendConfig);
        if (blendResult.path && blendResult.blendedCount > 0) {
            // Replace the path with the blended version. Map per-piece
            // attributes from the original pieces to the blended pieces
            // using the sourcePieceIndices mapping.
            auto& blended = *blendResult.path;
            const auto& srcIdx = blendResult.sourcePieceIndices;
            // Save originals before resizing
            auto origDeviations = std::move(deviations);
            auto origExtruderSpeeds = std::move(extruderSpeeds);
            auto origFeedRates = std::move(feedRates);
            deviations.assign(blended.numPieces(), 0.0f);
            extruderSpeeds.assign(blended.numPieces(), 0.0f);
            feedRates.assign(blended.numPieces(),
                             std::numeric_limits<double>::infinity());
            for (std::size_t j = 0; j < blended.numPieces() && j < srcIdx.size(); ++j) {
                std::size_t src = srcIdx[j];
                if (src < origDeviations.size()) {
                    deviations[j] = origDeviations[src];
                    extruderSpeeds[j] = origExtruderSpeeds[src];
                }
                if (src < origFeedRates.size()) {
                    feedRates[j] = origFeedRates[src];
                }
            }
            PlanningSegmentNurbsResult blendedResult(
                std::move(blended), std::move(deviations),
                std::move(extruderSpeeds), std::move(feedRates),
                std::move(dwellPoints));
            // Blending restructures pieces: one-to-one provenance is lost.
            blendedResult.zeroLengthAuxMotions =
                std::move(zeroLengthAuxMotions);
            blendedResult.dwellSourceSegmentIndices =
                std::move(dwellSourceSegmentIndices);
            blendedResult.commands = std::move(passthroughOut);
            return blendedResult;
        }
        // Blend didn't apply — return the original path
        PlanningSegmentNurbsResult unchangedResult(
            std::move(originalPath), std::move(deviations),
            std::move(extruderSpeeds), std::move(feedRates),
            std::move(dwellPoints));
        unchangedResult.sourceSegmentIndices =
            std::move(sourceSegmentIndices);
        unchangedResult.zeroLengthAuxMotions =
            std::move(zeroLengthAuxMotions);
        unchangedResult.dwellSourceSegmentIndices =
            std::move(dwellSourceSegmentIndices);
        unchangedResult.commands = std::move(passthroughOut);
        return unchangedResult;
    }

    PiecewiseNurbsPath path(std::move(curves));

    // ── Optional error-bounded geometric recompression ──
    // Merges runs of tiny degree-1 pieces into fitted / exact pieces
    // certified within opts.tolerance of the source polyline. Semantic
    // boundaries (feed changes, rapid transitions, extrusion-rate changes,
    // dwells, hard-anchored commands) always survive as piece boundaries.
    if (opts.enabled && path.numPieces() > 1) {
        const std::size_t nSrcPieces = path.numPieces();

        // segment index → piece index (skipped segments stay kNoPiece).
        std::vector<std::size_t> pieceForSegment(segments.size(), kNoPiece);
        for (std::size_t j = 0; j < sourceSegmentIndices.size(); ++j) {
            const std::size_t seg = sourceSegmentIndices[j];
            if (seg < pieceForSegment.size()) pieceForSegment[seg] = j;
        }

        // Semantic breaks (feed/rapid/extrusion/dwell/command/custom).
        std::vector<std::size_t> semanticBreaks =
            computeSemanticBreaks(segments, cmds, pieceForSegment,
                                  opts.semantic);

        // Split command anchors into hard breaks and floating ones per the
        // command policy; floating commands are re-anchored afterwards.
        std::vector<std::size_t> softCommandPieces;
        std::vector<std::size_t> hardBreaks = dwellBreakPieces;
        for (std::size_t c = 0; c < passthroughOut.size(); ++c) {
            const std::string code =
                (passthroughOut[c].parsed &&
                 !passthroughOut[c].parsed->code.empty())
                    ? toUpperAscii(passthroughOut[c].parsed->code)
                    : firstWordOf(passthroughOut[c].text);
            if (anchorPolicyForCode(code, opts.semantic.commands) ==
                CommandAnchorPolicy::HardBreak) {
                hardBreaks.push_back(passthroughBreakPieces[c]);
            } else {
                softCommandPieces.push_back(passthroughBreakPieces[c]);
            }
        }
        hardBreaks.insert(hardBreaks.end(), semanticBreaks.begin(),
                          semanticBreaks.end());
        std::sort(hardBreaks.begin(), hardBreaks.end());
        hardBreaks.erase(std::unique(hardBreaks.begin(), hardBreaks.end()),
                         hardBreaks.end());

        // ── Run the recompression pipeline ──
        recompress::PipelineResult rc = runRecompressionPipeline(
            path, opts, hardBreaks);
        const std::size_t nOut = rc.path.numPieces();

        // Remap per-piece attributes over each output piece's source range.
        std::vector<float> newDev(nOut, 0.0f);
        std::vector<float> newExt(nOut, 0.0f);
        std::vector<double> newFeed(nOut, 0.0);
        std::size_t feedFallbacks = 0;
        for (std::size_t j = 0; j < nOut && j < rc.sourceMap.size(); ++j) {
            const auto [b, e] = rc.sourceMap[j];
            newDev[j] = mergeMax(deviations, b, e);
            newExt[j] = mergeMax(extruderSpeeds, b, e);
            newFeed[j] = mergeFeedRates(feedRates, b, e, opts.attributes,
                                        &feedFallbacks);
        }
        deviations = std::move(newDev);
        extruderSpeeds = std::move(newExt);
        feedRates = std::move(newFeed);

        // Remap dwell/command arc lengths: an event at source-piece
        // boundary k sits at the start of the output piece whose source
        // range begins at k (guaranteed for hard breaks). A floating
        // command is re-anchored to the nearer boundary of the output
        // piece that covers it. An event at the path end maps to the
        // total length. Skipped entirely when there are no events —
        // piece(j).length() is adaptive quadrature on non-line pieces.
        if (!dwellPoints.empty() || !passthroughOut.empty()) {
            std::vector<double> outPrefix(nOut + 1, 0.0);
            for (std::size_t j = 0; j < nOut; ++j)
                outPrefix[j + 1] = outPrefix[j] + rc.path.piece(j).length();
            std::vector<double> srcPrefix(nSrcPieces + 1, 0.0);
            for (std::size_t j = 0; j < nSrcPieces; ++j)
                srcPrefix[j + 1] = srcPrefix[j] + path.piece(j).length();

            auto remapBoundary = [&](std::size_t k, double fallback) {
                if (k >= nSrcPieces) return outPrefix[nOut];
                for (std::size_t j = 0; j < nOut; ++j)
                    if (rc.sourceMap[j].first == k) return outPrefix[j];
                return fallback; // unreachable with hard breaks
            };
            auto remapFloating = [&](std::size_t k, double fallback) {
                if (k >= nSrcPieces) return outPrefix[nOut];
                for (std::size_t j = 0; j < nOut; ++j) {
                    const auto [b, e] = rc.sourceMap[j];
                    if (k < b || k >= e) continue;
                    const double s = srcPrefix[k];
                    return (std::abs(s - outPrefix[j]) <=
                            std::abs(s - outPrefix[j + 1]))
                               ? outPrefix[j]
                               : outPrefix[j + 1];
                }
                return fallback;
            };

            for (std::size_t d = 0; d < dwellPoints.size(); ++d)
                dwellPoints[d].arcLength = remapBoundary(
                    dwellBreakPieces[d], dwellPoints[d].arcLength);
            for (std::size_t c = 0; c < passthroughOut.size(); ++c)
                passthroughOut[c].arcLength = remapBoundary(
                    passthroughBreakPieces[c], passthroughOut[c].arcLength);
            for (const std::size_t k : softCommandPieces) {
                for (std::size_t c = 0; c < passthroughOut.size(); ++c)
                    if (passthroughBreakPieces[c] == k)
                        passthroughOut[c].arcLength = remapFloating(
                            k, passthroughOut[c].arcLength);
            }
            // Stable re-ordering keeps commands at the same boundary in
            // source order.
            std::stable_sort(passthroughOut.begin(), passthroughOut.end(),
                             [](const PassthroughCommand& a,
                                const PassthroughCommand& b) {
                                 if (a.arcLength != b.arcLength)
                                     return a.arcLength < b.arcLength;
                                 return a.sourceOrder < b.sourceOrder;
                             });
        }

        RecompressionStats stats;
        stats.sourcePieces = nSrcPieces;
        for (const auto& ps : rc.passStats) {
            stats.runsFitted += ps.fits;
            stats.runsSplit += ps.splits;
            stats.piecesKeptVerbatim += ps.piecesVerbatim;
        }
        stats.maxCertifiedDeviation = rc.maxCertifiedDeviation;

        // Provenance: per-output-piece source ranges (composed across all
        // passes) plus the first source segment of each range.
        std::vector<std::size_t> newSourceSegments;
        newSourceSegments.reserve(nOut);
        for (std::size_t j = 0; j < nOut && j < rc.sourceMap.size(); ++j) {
            const std::size_t b = rc.sourceMap[j].first;
            newSourceSegments.push_back(
                b < sourceSegmentIndices.size() ? sourceSegmentIndices[b]
                                                : std::size_t{0});
        }

        PlanningSegmentNurbsResult recompressed(
            std::move(rc.path), std::move(deviations),
            std::move(extruderSpeeds), std::move(feedRates),
            std::move(dwellPoints), std::move(stats));
        recompressed.sourcePieceRanges = std::move(rc.sourceMap);
        recompressed.sourceSegmentIndices = std::move(newSourceSegments);
        recompressed.originalPieceSourceSegments = std::move(sourceSegmentIndices);
        recompressed.zeroLengthAuxMotions = std::move(zeroLengthAuxMotions);
        recompressed.dwellSourceSegmentIndices =
            std::move(dwellSourceSegmentIndices);
        recompressed.commands = std::move(passthroughOut);
        return recompressed;
    }

    PlanningSegmentNurbsResult result(
        std::move(path), std::move(deviations), std::move(extruderSpeeds),
        std::move(feedRates), std::move(dwellPoints));
    result.sourceSegmentIndices = std::move(sourceSegmentIndices);
    result.zeroLengthAuxMotions = std::move(zeroLengthAuxMotions);
    result.dwellSourceSegmentIndices = std::move(dwellSourceSegmentIndices);
    result.commands = std::move(passthroughOut);
    return result;
}

PlanningSegmentNurbsResult piecewiseNurbsFromSegments(
    const std::vector<PlanningSegment>& segments)
{
    return piecewiseNurbsFromSegments(segments, SegmentRecompressOptions{});
}

} // namespace tether::motion
