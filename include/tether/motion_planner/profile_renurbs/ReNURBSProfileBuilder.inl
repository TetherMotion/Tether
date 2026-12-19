/**
 * @file ReNURBSProfileBuilder.inl
 * @brief Template implementation of ReNURBSProfileBuilder.
 *
 * @details
 * This is now a thin adapter that converts the velocity-specific inputs
 * (VelocityProfile, PathAdapter, KinematicLimits) into the generic
 * SampledCurve format and delegates to buildGenericReNURBSProfile.
 */

#pragma once

#include "tether/motion_planner/profile_renurbs/ReNURBSProfileBuilder.hpp"
#include "tether/motion_planner/profile_renurbs/GenericReNURBSBuilder.hpp"
#include "tether/motion_planner/profile_renurbs/GenericReNURBSCertifier.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace tether::motion::profile_renurbs {

namespace detail {

/**
 * Convert a ReNURBSConfig to a GenericReNURBSConfig with 4 quantities
 * (velocity, acceleration, jerk, time).
 */
template<std::size_t Dim, typename T>
GenericReNURBSConfig toGenericConfig(
    const ReNURBSConfig& cfg,
    const MotionPlanner::KinematicLimits<Dim, T>& limits) {

    GenericReNURBSConfig gc;
    gc.enabled = cfg.enabled;
    gc.maxControlPointsPerSegment = cfg.maxControlPointsPerSegment;
    gc.refinementGridMultiplier = cfg.refinementGridMultiplier;
    gc.certify = cfg.certify;
    gc.certificationEpsilon = cfg.certificationEpsilon;
    gc.certifyThrowOnFailure = cfg.certifyThrowOnFailure;

    // Jerk limit (uniform)
    double jMax = limits.path.jerkLimitEnabled
        ? limits.path.maxPathJerk
        : std::numeric_limits<double>::infinity();

    // Quantity 0: velocity
    {
        QuantitySpec qs;
        qs.name = "velocity";
        qs.epsilon = cfg.epsilonVelocity;
        qs.safetyMargin = cfg.safetyMarginVelocity;
        qs.degree = cfg.degreeVelocity;
        qs.lowerBound = 0.0;
        qs.limitType = LimitType::UpperPerSample;
        gc.quantities.push_back(qs);
    }
    // Quantity 1: acceleration
    {
        QuantitySpec qs;
        qs.name = "acceleration";
        qs.epsilon = cfg.epsilonAcceleration;
        qs.safetyMargin = cfg.safetyMarginAcceleration;
        qs.degree = cfg.degreeAcceleration;
        qs.lowerBound = std::nullopt; // can be negative
        qs.limitType = LimitType::UpperPerSample;
        gc.quantities.push_back(qs);
    }
    // Quantity 2: jerk
    {
        QuantitySpec qs;
        qs.name = "jerk";
        qs.epsilon = cfg.epsilonJerk;
        qs.safetyMargin = cfg.safetyMarginJerk;
        qs.degree = cfg.degreeJerk;
        qs.lowerBound = std::nullopt;
        if (std::isfinite(jMax)) {
            qs.limitType = LimitType::SymmetricUniform;
            qs.uniformLimit = jMax;
        } else {
            qs.limitType = LimitType::None;
        }
        gc.quantities.push_back(qs);
    }
    // Quantity 3: time
    {
        QuantitySpec qs;
        qs.name = "time";
        qs.epsilon = cfg.epsilonTime;
        qs.safetyMargin = 0.0;
        qs.degree = cfg.degreeTime;
        qs.lowerBound = 0.0;
        qs.limitType = LimitType::None;
        gc.quantities.push_back(qs);
    }
    return gc;
}

/**
 * Sample an arbitrary VelocityProfile into tabulated points.
 * If the profile is already a SampledVelocityProfile, reuse its points.
 * Otherwise, sample the public query API uniformly in arc length.
 */
inline std::vector<MotionPlanner::VelocityProfilePoint>
sampleProfileToPoints(const MotionPlanner::VelocityProfile& profile,
                      std::size_t numSamples = 200) {
    if (auto* sampled = dynamic_cast<const MotionPlanner::SampledVelocityProfile*>(&profile)) {
        return sampled->points();
    }

    std::vector<MotionPlanner::VelocityProfilePoint> points;
    double totalLength = profile.totalLength();
    if (totalLength <= 0.0 || numSamples < 2) return points;

    points.reserve(numSamples);
    double ds = totalLength / static_cast<double>(numSamples - 1);
    for (std::size_t i = 0; i < numSamples; ++i) {
        double s = std::min(i * ds, totalLength);
        MotionPlanner::VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocity = profile.velocityAt(s);
        pt.acceleration = profile.accelerationAt(s);
        pt.jerk = profile.jerkAt(s);
        pt.time = profile.timeAt(s);
        points.push_back(pt);
    }
    return points;
}

// ---------------------------------------------------------------------------
// E6/E7 discontinuity handling (ReNURBSConfig::splitAtDiscontinuities /
// smoothAccelBasicToppra)
// ---------------------------------------------------------------------------

/**
 * A jump counts as a discontinuity when it exceeds this fraction of the
 * quantity's sampled range within the segment. Scale-free: smooth
 * profiles (whose per-sample deltas are ~jerk·ds) never reach it, while
 * TOPP-RA switching jumps (a step of order the full accel/jerk range)
 * always do.
 */
constexpr double kDiscontinuityRelTol = 0.25;

/**
 * @brief Detect discontinuity split parameters inside each path segment.
 *
 * Scans adjacent profile samples within each PathAdapter segment and
 * records the arc length of the last left-side sample of every pair
 * whose acceleration
 * (E6, when splitAccel) or jerk (E7, when splitJerk) jumps by more than
 * kDiscontinuityRelTol of that quantity's sampled range. Candidates
 * closer than half the smallest sample spacing are merged (they describe
 * the same switch), and candidates within a hair of the segment ends are
 * dropped (the path-segment boundary already splits there).
 *
 * @return per-path-segment sorted split parameters (arc length).
 */
template<std::size_t Dim, typename T>
std::vector<std::vector<double>> detectDiscontinuitySplits(
    const std::vector<MotionPlanner::VelocityProfilePoint>& pts,
    const MotionPlanner::PathAdapter<Dim, T>& path,
    bool splitAccel, bool splitJerk) {

    std::vector<std::vector<double>> result(path.numSegments());
    if (pts.size() < 2 || (!splitAccel && !splitJerk)) return result;

    auto quantity = [](const MotionPlanner::VelocityProfilePoint& pt,
                       int q) -> double {
        return q == 0 ? pt.velocity
             : q == 1 ? pt.acceleration
                      : pt.jerk;
    };

    for (std::size_t seg = 0; seg < path.numSegments(); ++seg) {
        const auto& sg = path.segments()[seg];
        const double sStart = sg.cumulativeArcLength;
        const double sEnd = sStart + sg.arcLength;
        if (sEnd - sStart <= 0.0) continue;

        std::vector<std::size_t> idx;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            if (pts[i].arcLength >= sStart - 1e-9 &&
                pts[i].arcLength <= sEnd + 1e-9) {
                idx.push_back(i);
            }
        }
        if (idx.size() < 3) continue;

        auto range = [&](int q) {
            double lo = std::numeric_limits<double>::infinity();
            double hi = -lo;
            for (auto i : idx) {
                const double v = quantity(pts[i], q);
                lo = std::min(lo, v);
                hi = std::max(hi, v);
            }
            return hi - lo;
        };
        const double rangeA = range(1);
        const double rangeJ = range(2);
        // Absolute floor scaled to the range keeps numerical noise in
        // near-constant quantities from registering as a discontinuity.
        const double tolA = std::max(1e-9 * std::max(1.0, rangeA),
                                     kDiscontinuityRelTol * rangeA);
        const double tolJ = std::max(1e-9 * std::max(1.0, rangeJ),
                                     kDiscontinuityRelTol * rangeJ);

        std::vector<double> cand;
        for (std::size_t k = 0; k + 1 < idx.size(); ++k) {
            const auto i = idx[k];
            const auto j = idx[k + 1];
            // Split AT the last left-side sample's arc length: the left
            // sub-piece then ends on a real sample (its true limit value)
            // and the right sub-piece opens with that same sample followed
            // by the first right-side sample — the jump becomes a
            // one-sample-width ramp inside the right piece. Every spline
            // node stays a real profile sample (no averaged fake boundary
            // values, which ring near the split), and sample interpolation
            // holds on both sides.
            const double splitParam = pts[i].arcLength;
            if (splitAccel &&
                std::abs(pts[j].acceleration - pts[i].acceleration) > tolA) {
                cand.push_back(splitParam);
            }
            if (splitJerk &&
                std::abs(pts[j].jerk - pts[i].jerk) > tolJ) {
                cand.push_back(splitParam);
            }
        }
        if (cand.empty()) continue;

        std::sort(cand.begin(), cand.end());
        double minSpacing = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k + 1 < idx.size(); ++k) {
            minSpacing = std::min(
                minSpacing, pts[idx[k + 1]].arcLength - pts[idx[k]].arcLength);
        }
        const double minGap = 0.5 * minSpacing;

        std::vector<double> kept;
        for (double c : cand) {
            if (c <= sStart + 1e-9 || c >= sEnd - 1e-9) continue;
            if (!kept.empty() && c - kept.back() < minGap) continue;
            kept.push_back(c);
        }
        result[seg] = std::move(kept);
    }
    return result;
}

/**
 * @brief E5: detect zero-velocity region split parameters.
 *
 * t(s) is singular where v = 0 (dt/ds = 1/v → ∞), so a dwell or stall
 * must be isolated into its own sub-piece whose time curve is fit
 * piecewise-linearly (see SegmentInfo::piecewiseLinearQuantities).
 *
 * A "region" is a maximal run of consecutive in-segment samples with
 * velocity <= vTol. Each boundary of the run that has a moving
 * neighbour inside the segment produces one split parameter at the
 * last left-side sample's arc length (same convention as
 * detectDiscontinuitySplits). Runs touching a segment end only split
 * on their interior side — the segment boundary already separates
 * there.
 *
 * @return per-path-segment sorted split parameters (arc length).
 */
template<std::size_t Dim, typename T>
std::vector<std::vector<double>> detectZeroVelocitySplits(
    const std::vector<MotionPlanner::VelocityProfilePoint>& pts,
    const MotionPlanner::PathAdapter<Dim, T>& path,
    double vTol) {

    std::vector<std::vector<double>> result(path.numSegments());
    if (pts.size() < 2 || vTol < 0.0) return result;

    for (std::size_t seg = 0; seg < path.numSegments(); ++seg) {
        const auto& sg = path.segments()[seg];
        const double sStart = sg.cumulativeArcLength;
        const double sEnd = sStart + sg.arcLength;
        if (sEnd - sStart <= 0.0) continue;

        std::vector<std::size_t> idx;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            if (pts[i].arcLength >= sStart - 1e-9 &&
                pts[i].arcLength <= sEnd + 1e-9) {
                idx.push_back(i);
            }
        }
        if (idx.size() < 2) continue;

        for (std::size_t k = 0; k < idx.size();) {
            if (pts[idx[k]].velocity > vTol) { ++k; continue; }
            std::size_t kEnd = k;
            while (kEnd + 1 < idx.size() &&
                   pts[idx[kEnd + 1]].velocity <= vTol) {
                ++kEnd;
            }
            // Run = idx[k..kEnd]. A single-sample run touching a segment
            // end is just the normal rest endpoint (decelerate-to-stop)
            // — not a dwell region — so it produces no splits. Longer
            // runs, and any strictly interior run, do split.
            const bool touchesStart = (k == 0);
            const bool touchesEnd = (kEnd + 1 == idx.size());
            if (kEnd - k + 1 == 1 && (touchesStart || touchesEnd)) {
                k = kEnd + 1;
                continue;
            }
            // Split at the last left-side sample of each boundary that
            // has an in-segment neighbour.
            if (k > 0) {
                result[seg].push_back(pts[idx[k - 1]].arcLength);
            }
            if (kEnd + 1 < idx.size()) {
                result[seg].push_back(pts[idx[kEnd]].arcLength);
            }
            k = kEnd + 1;
        }
    }
    return result;
}

/**
 * @brief E6 option B (ReNURBSConfig::smoothAccelBasicToppra).
 *
 * Relax the acceleration samples around each detected discontinuity
 * instead of splitting the segment: a single [1,2,1]/4 binomial pass
 * over a ±2-sample window spreads the jump into a steep ramp the spline
 * can represent with higher continuity. The fitted curve then
 * interpolates the *smoothed* samples — it no longer reproduces the
 * true piecewise-constant acceleration near the switch (the plan's
 * "least-squares relaxation away from the samples"; this is the
 * pragmatic sampled-data analog). Opt-in only; the certifier sees the
 * same smoothed samples, so compliance is still checked self-consistently.
 */
template<std::size_t Dim, typename T>
void smoothAccelerationDiscontinuities(
    std::vector<MotionPlanner::VelocityProfilePoint>& pts,
    const MotionPlanner::PathAdapter<Dim, T>& path) {

    const auto splits = detectDiscontinuitySplits<Dim, T>(
        pts, path, /*splitAccel=*/true, /*splitJerk=*/false);
    constexpr std::ptrdiff_t kWindow = 2;
    for (std::size_t seg = 0; seg < path.numSegments(); ++seg) {
        for (double sp : splits[seg]) {
            // pts are ordered by arcLength (E10 guard upstream); find the
            // sample pair straddling the split.
            const auto it = std::upper_bound(
                pts.begin(), pts.end(), sp,
                [](double v, const MotionPlanner::VelocityProfilePoint& pt) {
                    return v < pt.arcLength;
                });
            const std::ptrdiff_t center =
                static_cast<std::ptrdiff_t>(std::distance(pts.begin(), it));
            const std::ptrdiff_t lo = center - kWindow - 1;
            const std::ptrdiff_t hi = center + kWindow + 1;
            if (lo < 0 || hi >= static_cast<std::ptrdiff_t>(pts.size())) {
                continue;
            }
            // Snapshot originals so the pass is order-independent.
            std::vector<double> orig;
            orig.reserve(static_cast<std::size_t>(hi - lo + 1));
            for (std::ptrdiff_t k = lo; k <= hi; ++k) {
                orig.push_back(pts[k].acceleration);
            }
            for (std::ptrdiff_t k = lo + 1; k <= hi - 1; ++k) {
                const std::size_t o =
                    static_cast<std::size_t>(k - lo);
                pts[k].acceleration =
                    0.25 * orig[o - 1] + 0.5 * orig[o] + 0.25 * orig[o + 1];
            }
        }
    }
}

/**Convert profile points + path (+ optional split params) into generic samples + segments. */
template<std::size_t Dim, typename T>
void toGenericSamples(
    const std::vector<MotionPlanner::VelocityProfilePoint>& pts,
    const MotionPlanner::PathAdapter<Dim, T>& path,
    const std::vector<std::vector<double>>& splits,
    std::vector<GenericSample>& samples,
    std::vector<SegmentInfo>& segments) {

    samples.reserve(pts.size());
    for (const auto& pt : pts) {
        GenericSample s;
        s.parameter = pt.arcLength;
        s.quantities = {pt.velocity, pt.acceleration, pt.jerk, pt.time};
        s.limits = {pt.velocityLimit, pt.accelerationLimit,
                    std::numeric_limits<double>::infinity(),  // jerk limit is uniform
                    std::numeric_limits<double>::infinity()}; // time has no limit
        samples.push_back(s);
    }

    // Build segments from PathAdapter, subdivided at detected
    // discontinuities when splitAtDiscontinuities produced split params.
    // Sub-pieces inherit the parent segment's sourceRef; the generic
    // builder numbers them sequentially, so ReNURBSSegmentProfile::
    // segmentIndex is the perSegment ordinal — locate sub-pieces on the
    // path via sStart/sEnd.
    std::size_t numSegs = path.numSegments();
    for (std::size_t i = 0; i < numSegs; ++i) {
        const auto& sg = path.segments()[i];
        const double sStart = sg.cumulativeArcLength;
        const double sEnd = sStart + sg.arcLength;
        double prev = sStart;
        static const std::vector<double> kNoSplits;
        const auto& segSplits =
            i < splits.size() ? splits[i] : kNoSplits;
        auto emit = [&](double pEnd) {
            if (pEnd - prev <= 0.0) return;
            SegmentInfo si;
            si.paramStart = prev;
            si.paramEnd = pEnd;
            si.sourceRef = sg.sourceRef;
            segments.push_back(si);
            prev = pEnd;
        };
        for (double sp : segSplits) emit(sp);
        emit(sEnd);
    }
}

} // namespace detail

template<std::size_t Dim, typename T>
ReNURBSProfile buildReNURBSProfile(
    const MotionPlanner::VelocityProfile& profile,
    const MotionPlanner::PathAdapter<Dim, T>& path,
    const MotionPlanner::KinematicLimits<Dim, T>& limits,
    const ReNURBSConfig& config) {

    // Sample once; E6/E7 handling may relax (smoothAccelBasicToppra) or
    // split (splitAtDiscontinuities) at detected a(s)/j(s) jumps.
    auto pts = detail::sampleProfileToPoints(profile);

    if (config.smoothAccelBasicToppra) {
        detail::smoothAccelerationDiscontinuities<Dim, T>(pts, path);
    }
    auto splits = config.splitAtDiscontinuities
        ? detail::detectDiscontinuitySplits<Dim, T>(
              pts, path,
              /*splitAccel=*/!config.smoothAccelBasicToppra,
              /*splitJerk=*/true)
        : std::vector<std::vector<double>>(path.numSegments());

    // E5: zero-velocity regions make t(s) singular (dt/ds = 1/v). Split
    // them out under the same flag, then mark the resulting sub-pieces
    // for a piecewise-linear time fit below.
    const double vZeroTol = std::max(1e-9, config.epsilonVelocity);
    if (config.splitAtDiscontinuities) {
        auto zeroSplits = detail::detectZeroVelocitySplits<Dim, T>(
            pts, path, vZeroTol);
        for (std::size_t seg = 0; seg < splits.size(); ++seg) {
            auto& dst = splits[seg];
            const auto& src = zeroSplits[seg];
            dst.insert(dst.end(), src.begin(), src.end());
            std::sort(dst.begin(), dst.end());
            dst.erase(std::unique(dst.begin(), dst.end(),
                [](double a, double b) {
                    return std::abs(a - b) <= 1e-9;
                }),
                dst.end());
        }
    }

    // Convert to generic format
    auto genericConfig = detail::toGenericConfig<Dim, T>(config, limits);

    std::vector<GenericSample> samples;
    std::vector<SegmentInfo> segments;
    detail::toGenericSamples<Dim, T>(pts, path, splits, samples, segments);

    // E5: a sub-piece whose interior samples are all (near-)zero
    // velocity gets exact piecewise-linear fits for time AND velocity —
    // the sampled time deltas ARE the dwell duration (a spline cannot
    // represent the 1/v slope without ringing), and a smoothing spline
    // through the zero-velocity samples rings above zero between knots
    // (observed residual ~7e-2 vs epsilon ~1e-4), while a degree-1 fit
    // is exact by construction and stays ≥ 0. Endpoint samples are
    // excluded so a moving piece that merely touches a zero boundary
    // sample is not misclassified.
    std::size_t timeQi = genericConfig.quantities.size();
    std::size_t velQi = genericConfig.quantities.size();
    for (std::size_t qi = 0; qi < genericConfig.quantities.size(); ++qi) {
        if (genericConfig.quantities[qi].name == "time") timeQi = qi;
        if (genericConfig.quantities[qi].name == "velocity") velQi = qi;
    }
    if (timeQi < genericConfig.quantities.size() ||
        velQi < genericConfig.quantities.size()) {
        for (auto& si : segments) {
            bool hasInterior = false;
            bool allZero = true;
            for (const auto& pt : pts) {
                if (pt.arcLength <= si.paramStart + 1e-12 ||
                    pt.arcLength >= si.paramEnd - 1e-12) {
                    continue;
                }
                hasInterior = true;
                if (pt.velocity > vZeroTol) {
                    allZero = false;
                    break;
                }
            }
            if (hasInterior && allZero) {
                if (timeQi < genericConfig.quantities.size()) {
                    si.piecewiseLinearQuantities.push_back(timeQi);
                }
                if (velQi < genericConfig.quantities.size()) {
                    si.piecewiseLinearQuantities.push_back(velQi);
                }
            }
        }
    }

    // Build using the generic builder
    auto genericProfile = buildGenericReNURBSProfile(samples, segments, genericConfig);

    // Convert back to velocity-specific format
    return toVelocityProfile(genericProfile);
}

} // namespace tether::motion::profile_renurbs
