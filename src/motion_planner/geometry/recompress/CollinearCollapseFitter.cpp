/**
 * @file CollinearCollapseFitter.cpp
 * @brief Near-collinear span → single line (see header for the proof)
 */

#include "tether/motion_planner/geometry/recompress/CollinearCollapseFitter.hpp"
#include "tether/motion_planner/geometry/recompress/detail/PolylineGeometry.hpp"

#include <algorithm>
#include <stdexcept>

namespace tether::motion::recompress {

FitOutcome CollinearCollapseFitter::tryFit(
    const SpanInput& span, double tolerance,
    const HausdorffCertifier& /*certifier*/) const {
    FitOutcome out;
    const std::vector<RVec>& vts = span.vertices;
    const std::size_t n = vts.size();
    if (n < 2) {
        out.declineReason = "too-short";
        return out;
    }
    // Closed runs (front == back) have no chord — the arc fitter's job.
    if (span.closedLoop || vts.front().distanceTo(vts.back()) <= 1e-9) {
        out.declineReason = "closed-loop";
        out.splitHint = n / 2;
        return out;
    }

    // Self-segmenting greedy driver — same architecture as the arc fitter:
    // sweep left to right, grow the largest certifiable collinear window at
    // every position, emit one exact line per window. The minimum window is
    // a single source piece, which trivially has zero chord deviation, so
    // the sweep never declines: curved or cornered stretches simply come
    // out as one exact line per source piece (the deviation-free source
    // geometry itself). No recursion depth cap can strangle long spans this
    // way — the failure mode of the old whole-span-or-decline design.
    std::vector<NurbsCurve> pieces;
    std::vector<std::pair<std::size_t, std::size_t>> ranges;
    double worstDev = 0.0;
    const std::size_t last = n - 1;
    std::size_t s = 0;

    auto chordDev = [&](std::size_t a, std::size_t e) {
        double worst = 0.0;
        for (std::size_t i = a + 1; i < e; ++i) {
            worst = std::max(worst,
                             detail::pointSegDist(vts[i], vts[a], vts[e]));
        }
        return worst;
    };

    while (s < last) {
        // Grow exponentially: test vertex windows of size 2,3,5,9,... then
        // bisect inside the failing bracket. Every scan is linear in the
        // window, so this is O(w log w) per emitted piece rather than the
        // O(w^2) of naive extension.
        std::size_t lo = s + 1;          // passing (single piece: deviation 0)
        double loDev = 0.0;
        std::size_t step = 1;
        std::size_t probe = lo;
        while (probe < last) {
            const std::size_t next = std::min(last, probe + step);
            const double dev = chordDev(s, next);
            if (dev > tolerance) {
                // Bisect between probe (passing) and next (failing).
                std::size_t good = probe, bad = next;
                double goodDev = loDev;
                while (bad - good > 1) {
                    const std::size_t mid = good + (bad - good) / 2;
                    const double d = chordDev(s, mid);
                    if (d <= tolerance) { good = mid; goodDev = d; }
                    else { bad = mid; }
                }
                probe = good;
                loDev = goodDev;
                break;
            }
            loDev = dev;
            probe = next;
            if (probe == last) break;
            step *= 2;
        }
        lo = probe;

        try {
            pieces.push_back(NurbsCurve::fromLine(vts[s], vts[lo]));
        } catch (const std::exception&) {
            out.declineReason = "degenerate-line";
            out.pieces.clear();
            out.pieceRanges.clear();
            out.splitHint = std::clamp<std::size_t>(s, 1, n - 2);
            return out;
        }
        ranges.emplace_back(span.sourcePieceBegin + s,
                            span.sourcePieceBegin + lo);
        worstDev = std::max(worstDev, loDev);
        s = lo;
    }

    out.success = true;
    out.pieces = std::move(pieces);
    out.pieceRanges = std::move(ranges);
    out.certifiedDeviation = worstDev;
    return out;
}

} // namespace tether::motion::recompress
