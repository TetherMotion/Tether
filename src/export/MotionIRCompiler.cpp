/**
 * @file MotionIRCompiler.cpp
 * @brief Adaptive Hermite-knot compiler implementation.
 */

#include "tether/export/MotionIRCompiler.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace GCodeExport {

// ============================================================================
// Hermite evaluation (reference implementation of the format semantics)
// ============================================================================

double irHermitePosition(const IrKnot& k0, const IrKnot& k1, double tau) {
    const double h = k1.dt;
    if (h <= 0.0)
        return k0.pos;
    const double u = std::clamp(tau / h, 0.0, 1.0);
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    const double h10 = u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 = u3 - u2;
    return h00 * k0.pos + h10 * h * k0.vel
         + h01 * k1.pos + h11 * h * k1.vel;
}

double irHermiteVelocity(const IrKnot& k0, const IrKnot& k1, double tau) {
    const double h = k1.dt;
    if (h <= 0.0)
        return k0.vel;
    const double u = std::clamp(tau / h, 0.0, 1.0);
    const double u2 = u * u;
    // dH/dt = (dH/du) / h
    const double dh00 = 6.0 * u2 - 6.0 * u;
    const double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
    const double dh01 = -6.0 * u2 + 6.0 * u;
    const double dh11 = 3.0 * u2 - 2.0 * u;
    return (dh00 * k0.pos + dh10 * h * k0.vel
          + dh01 * k1.pos + dh11 * h * k1.vel) / h;
}

namespace {

/** @brief Cumulative knot times; index i = absolute local time of knot i. */
std::vector<double> knotTimes(const std::vector<IrKnot>& knots) {
    std::vector<double> times(knots.size());
    double acc = 0.0;
    for (std::size_t i = 0; i < knots.size(); ++i) {
        acc += knots[i].dt;
        times[i] = acc;
    }
    return times;
}

/** @brief Locate the interval containing t: index of the interval start knot. */
std::size_t findInterval(const std::vector<double>& times, double t) {
    if (times.size() < 2)
        return 0;
    // times[0] is always 0 (first knot has dt = 0)
    auto it = std::upper_bound(times.begin(), times.end(), t);
    std::size_t idx = static_cast<std::size_t>(it - times.begin());
    if (idx == 0)
        return 0;
    return std::min(idx - 1, times.size() - 2);
}

} // namespace

double irEvaluatePosition(const std::vector<IrKnot>& knots, double t) {
    if (knots.empty())
        return 0.0;
    if (knots.size() == 1)
        return knots[0].pos;
    const std::vector<double> times = knotTimes(knots);
    const double total = times.back();
    if (t <= 0.0)
        return knots.front().pos;
    if (t >= total)
        return knots.back().pos;
    const std::size_t i = findInterval(times, t);
    return irHermitePosition(knots[i], knots[i + 1], t - times[i]);
}

double irEvaluateVelocity(const std::vector<IrKnot>& knots, double t) {
    if (knots.empty())
        return 0.0;
    if (knots.size() == 1)
        return knots[0].vel;
    const std::vector<double> times = knotTimes(knots);
    const double total = times.back();
    if (t <= 0.0)
        return knots.front().vel;
    if (t >= total)
        return knots.back().vel;
    const std::size_t i = findInterval(times, t);
    return irHermiteVelocity(knots[i], knots[i + 1], t - times[i]);
}

// ============================================================================
// Adaptive knot placement
// ============================================================================

namespace {

/**
 * @brief Maximum interior deviation of the Hermite interpolant vs. the
 * source over one candidate interval.
 *
 * Samples at fractions k/(n+1) for k = 1..n. Both position and velocity
 * deviation are reported; the caller decides whether to bisect.
 */
struct IntervalError {
    double position = 0.0;
    double velocity = 0.0;
};

IntervalError measureInterval(const IrChannelSource& source,
                              double t0, double h,
                              const IrKnot& k0, const IrKnot& k1,
                              int samples) {
    IntervalError err;
    for (int s = 1; s <= samples; ++s) {
        const double tau = h * static_cast<double>(s) / (samples + 1);
        const double t = t0 + tau;
        const double hp = irHermitePosition(k0, k1, tau);
        const double hv = irHermiteVelocity(k0, k1, tau);
        err.position = std::max(err.position,
                                std::fabs(hp - source.position(t)));
        err.velocity = std::max(err.velocity,
                                std::fabs(hv - source.velocity(t)));
    }
    return err;
}

} // namespace

std::vector<IrKnot> irCompileChannel(
    const IrChannelSource& source,
    double duration,
    const IrCompilerOptions& options,
    IrChannelCompileStats* stats,
    const std::vector<double>* breakTimes) {
    if (!source.position || !source.velocity)
        throw std::invalid_argument("irCompileChannel: source functions must be set");
    if (!(duration > 0.0))
        throw std::invalid_argument("irCompileChannel: duration must be positive");
    if (!(options.initialStep > 0.0) || !(options.minStep > 0.0))
        throw std::invalid_argument("irCompileChannel: step sizes must be positive");
    if (options.minStep > options.initialStep)
        throw std::invalid_argument("irCompileChannel: minStep exceeds initialStep");
    if (options.placementSamples < 1)
        throw std::invalid_argument("irCompileChannel: placementSamples must be >= 1");

    // Sanitize break times: strictly interior, sorted, merged within 1 ns.
    // Effective breaks are the union of the explicit parameter and the
    // source's own per-channel discontinuities.
    std::vector<double> breaks;
    {
        const auto collect = [&](const std::vector<double>* list) {
            if (!list) return;
            for (const double b : *list)
                if (b > 1e-9 && b < duration - 1e-9)
                    breaks.push_back(b);
        };
        collect(breakTimes);
        collect(&source.breakTimes);
        std::sort(breaks.begin(), breaks.end());
        breaks.erase(std::unique(breaks.begin(), breaks.end(),
                                 [](double a, double b) { return b - a < 1e-9; }),
                     breaks.end());
    }
    // One-sided velocity sampling backoff at discontinuities. The velocity
    // error this introduces is acceleration times 1 ns — order 1e-6 mm/s
    // for any physically plausible acceleration, far below certification
    // tolerances.
    constexpr double kSideEps = 1e-9;

    std::vector<IrKnot> knots;
    IrChannelCompileStats localStats;

    IrKnot k0;
    k0.dt = 0.0;
    k0.pos = source.position(0.0);
    k0.vel = source.velocity(0.0);
    knots.push_back(k0);

    std::size_t nextBreak = 0;
    double t = 0.0;
    // Exact-duration guard: floating point accumulation of accepted steps
    // never exceeds duration because the final step is clamped.
    while (t < duration) {
        // fp accumulation remainder at the true end; endpoints already
        // covered. Must be tested against the raw remainder, NOT the
        // break-capped interval — corner clusters can produce
        // microsecond-scale inter-break gaps mid-block, which are legal
        // intervals, not termination.
        if (duration - t <= 1e-12)
            break;
        // Cap the trial interval at the next discontinuity: interpolation
        // may never span a velocity step.
        bool breakLimited = false;
        double hCap = duration - t;
        if (nextBreak < breaks.size() && breaks[nextBreak] - t < hCap) {
            const double gap = breaks[nextBreak] - t;
            if (gap <= 0.0) {
                // Already at/past this break (fp noise or a tighter cluster
                // than the 1 ns merge). Skipping it is harmless: the
                // interval marginally spanning it errs by at most
                // gap times acceleration.
                ++nextBreak;
                continue;
            }
            hCap = gap;
            breakLimited = true;
        }
        double h = std::min(options.initialStep, hCap);
        for (;;) {
            IrKnot trial;
            trial.dt = h;
            trial.pos = source.position(t + h);
            // A trial ending exactly at a discontinuity must measure
            // against the left-side velocity — sampling the exact break
            // time would yield the right-side value on conventional
            // half-open arc tiling, making convergence impossible.
            const bool trialEndsAtBreak = breakLimited && (h == hCap);
            trial.vel = trialEndsAtBreak ? source.velocity(t + h - kSideEps)
                                         : source.velocity(t + h);
            const IntervalError err = measureInterval(
                source, t, h, k0, trial, options.placementSamples);
            const bool within =
                err.position <= options.toleranceMm * options.placementMargin
             && err.velocity <= options.velocityToleranceMmS * options.placementMargin;
            if (within)
                break;
            if (h <= options.minStep * 1.000001) {
                // Cannot refine further — accept. The repair pass
                // re-measures with dense sampling and owns the final
                // hitMinStep verdict; placement's sparse samples are
                // heuristic and must not set the flag.
                break;
            }
            h = std::max(h * 0.5, options.minStep);
            if (h > hCap)
                h = hCap;
        }

        const double tEnd = t + h;
        const bool endsAtBreak = breakLimited && (h == hCap);
        IrKnot k1;
        k1.dt = h;
        k1.pos = source.position(tEnd);
        // At a discontinuity the end knot carries the left-side velocity;
        // the re-anchor knot after it carries the right-side value.
        k1.vel = endsAtBreak ? source.velocity(tEnd - kSideEps)
                             : source.velocity(tEnd);
        knots.push_back(k1);
        t = tEnd;

        if (endsAtBreak) {
            // Snap the interval end to the exact break time. fp
            // accumulation of the capped step can land the end within
            // ~1e-12 s of the break, which would otherwise spawn a
            // degenerate dust interval in the next iteration — and
            // certification of such an interval is ambiguous because
            // the source velocity is one-sided at the junction.
            const double exactBreak = breaks[nextBreak];
            const double snapErr = exactBreak - t;  // t == tEnd here
            if (std::fabs(snapErr) <= 1e-9 && knots.back().dt + snapErr > 0.0) {
                IrKnot& kEnd = knots.back();
                kEnd.dt += snapErr;
                kEnd.pos = source.position(exactBreak);
                kEnd.vel = source.velocity(exactBreak - kSideEps);
                t = exactBreak;
            }
            ++nextBreak;
            IrKnot anchor;
            anchor.dt = 0.0;
            anchor.pos = source.position(t);
            anchor.vel = source.velocity(t + kSideEps);
            knots.push_back(anchor);
            k0 = anchor;
        } else {
            k0 = k1;
            k0.dt = 0.0;  // dt is redefined per knot relative to its predecessor
        }
    }

    // ------------------------------------------------------------------
    // Certification-driven repair pass.
    //
    // The greedy pass samples few interior points per interval, which is
    // fast but can alias: oscillatory content whose period divides the
    // interval length may be invisible at the placement sample times.
    // The repair pass re-measures every interval with the dense
    // certification sampling and bisects failures at their exact
    // midpoint state until they pass or reach minStep. Because exact
    // endpoint states are re-sampled at insertion, continuity and the
    // shared-knot invariant are preserved exactly.
    // ------------------------------------------------------------------
    const int certSamples = std::max(options.certificationSamples, 3);
    std::size_t i = 0;
    while (i + 1 < knots.size()) {
        const double h = knots[i + 1].dt;
        if (h <= 0.0) {
            // Zero-length re-anchor knot at a discontinuity: nothing to
            // certify or repair.
            ++i;
            continue;
        }
        if (h <= 1e-8) {
            // Degenerate dust interval (fp-level spacing, typically
            // adjacent to a velocity break). The source velocity is
            // one-sided-ambiguous within fp distance of a junction, so
            // dense certification cannot measure it; the interval's
            // interpolation error is bounded by h times the velocity
            // step — orders below tolerance. Skip.
            ++i;
            continue;
        }
        // Reconstruct the absolute start time of this interval.
        double t0 = 0.0;
        for (std::size_t j = 1; j <= i; ++j)
            t0 += knots[j].dt;
        const IntervalError err = measureInterval(
            source, t0, h, knots[i], knots[i + 1], certSamples);
        const bool pass = err.position <= options.toleranceMm
                       && err.velocity <= options.velocityToleranceMmS;
        if (pass) {
            ++i;
            continue;
        }
        if (h <= options.minStep * 1.000001) {
            localStats.hitMinStep = true;
            ++i;
            continue;
        }
        // Bisect at the exact midpoint state.
        const double half = h * 0.5;
        IrKnot mid;
        mid.dt = half;
        mid.pos = source.position(t0 + half);
        mid.vel = source.velocity(t0 + half);
        knots[i + 1].dt = h - half;
        knots.insert(knots.begin() + static_cast<std::ptrdiff_t>(i + 1), mid);
        // Re-measure the (new) left half next; do not advance.
    }

    // First knot carries dt = 0 by construction; all others carry their
    // interval length. Knot count is at least 2 for positive duration.
    localStats.knotCount = static_cast<std::uint32_t>(knots.size());
    if (stats)
        *stats = localStats;
    return knots;
}

// ============================================================================
// Certification
// ============================================================================

IrChannelCertification irCertifyChannel(
    const std::vector<IrKnot>& knots,
    const IrChannelSource& source,
    int samples) {
    IrChannelCertification cert;
    cert.knotCount = static_cast<std::uint32_t>(knots.size());
    if (knots.size() < 2)
        return cert;
    samples = std::max(samples, 3);
    const std::vector<double> times = knotTimes(knots);
    for (std::size_t i = 0; i + 1 < knots.size(); ++i) {
        const double h = knots[i + 1].dt;
        if (h <= 1e-8)
            continue;  // re-anchor knot / degenerate dust interval
        for (int s = 1; s <= samples; ++s) {
            const double tau = h * static_cast<double>(s) / (samples + 1);
            const double t = times[i] + tau;
            const double dp = std::fabs(
                irHermitePosition(knots[i], knots[i + 1], tau)
                - source.position(t));
            const double dv = std::fabs(
                irHermiteVelocity(knots[i], knots[i + 1], tau)
                - source.velocity(t));
            cert.maxPositionDeviation = std::max(cert.maxPositionDeviation, dp);
            cert.maxVelocityDeviation = std::max(cert.maxVelocityDeviation, dv);
        }
    }
    return cert;
}

// ============================================================================
// Document compilation
// ============================================================================

IrDocument irCompileDocument(
    const std::vector<IrChannelInfo>& channels,
    const std::vector<IrBlockInput>& blocks,
    const IrCompilerOptions& options,
    std::vector<IrChannelCompileStats>* compileStats) {
    if (channels.empty())
        throw std::invalid_argument("irCompileDocument: no channels");
    if (channels.size() > kIrMaxChannels)
        throw std::invalid_argument("irCompileDocument: too many channels");

    IrDocument doc;
    doc.channels = channels;
    doc.extrusionCompensated = options.compensatedExtrusion;
    doc.certification.assign(channels.size(), IrChannelCertification{});

    std::vector<IrChannelCompileStats> agg(channels.size());

    for (const auto& input : blocks) {
        IrBlock block;
        block.id = input.id;
        block.duration = input.duration;
        if (input.duration > 0.0) {
            for (std::size_t c = 0; c < input.channels.size(); ++c) {
                if (!input.channels[c].has_value())
                    continue;
                if (c >= channels.size())
                    throw std::invalid_argument(
                        "irCompileDocument: block channel index out of range");
                IrChannelCompileStats stats;
                IrChannelStream stream;
                stream.channelIndex = static_cast<std::uint32_t>(c);
                stream.knots = irCompileChannel(
                    *input.channels[c], input.duration, options, &stats,
                    input.breakTimes.empty() ? nullptr : &input.breakTimes);
                block.streams.push_back(std::move(stream));

                agg[c].knotCount += stats.knotCount;
                agg[c].hitMinStep = agg[c].hitMinStep || stats.hitMinStep;
            }
        }
        doc.blocks.push_back(std::move(block));
    }

    // Independent denser certification pass over the finished streams.
    for (const auto& input : blocks) {
        const IrBlock* compiled = nullptr;
        for (const auto& b : doc.blocks)
            if (b.id == input.id) { compiled = &b; break; }
        if (!compiled)
            continue;
        for (const auto& stream : compiled->streams) {
            const auto& sourceOpt = input.channels.at(stream.channelIndex);
            if (!sourceOpt.has_value())
                continue;
            IrChannelCertification cert = irCertifyChannel(
                stream.knots, *sourceOpt, options.certificationSamples);
            auto& out = doc.certification[stream.channelIndex];
            out.maxPositionDeviation = std::max(out.maxPositionDeviation,
                                                cert.maxPositionDeviation);
            out.maxVelocityDeviation = std::max(out.maxVelocityDeviation,
                                                cert.maxVelocityDeviation);
        }
    }
    for (std::size_t c = 0; c < channels.size(); ++c) {
        doc.certification[c].knotCount = agg[c].knotCount;
        doc.certification[c].hitMinStep = agg[c].hitMinStep;
    }

    if (compileStats)
        *compileStats = std::move(agg);
    return doc;
}

} // namespace GCodeExport
