/**
 * @file BasicTOPPRA.hpp
 * @brief Exact 2nd-order TOPP-RA velocity profiler (bang-bang acceleration).
 *
 * @details
 * This profiler implements the exact scalar second-order time-optimal
 * path parameterization: backward controllable-interval propagation +
 * greedy forward extraction over a grid anchored at the *certified*
 * envelope critical points (ExactEnvelope candidates and authority
 * probes), with every per-node linear constraint program solved in
 * closed form by vertex enumeration. See ScalarTOPP.hpp for the core
 * solver and docs/motion/SnapspaceRewriteEvaluation.md for the
 * architectural context.
 *
 * Properties of the produced profile:
 *
 *  - exact-to-grid time-optimal: bang-bang acceleration, constraint-
 *    active at binding stamps/caps — no over-braking;
 *  - consumes ALL adapter constraint inputs: feed rate, per-segment
 *    velocity limits, corner-velocity stamps, dwell points, centripetal
 *    and per-axis velocity limits, per-axis acceleration coupling
 *    |T_i·u + κ_i·x| ≤ amax_i;
 *  - output is independent of the numSamples discretization knob (the
 *    knob only controls points() materialization density);
 *  - acceleration is discontinuous at switching points — this is the
 *    honest 2nd-order model (no jerk limit). For jerk-constrained
 *    profiling use the jerk-limited profilers.
 *
 * Exactness scope: constraints are enforced at grid nodes (exact-to-grid,
 * the standard TOPP-RA semantics). Grid positions are the certified
 * envelope extrema and term crossings — no constraint feature is ever
 * missed — plus dwell positions, endpoints, and uniform refinement of
 * intervals wider than maxGridInterval().
 *
 * @see VelocityProfiler.hpp for the abstract interface.
 * @see ScalarTOPP.hpp for the geometry-free core solver.
 * @see ExactEnvelope.hpp for the certified envelope analysis.
 */

#pragma once

#include "VelocityProfile.hpp"
#include "VelocityProfiler.hpp"
#include "PathAdapter.hpp"
#include "ScalarTOPP.hpp"
#include "analytical/ExactEnvelope.hpp"
#include "analytical/CouplingEnclosure.hpp"
#include <chrono>
#include <cstdio>
#include <vector>
#include <array>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>

namespace MotionPlanner {

/**
 * @brief VelocityProfile backed by an exact bang-bang segment structure.
 *
 * Queries are closed-form on the exact representation; `points()` is a
 * materialized uniform sampling for legacy consumers (diagnostic — the
 * exact representation is the segments).
 */
class ExactScalarVelocityProfile : public SampledVelocityProfile {
public:
    ExactScalarVelocityProfile(scalar_topp::ExactProfile profile,
                               size_t numSamples)
        : prof_(std::move(profile)) {
        materialize(numSamples);
    }

    double velocityAt(double arcLength) const override {
        return prof_.velocityAt(clampS(arcLength));
    }

    double accelerationAt(double arcLength) const override {
        return prof_.accelAt(clampS(arcLength));
    }

    double jerkAt(double arcLength) const override {
        (void)arcLength;
        return 0.0;  // 2nd-order profile: jerk not modeled.
    }

    double timeAt(double arcLength) const override { return timeAtLeft(arcLength); }

    double timeAtLeft(double arcLength) const override {
        const double s = clampS(arcLength);
        return prof_.motionTimeAt(s) + prof_.dwellBefore(s);
    }

    double timeAtRight(double arcLength) const override {
        const double s = clampS(arcLength);
        return prof_.motionTimeAt(s) + prof_.dwellAtOrBefore(s);
    }

    bool hasSideAwareTimeAt(double arcLength) const override {
        const double s = clampS(arcLength);
        for (const auto& d : prof_.dwells())
            if (std::abs(d.s - s) <= 1e-9) return true;
        return false;
    }

    double arcLengthAt(double time) const override {
        const double tTotal = totalTime();
        const double t = std::clamp(time, 0.0, tTotal);
        // Walk dwell pauses: if t falls inside a pause the position is
        // the dwell position; otherwise subtract preceding pauses and
        // invert the motion time map.
        double tMotion = t;
        for (const auto& d : prof_.dwells()) {
            const double tStart = prof_.motionTimeAt(d.s) +
                prof_.dwellBefore(d.s);
            const double tEnd = tStart + d.duration;
            if (t >= tStart - 1e-12 && t < tEnd) {
                return d.s;
            }
            if (t >= tEnd) tMotion -= d.duration;
        }
        return prof_.arcLengthAtMotionTime(std::max(0.0, tMotion));
    }

    double totalTime() const override {
        double dwell = 0.0;
        for (const auto& d : prof_.dwells()) dwell += d.duration;
        return prof_.motionTotalTime() + dwell;
    }

    double totalLength() const override { return prof_.totalLength(); }

    const std::vector<VelocityProfilePoint>& points() const override {
        return points_;
    }

    /// Access the exact segment representation.
    const scalar_topp::ExactProfile& exact() const { return prof_; }

private:
    double clampS(double s) const {
        return std::clamp(s, 0.0, prof_.totalLength());
    }

    void materialize(size_t numSamples) {
        const double L = prof_.totalLength();
        if (L <= 0.0 || numSamples < 2) return;
        points_.reserve(numSamples);
        for (size_t i = 0; i < numSamples; ++i) {
            const double s = L * static_cast<double>(i) /
                             static_cast<double>(numSamples - 1);
            VelocityProfilePoint pt;
            pt.arcLength = s;
            pt.velocity = velocityAt(s);
            pt.acceleration = accelerationAt(s);
            pt.time = timeAtLeft(s);
            points_.push_back(pt);
        }
    }

    scalar_topp::ExactProfile prof_;
    std::vector<VelocityProfilePoint> points_;
};

/**
 * @brief Exact 2nd-order TOPP-RA velocity profiler.
 *
 * See the file-level documentation for the construction. The public
 * interface is unchanged from the legacy grid-integration profiler.
 */
template<size_t Dim, typename T = double>
class BasicTOPPRA : public VelocityProfiler<Dim, T> {
public:
    using Path = PathAdapter<Dim, T>;
    using Limits = KinematicLimits<Dim, T>;

    explicit BasicTOPPRA(Limits limits = {})
        : limits_(std::move(limits)) {}

    std::unique_ptr<VelocityProfile> computeProfile(const Path& path,
                           T feedRate,
                           T startVelocity = T(0),
                           T endVelocity = T(0),
                           size_t numSamples = 100,
                           T startAcceleration = T(0),
                           T startJerk = T(0)) override {
        (void)startJerk;  // 2nd-order profiler: unbounded jerk by design.
        (void)startAcceleration;  // interface compatibility only.

        if (path.numSegments() == 0 || numSamples < 2 ||
            feedRate <= T(0) || limits_.path.maxPathAcceleration <= T(0) ||
            limits_.path.maxCentripetalAcceleration < T(0)) {
            return std::make_unique<SampledVelocityProfile>();
        }
        const double L = static_cast<double>(path.totalLength());
        if (!(L > 0.0)) return std::make_unique<SampledVelocityProfile>();

        const bool dbgTiming = std::getenv("TOPPRA_TIMING") != nullptr;
        const auto tstart = std::chrono::steady_clock::now();
        const auto lap = [&](const char* what) {
            if (dbgTiming)
                std::fprintf(stderr, "[topra-time] %-24s %.2fs\n", what,
                    std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - tstart).count());
        };

        // ---- 1. Certified envelope analysis: grid positions. --------
        const auto envRes =
            analytical::ExactEnvelope<Dim, T>().analyze(
                path, limits_, feedRate, 0.0, L);
        lap("envelope");

        const double epsS = 1e-9 * L + 1e-12;
        std::vector<double> pos;
        pos.reserve(envRes.candidates.size() +
                    envRes.authorityProbes.size() +
                    path.dwellPoints().size() + 2);
        pos.push_back(0.0);
        pos.push_back(L);
        for (const auto& c : envRes.candidates) pos.push_back(c.s);
        for (double s : envRes.authorityProbes) pos.push_back(s);
        for (const auto& [s, dur] : path.dwellPoints())
            if (s > epsS && s < L - epsS) pos.push_back(s);
        std::sort(pos.begin(), pos.end());

        // Junction arc positions (exact piece boundaries): needed both
        // for stamps AND as grid positions — enclosure intervals must
        // never straddle a piece boundary.
        std::vector<double> junctionS;
        {
            double acc = 0.0;
            const auto& segs = path.segments();
            for (size_t i = 0; i + 1 < segs.size(); ++i) {
                acc += static_cast<double>(segs[i].arcLength);
                junctionS.push_back(acc);
            }
        }
        pos.insert(pos.end(), junctionS.begin(), junctionS.end());

        // Dedupe positions (prefer exact ordering; merge within epsS).
        std::vector<double> grid;
        grid.reserve(pos.size());
        for (double s : pos) {
            if (s < -epsS || s > L + epsS) continue;
            const double sc = std::clamp(s, 0.0, L);
            if (!grid.empty() && sc - grid.back() < epsS) continue;
            grid.push_back(sc);
        }
        if (grid.size() < 2 || grid.front() > epsS ||
            grid.back() < L - epsS) {
            return std::make_unique<SampledVelocityProfile>();
        }
        grid.front() = 0.0;
        grid.back() = L;

        // Adaptive refinement of wide intervals. The per-interval
        // coupling constraints are certified by Bernstein enclosure, so
        // refinement is NOT a correctness requirement — it only reduces
        // conservatism where coefficients actually vary across an
        // interval. On straight pieces the coefficients are exactly
        // constant: refinement there is pure cost, and at production
        // scale (multi-kilometer toolpaths) uniform refinement would
        // multiply the node count beyond reach. Criterion: refine only
        // intervals whose piece carries significant curvature.
        {
            const auto& innerRef = path.inner();
            std::vector<double> refined;
            refined.reserve(grid.size());
            for (size_t i = 0; i + 1 < grid.size(); ++i) {
                refined.push_back(grid[i]);
                const double w = grid[i + 1] - grid[i];
                if (w <= maxGridInterval_) continue;
                // Curvature probe at the interval midpoint: lines are
                // exactly zero, curves trigger refinement.
                double kappa = 0.0;
                if (innerRef.numPieces() > 0) {
                    const double mid = 0.5 * (grid[i] + grid[i + 1]);
                    kappa = innerRef.evaluate(
                        std::clamp(mid, 0.0, L), 2).curvature.norm();
                }
                if (kappa < 1e-9) continue;  // straight — coefficients constant
                const int nSub = static_cast<int>(
                    std::ceil(w / maxGridInterval_));
                for (int k = 1; k < nSub; ++k)
                    refined.push_back(grid[i] + w * k / nSub);
            }
            refined.push_back(grid.back());
            grid = std::move(refined);
        }

        if (dbgTiming)
            std::fprintf(stderr, "[topra-time] grid nodes = %zu\n", grid.size());
        lap("grid");
        // ---- 2. Envelope/geometry evaluation per node. --------------
        const auto& inner = path.inner();
        const double capGlobal = std::min(
            static_cast<double>(feedRate),
            static_cast<double>(limits_.path.maxPathVelocity));
        const double aCent =
            static_cast<double>(limits_.path.maxCentripetalAcceleration);
        const auto& corners = path.cornerVelocities();
        const auto& segsInfo = path.segments();
        const auto& dwells = path.dwellPoints();

        // Junction lookup: position → corner stamp.
        const auto stampAt = [&](double s) -> double {
            // Find nearest junction within epsS.
            auto it = std::lower_bound(junctionS.begin(), junctionS.end(),
                                       s - epsS);
            if (it != junctionS.end() && std::abs(*it - s) <= epsS) {
                const size_t j =
                    static_cast<size_t>(it - junctionS.begin()) + 1;
                if (j < corners.size()) return corners[j];
            }
            return std::numeric_limits<double>::infinity();
        };

        // Cumulative piece start positions (piece = adapter segment).
        std::vector<double> pieceStart;
        {
            double acc = 0.0;
            for (const auto& sg : path.segments()) {
                pieceStart.push_back(acc);
                acc += static_cast<double>(sg.arcLength);
            }
        }
        const auto pieceStartAt = [&](size_t pi) {
            return pi < pieceStart.size() ? pieceStart[pi] : 0.0;
        };

        // Certified coupling enclosures per interval, cached per piece.
        // PieceCouplingEnclosure construction (Bernstein forms) is
        // per-piece; intervals never straddle pieces because junction
        // positions are grid nodes.
        std::vector<std::optional<analytical::PieceCouplingEnclosure>> encCache(
            inner.numPieces());
        const auto enclosureAt = [&](double s0, double s1) {
            const double mid = 0.5 * (s0 + s1);
            const auto loc = inner.locate(std::clamp(mid, 0.0, L));
            const size_t pi = loc.piece;
            if (!encCache[pi])
                encCache[pi].emplace(inner.piece(pi));
            bool exact = true;
            const double local0 =
                std::clamp(s0 - pieceStartAt(pi), 0.0, inner.piece(pi).length());
            const double local1 =
                std::clamp(s1 - pieceStartAt(pi), 0.0, inner.piece(pi).length());
            auto r = encCache[pi]->enclose(local0, local1, exact);
            (void)exact;
            return r;
        };

        const auto buildNodes = [&](const std::vector<double>& positions) {
        std::vector<scalar_topp::Node> nodes(positions.size());
        for (size_t i = 0; i < positions.size(); ++i) {
            const double s = positions[i];
            auto& node = nodes[i];
            node.s = s;

            // Continuous envelope terms at s (cap global, centripetal,
            // axis velocity) — these vary smoothly, no discontinuities.
            double envCont = capGlobal;
            // One-sided interior feed caps: at a feed-step node the
            // step is exactly AT the point — the interior ceiling left
            // and right of it differs. The point constraint is the
            // tighter of both (velocity is continuous, so the left
            // piece's cap binds up to and including the breakpoint).
            double capL = std::numeric_limits<double>::infinity();
            double capR = std::numeric_limits<double>::infinity();
            if (path.hasPerSegmentVelocityLimits()) {
                const auto& caps = path.segmentMaxVelocities();
                const auto capAtSide = [&](double sq) {
                    const size_t idx = path.segmentIndexAtArcLength(
                        static_cast<T>(std::clamp(sq, 0.0, L)));
                    return idx < caps.size()
                        ? static_cast<double>(caps[idx])
                        : std::numeric_limits<double>::infinity();
                };
                capL = capAtSide(s - epsS);
                capR = capAtSide(s + epsS);
            }

            tether::motion::ArcDerivatives derivs;
            bool haveDerivs = false;
            if (inner.numPieces() > 0) {
                derivs = inner.evaluate(s, 2);
                haveDerivs = true;
                const double kappa = derivs.curvature.norm();
                if (kappa > 1e-12 && aCent > 0.0)
                    envCont = std::min(envCont, std::sqrt(aCent / kappa));
                for (size_t d = 0; d < Dim && d < derivs.tangent.dim();
                     ++d) {
                    const double ti = std::abs(derivs.tangent[
                        static_cast<int>(d)]);
                    if (ti > 1e-12) {
                        envCont = std::min(envCont,
                            static_cast<double>(
                                limits_.axis.maxVelocity[
                                    static_cast<int>(d)]) / ti);
                    }
                }
            }
            // Interior one-sided ceilings (velocity space): continuous
            // terms plus the one-sided feed cap. These are ALWAYS the
            // continuous envelope — never the point constraint. Stamps,
            // dwells and rest endpoints constrain the velocity AT the
            // node only; the interior ceiling line that the insertion
            // detection interpolates must not collapse toward them, or
            // no switch position near a hard node ever validates.
            {
                const double contL = std::min(envCont, capL);
                const double contR = std::min(envCont, capR);
                node.xMaxL = contL * contL;
                node.xMaxR = contR * contR;
            }

            // Point constraint: tighter of both sides plus stamps.
            double env = std::min({envCont, capL, capR});
            // Corner stamps are point constraints — exact at junctions.
            env = std::min(env, stampAt(s));

            node.xMax = env * env;

            // Dwell: hard zero-velocity node.
            for (const auto& [sd, dur] : dwells) {
                (void)dur;
                if (std::abs(sd - s) <= epsS) {
                    node.xMax = 0.0;
                    break;
                }
            }

            // Acceleration constraints.
            const double amax =
                static_cast<double>(limits_.path.maxPathAcceleration);
            node.constraints.push_back({1.0, 0.0, -amax});
            node.constraints.push_back({-1.0, 0.0, -amax});

            // Per-axis coupling with certified INTERVAL enclosures:
            // for s in [s_i, s_{i+1}], x(s) = x_i + 2uσ, σ ∈ [0, ds],
            //   g(s) = u·(T(s) + 2σκ(s)) + x_i·κ(s).
            // With T ∈ [tlo,thi], κ ∈ [klo,khi] (certified), the exact
            // robust counterpart over the coefficient box is the corner
            // set (x ≥ 0 always, so b-extremes are one-sided):
            //   u·Alo + x·khi ≤ amax,  u·Ahi + x·khi ≤ amax
            //   −u·Alo − x·klo ≤ amax, −u·Ahi − x·klo ≤ amax
            // with Alo = tlo + min(0, 2·ds·klo),
            //      Ahi = thi + max(0, 2·ds·khi).
            if (haveDerivs && i + 1 < positions.size()) {
                const double ds = positions[i + 1] - s;
                const auto enc = enclosureAt(s, positions[i + 1]);
                for (size_t d = 0; d < Dim && d < enc.size(); ++d) {
                    const double ad = static_cast<double>(
                        limits_.axis.maxAcceleration[static_cast<int>(d)]);
                    if (!(ad > 0.0) || !std::isfinite(ad)) continue;
                    const auto& r = enc[d];
                    if (!std::isfinite(r.klo) || !std::isfinite(r.khi))
                        continue;  // degenerate — coupling inoperative
                    const double aLo =
                        r.tlo + std::min(0.0, 2.0 * ds * r.klo);
                    const double aHi =
                        r.thi + std::max(0.0, 2.0 * ds * r.khi);
                    node.constraints.push_back({aLo, r.khi, -ad});
                    node.constraints.push_back({aHi, r.khi, -ad});
                    node.constraints.push_back({-aLo, -r.klo, -ad});
                    node.constraints.push_back({-aHi, -r.klo, -ad});
                }
            } else if (haveDerivs) {
                // Terminal node: no outgoing interval — pointwise.
                for (size_t d = 0; d < Dim && d < derivs.tangent.dim();
                     ++d) {
                    const double Td = derivs.tangent[static_cast<int>(d)];
                    const double Kd = derivs.curvature[static_cast<int>(d)];
                    const double ad = static_cast<double>(
                        limits_.axis.maxAcceleration[static_cast<int>(d)]);
                    if (!(ad > 0.0) || !std::isfinite(ad)) continue;
                    node.constraints.push_back({Td, Kd, -ad});
                    node.constraints.push_back({-Td, -Kd, -ad});
                }
            }
        }
            return nodes;
        };

        // ---- 3. Solve backward/forward with switch-point insertion. --
        double xStart = static_cast<double>(startVelocity);
        double xEnd = static_cast<double>(endVelocity);
        xStart *= xStart;
        xEnd *= xEnd;

        // Iterative switch-point insertion: the forward pass reports
        // exact interior positions where the continuous-optimal control
        // switches (closed-form line intersections — see ScalarTOPP).
        // Inserting them as nodes makes the solution continuous-exact
        // for piecewise-constant limit structure; iteration converges
        // when no clamped intervals remain.
        const auto solveLenient = [&](const std::vector<scalar_topp::Node>& nodes) {
            double xs = xStart, xe = xEnd;
            if (std::isfinite(nodes.front().xMax))
                xs = std::min(xs, nodes.front().xMax);
            if (std::isfinite(nodes.back().xMax))
                xe = std::min(xe, nodes.back().xMax);
            auto result = scalar_topp::solve(nodes, xs, xe);
            if (!result.feasible && xs > 0.0) {
                // Start state outside the controllable tube: clamp into
                // the tube (documented lenient semantics), re-solve.
                auto probe = scalar_topp::solve(nodes, 0.0, xe);
                if (probe.feasible && !probe.controllableHi.empty()) {
                    const double clamped =
                        std::min(xs, probe.controllableHi[0]);
                    if (clamped > 0.0)
                        result = scalar_topp::solve(nodes, clamped, xe);
                }
            }
            return result;
        };

        scalar_topp::Result result;
        {
            // Insertion iteration. Positions computed against the exact
            // node tube are exact for piecewise-constant constraint
            // structure; for varying coefficients (curved pieces) they
            // are refined iteratively. Empirically the entire attainable
            // time gain materializes in the first pass — later iterations
            // chase floating-point noise: positions re-fire near
            // existing nodes because clamped-interval detection cannot
            // distinguish a true switch from quantization residue. Since
            // positional error costs time only to second order, the
            // physically meaningful convergence criterion is the total
            // time improvement, not positional stagnation.
            // Budget: sparse grids need several genuine fixed-point
            // rounds (an accel→ceiling switch must exist before the
            // cruise→brake switch behind it becomes detectable); dense
            // grids terminate on the time criterion long before this.
            constexpr int kMaxInsertionIters = 8;
            // Positions closer than this to an existing node are
            // duplicates. The scale is physical: a micron of switch
            // position error costs time only to second order (below
            // nanoseconds at print speeds), while the floating-point
            // noise floor of the crossing computation — cancellation
            // against x-magnitudes up to v² ~ 1e4–1e5 — re-fires
            // positions well under it.
            const double minSep = std::max(1e-11 * L, 1e-3) + 1e-13;
            double prevTotalTime = std::numeric_limits<double>::infinity();
            auto totalTimeOf = [](const scalar_topp::Result& r) {
                double tSum = 0.0;
                for (const auto& sg : r.segments) {
                    const double v0 = std::sqrt(std::max(sg.x0, 0.0));
                    const double v1 = std::sqrt(std::max(sg.x1, 0.0));
                    if (v0 + v1 > 1e-12)
                        tSum += 2.0 * (sg.s1 - sg.s0) / (v0 + v1);
                }
                return tSum;
            };
            for (int iter = 0;; ++iter) {
                auto nodes = buildNodes(grid);
                lap("  buildNodes");
                result = solveLenient(nodes);
                lap("  solve");
                const double totalTime = totalTimeOf(result);
                if (dbgTiming)
                    std::fprintf(stderr,
                        "[topra-time] iter %d: insertions=%zu T=%.6f\n",
                        iter, result.insertions.size(), totalTime);
                // Physically meaningful convergence: sub-millisecond
                // print-time gains are noise — positional error costs
                // time only to second order. Exact cases terminate on
                // empty insertions before this ever engages.
                const double improvement = prevTotalTime - totalTime;
                // Noise-floor scaling: positional noise grows with the
                // x-magnitudes and node count, so the stopping
                // improvement scales with total time; the absolute
                // floor keeps small cases strict.
                const double timeTol = std::max(1e-6 * totalTime, 1e-3);
                const bool converged =
                    iter > 0 && improvement >= 0.0 && improvement < timeTol;
                if (!result.feasible || result.insertions.empty() ||
                    converged || iter >= kMaxInsertionIters)
                    break;
                prevTotalTime = totalTime;
                // Merge insertion positions into the grid.
                std::vector<double> merged;
                merged.reserve(grid.size() + result.insertions.size());
                size_t gi = 0;
                for (double sIns : result.insertions) {
                    while (gi < grid.size() && grid[gi] < sIns - minSep) {
                        merged.push_back(grid[gi]);
                        ++gi;
                    }
                    if (gi < grid.size() &&
                        std::abs(grid[gi] - sIns) < minSep)
                        continue;  // already have a node here
                    if (!merged.empty() &&
                        sIns - merged.back() < minSep)
                        continue;
                    merged.push_back(sIns);
                }
                while (gi < grid.size()) merged.push_back(grid[gi++]);
                if (merged.size() == grid.size()) break;  // no progress
                grid = std::move(merged);
            }
        }
        if (!result.feasible || result.segments.empty()) {
            return std::make_unique<SampledVelocityProfile>();
        }

        // ---- 4. Wrap exact representation + dwell pauses. ------------
        std::vector<scalar_topp::ExactProfile::Dwell> pauses;
        for (const auto& [sd, dur] : dwells)
            if (dur > 0.0) pauses.push_back({sd, dur});
        return std::make_unique<ExactScalarVelocityProfile>(
            scalar_topp::ExactProfile(std::move(result.segments),
                                      std::move(pauses)),
            numSamples);
    }

    Limits& limits() { return limits_; }
    Limits limits() const override { return limits_; }

    ProfilerType type() const override { return ProfilerType::ToppraBasic; }
    const char* name() const override {
        return "BasicTOPPRA (exact 2nd-order TOPP-RA)";
    }
    ProfileDerivativeOrder derivativeOrder() const override {
        return ProfileDerivativeOrder::Acceleration;
    }

    /// Maximum grid interval width for uniform refinement [units].
    /// Envelope-critical positions are always exact regardless; this only
    /// controls coupling-coefficient accuracy on long quiet stretches.
    void setMaxGridInterval(double w) { maxGridInterval_ = w; }
    double maxGridInterval() const { return maxGridInterval_; }

private:
    Limits limits_;
    double maxGridInterval_ = 1.0;
};

// ============================================================================
// Type Aliases
// ============================================================================

using BasicTOPPRA2D = BasicTOPPRA<2, double>;
using BasicTOPPRA3D = BasicTOPPRA<3, double>;

}  // namespace MotionPlanner
