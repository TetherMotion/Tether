/**
 * @file MotionExecutor.hpp
 * @brief Kernel-driven streaming motion executor.
 *
 * @details
 * MotionExecutor is the Tether-side counterpart of a klippy-style
 * move queue: it accepts a stream of absolute-position move commands,
 * buffers them into planning windows, runs each window through the
 * motion_planner kernel (MotionPlanBuilder + VelocityProfiler), and
 * hands the finished MotionPlan to an IPlanSink in executor-timeline
 * order.
 *
 * Design notes:
 *
 * - The executor owns *planning time*, not wall time. Every emitted
 *   plan carries an absolute `startTimeSec` on the executor timeline;
 *   the sink decides how to realize it (queue_step scheduling, native
 *   axis setpoints, logging, ...).
 *
 * - flush() emits a final rest-to-rest window. flushRolling() is the
 *   continuous-path streaming operation: it profiles the currently known
 *   lookahead to rest, emits only a dynamically quiet prefix whose final
 *   velocity/acceleration/jerk match the retained tail boundary, and
 *   reoptimizes the unemitted tail when more input arrives. Rolling cuts
 *   therefore avoid the historical rest-to-rest velocity break at
 *   buffered-window boundaries without committing motion that might need
 *   to be reoptimized.
 *
 * - Feed rates are carried per move in mm/min (klippy convention);
 *   the planner consumes mm/s internally via the segment converter.
 *   speedOverride scales every subsequently planned window (M220-style
 *   runtime factor).
 *
 * - setPosition() rebases the logical position (post-homing / G92) —
 *   pending moves are flushed first, matching upstream
 *   toolhead.set_position semantics.
 *
 * - Runtime kinematic-limit changes (setKinematicLimits) affect only
 *   subsequently planned windows — the M204 / SET_VELOCITY_LIMIT
 *   analogue.
 */
#pragma once

#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/MotionSegment.hpp"
#include "tether/motion_planner/VelocityProfiler.hpp"
#include "tether/motion_planner/geometry/NurbsCurve.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <optional>
#include <utility>
#include <vector>

namespace tether::motion::executor {

// ---------------------------------------------------------------------------
// Configuration and command types
// ---------------------------------------------------------------------------

/// Per-axis executor metadata (informational for sinks).
template<typename T = double>
struct ExecutorAxisInfo {
    /// Human-readable axis name ("X", "Y", "Z", "E", ...).
    std::string name;
    /// Steps per mm for stepper output (> 0 marks a stepper axis).
    double stepsPerMm = 0.0;
    /// Direction invert flag for stepper output.
    bool invertDirection = false;
};

/**
 * @brief One queued move: absolute target positions in executor units
 *        (mm) plus an optional feed rate.
 *
 * feedMmPerMin <= 0 keeps the modal feed rate (last explicitly set
 * value, or defaultFeedMmPerMin before the first explicit feed).
 */
template<size_t Dim, typename T = double>
struct MoveCommand {
    /// Absolute target position per axis.
    MotionPlanner::Vec<Dim, T> target{};
    /// Feed rate in mm/min; <= 0 selects the modal feed rate.
    double feedMmPerMin = 0.0;
    /// Role hint (print vs rapid) — currently informational; sinks may
    /// use it for step-gen classification (e.g. extrude-only limits).
    bool isPrintMove = true;
};

/// MotionExecutor configuration.
template<size_t Dim, typename T = double>
struct MotionExecutorConfig {
    /// Kinematic limits handed to every MotionPlanBuilder.
    MotionPlanner::KinematicLimits<Dim, T> limits{};
    /// Velocity profiler selection (default: ParetoTimeEnergy).
    MotionPlanner::ProfilerType profiler =
        MotionPlanner::ProfilerType::ParetoTimeEnergy;
    /// MotionPlan configuration (blend tolerance, sample interval, ...).
    MotionPlanner::MotionPlanConfig<T> plan{};
    /// Plan a window once this many moves are buffered.
    /// 0 disables the count trigger (flush() still works).
    size_t maxMovesPerWindow = 64;
    /// Plan a window once the buffered path length reaches this many mm.
    /// 0 disables the length trigger.
    double maxWindowPathLengthMm = 0.0;
    /// Modal feed rate before any explicit feed (mm/min).
    double defaultFeedMmPerMin = 1500.0;
    /// Global speed factor applied to subsequently planned windows.
    double speedOverride = 1.0;
    /// Per-axis metadata (names / steps-per-mm) for sinks.
    std::array<ExecutorAxisInfo<T>, Dim> axes{};
    /// Runtime machine axis count. The template dimension is the capacity
    /// ceiling; machines with fewer axes set this to their axis count so
    /// geometry embedding and runtime-dimensioned constraint evaluation
    /// scale with the machine rather than the ceiling. Defaults to Dim
    /// (status quo: machine dimension equals template dimension).
    size_t machineDim = Dim;
};

// ---------------------------------------------------------------------------
// Plan sink interface
// ---------------------------------------------------------------------------

/**
 * @brief Receives planned motion windows in executor-timeline order.
 *
 * Implementations realize the plan: discretize to step commands,
 * stream axis setpoints, record for analysis, ...
 */
template<size_t Dim, typename T = double>
class IPlanSink {
public:
    virtual ~IPlanSink() = default;

    /**
     * @brief A planned window is ready for realization.
     *
     * The window covers executor time
     * [startTimeSec, startTimeSec + plan.totalDuration()). Windows
     * arrive strictly in order; the sink owns the plan afterwards.
     */
    virtual void onPlan(MotionPlanner::MotionPlan<Dim, T> plan,
                        double startTimeSec) = 0;

    /**
     * @brief Notification of a scheduled dwell gap (optional).
     *
     * The gap occupies [gapStartSec, gapStartSec + durationSec) on the
     * executor timeline. Motion resumes with the next onPlan() whose
     * startTimeSec reflects the gap.
     */
    virtual void onDwell(double durationSec, double gapStartSec) {}
};

// ---------------------------------------------------------------------------
// MotionExecutor
// ---------------------------------------------------------------------------

/**
 * @brief Streaming executor: moves in → planned windows out.
 *
 * @tparam Dim Plan dimensionality (e.g. 4 for X/Y/Z/E).
 * @tparam T   Numeric type (usually double).
 */
template<size_t Dim, typename T = double>
class MotionExecutor {
public:
    using Vec = MotionPlanner::Vec<Dim, T>;
    using Plan = MotionPlanner::MotionPlan<Dim, T>;
    using Limits = MotionPlanner::KinematicLimits<Dim, T>;
    using Config = MotionExecutorConfig<Dim, T>;

    /**
     * @brief Construct the executor.
     * @param sink  Plan sink receiving windows (must outlive the executor).
     * @param cfg   Executor configuration.
     */
    MotionExecutor(IPlanSink<Dim, T>& sink, Config cfg = {})
        : sink_(sink), cfg_(std::move(cfg))
    {
        commandedPos_ = Vec{};
        planPos_ = commandedPos_;
        chainPos_ = commandedPos_;
        feedMmPerMin_ = cfg_.defaultFeedMmPerMin;
        limits_ = cfg_.limits;
    }

    MotionExecutor(const MotionExecutor&) = delete;
    MotionExecutor& operator=(const MotionExecutor&) = delete;
    MotionExecutor(MotionExecutor&&) = delete;
    MotionExecutor& operator=(MotionExecutor&&) = delete;

    // ------------------------------------------------------------------
    // Move API
    // ------------------------------------------------------------------

    /**
     * @brief Queue a move to an absolute target position.
     * @param target         Absolute target position per axis (executor
     *                       units = mm).
     * @param feedMmPerMin   Feed rate in mm/min; <= 0 keeps the modal
     *                       feed rate.
     * @param isPrintMove    Role hint forwarded to the sink metadata.
     */
    void move(const Vec& target, double feedMmPerMin = 0.0,
              bool isPrintMove = true)
    {
        if (feedMmPerMin > 0.0)
            feedMmPerMin_ = feedMmPerMin;

        // Upstream drops zero-length moves (toolhead.move moveD == 0).
        T maxDelta = T(0);
        for (size_t i = 0; i < Dim; ++i) {
            maxDelta = std::max(maxDelta,
                                std::abs(target[i] - commandedPos_[i]));
        }
        if (maxDelta <= T(1e-12))
            return;

        PendingMove pm;
        pm.target = target;
        pm.feedMmPerMin = feedMmPerMin_;
        pm.isPrintMove = isPrintMove;

        // Window trigger bookkeeping: path length chains through the
        // pending moves (planPos_ is the window's geometric start).
        T segLenSq = T(0);
        for (size_t i = 0; i < Dim; ++i) {
            const T d = target[i] - chainPos_[i];
            segLenSq += d * d;
        }
        pm.lengthMm = std::sqrt(segLenSq);
        pendingPathLengthMm_ += pm.lengthMm;
        pending_.push_back(std::move(pm));
        chainPos_ = target;
        commandedPos_ = target;

        if (windowFull())
            flush();
    }

    /**
     * @brief Queue a move from a MoveCommand.
     */
    void move(const MoveCommand<Dim, T>& cmd)
    {
        move(cmd.target, cmd.feedMmPerMin, cmd.isPrintMove);
    }

    /**
     * @brief Queue a native circular/helical arc move.
     *
     * Unlike move(), equal start/end planar coordinates are meaningful:
     * they command a full circle. Non-plane axes (including extrusion)
     * interpolate linearly with arc travel in the planner's arc segment
     * representation.
     *
     * @param target       Absolute target position per axis.
     * @param center       Absolute arc-center position; only the two
     *                     plane coordinates are geometrically relevant.
     * @param plane        Plane of the circular interpolation.
     * @param clockwise    true for CW (G2), false for CCW (G3).
     * @param feedMmPerMin Feed rate in mm/min; <= 0 keeps modal feed.
     */
    void moveArc(const Vec& target, const Vec& center,
                 MotionPlanner::ArcPlane plane, bool clockwise,
                 double feedMmPerMin = 0.0, bool isPrintMove = true)
    {
        if (feedMmPerMin > 0.0)
            feedMmPerMin_ = feedMmPerMin;

        const auto [i1, i2] = arcPlaneAxes(plane);
        const double dx = static_cast<double>(chainPos_[i1] - center[i1]);
        const double dy = static_cast<double>(chainPos_[i2] - center[i2]);
        const double radius = std::hypot(dx, dy);
        if (radius <= 1e-12)
            throw std::invalid_argument(
                "MotionExecutor::moveArc: zero arc radius");

        PendingMove pm;
        pm.target = target;
        pm.feedMmPerMin = feedMmPerMin_;
        pm.isPrintMove = isPrintMove;
        pm.isArc = true;
        pm.arcCenter = center;
        pm.arcPlane = plane;
        pm.arcClockwise = clockwise;
        pm.lengthMm =
            estimateArcLength(chainPos_, target, center, plane,
                              clockwise);
        pendingPathLengthMm_ += pm.lengthMm;
        pending_.push_back(std::move(pm));

        chainPos_ = target;
        commandedPos_ = target;

        if (windowFull())
            flush();
    }

    /**
     * @brief Queue an application-compiled NURBS curve in executor space.
     *
     * This is the native-curve counterpart of move()/moveArc() for
     * nonlinear transform compilers (bed mesh and similar). Control points
     * are absolute executor coordinates. The first point must continue the
     * current commanded position and the last point becomes the commanded
     * target. Multi-span curves are supported through the knot vector;
     * endpoint knots must be clamped. The curve is handed to the planner
     * as geometry — no application-side position override is involved.
     */
    void moveNurbs(const std::vector<Vec>& controlPoints,
                   std::vector<double> weights, std::vector<double> knots,
                   size_t degree, double feedMmPerMin = 0.0,
                   bool isPrintMove = true)
    {
        if constexpr (Dim > MotionPlanner::MAX_MOTION_AXES) {
            throw std::invalid_argument(
                "MotionExecutor::moveNurbs: executor dimension exceeds MotionSegment axes");
        }
        if (controlPoints.size() < 2)
            throw std::invalid_argument(
                "MotionExecutor::moveNurbs: need at least two control points");
        if (degree == 0)
            throw std::invalid_argument(
                "MotionExecutor::moveNurbs: degree must be positive");
        if (weights.empty())
            weights.assign(controlPoints.size(), 1.0);
        if (weights.size() != controlPoints.size())
            throw std::invalid_argument(
                "MotionExecutor::moveNurbs: weight/control-point count mismatch");
        if (knots.size() != controlPoints.size() + degree + 1)
            throw std::invalid_argument(
                "MotionExecutor::moveNurbs: invalid knot count");
        // The executor chains positions through the first/last control
        // points. Those are curve endpoints only for clamped knot vectors.
        for (size_t i = 0; i <= degree; ++i) {
            if (knots[i] != knots.front() ||
                knots[knots.size() - 1 - i] != knots.back())
                throw std::invalid_argument(
                    "MotionExecutor::moveNurbs: endpoint knots must be clamped");
        }

        if (feedMmPerMin > 0.0)
            feedMmPerMin_ = feedMmPerMin;

        T maxStartError = T(0);
        for (size_t i = 0; i < Dim; ++i)
            maxStartError = std::max(
                maxStartError,
                std::abs(controlPoints.front()[i] - chainPos_[i]));
        if (maxStartError > T(1e-8))
            throw std::invalid_argument(
                "MotionExecutor::moveNurbs: curve does not start at the chained position");

        PendingMove pm;
        pm.target = controlPoints.back();
        pm.feedMmPerMin = feedMmPerMin_;
        pm.isPrintMove = isPrintMove;
        pm.isNurbs = true;
        pm.nurbsControlPoints = controlPoints;
        pm.nurbsWeights = std::move(weights);
        pm.nurbsKnots = std::move(knots);
        pm.nurbsDegree = degree;

        // Exact curve length for rolling-tail/flush heuristics. The planner
        // recomputes all timing exactly; this is only executor bookkeeping.
        std::vector<tether::motion::RVec> cps;
        cps.reserve(controlPoints.size());
        for (const auto& cp : controlPoints) {
            tether::motion::RVec v = tether::motion::RVec::zero(Dim);
            for (size_t i = 0; i < Dim; ++i)
                v[i] = static_cast<double>(cp[i]);
            cps.push_back(v);
        }
        tether::motion::NurbsCurve measure(
            cps, pm.nurbsWeights, pm.nurbsKnots,
            static_cast<int>(degree));
        pm.lengthMm = measure.length();
        pendingPathLengthMm_ += pm.lengthMm;
        pending_.push_back(std::move(pm));

        chainPos_ = controlPoints.back();
        commandedPos_ = controlPoints.back();

        if (windowFull())
            flush();
    }

    /**
     * @brief Schedule a dwell gap.
     *
     * Pending moves are flushed first (matching upstream
     * toolhead.dwell, which flushes the lookahead queue), then the
     * executor timeline advances by @p seconds and the sink is notified
     * via onDwell().
     */
    void dwell(double seconds)
    {
        if (seconds <= 0.0)
            return;
        flush();
        const double gapStart = timeSec_;
        timeSec_ += seconds;
        sink_.onDwell(seconds, gapStart);
    }

    /**
     * @brief Rebase the logical position (post-homing / G92).
     *
     * Flushes pending motion first — upstream
     * toolhead.set_position flushes step generation before rebasing.
     */
    void setPosition(const Vec& pos)
    {
        flush();
        commandedPos_ = pos;
        planPos_ = pos;
        chainPos_ = pos;
        rollingStartVelocity_ = 0.0;
    }

    /**
     * @brief Plan and emit every buffered move, ending at rest.
     * @return Number of input moves consumed (normally all pending moves).
     */
    size_t flush()
    {
        const size_t count = planWindow(
            pending_.size(), static_cast<T>(rollingStartVelocity_), T(0));
        rollingStartVelocity_ = 0.0;
        return count;
    }

    /** Number of input moves a flushRolling() call would emit. Zero means
     * no pending motion. The count includes the all-motion fallback used
     * when insufficient lookahead exists for a safe nonzero-velocity cut.
     */
    size_t rollingFlushMoveCount() const
    {
        if (pending_.empty())
            return 0;
        const size_t prefix = rollingPrefixCount();
        return prefix == 0 ? pending_.size() : prefix;
    }

    /**
     * @brief Rolling buffered flush preserving scalar velocity across the
     * emitted/tail boundary when enough lookahead is available.
     *
     * The executor first profiles all currently buffered motion to rest,
     * samples the velocity at a move boundary ahead of a retained braking
     * tail, emits only the prefix with that boundary velocity, and carries
     * the velocity into the next rolling plan. The unemitted tail is
     * reoptimized when more input arrives; if input ends, the ordinary
     * flush() plans it to rest. This is the rolling-lookahead analogue of
     * upstream trapq flushing and avoids rest-to-rest velocity breaks at
     * buffered-window boundaries.
     *
     * Rolling cuts are currently supported only in ExactPath mode because
     * geometrically blended pieces span input-move boundaries. Blended
     * windows fall back to a final rest-to-rest flush rather than cutting
     * approximate geometry incorrectly.
     *
     * @return Number of input moves consumed by the emitted window.
     */
    size_t flushRolling()
    {
        if (pending_.empty())
            return 0;
        if (pending_.size() < 2)
            return flush();

        // Tail-retention heuristic in arc length: the cut must leave
        // enough geometry behind it that the retained tail alone can
        // brake the boundary velocity to rest — this is what makes the
        // cut safe even if no further input ever arrives. The exact
        // safety proof does not rely on the estimate's accuracy: the
        // boundary velocity is sampled from a plan that reaches rest
        // inside the retained tail.
        const double feedMmS =
            std::max(1e-9, feedMmPerMin_ * cfg_.speedOverride / 60.0);
        double vMax = feedMmS;
        if (limits_.path.maxPathVelocity > T(0) &&
            std::isfinite(static_cast<double>(limits_.path.maxPathVelocity)))
            vMax = std::min(
                vMax, static_cast<double>(limits_.path.maxPathVelocity));
        double aMax = std::numeric_limits<double>::infinity();
        const auto tightenPositive = [&aMax](double value) {
            if (value > 0.0 && std::isfinite(value))
                aMax = std::min(aMax, value);
        };
        tightenPositive(
            static_cast<double>(limits_.path.maxPathAcceleration));
        tightenPositive(
            static_cast<double>(limits_.maxSubspaceAcceleration));
        for (size_t axis = 0; axis < Dim; ++axis) {
            tightenPositive(
                static_cast<double>(limits_.axis.maxAcceleration[axis]));
        }
        if (!(vMax > 0.0) || !(aMax > 0.0) || !std::isfinite(aMax))
            return flush();

        // Degenerate-input guards: zero-length moves produce no curve
        // and silently shift the provenance index alignment, and
        // partially consumed arc/NURBS moves cannot be re-chained from
        // the cut position (the tail would re-chain them as straight
        // lines). Both are rare degenerate configurations for rolling
        // streaming — fall back to rest-to-rest rather than risk
        // geometric corruption.
        for (const auto& pm : pending_) {
            if (pm.isArc || pm.isNurbs)
                return flush();
            if (pm.lengthMm <= 1e-12)
                return flush();
        }

        // Profile all currently known motion to rest. The retained tail
        // makes this boundary velocity safe by construction.
        auto fullPlan = buildPlan(pending_.size(),
                                  static_cast<T>(rollingStartVelocity_),
                                  T(0));
        if (!fullPlan.profile())
            return flush();
        // Rest-to-rest fallback reusing the already-built full plan: it is
        // exactly the plan flush() would build (all pending moves, same
        // start state, rest end state), so emitting it directly saves a
        // complete re-solve whenever the scan declines to cut. This is
        // what bounds rolling-mode CPU near rest-to-rest cost in geometry
        // where rolling never engages.
        const auto emitFullPlanToRest = [&]() -> size_t {
            rollingStartVelocity_ = 0.0;
            return emitWindow(pending_.size(), std::move(fullPlan));
        };

        const auto& adapter = fullPlan.path();
        if (!adapter.hasInner())
            return flush(); // no usable geometry at all — degenerate
        const auto& pieces = adapter.inner().pieces();
        const auto& spans = adapter.pieceSegmentSpans();
        if (pieces.empty() || spans.size() != pieces.size())
            return emitFullPlanToRest();
        // Provenance sanity: spans must be nonnegative, nondecreasing,
        // and cover the input-move range — otherwise input-move
        // bookkeeping cannot be trusted (e.g. silently dropped
        // zero-length segments) and rolling must degenerate.
        for (size_t i = 0; i < spans.size(); ++i) {
            if (spans[i].first < 0 || spans[i].second < spans[i].first)
                return emitFullPlanToRest();
            if (i > 0 && spans[i].first < spans[i - 1].first)
                return emitFullPlanToRest();
        }

        // Collect candidate cut positions. Bookkeeping primitive:
        // lastCoveringPiece[j] = index of the last piece whose span
        // covers input move j — move j is fully consumed exactly when
        // that piece is fully emitted. A cut position is admissible
        // only if the first not-fully-emitted piece is single-span:
        // those pieces reconstruct exactly from chained input segments,
        // while blend pieces are synthesized geometry that a partially
        // consumed input stream cannot reproduce.
        const size_t numMoves = pending_.size();
        std::vector<int> lastCoveringPiece(numMoves, -1);
        for (size_t i = 0; i < spans.size(); ++i) {
            for (int j = spans[i].first;
                 j <= spans[i].second && j < static_cast<int>(numMoves);
                 ++j) {
                lastCoveringPiece[j] = static_cast<int>(i);
            }
        }
        struct CutCandidate {
            double s;          // arc length of the cut
            int consumedMoves; // leading input moves fully consumed
        };
        std::vector<CutCandidate> candidates;
        const auto consumedCount = [&](int fullyEmittedThrough) -> int {
            // Moves 0..n-1 fully consumed: largest n with
            // lastCoveringPiece[n-1] <= fullyEmittedThrough.
            int n = 0;
            while (n < static_cast<int>(numMoves) &&
                   lastCoveringPiece[n] >= 0 &&
                   lastCoveringPiece[n] <= fullyEmittedThrough) {
                ++n;
            }
            return n;
        };
        {
            double cum = 0.0;
            const size_t np = pieces.size();
            for (size_t i = 0; i + 1 < np; ++i) {
                const double len = pieces[i].length();
                const double sEnd = cum + len;
                const bool singleSpan =
                    spans[i].second == spans[i].first;
                // Interior (midpoint) candidate of single-span pieces:
                // steady-state velocity extrema live mid-piece in dense
                // cornering — piece ends are accelerating regions there.
                // The first not-fully-emitted piece is piece i itself
                // (single-span), so reconstruction is always safe.
                // Curvature-safety: the cut piece must be linear
                // (degree 1). Trimmed or whole high-degree pieces at
                // the prefix end empirically break emission — the
                // marginal end state in a high-curvature region sends
                // the solver into fallback cascades whose globally
                // conservative profiles creep at corner speed. Linear
                // pieces trim exactly and their zero-curvature end
                // state is trivially feasible.
                if (singleSpan && len > 1e-9 && pieces[i].degree() == 1) {
                    candidates.push_back(
                        {cum + 0.5 * len,
                         consumedCount(static_cast<int>(i) - 1)});
                }
                // Exact-end candidate: admissible when the successor
                // piece is single-span (end of a blend in blended mode,
                // any piece end in ExactPath) — then the first
                // not-fully-emitted piece reconstructs exactly.
                const bool successorSingleSpan =
                    spans[i + 1].second == spans[i + 1].first;
                // The exact-end cut makes piece i the LAST piece of the
                // prefix — same linearity requirement as the mid-piece
                // case (a blend piece at the prefix end is the canonical
                // degenerate configuration).
                if (successorSingleSpan && pieces[i].degree() == 1) {
                    candidates.push_back(
                        {sEnd, consumedCount(static_cast<int>(i))});
                }
                cum = sEnd;
            }
        }
        if (candidates.empty())
            return emitFullPlanToRest();

        const double totalLen = adapter.inner().totalLength();
        const auto& profile = *fullPlan.profile();

        // Cheap quality pass over all candidates: the seam's entire value
        // is the carried speed, so positions the full plan traverses
        // slowly — above all the window's own braking tail, which a
        // depth-first scan would probe first — are worthless regardless
        // of how quiet they are. Velocity is cheap to sample (no solve),
        // so the scan is ordered best-carry-first instead of
        // longest-first: the positions worth probing at all are the
        // high-carry ones, and probing them first terminates the scan
        // after the fewest solves.
        std::vector<double> candV(candidates.size(), 0.0);
        double maxCandV = 0.0;
        for (size_t ci = 0; ci < candidates.size(); ++ci) {
            candV[ci] = profile.velocityAt(candidates[ci].s);
            maxCandV = std::max(maxCandV, candV[ci]);
        }
        std::vector<size_t> scanOrder(candidates.size());
        for (size_t ci = 0; ci < candidates.size(); ++ci)
            scanOrder[ci] = ci;
        const double bucketW = 0.02 * maxCandV + 1e-12;
        std::sort(scanOrder.begin(), scanOrder.end(),
                  [&](size_t x, size_t y) {
                      // Best carry first; near-equal velocity (same 2%
                      // bucket) prefers the deeper cut — fewer seams per
                      // unit print time. Bucketized comparison keeps the
                      // ordering strict-weak.
                      const double bx = std::floor(candV[x] / bucketW);
                      const double by = std::floor(candV[y] / bucketW);
                      if (bx != by)
                          return bx > by;
                      return candidates[x].s > candidates[y].s;
                  });

        constexpr double kVelocityEpsilon = 1e-7;
        constexpr double kAccelEpsilon = 1e-6;
        constexpr double kJerkEpsilon = 1e-5;
        const double previousStartVelocity = rollingStartVelocity_;
        const CutCandidate* chosen = nullptr;
        double chosenBoundaryVelocity = 0.0;
        std::optional<Plan> chosenPlan;

        // Scan best-carry-first (see the ordering pass above); near-equal
        // carries prefer the deeper cut, committing the most lookahead
        // per flush.
        int dbgReplans = 0, dbgQuietFail = 0, dbgVerifyFail = 0;
        int dbgConsFail = 0, dbgTailFail = 0, dbgQualityFail = 0;
        for (const size_t scanIdx : scanOrder) {
            const auto it = candidates.begin() +
                            static_cast<std::ptrdiff_t>(scanIdx);
            const double s = it->s;
            if (it->consumedMoves < 1 ||
                it->consumedMoves > static_cast<int>(pending_.size())) {
                ++dbgConsFail;
                continue;
            }
            // Braking-room requirement scaled by the ACTUAL boundary
            // velocity at this candidate, not worst-case feed: the full
            // plan's suffix is itself a demonstrated feasible braking
            // trajectory from this state to rest over exactly the
            // retained geometry, so the margin only needs to cover the
            // jerk ramp-up from the quiet (a=0, j=0) boundary state into
            // braking — not a worst-case stop from feed speed. Cutting
            // at cruise still demands real room (v²/a grows fast); cuts
            // at cornering speeds need little.
            const double vB = profile.velocityAt(s);
            // Feed-proximity economic filter: a seam only preserves its
            // speed when the velocity here is imposed by the FEED CAP,
            // not by cornering. At the feed cap the acceleration phase
            // is complete by definition, so the quiet end state is
            // reproducible nearly exactly (measured vEnd/vB ~ 0.9 at
            // feed-capped positions). Corner-imposed velocities are
            // different physics: the seamless plan is still mid-ramp,
            // and ending quiet forces the ramp to finish early — the
            // achievable quiet-end velocity collapses to half of vB
            // (measured uniformly in corner-dominated windows), making
            // the seam worthless. Both quantities are already in hand —
            // no solve is spent on positions that cannot pay.
            static const double feedFrac = [] {
                if (const char* e = std::getenv("TETHER_ROLLING_FEEDFRAC"))
                    return std::max(0.0, std::atof(e));
                return 0.9;
            }();
            if (vB < feedFrac * feedMmS) {
                ++dbgTailFail;
                continue;
            }
            // Braking-rate estimate for the tail requirement: the
            // scalar braking rate along the path is the PATH
            // acceleration limit, not the minimum over all axes —
            // stationary axes (Z on planar moves, inactive extruders)
            // contribute nothing to horizontal braking and their tiny
            // limits would inflate the requirement by an order of
            // magnitude, rejecting every cruise-speed cut. Per-axis
            // feasibility of the actual braking trajectory is enforced
            // by the solver itself; this is only the operational
            // tail-size heuristic.
            double brakeA = aMax;
            if (static_cast<double>(limits_.path.maxPathAcceleration) > 0.0 &&
                std::isfinite(static_cast<double>(limits_.path.maxPathAcceleration)))
                brakeA = static_cast<double>(limits_.path.maxPathAcceleration);
            const double tailNeed =
                vB * vB / brakeA + 0.25 * vB;
            if (totalLen - s < tailNeed) {
                ++dbgTailFail;
                continue;
            }
            const double boundaryVelocity = profile.velocityAt(s);
            if (!std::isfinite(boundaryVelocity) ||
                boundaryVelocity < 1e-9)
                continue;
            // Tail-continuation feasibility: the retained tail re-plans
            // from the carried boundary state (vB, a=0, j=0). If the
            // full plan is accelerating or cruising here, that start
            // state is strictly easier than what the full plan faced
            // at the same position — continuation feasibility is
            // preserved by construction. If the full plan is
            // DECELERATING, the tail inherits the speed but none of the
            // invested braking, and the jerk ramp-up into braking can
            // make the constraint ahead unreachable — the cut is
            // unsafe. (Strict quietness — a=j=0 — is NOT required:
            // both sides of the seam are quiet by construction, since
            // the prefix end state is verified below and the tail
            // replan starts from rest-state acceleration; the full
            // plan's own dynamic state at s never executes.)
            const double accelAtCut = profile.accelerationAt(s);
            if (accelAtCut < -kAccelEpsilon) {
                ++dbgQuietFail;
                continue;
            }
            // Economic pre-filter BEFORE paying the candidate solve: the
            // seam cost is physically the acceleration wind-down — ending
            // quiet-hot while the full plan is accelerating hard here
            // means finishing the ramp early, which measurably costs more
            // time than the carry is worth in corner-dominated geometry
            // (dense-infill seams measured 30-70ms cost against 2-20ms
            // benefit). At cruise plateaus the full plan is already at
            // a≈0, the quiet end is nearly free, and those are exactly
            // the cuts worth taking. The threshold scales with the path
            // acceleration limit so it is machine-independent; candidates
            // failing it are skipped WITHOUT a solve, keeping the scan
            // cheap even when it walks deep into the window.
            if (std::isfinite(brakeA) && brakeA > 0.0 &&
                accelAtCut > 0.1 * brakeA) {
                ++dbgQuietFail;
                continue;
            }
            ++dbgReplans;

            // Velocity-only replan of the geometric prefix: the pieces
            // are bit-identical to the full plan's (shared immutable
            // backing), so the quietness sampled at the cut actually
            // describes the candidate's boundary region — the end-state
            // verification below is meaningful rather than hopeful.
            auto prefixAdapter = adapter.prefixThroughArcLength(s);
            const double prefixAdapterLen =
                prefixAdapter.inner().totalLength();
            const size_t piecesBeforeMove =
                prefixAdapter.inner().pieces().size();
            MotionPlanner::MotionPlanBuilder<Dim, T> builder(
                limits_, cfg_.plan, cfg_.profiler);
            builder.setAxisSpaceDim(cfg_.machineDim);
            const T defaultFeedMmS = static_cast<T>(
                feedMmPerMin_ * cfg_.speedOverride / 60.0);
            // Primary target derating: ending quiet at EXACTLY the
            // sampled pass-through velocity is feasible only when the
            // full plan is bitwise-flat here (a truly settled cruise
            // plateau — constant velocity continues for free). Any
            // residual acceleration, however small, means the ramp
            // must finish early and the exact target is rejected by
            // the emission's terminal settling — measured universally
            // in practice — while a target a few percent lower admits
            // an exact solve (measured: hits the derated target to
            // machine precision). The seam carries the ACTUAL end
            // velocity either way, so the derate costs nothing in
            // exactness and almost nothing in quality, while skipping
            // a near-certainly-wasted full-emission solve.
            const double primaryScale =
                std::abs(accelAtCut) < 1e-6 ? 1.0 : 0.98;
            auto candidatePlan = builder.buildFromAdapter(
                std::move(prefixAdapter), defaultFeedMmS,
                static_cast<T>(previousStartVelocity),
                static_cast<T>(boundaryVelocity * primaryScale));
            double duration =
                static_cast<double>(candidatePlan.totalDuration());
            if (!(duration > 0.0)) {
                // Retry ladder for hot-end infeasibility: the solver's
                // triangular-pulse pre-test rejects the requested end
                // velocity outright when it exceeds the quiet-end-
                // achievable maximum for this geometry, even though a
                // lower hot end is perfectly feasible — and successful
                // solves treat the target as a cap anyway (measured:
                // identical durations across target variations). Since
                // the seam carries the ACTUAL end velocity, reducing
                // the target costs nothing in exactness and little in
                // quality — the natural quiet-end velocity is whatever
                // the physics admits. Retry with reduced targets; the
                // first success wins.
                for (const double scale : {0.98, 0.95, 0.9, 0.8, 0.7, 0.55, 0.4, 0.25}) {
                    if (scale >= primaryScale)
                        continue;
                    if (std::getenv("TETHER_ROLLING_DEBUG"))
                        fprintf(stderr,
                                "  ladderfire s=%.2f scale=%.2f\n",
                                s, scale);
                    auto retryAdapter =
                        adapter.prefixThroughArcLength(s);
                    MotionPlanner::MotionPlanBuilder<Dim, T> rb2(
                        limits_, cfg_.plan, cfg_.profiler);
                    rb2.setAxisSpaceDim(cfg_.machineDim);
                    candidatePlan = rb2.buildFromAdapter(
                        std::move(retryAdapter), defaultFeedMmS,
                        static_cast<T>(previousStartVelocity),
                        static_cast<T>(boundaryVelocity * scale));
                    duration = static_cast<double>(
                        candidatePlan.totalDuration());
                    if (duration > 0.0)
                        break;
                }
            }
            if (!(duration > 0.0))
                continue;
            // Degenerate-candidate guard: the full plan reaches this
            // cut position in timeAt(s) while merely passing through —
            // a hot-ending rolling prefix over identical geometry and
            // identical start state should take essentially the same
            // time (slightly longer at most: its end state is more
            // constrained). A candidate dramatically slower than the
            // full plan's own traversal is empirically defective —
            // emission fallback cascades on marginal end states produce
            // globally conservative profiles that creep at corner speed
            // — reject it and let the scan try the next quiet position.
            // Without this guard rolling can produce print times
            // several times WORSE than the rest-to-rest fallback.
            const double fullTraversal = profile.timeAt(s);
            if (std::getenv("TETHER_ROLLING_DEBUG")) {
                fprintf(stderr,
                        "  qualityprobe s=%.2f dur=%.3f fullT=%.3f vB=%.2f %s\n",
                        s, duration, fullTraversal, boundaryVelocity,
                        (std::isfinite(fullTraversal) &&
                         duration > 1.5 * fullTraversal + 0.01) ? "REJECT" : "pass");
            }
            if (std::isfinite(fullTraversal) &&
                duration > 1.5 * fullTraversal + 0.01) {
                ++dbgQualityFail;
                continue;
            }
            const auto endState = candidatePlan.evaluateAt(
                static_cast<T>(duration));
            if (std::getenv("TETHER_ROLLING_DEBUG") && dbgReplans < 40) {
                fprintf(stderr,
                        "  verifyprobe s=%.2f vEnd=%.6f vB=%.6f dv=%.2e aEnd=%.2e jEnd=%.2e\n",
                        s, endState.pathVelocity, boundaryVelocity,
                        std::abs(endState.pathVelocity - boundaryVelocity),
                        std::abs(endState.pathAcceleration),
                        profile.hasJerk() ? std::abs(endState.pathJerk) : 0.0);
            }
            // Seam verification. The boundary velocity sampled from
            // the full plan is generally NOT exactly reproducible as a
            // quiet end state when the full plan is accelerating at
            // the cut — ending quiet means finishing the acceleration
            // ramp early, which the geometry may not admit. Rather
            // than rejecting these candidates, the carried boundary
            // velocity becomes the prefix's ACTUAL end velocity: the
            // seam is then exact by construction (the tail re-plans
            // from precisely the physical state the prefix ends in),
            // and feasibility of the tail is preserved because the
            // actual end velocity never exceeds the full plan's
            // velocity at the cut (verified below) while the tail
            // faces the same constraints. What must be verified:
            //  - finite positive end velocity (a hot seam exists);
            //  - no meaningful overshoot above the full plan's
            //    velocity — the tail would inherit MORE speed than the
            //    demonstrated-feasible continuation had, which the
            //    braking room ahead may not admit;
            //  - a quiet end state — the tail replan assumes rest-state
            //    acceleration, so a nonzero end acceleration would be
            //    a jerk impulse across the seam;
            //  - a sane fraction of the target velocity — a seam that
            //    loses most of the speed is worthless as rolling (the
            //    duration guard cannot see it: a slow end does not
            //    inflate the prefix's own duration).
            if (!std::isfinite(endState.pathVelocity) ||
                endState.pathVelocity < 0.5 * boundaryVelocity ||
                endState.pathVelocity >
                        boundaryVelocity * 1.01 + 1e-9 ||
                std::abs(endState.pathAcceleration) > kAccelEpsilon ||
                (profile.hasJerk() &&
                 std::abs(endState.pathJerk) > kJerkEpsilon)) {
                ++dbgVerifyFail;
                continue;
            }

            if (std::getenv("TETHER_ROLLING_DEBUG")) {
                fprintf(stderr,
                        "  canddetail s=%.3f slicedLen=%.3f v0=%.3f vB=%.4f "
                        "dur=%.4f pieces=%zu\n",
                        s, prefixAdapterLen, previousStartVelocity,
                        boundaryVelocity, duration,
                        piecesBeforeMove);
            }
            chosen = &*it;
            // Carry the ACTUAL end velocity, not the sampled target —
            // see the seam-verification comment above.
            chosenBoundaryVelocity = endState.pathVelocity;
            chosenPlan = std::move(candidatePlan);
            break;
        }

        if (std::getenv("TETHER_ROLLING_DEBUG")) {
            fprintf(stderr,
                    "flushRolling: candidates=%zu replans=%d quietfail=%d "
                    "verifyfail=%d chosen=%s vB=%.3f consumed=%d\n",
                    candidates.size(), dbgReplans, dbgQuietFail,
                    dbgVerifyFail, chosen ? "yes" : "NO",
                    chosenBoundaryVelocity,
                    chosen ? chosen->consumedMoves : -1);
            fprintf(stderr,
                    "  consfail=%d tailfail=%d totalLen=%.1f "
                    "maxcons=%d\n",
                    dbgConsFail, dbgTailFail, totalLen,
                    candidates.empty() ? -1 : [&]{
                        int m = 0;
                        for (const auto& c : candidates)
                            m = std::max(m, c.consumedMoves);
                        return m;
                    }());
        }

        if (!chosenPlan || !chosen)
            return emitFullPlanToRest();

        // Emit: sink + timeline, then the move bookkeeping. The cut
        // position — not a move endpoint — becomes the new chain start,
        // so the retained tail re-chains the partially consumed move
        // from exactly the cut point onward.
        const size_t consumed = static_cast<size_t>(chosen->consumedMoves);
        const double cutS = chosen->s;
        const T duration = chosenPlan->totalDuration();
        Vec cutPos{};
        {
            const auto posVec =
                adapter.inner().evaluatePosition(cutS);
            // Pieces live in the machine-dimensional embedded space;
            // axes beyond it are stationary machine absences and keep
            // their zero-initialized executor value.
            const size_t curveDim = adapter.inner().dim();
            for (size_t axis = 0; axis < Dim && axis < curveDim; ++axis)
                cutPos[axis] = static_cast<T>(posVec[axis]);
        }
        if (duration > T(0)) {
            sink_.onPlan(std::move(*chosenPlan), timeSec_);
            timeSec_ += static_cast<double>(duration);
        }
        pending_.erase(pending_.begin(),
                       pending_.begin() +
                           std::min(consumed, pending_.size()));
        planPos_ = cutPos;
        if (pending_.empty())
            chainPos_ = planPos_;
        pendingPathLengthMm_ = 0.0;
        for (const auto& pm : pending_)
            pendingPathLengthMm_ += pm.lengthMm;
        rollingStartVelocity_ = chosenBoundaryVelocity;
        return consumed;
    }

    /**
     * @brief Drop all buffered (not yet planned) moves.
     *
     * Emitted plans are unaffected — the sink owns them. The commanded
     * position is retained (it reflects what was commanded, matching
     * upstream behavior where dropped lookahead moves still advanced
     * commanded_pos).
     */
    void cancel()
    {
        pending_.clear();
        pendingPathLengthMm_ = 0.0;
        chainPos_ = planPos_;
        rollingStartVelocity_ = 0.0;
    }

    // ------------------------------------------------------------------
    // Runtime configuration
    // ------------------------------------------------------------------

    /**
     * @brief Replace the kinematic limits used by subsequently planned
     *        windows (M204 / SET_VELOCITY_LIMIT analogue).
     */
    void setKinematicLimits(const Limits& limits) { limits_ = limits; }

    /**
     * @brief Adjust the runtime machine dimension for subsequently
     *        planned windows.
     *
     * Read per plan build, so growing the axis space (an extruder slot
     * appearing at runtime, #71 multi-extrusion) takes effect on the
     * next window without disturbing in-flight plans. Positions are
     * absolute per axis slot and ceiling-wide internally, so widening
     * never loses state. Shrinking is the caller's responsibility —
     * slots at or above the new dimension must carry no further motion.
     */
    void setMachineDim(size_t dim)
    {
        cfg_.machineDim = std::min(dim, static_cast<size_t>(Dim));
    }

    /**@return Runtime machine dimension used for new windows. */
    size_t machineDim() const { return cfg_.machineDim; }

    /**@return Mutable kinematic limits (affects next planned window). */
    Limits& limits() { return limits_; }
    /**@return Current kinematic limits. */
    const Limits& limits() const { return limits_; }

    /**@return Mutable MotionPlan configuration for subsequently planned windows. */
    MotionPlanner::MotionPlanConfig<T>& planConfig() { return cfg_.plan; }
    /**@return Current MotionPlan configuration. */
    const MotionPlanner::MotionPlanConfig<T>& planConfig() const { return cfg_.plan; }

    /**
     * @brief Set the global speed factor applied to subsequently planned
     *        windows (M220 analogue). Values <= 0 are clamped to a small
     *        positive epsilon by the planner's own feed-override clamps.
     */
    void setSpeedOverride(double factor)
    {
        if (factor > 0.0)
            cfg_.speedOverride = factor;
    }
    /**@return Current speed override factor. */
    double speedOverride() const { return cfg_.speedOverride; }

    // ------------------------------------------------------------------
    // Inspection
    // ------------------------------------------------------------------

    /**@return Commanded position (last move target / setPosition). */
    const Vec& position() const { return commandedPos_; }

    /**@return Executor timeline: end time of the last emitted window. */
    double timeSec() const { return timeSec_; }

    /**@return Number of buffered moves awaiting planning. */
    size_t pendingMoves() const { return pending_.size(); }

    /**@return True when nothing is buffered for planning. */
    bool drained() const { return pending_.empty(); }

    /**@return Modal feed rate in mm/min. */
    double feedMmPerMin() const { return feedMmPerMin_; }

private:
    struct PendingMove {
        Vec target{};
        double feedMmPerMin = 0.0;
        bool isPrintMove = true;
        bool isArc = false;
        bool isNurbs = false;
        double lengthMm = 0.0;
        Vec arcCenter{};
        MotionPlanner::ArcPlane arcPlane = MotionPlanner::ArcPlane::XY;
        bool arcClockwise = false;
        std::vector<Vec> nurbsControlPoints;
        std::vector<double> nurbsWeights;
        std::vector<double> nurbsKnots;
        size_t nurbsDegree = 0;
    };

    static std::pair<size_t, size_t>
    arcPlaneAxes(MotionPlanner::ArcPlane plane)
    {
        switch (plane) {
        case MotionPlanner::ArcPlane::XY: return {0, 1};
        case MotionPlanner::ArcPlane::XZ: return {0, 2};
        case MotionPlanner::ArcPlane::YZ: return {1, 2};
        }
        return {0, 1};
    }

    /// Estimate arc travel for window-trigger bookkeeping. Plane axes
    /// use circular travel; non-plane displacement is combined as a
    /// Euclidean helical/extra-axis contribution. This is only a flush
    /// heuristic — exact timing comes from the finished MotionPlan.
    static double estimateArcLength(
        const Vec& start, const Vec& end, const Vec& center,
        MotionPlanner::ArcPlane plane, bool clockwise)
    {
        constexpr double kTwoPi = 2.0 * MotionPlanner::MathConstants::PI;
        const auto [i1, i2] = arcPlaneAxes(plane);
        const double sx = static_cast<double>(start[i1] - center[i1]);
        const double sy = static_cast<double>(start[i2] - center[i2]);
        const double ex = static_cast<double>(end[i1] - center[i1]);
        const double ey = static_cast<double>(end[i2] - center[i2]);
        const double radius = std::hypot(sx, sy);
        double sweep = std::atan2(sx * ey - sy * ex,
                                  sx * ex + sy * ey);
        if (sweep < 0.0)
            sweep += kTwoPi;
        if (clockwise)
            sweep -= kTwoPi;
        if (sweep == 0.0 && std::abs(ex - sx) <= 1e-12 &&
            std::abs(ey - sy) <= 1e-12)
            sweep = clockwise ? -kTwoPi : kTwoPi;

        double extraSq = 0.0;
        for (size_t i = 0; i < Dim; ++i) {
            if (i == i1 || i == i2)
                continue;
            const double d = static_cast<double>(end[i] - start[i]);
            extraSq += d * d;
        }
        const double flat = std::abs(sweep) * radius;
        return std::sqrt(flat * flat + extraSq);
    }

    bool windowFull() const
    {
        if (cfg_.maxMovesPerWindow > 0 &&
            pending_.size() >= cfg_.maxMovesPerWindow)
            return true;
        if (cfg_.maxWindowPathLengthMm > 0.0 &&
            pendingPathLengthMm_ >= cfg_.maxWindowPathLengthMm)
            return true;
        return false;
    }

    /// Choose a prefix boundary that leaves enough unemitted tail motion
    /// to brake safely if no further input arrives. Returns zero when no
    /// useful rolling cut exists (including blended geometry, whose pieces
    /// span input-move boundaries).
    size_t rollingPrefixCount() const
    {
        if (pending_.size() < 2 || cfg_.plan.blendTolerance != T(0))
            return 0;

        const double feedMmS =
            std::max(1e-9, feedMmPerMin_ * cfg_.speedOverride / 60.0);
        double vMax = feedMmS;
        if (limits_.path.maxPathVelocity > T(0) &&
            std::isfinite(static_cast<double>(limits_.path.maxPathVelocity)))
            vMax = std::min(
                vMax, static_cast<double>(limits_.path.maxPathVelocity));
        // Use the tightest positive scalar acceleration authority for the
        // braking-tail estimate. Klipper-style configurations often keep
        // the Euclidean path cap deliberately inflated because per-axis or
        // spatial-subspace constraints do the real limiting; using that
        // inflated cap here would underestimate the required retained tail
        // and needlessly degenerate rolling cuts into rest-to-rest
        // flushes. Axis minima are conservative for mixed-direction
        // moves (a direction-aligned axis is the worst case), which is the
        // correct side for a lookahead-retention heuristic.
        double aMax = std::numeric_limits<double>::infinity();
        const auto tightenPositive = [&aMax](double value) {
            if (value > 0.0 && std::isfinite(value))
                aMax = std::min(aMax, value);
        };
        tightenPositive(
            static_cast<double>(limits_.path.maxPathAcceleration));
        tightenPositive(
            static_cast<double>(limits_.maxSubspaceAcceleration));
        for (size_t axis = 0; axis < Dim; ++axis) {
            tightenPositive(
                static_cast<double>(limits_.axis.maxAcceleration[axis]));
        }
        if (!(vMax > 0.0) || !(aMax > 0.0) ||
            !std::isfinite(aMax))
            return 0;

        // Trapezoidal braking distance, doubled as a simple conservative
        // allowance for jerk-limited accel removal, plus a short time tail.
        // The exact safety proof does not rely on this estimate: the
        // boundary velocity is sampled from a plan that reaches rest inside
        // the retained tail. This estimate only keeps the tail large enough
        // for that velocity to be usefully nonzero.
        const double tailLength =
            vMax * vMax / aMax + 0.25 * vMax;

        double tail = 0.0;
        size_t tailCount = 0;
        for (auto it = pending_.rbegin(); it != pending_.rend(); ++it) {
            tail += it->lengthMm;
            ++tailCount;
            if (tail >= tailLength)
                break;
        }
        if (tailCount == 0 || tailCount >= pending_.size())
            return 0;
        return pending_.size() - tailCount;
    }

    /// Build (but do not emit) the plan over the first count pending
    /// input moves with explicit scalar boundary velocities.
    Plan buildPlan(size_t count, T startVelocity, T endVelocity) const
    {
        MotionPlanner::MotionSegmentList segments;
        Vec chain = planPos_;
        const double speedOverride = cfg_.speedOverride;
        count = std::min(count, pending_.size());
        for (size_t i = 0; i < count; ++i) {
            const auto& pm = pending_[i];
            // MotionSegment::feedrate is mm/s (see GCodeAdapter, which
            // stores F in mm/min and divides by 60 at segment creation).
            const double feedMmS = pm.feedMmPerMin * speedOverride / 60.0;
            if (pm.isArc) {
                if (pm.arcClockwise) {
                    segments.append(MotionPlanner::MotionSegment::arcCW(
                        chain, pm.target, pm.arcCenter, feedMmS,
                        pm.arcPlane));
                } else {
                    segments.append(MotionPlanner::MotionSegment::arcCCW(
                        chain, pm.target, pm.arcCenter, feedMmS,
                        pm.arcPlane));
                }
            } else if (pm.isNurbs) {
                std::array<double, MotionPlanner::MAX_MOTION_AXES> start{};
                std::array<double, MotionPlanner::MAX_MOTION_AXES> end{};
                std::vector<std::array<double,
                    MotionPlanner::MAX_MOTION_AXES>> poles(
                    pm.nurbsControlPoints.size());
                for (size_t axis = 0; axis < Dim; ++axis) {
                    start[axis] = static_cast<double>(chain[axis]);
                    end[axis] = static_cast<double>(pm.target[axis]);
                }
                for (size_t cp = 0; cp < pm.nurbsControlPoints.size(); ++cp)
                    for (size_t axis = 0; axis < Dim; ++axis)
                        poles[cp][axis] = static_cast<double>(
                            pm.nurbsControlPoints[cp][axis]);
                auto seg = MotionPlanner::MotionSegment::nurbs(
                    start, end, poles, pm.nurbsWeights, pm.nurbsKnots,
                    pm.nurbsDegree, feedMmS);
                // Transform-compiled curves are already full-dimensional.
                // Interior-only motion (for example Z modulation with zero
                // net Z travel) must not be compressed away by endpoint
                // comparisons, so pin every machine axis as active. The pin
                // count must follow the runtime machine dimension, not the
                // compile-time ceiling: the converter builds curves with
                // numActiveAxes components, and a ceiling-wide pin would
                // inflate native curves beyond the machine space they were
                // authored in.
                const size_t pinAxes =
                    std::min(cfg_.machineDim, static_cast<size_t>(Dim));
                for (size_t axis = 0; axis < pinAxes; ++axis)
                    seg.activeAxes[axis] = true;
                seg.numActiveAxes = pinAxes;
                segments.append(seg);
            } else {
                segments.append(MotionPlanner::MotionSegment::linear(
                    chain, pm.target, feedMmS));
            }
            chain = pm.target;
        }

        MotionPlanner::MotionPlanBuilder<Dim, T> builder(
            limits_, cfg_.plan, cfg_.profiler);
        builder.setAxisSpaceDim(cfg_.machineDim);
        // build()'s feedRate argument is the path-level default in mm/s;
        // per-segment feedrates (mm/min, converted internally) dominate.
        const T defaultFeedMmS =
            static_cast<T>(feedMmPerMin_ * speedOverride / 60.0);
        return builder.build(segments, defaultFeedMmS,
                             startVelocity, endVelocity);
    }

    /// Emit an already-built plan over the first count pending moves.
    /// Consumed moves are erased; unemitted tail moves remain pending for
    /// rolling reoptimization. Returns the consumed input-move count.
    size_t emitWindow(size_t count, Plan plan)
    {
        if (pending_.empty() || count == 0)
            return 0;
        count = std::min(count, pending_.size());

        const T duration = plan.totalDuration();
        if (duration > T(0)) {
            sink_.onPlan(std::move(plan), timeSec_);
            timeSec_ += static_cast<double>(duration);
        }

        const Vec emittedEnd = pending_[count - 1].target;
        pending_.erase(pending_.begin(), pending_.begin() + count);
        planPos_ = emittedEnd;
        if (pending_.empty())
            chainPos_ = planPos_;
        pendingPathLengthMm_ = 0.0;
        for (const auto& pm : pending_)
            pendingPathLengthMm_ += pm.lengthMm;
        return count;
    }

    /// Build and emit a plan over the first count pending moves. Consumed
    /// moves are erased; unemitted tail moves remain pending for rolling
    /// reoptimization. Returns the consumed input-move count.
    size_t planWindow(size_t count, T startVelocity, T endVelocity)
    {
        if (pending_.empty() || count == 0)
            return 0;
        count = std::min(count, pending_.size());
        return emitWindow(count,
                          buildPlan(count, startVelocity, endVelocity));
    }

    IPlanSink<Dim, T>& sink_;
    Config cfg_;
    Limits limits_{};

    /// Commanded position — updated eagerly in move()/setPosition().
    Vec commandedPos_{};
    /// Position at the end of the last emitted window (pending-chain start).
    Vec planPos_{};
    /// End position of the last buffered pending move.
    Vec chainPos_{};

    double feedMmPerMin_ = 0.0;
    double timeSec_ = 0.0;
    /// Scalar path velocity carried into the next rolling window.
    double rollingStartVelocity_ = 0.0;
    double pendingPathLengthMm_ = 0.0;
    std::vector<PendingMove> pending_;
};

} // namespace tether::motion::executor
