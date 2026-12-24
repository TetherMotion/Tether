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
 * - Windows are planned independently: each MotionPlan starts and ends
 *   at rest, so window boundaries are velocity breaks. Choose
 *   maxMovesPerWindow / maxWindowPathLengthMm large enough that
 *   boundaries are rare, or flush() only at semantic stops (dwell,
 *   setPosition, end of stream).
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

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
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
        pending_.push_back(std::move(pm));

        // Window trigger bookkeeping: path length chains through the
        // pending moves (planPos_ is the window's geometric start).
        T segLenSq = T(0);
        for (size_t i = 0; i < Dim; ++i) {
            const T d = target[i] - chainPos_[i];
            segLenSq += d * d;
        }
        pendingPathLengthMm_ += std::sqrt(segLenSq);
        chainPos_ = target;
        commandedPos_ = target;

        if (windowFull())
            planWindow();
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
        pending_.push_back(std::move(pm));

        pendingPathLengthMm_ +=
            estimateArcLength(chainPos_, target, center, plane,
                              clockwise);
        chainPos_ = target;
        commandedPos_ = target;

        if (windowFull())
            planWindow();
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
    }

    /**
     * @brief Plan and emit every buffered move.
     */
    void flush() { planWindow(); }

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
    }

    // ------------------------------------------------------------------
    // Runtime configuration
    // ------------------------------------------------------------------

    /**
     * @brief Replace the kinematic limits used by subsequently planned
     *        windows (M204 / SET_VELOCITY_LIMIT analogue).
     */
    void setKinematicLimits(const Limits& limits) { limits_ = limits; }

    /**@return Mutable kinematic limits (affects next planned window). */
    Limits& limits() { return limits_; }
    /**@return Current kinematic limits. */
    const Limits& limits() const { return limits_; }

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
        Vec arcCenter{};
        MotionPlanner::ArcPlane arcPlane = MotionPlanner::ArcPlane::XY;
        bool arcClockwise = false;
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

    /// Build one MotionPlan over all pending moves and hand it to the
    /// sink. Window boundaries are velocity breaks (each plan starts
    /// and ends at rest).
    void planWindow()
    {
        if (pending_.empty())
            return;

        MotionPlanner::MotionSegmentList segments;
        Vec chain = planPos_;
        const double override = cfg_.speedOverride;
        for (const auto& pm : pending_) {
            // MotionSegment::feedrate is mm/s (see GCodeAdapter, which
            // stores F in mm/min and divides by 60 at segment creation).
            const double feedMmS = pm.feedMmPerMin * override / 60.0;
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
            } else {
                segments.append(MotionPlanner::MotionSegment::linear(
                    chain, pm.target, feedMmS));
            }
            chain = pm.target;
        }

        MotionPlanner::MotionPlanBuilder<Dim, T> builder(
            limits_, cfg_.plan, cfg_.profiler);
        // build()'s feedRate argument is the path-level default in mm/s;
        // per-segment feedrates (mm/min, converted internally) dominate.
        const T defaultFeedMmS =
            static_cast<T>(feedMmPerMin_ * override / 60.0);
        auto plan = builder.build(segments, defaultFeedMmS);
        const T duration = plan.totalDuration();
        if (duration > T(0)) {
            sink_.onPlan(std::move(plan), timeSec_);
            timeSec_ += static_cast<double>(duration);
        }

        planPos_ = commandedPos_;
        chainPos_ = commandedPos_;
        pending_.clear();
        pendingPathLengthMm_ = 0.0;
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
    double pendingPathLengthMm_ = 0.0;
    std::vector<PendingMove> pending_;
};

} // namespace tether::motion::executor
