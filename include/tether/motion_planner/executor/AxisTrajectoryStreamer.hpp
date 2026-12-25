/**
 * @file AxisTrajectoryStreamer.hpp
 * @brief Realizes MotionExecutor plan windows as native axis setpoints.
 *
 * @details
 * AxisTrajectoryStreamer is an IPlanSink that consumes planned windows
 * and streams position setpoints to tether::common::IAxis instances —
 * the native-drive (EtherCAT / CiA 402) counterpart of step-sequence
 * output.
 *
 * Operation:
 *
 * - onPlan() queues the window keyed by its executor-timeline start.
 * - tick(executorNowSec) is called by the consumer's cyclic task; it
 *   evaluates the active window at the current executor time and issues
 *   setTargetPosition() on every bound axis.
 *
 * The executor timeline is owned by the MotionExecutor — the streamer
 * does not run its own clock. Map executor time to your cyclic clock
 * however fits (steady_clock offset, MCU print_time, ...).
 *
 * Position-mode streaming: each tick sends the trajectory position as
 * a position target with velocity/acceleration feed-forward magnitudes
 * so the drive can pick an appropriate profile. Negative velocities
 * are conveyed implicitly through the position delta (IAxis velocity
 * fields are unsigned magnitudes).
 *
 * Homing / torque-based actions are deliberately NOT part of this
 * interface — they are axis-level operations the consumer issues
 * directly on IAxis (IAxis::home with a HomingCommand, including
 * torque/current-based methods per drive configuration).
 */
#pragma once

#include "tether/common/IAxis.hpp"
#include "tether/common/MotionTypes.hpp"
#include "tether/motion_planner/executor/MotionExecutor.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>

namespace tether::motion::executor {

/**
 * @brief Streams planned windows to native IAxis position targets.
 *
 * @tparam Dim Plan dimensionality.
 * @tparam T   Numeric type (usually double).
 */
template<size_t Dim, typename T = double>
class AxisTrajectoryStreamer : public IPlanSink<Dim, T> {
public:
    using Plan = MotionPlanner::MotionPlan<Dim, T>;
    using Vec = MotionPlanner::Vec<Dim, T>;

    /// Binding between a plan axis and a native drive axis.
    struct AxisBinding {
        /// Drive axis (non-owning; must outlive the streamer).
        /// nullptr disables streaming for this plan axis.
        tether::common::IAxis* axis = nullptr;
        /// Executor units → IAxis internal units scale for position.
        double posUnitsPerMm = 1.0;
        /// Executor units/s → IAxis internal units/s scale for the
        /// velocity feed-forward magnitude.
        double velUnitsPerMmS = 1.0;
        /// Executor units/s² → IAxis internal units/s² scale for the
        /// acceleration feed-forward magnitude.
        double accUnitsPerMmS2 = 1.0;
    };

    /**
     * @brief Construct with per-plan-axis bindings.
     * @param bindings  One entry per plan axis index.
     */
    explicit AxisTrajectoryStreamer(std::array<AxisBinding, Dim> bindings)
        : bindings_(bindings) {}

    // -- IPlanSink ---------------------------------------------------------

    void onPlan(Plan plan, double startTimeSec) override
    {
        ScheduledPlan sp;
        sp.startTimeSec = startTimeSec;
        sp.plan = std::move(plan);
        queue_.push_back(std::move(sp));
    }

    // -- Streaming ---------------------------------------------------------

    /**
     * @brief Advance the streamer to executor time @p nowSec.
     *
     * Issues position targets for the active window. Expired windows
     * are dropped. Safe to call at any rate; call from the cyclic
     * motion task.
     *
     * @param nowSec Current executor-timeline time in seconds.
     */
    void tick(double nowSec)
    {
        // Drop completed windows.
        while (!queue_.empty() &&
               nowSec >=
                   queue_.front().startTimeSec +
                       queue_.front().plan.totalDuration()) {
            queue_.pop_front();
        }
        if (queue_.empty())
            return;

        const auto& front = queue_.front();
        const double localT = nowSec - front.startTimeSec;
        if (localT < 0.0)
            return; // window not started yet (queue is time-ordered)

        auto state = front.plan.evaluateAt(static_cast<T>(localT));
        for (size_t i = 0; i < Dim; ++i) {
            const auto& b = bindings_[i];
            if (!b.axis)
                continue;
            tether::common::MotionCommand cmd{};
            cmd.targetPosition = static_cast<int32_t>(std::llround(
                state.position[i] * b.posUnitsPerMm));
            cmd.velocity = static_cast<uint32_t>(std::llround(
                std::abs(state.velocity[i]) * b.velUnitsPerMmS));
            cmd.acceleration = static_cast<uint32_t>(std::llround(
                std::abs(state.acceleration[i]) * b.accUnitsPerMmS2));
            cmd.profileType = tether::common::ProfileType::Trapezoidal;
            b.axis->setTargetPosition(cmd.targetPosition, cmd);
        }
    }

    /**@brief Stop all bound axes immediately. */
    void stopAll()
    {
        for (const auto& b : bindings_) {
            if (b.axis)
                b.axis->stop();
        }
        queue_.clear();
    }

    /**@return True while planned windows remain unrealized. */
    bool busy() const { return !queue_.empty(); }

    /**@return Number of queued (not yet started/finished) windows. */
    size_t queuedWindows() const { return queue_.size(); }

private:
    struct ScheduledPlan {
        double startTimeSec = 0.0;
        Plan plan;
    };

    std::array<AxisBinding, Dim> bindings_{};
    std::deque<ScheduledPlan> queue_;
};

} // namespace tether::motion::executor
