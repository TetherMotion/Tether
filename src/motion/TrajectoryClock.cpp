/**
 * @file TrajectoryClock.cpp
 * @brief Implementation of TrajectoryClock.
 */

#include "tether/motion/TrajectoryClock.hpp"

#include <cmath>

namespace tether::motion {

void TrajectoryClock::reset() {
    tau_ = 0.0;
    override_ = 1.0;
    frozen_ = false;
    cumulativeFrozenSec_ = 0.0;
}

double TrajectoryClock::advance(double dtSeconds) {
    if (dtSeconds < 0.0) dtSeconds = 0.0;
    if (frozen_) {
        cumulativeFrozenSec_ += dtSeconds;
        return tau_;
    }
    tau_ += dtSeconds * override_;
    return tau_;
}

void TrajectoryClock::setOverride(double factor) {
    if (factor < 0.0 || !std::isfinite(factor)) return;
    override_ = factor;
}

} // namespace tether::motion
