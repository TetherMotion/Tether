/**
 * @file AttributeMergePolicy.hpp
 * @brief Configurable merging of per-piece attributes over a source range
 *
 * @details
 * When the recompressor merges several source pieces into one output piece,
 * the per-piece attribute arrays (feed rate, corner deviation, extruder speed)
 * must be collapsed over the output piece's source range. The original
 * implementation hard-coded a conservative policy; this header makes it
 * explicit and testable.
 *
 * `deviations` and `extruderSpeeds` are always merged by **max** — they are
 * diagnostics/colour-map data where conservative is correct — so they are not
 * configurable.
 *
 * Feed rate is the one attribute with a real semantic choice:
 * - `MinPositive` (default, legacy): the tightest cap wins. Always safe: a
 *   merged piece never gets a looser cap than its tightest source segment.
 * - `ExactUniform`: valid only when feed-rate changes are hard span
 *   boundaries. Then every source feed in the range is equal and the exact
 *   value can be used. On violation the merge falls back to `MinPositive`
 *   (never wrong, just conservative) and increments an optional diagnostic
 *   counter.
 *
 * The header is dependency-free so it can be unit-tested without any
 * converter machinery.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace tether::motion {

/**How feed rates are collapsed over a merged source range. */
enum class FeedMergeMode {
    MinPositive,   ///< tightest cap wins (legacy, always safe)
    ExactUniform,  ///< assert uniformity, else fall back to MinPositive
};

/**Attribute merge configuration. */
struct AttributeMergePolicy {
    FeedMergeMode feedMode = FeedMergeMode::MinPositive;
    double feedRelTol = 1e-9;
};

/**
 * @brief Collapse `feeds[begin, end)` into one feed value.
 *
 * Non-positive entries mean "no limit" and are ignored; the result is 0 when
 * the whole range is unbounded.
 *
 * @param fallbackCount optional counter incremented whenever
 *        `ExactUniform` had to fall back to `MinPositive`.
 */
inline double mergeFeedRates(const std::vector<double>& feeds,
                             std::size_t begin, std::size_t end,
                             const AttributeMergePolicy& policy,
                             std::size_t* fallbackCount = nullptr) {
    double minPositive = 0.0;
    double first = 0.0;
    bool uniform = true;
    bool any = false;
    for (std::size_t i = begin; i < end && i < feeds.size(); ++i) {
        const double f = feeds[i];
        if (!(f > 0.0)) continue;
        if (!any) {
            first = f;
            any = true;
        } else {
            const double hi = std::max(first, f);
            if (hi > 0.0 && std::abs(f - first) / hi > policy.feedRelTol)
                uniform = false;
        }
        minPositive = (minPositive > 0.0) ? std::min(minPositive, f) : f;
    }
    if (policy.feedMode == FeedMergeMode::ExactUniform && any && uniform)
        return first;
    if (policy.feedMode == FeedMergeMode::ExactUniform && any && !uniform &&
        fallbackCount)
        ++(*fallbackCount);
    return minPositive;
}

/**Collapse `values[begin, end)` by maximum (conservative diagnostics). */
template <typename T>
inline T mergeMax(const std::vector<T>& values, std::size_t begin,
                  std::size_t end, T init = T{}) {
    T best = init;
    for (std::size_t i = begin; i < end && i < values.size(); ++i)
        best = std::max(best, values[i]);
    return best;
}

} // namespace tether::motion
