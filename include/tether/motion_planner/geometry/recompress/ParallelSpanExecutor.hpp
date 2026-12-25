/**
 * @file ParallelSpanExecutor.hpp
 * @brief Deterministic parallel execution of independent span jobs
 *
 * @details
 * Span jobs are independent by construction (`SpanPartitioner` guarantees
 * disjoint, contiguous spans), so they are the natural unit of parallel
 * work. This executor runs a per-span work function on a small thread pool
 * and returns results in **original span order**, which makes the output
 * bit-identical for any thread count — a hard requirement, because
 * certification and tests must be reproducible.
 *
 * ### Why this is safe
 *
 * `NurbsCurve` and `PiecewiseNurbsPath` memoize arc lengths in `mutable`
 * caches and are therefore not thread-safe (one path per thread). The
 * pipeline respects that with a strict three-phase structure:
 *
 * 1. **Phase 0 (calling thread):** extract value-semantic `SpanInput`s and
 *    copies of the span's source pieces. The shared path is never touched by
 *    a worker.
 * 2. **Phase 1 (workers):** every work item is pure values; workers build and
 *    evaluate their own candidate curves locally. No shared mutable state,
 *    no locks in the hot path.
 * 3. **Phase 2 (calling thread):** concatenate results in span order.
 *
 * ### Scheduling
 *
 * Workers grab indices from an atomic counter, which self-balances — span
 * cost varies a lot because of recursive splitting. Spans are deliberately
 * *not* re-sorted by size: the counter already balances and keeping the
 * natural order keeps the implementation trivial.
 */
#pragma once

#include "tether/motion_planner/geometry/recompress/SpanRefiner.hpp"

#include <cstddef>
#include <functional>
#include <vector>

namespace tether::motion::recompress {

/**Executor tunables. */
struct ExecutorConfig {
    std::size_t maxThreads = 0;  ///< 0 = hardware concurrency, 1 = sequential
};

class ParallelSpanExecutor {
public:
    explicit ParallelSpanExecutor(ExecutorConfig cfg = {}) : cfg_(cfg) {}

    /**
     * @brief Run `fn(i)` for i in [0, itemCount) and collect in index order.
     *
     * `fn` must be free of shared mutable state. When `maxThreads == 1` or
     * `itemCount < 2`, everything runs inline on the calling thread
     * (bit-identical fast path).
     *
     * Exception safety: if any `fn(i)` throws, scheduling stops, all workers
     * join, and the first exception is rethrown on the calling thread.
     */
    std::vector<RefinedSpan> run(
        std::size_t itemCount,
        const std::function<RefinedSpan(std::size_t)>& fn) const;

    /**Effective worker count for `itemCount` items (≥ 1). */
    std::size_t workerCount(std::size_t itemCount) const;

private:
    ExecutorConfig cfg_;
};

} // namespace tether::motion::recompress
