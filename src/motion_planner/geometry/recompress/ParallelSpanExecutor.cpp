/**
 * @file ParallelSpanExecutor.cpp
 * @brief Deterministic parallel span execution (see header)
 */

#include "tether/motion_planner/geometry/recompress/ParallelSpanExecutor.hpp"

#include <algorithm>
#include <atomic>
#include <exception>
#include <mutex>
#include <thread>

namespace tether::motion::recompress {

std::size_t ParallelSpanExecutor::workerCount(std::size_t itemCount) const {
    if (itemCount < 2) return 1;
    std::size_t n = cfg_.maxThreads;
    if (n == 0) n = std::thread::hardware_concurrency();
    if (n == 0) n = 1;
    return std::min(n, itemCount);
}

std::vector<RefinedSpan> ParallelSpanExecutor::run(
    std::size_t itemCount,
    const std::function<RefinedSpan(std::size_t)>& fn) const {
    std::vector<RefinedSpan> results(itemCount);
    if (itemCount == 0) return results;

    const std::size_t workers = workerCount(itemCount);
    if (workers <= 1) {
        for (std::size_t i = 0; i < itemCount; ++i) results[i] = fn(i);
        return results;
    }

    std::atomic<std::size_t> next{0};
    std::atomic<bool> stop{false};
    std::exception_ptr error;
    std::mutex errorMutex;

    auto worker = [&] {
        for (;;) {
            if (stop.load(std::memory_order_relaxed)) return;
            const std::size_t i = next.fetch_add(1, std::memory_order_relaxed);
            if (i >= itemCount) return;
            try {
                results[i] = fn(i);
            } catch (...) {
                std::lock_guard<std::mutex> lock(errorMutex);
                if (!error) error = std::current_exception();
                stop.store(true, std::memory_order_relaxed);
                return;
            }
        }
    };

    std::vector<std::thread> pool;
    pool.reserve(workers - 1);
    for (std::size_t w = 1; w < workers; ++w) pool.emplace_back(worker);
    worker();  // the calling thread participates
    for (auto& t : pool) t.join();

    if (error) std::rethrow_exception(error);
    return results;
}

} // namespace tether::motion::recompress
