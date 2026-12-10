#pragma once

/**
 * @file RtHistogram.hpp
 * @brief Lock-free log2-scaled nanosecond latency histogram for realtime
 *        instrumentation.
 *
 * Design constraints:
 *   - record() runs on the cyclic RT thread: no allocation, no locks,
 *     a handful of relaxed atomic operations per sample.
 *   - snapshot()/reset()/export may run on any thread; snapshots are
 *     approximate under concurrent recording (acceptable for statistics —
 *     no sample is counted in the wrong bucket, the totals may lag the
 *     bucket sum by in-flight increments).
 *
 * Buckets are powers of two in nanoseconds: bucket i covers
 * [2^(i+kMinPow2), 2^(i+kMinPow2+1)) ns.  With kMinPow2=4 (16 ns) and
 * kNumBuckets=32 the covered range is 16 ns .. ~69 s, plus underflow and
 * overflow buckets — 34 buckets total.  Log scaling keeps µs resolution
 * where cyclic jitter lives while still capturing the 10-100 ms tail
 * events that matter for RT diagnosis.
 *
 * The same-packet TX→RX delay measured on an EtherCAT segment (slaves
 * forward frames in hardware) is a proxy for host kernel + NIC + RX-path
 * latency; the cyclic wake lateness is the TX-thread jitter.  Both are
 * recorded into one RtHistogramPair (see below) for joint export.
 */

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

namespace Tether {
namespace Utils {

class RtHistogram {
public:
    static constexpr int kMinPow2       = 4;   /**< bucket 0 starts at 2^4 = 16 ns */
    static constexpr int kNumLogBuckets = 32;  /**< powers 4 .. 35 (≈16 ns .. 69 s) */
    static constexpr int kUnderflow     = kNumLogBuckets;     /**< index of <16 ns bucket */
    static constexpr int kOverflow      = kNumLogBuckets + 1; /**< index of >=2^36 bucket */
    static constexpr int kNumBuckets    = kNumLogBuckets + 2;

    /** Record one sample (nanoseconds).  RT-safe: ~4 relaxed atomics. */
    void record(uint64_t ns) {
        int b;
        if (ns < (1ULL << kMinPow2)) {
            b = kUnderflow;
        } else {
            // floor(log2(ns)) — portable binary search, no intrinsics needed
            int p = 0;
            uint64_t v = ns;
            while (v >>= 1) ++p;
            b = p - kMinPow2;
            if (b >= kNumLogBuckets) b = kOverflow;
        }
        buckets_[b].fetch_add(1, std::memory_order_relaxed);
        count_.fetch_add(1, std::memory_order_relaxed);
        sum_ns_.fetch_add(ns, std::memory_order_relaxed);

        // Max: relaxed CAS loop — single writer in practice, cheap.
        uint64_t cur_max = max_ns_.load(std::memory_order_relaxed);
        while (ns > cur_max &&
               !max_ns_.compare_exchange_weak(cur_max, ns,
                                              std::memory_order_relaxed)) {}
        // Min: same, but only worth the CAS when it can win.
        uint64_t cur_min = min_ns_.load(std::memory_order_relaxed);
        while (ns < cur_min &&
               !min_ns_.compare_exchange_weak(cur_min, ns,
                                              std::memory_order_relaxed)) {}
    }

    struct Snapshot {
        uint64_t buckets[kNumBuckets]{};
        uint64_t count  = 0;
        uint64_t sum_ns = 0;
        uint64_t min_ns = 0;
        uint64_t max_ns = 0;

        double meanNs() const {
            return count ? static_cast<double>(sum_ns) / count : 0.0;
        }

        /**
         * Approximate percentile in ns, using bucket lower/upper geometric
         * mean as the sample estimate.  Returns 0 when empty.
         */
        uint64_t percentileNs(double pct) const {
            if (!count) return 0;
            uint64_t target = static_cast<uint64_t>(
                (pct / 100.0) * static_cast<double>(count));
            if (target >= count) target = count - 1;
            uint64_t acc = 0;
            for (int i = 0; i < kNumBuckets; ++i) {
                acc += buckets[i];
                if (acc > target) return bucketEstimateNs(i);
            }
            return bucketEstimateNs(kNumBuckets - 1);
        }

        /** Share of samples at or beyond @p threshold_ns, in [0,1]. */
        double tailShare(uint64_t threshold_ns) const {
            if (!count) return 0.0;
            uint64_t tail = 0;
            for (int i = 0; i < kNumBuckets; ++i) {
                if (bucketUpperNs(i) >= threshold_ns) tail += buckets[i];
            }
            return static_cast<double>(tail) / count;
        }

        /** Lower edge of bucket i (ns); 0 for the underflow bucket. */
        static uint64_t bucketLowerNs(int i) {
            if (i >= kUnderflow) return 0;   // underflow/overflow: no lower edge
            return 1ULL << (i + kMinPow2);
        }
        /** Upper edge (exclusive) of bucket i; overflow = UINT64_MAX. */
        static uint64_t bucketUpperNs(int i) {
            if (i == kOverflow) return UINT64_MAX;
            if (i == kUnderflow) return 1ULL << kMinPow2;
            return 1ULL << (i + kMinPow2 + 1);
        }
        /** Geometric-mean estimate for samples in bucket i. */
        static uint64_t bucketEstimateNs(int i) {
            const uint64_t lo = bucketLowerNs(i);
            const uint64_t hi = bucketUpperNs(i);
            if (i == kUnderflow) return lo;
            if (i == kOverflow) return lo;
            return lo + (hi - lo) / 2;
        }
    };

    Snapshot snapshot() const {
        Snapshot s;
        for (int i = 0; i < kNumBuckets; ++i)
            s.buckets[i] = buckets_[i].load(std::memory_order_relaxed);
        s.count  = count_.load(std::memory_order_relaxed);
        s.sum_ns = sum_ns_.load(std::memory_order_relaxed);
        s.min_ns = min_ns_.load(std::memory_order_relaxed);
        s.max_ns = max_ns_.load(std::memory_order_relaxed);
        if (s.min_ns == UINT64_MAX) s.min_ns = 0;
        return s;
    }

    void reset() {
        for (auto& b : buckets_) b.store(0, std::memory_order_relaxed);
        count_.store(0, std::memory_order_relaxed);
        sum_ns_.store(0, std::memory_order_relaxed);
        min_ns_.store(UINT64_MAX, std::memory_order_relaxed);
        max_ns_.store(0, std::memory_order_relaxed);
    }

private:
    std::atomic<uint64_t> buckets_[kNumBuckets]{};
    std::atomic<uint64_t> count_{0};
    std::atomic<uint64_t> sum_ns_{0};
    std::atomic<uint64_t> min_ns_{UINT64_MAX};
    std::atomic<uint64_t> max_ns_{0};
};

/**
 * @brief The pair of histograms the cyclic instrumentation records.
 *
 * tx_thread_jitter — cyclic-thread wake lateness (woke_ns - deadline_ns)
 * per cycle.  This is the dominant component of TX timing jitter: frame
 * emission follows the wake by a small near-constant offset.
 *
 * tx_to_rx_delay — same-packet send→kernel-RX-stamp delay per cyclic LRW
 * datagram.  EtherCAT slaves forward frames in hardware (sub-µs per
 * slave), so this round-trip is dominated by host TX path (kernel,
 * driver, NIC), the wire, and the host RX path (IRQ/softirq/NIC stamp) —
 * an imperfect but useful proxy for host-side kernel + NIC + RX latency.
 */
struct RtHistogramPair {
    RtHistogram tx_thread_jitter;
    RtHistogram tx_to_rx_delay;

    /** Master enable switch — one atomic load per instrumented site. */
    std::atomic<bool> enabled{false};

    void setEnabled(bool on) { enabled.store(on, std::memory_order_release); }
    bool isEnabled() const { return enabled.load(std::memory_order_acquire); }

    void reset() {
        tx_thread_jitter.reset();
        tx_to_rx_delay.reset();
    }

    /**
     * Export both histograms as long-format CSV:
     *   metric,bucket_index,bucket_lower_ns,bucket_upper_ns,count
     * followed by per-metric summary rows (count/mean/min/max/p50/p90/
     * p99/p999) with the bucket fields empty.  Returns false when the
     * file cannot be written.
     */
    bool writeCsv(const std::string& path) const;

    /** Append one histogram's rows to an open CSV file. */
    static void writeHistogramCsvRows(std::FILE* f, const char* metric,
                                      const RtHistogram::Snapshot& s);
};

inline void RtHistogramPair::writeHistogramCsvRows(
        std::FILE* f, const char* metric, const RtHistogram::Snapshot& s) {
    for (int i = 0; i < RtHistogram::kNumBuckets; ++i) {
        if (!s.buckets[i]) continue;
        std::fprintf(f, "%s,%d,%llu,%llu,%llu\n", metric, i,
                     static_cast<unsigned long long>(
                         RtHistogram::Snapshot::bucketLowerNs(i)),
                     static_cast<unsigned long long>(
                         RtHistogram::Snapshot::bucketUpperNs(i)),
                     static_cast<unsigned long long>(s.buckets[i]));
    }
    // Summary row — bucket fields empty so parsers can filter on them.
    std::fprintf(f,
        "%s_summary,,,,%llu;mean_ns=%.1f;min_ns=%llu;max_ns=%llu;"
        "p50_ns=%llu;p90_ns=%llu;p99_ns=%llu;p999_ns=%llu\n",
        metric,
        static_cast<unsigned long long>(s.count), s.meanNs(),
        static_cast<unsigned long long>(s.min_ns),
        static_cast<unsigned long long>(s.max_ns),
        static_cast<unsigned long long>(s.percentileNs(50.0)),
        static_cast<unsigned long long>(s.percentileNs(90.0)),
        static_cast<unsigned long long>(s.percentileNs(99.0)),
        static_cast<unsigned long long>(s.percentileNs(99.9)));
}

inline bool RtHistogramPair::writeCsv(const std::string& path) const {
    errno = 0;
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (!f) return false;  // errno set — caller should log it
    std::fprintf(f, "metric,bucket_index,bucket_lower_ns,bucket_upper_ns,count\n");
    writeHistogramCsvRows(f, "tx_thread_jitter", tx_thread_jitter.snapshot());
    writeHistogramCsvRows(f, "tx_to_rx_delay", tx_to_rx_delay.snapshot());
    const bool ok = std::fclose(f) == 0;
    return ok;
}

} // namespace Utils
} // namespace Tether
