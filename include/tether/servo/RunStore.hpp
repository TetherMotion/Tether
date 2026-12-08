/**
 * @file RunStore.hpp
 * @brief Persistent run store for servo test records (ServoMagigianPlan §2.8.1).
 *
 * Disk-backed under <dataDir>/servo-runs/: run-<id>.hdr (JSON header —
 * the machine.servo.run.info payload) + run-<id>.bin (fixed-stride
 * RunSample rows, byte-identical to the export wire format). A writer
 * thread flushes new samples periodically so tick() never does file I/O;
 * worst-case crash loss is the unflushed tail. Startup recovery marks
 * incomplete runs Interrupted. Retention evicts oldest unpinned runs.
 */
#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <vector>

#include "tether/servo/RunRecord.hpp"

namespace tether::servo {

class RunStore {
public:
    RunStore(std::filesystem::path dataDir, StoragePolicy policy = {});
    ~RunStore();
    RunStore(const RunStore&) = delete;
    RunStore& operator=(const RunStore&) = delete;

    /// Startup scan: load sealed runs into the index, recover incomplete
    /// runs as Interrupted. Call once after construction (ctor does it).
    void recoverFromDisk();

    /// Create a run at arm time; returns the new runId. Writes the
    /// incomplete .hdr + empty .bin atomically.
    uint64_t createRun(const RunHeader& header);

    /// Pre-size the pending-sample buffer so appendSample() never
    /// allocates on the real-time thread. Call once at arm time.
    void reserveSamples(uint64_t runId, size_t count);

    /// Hot path — appends to the in-memory record only (mutex-protected,
    /// no file I/O). Samples are flushed by the writer thread.
    void appendSample(uint64_t runId, const RunSample& sample);
    void addEvent(uint64_t runId, RunEvent event);

    /// Seal: finalize .bin tail, rewrite .hdr with end state + metrics,
    /// enforce retention. Idempotent.
    void sealRun(uint64_t runId, MetricsResult metrics,
                 ExecEndState endState, const std::string& reason);

    /// Queries (IO layer).
    std::vector<RunListEntry> list() const;                 ///< newest first
    size_t sampleCount(uint64_t runId) const;               ///< cheap index lookup
    std::optional<RunRecord> get(uint64_t runId) const;      ///< lazy-loads samples
    bool exportSamples(uint64_t runId, size_t offset, size_t maxRows,
                       std::vector<RunSample>& out,
                       size_t& totalRows) const;            ///< reads .bin directly
    bool remove(uint64_t runId);
    bool setPinned(uint64_t runId, bool pinned);

    const StoragePolicy& policy() const;
    void setPolicy(const StoragePolicy& policy);
    /// Storage root directory (the parent of servo-runs/).
    const std::filesystem::path& dataDir() const;
    /// Writer flush interval (default 500 ms); tests may shorten it.
    void setWriterIntervalMs(int ms);

private:
    void flushPendingLocked();   ///< caller holds impl_->mtx
    void enforceRetention();     ///< caller holds impl_->mtx

    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace tether::servo
