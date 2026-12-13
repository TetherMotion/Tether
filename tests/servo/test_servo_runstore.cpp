/**
 * @file test_servo_runstore.cpp — RunStore persistence + recovery tests.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <thread>

#include "tether/servo/RunStore.hpp"

namespace servo = tether::servo;
namespace fs = std::filesystem;

namespace {

fs::path makeTempDir(const char* tag) {
    auto d = fs::temp_directory_path() /
             (std::string("servo_store_") + tag + "_" +
              std::to_string(
                  std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(d);
    return d;
}

servo::RunHeader makeHeader(uint64_t idHint = 0) {
    servo::RunHeader h;
    h.config.kind = LiveTune::TestKind::Sinusoid;
    h.config.axes = {0};
    h.config.params = {{"amplitudeMm", 5.0}};
    h.scaling.assign(1, tether::motion::AxisScalingConfig{});
    h.limits.assign(1, tether::motion::AxisLimits{});
    h.torqueLimitPercentPerAxis.fill(100.0);
    (void)idHint;
    return h;
}

servo::RunSample makeSample(uint64_t t) {
    servo::RunSample s;
    s.timestampUs = t;
    s.tauSec = double(t) / 1e6;
    s.idealPosMm[0] = 1.0;
    s.actualPosMm[0] = 0.9;
    s.lagMm[0] = 0.1;
    return s;
}

} // namespace

TEST(RunStore, CreateAppendSealRoundTrip) {
    auto dir = makeTempDir("roundtrip");
    {
        servo::RunStore store(dir);
        uint64_t id = store.createRun(makeHeader());
        EXPECT_EQ(id, 1u);
        store.reserveSamples(id, 100);
        for (int i = 0; i < 50; ++i) store.appendSample(id, makeSample(i));
        servo::RunEvent e{123, "start", "test"};
        store.addEvent(id, e);
        servo::MetricsResult m;
        m.scalars["rmsErrorMm"] = 0.05;
        store.sealRun(id, m, servo::ExecEndState::Completed, "done");
    }

    servo::RunStore store(dir);
    auto list = store.list();
    ASSERT_EQ(list.size(), 1u);
    EXPECT_EQ(list[0].endState, servo::ExecEndState::Completed);
    EXPECT_EQ(list[0].sampleCount, 50u);
    EXPECT_EQ(list[0].testName, "sinusoid");

    auto rec = store.get(list[0].runId);
    ASSERT_TRUE(rec.has_value());
    EXPECT_TRUE(rec->sealed);
    EXPECT_EQ(rec->samples.size(), 50u);
    EXPECT_DOUBLE_EQ(rec->samples[24].tauSec, 24e-6);
    EXPECT_EQ(rec->events.size(), 1u);
    EXPECT_EQ(rec->events[0].kind, "start");
    EXPECT_DOUBLE_EQ(rec->metrics.scalars.at("rmsErrorMm"), 0.05);

    // Chunked export matches stored rows.
    std::vector<servo::RunSample> out;
    size_t total = 0;
    ASSERT_TRUE(store.exportSamples(list[0].runId, 10, 20, out, total));
    EXPECT_EQ(total, 50u);
    ASSERT_EQ(out.size(), 20u);
    EXPECT_DOUBLE_EQ(out[0].tauSec, 10e-6);

    fs::remove_all(dir);
}

TEST(RunStore, UnsealedRunRecoversAsInterrupted) {
    auto dir = makeTempDir("interrupt");
    uint64_t id = 0;
    {
        servo::RunStore store(dir);
        store.setWriterIntervalMs(50);
        id = store.createRun(makeHeader());
        store.reserveSamples(id, 100);
        for (int i = 0; i < 30; ++i) store.appendSample(id, makeSample(i));
        // No seal — simulate crash. Dtor flushes but leaves sealed=false.
    }

    servo::RunStore store(dir);
    auto list = store.list();
    ASSERT_EQ(list.size(), 1u);
    EXPECT_EQ(list[0].endState, servo::ExecEndState::Interrupted);
    EXPECT_TRUE(list[0].partial);
    EXPECT_EQ(list[0].sampleCount, 30u);

    auto rec = store.get(list[0].runId);
    ASSERT_TRUE(rec.has_value());
    EXPECT_TRUE(rec->sealed);
    EXPECT_EQ(rec->header.endState, servo::ExecEndState::Interrupted);
    EXPECT_EQ(rec->samples.size(), 30u);

    fs::remove_all(dir);
}

TEST(RunStore, WriterFlushesPendingSamples) {
    auto dir = makeTempDir("flush");
    servo::RunStore store(dir);
    store.setWriterIntervalMs(50);
    uint64_t id = store.createRun(makeHeader());
    store.reserveSamples(id, 1000);
    for (int i = 0; i < 100; ++i) store.appendSample(id, makeSample(i));

    // Wait for the writer thread to flush.
    bool flushed = false;
    for (int i = 0; i < 100 && !flushed; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        std::vector<servo::RunSample> out;
        size_t total = 0;
        if (store.exportSamples(id, 0, 200, out, total) && total == 100 &&
            out.size() == 100)
            flushed = true;
    }
    EXPECT_TRUE(flushed);

    store.sealRun(id, servo::MetricsResult{}, servo::ExecEndState::Completed,
                  "done");
    fs::remove_all(dir);
}

TEST(RunStore, RetentionEvictsOldestUnpinned) {
    auto dir = makeTempDir("retention");
    {
        servo::StoragePolicy pol;
        pol.maxRuns = 2;
        servo::RunStore store(dir, pol);
        for (int i = 0; i < 3; ++i) {
            uint64_t id = store.createRun(makeHeader());
            store.appendSample(id, makeSample(i));
            store.sealRun(id, servo::MetricsResult{},
                          servo::ExecEndState::Completed, "done");
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        EXPECT_EQ(store.list().size(), 2u);
    }
    // Verify across restart too.
    servo::RunStore store(dir);
    EXPECT_EQ(store.list().size(), 2u);
    fs::remove_all(dir);
}

TEST(RunStore, PinExemptsFromRetention) {
    auto dir = makeTempDir("pin");
    uint64_t first = 0;
    {
        servo::StoragePolicy pol;
        pol.maxRuns = 2;
        servo::RunStore store(dir, pol);
        first = store.createRun(makeHeader());
        store.sealRun(first, servo::MetricsResult{},
                      servo::ExecEndState::Completed, "done");
        store.setPinned(first, true);
        for (int i = 0; i < 3; ++i) {
            uint64_t id = store.createRun(makeHeader());
            store.sealRun(id, servo::MetricsResult{},
                          servo::ExecEndState::Completed, "done");
        }
        auto list = store.list();
        EXPECT_EQ(list.size(), 2u);  // pinned + newest unpinned
        bool foundPinned = false;
        for (auto& e : list)
            if (e.runId == first && e.pinned) foundPinned = true;
        EXPECT_TRUE(foundPinned);
    }
    servo::RunStore store(dir);
    auto list = store.list();
    EXPECT_EQ(list.size(), 2u);
    fs::remove_all(dir);
}

TEST(RunStore, ExportServesPendingWhenBinMissingBeforeFlush) {
    auto dir = makeTempDir("nobin_pending");
    servo::RunStore store(dir);
    store.setWriterIntervalMs(60000);  // keep all rows pending
    uint64_t id = store.createRun(makeHeader());
    for (int i = 0; i < 10; ++i) store.appendSample(id, makeSample(i));

    // Simulate ensureBinFile having failed at createRun: nothing was
    // ever flushed, so export must still serve the pending rows.
    fs::remove(dir / "servo-runs" /
               ("run-" + std::to_string(id) + ".bin"));

    std::vector<servo::RunSample> out;
    size_t total = 0;
    ASSERT_TRUE(store.exportSamples(id, 0, 100, out, total));
    EXPECT_EQ(total, 10u);
    ASSERT_EQ(out.size(), 10u);
    EXPECT_DOUBLE_EQ(out[3].tauSec, 3e-6);

    // sealRun self-heals the missing .bin (flushedRows was still 0).
    store.sealRun(id, servo::MetricsResult{}, servo::ExecEndState::Completed,
                  "done");
    EXPECT_TRUE(fs::exists(dir / "servo-runs" /
                           ("run-" + std::to_string(id) + ".bin")));
    out.clear();
    total = 0;
    ASSERT_TRUE(store.exportSamples(id, 0, 100, out, total));
    EXPECT_EQ(total, 10u);
    EXPECT_EQ(out.size(), 10u);

    fs::remove_all(dir);
}

TEST(RunStore, ExportFailsWhenFlushedBinMissing) {
    auto dir = makeTempDir("nobin_flushed");
    servo::RunStore store(dir);
    uint64_t id = store.createRun(makeHeader());
    for (int i = 0; i < 10; ++i) store.appendSample(id, makeSample(i));
    store.sealRun(id, servo::MetricsResult{}, servo::ExecEndState::Completed,
                  "done");

    // Rows are durable in .bin — deleting it is genuine data loss and
    // export must fail rather than silently drop the flushed rows.
    fs::remove(dir / "servo-runs" /
               ("run-" + std::to_string(id) + ".bin"));
    std::vector<servo::RunSample> out;
    size_t total = 0;
    EXPECT_FALSE(store.exportSamples(id, 0, 100, out, total));

    fs::remove_all(dir);
}

TEST(RunStore, RemoveDeletesFiles) {
    auto dir = makeTempDir("remove");
    servo::RunStore store(dir);
    uint64_t id = store.createRun(makeHeader());
    store.sealRun(id, servo::MetricsResult{}, servo::ExecEndState::Completed,
                  "done");
    ASSERT_TRUE(store.remove(id));
    EXPECT_TRUE(store.list().empty());
    EXPECT_FALSE(fs::exists(dir / "servo-runs" / ("run-" + std::to_string(id) + ".hdr")));
    fs::remove_all(dir);
}
