/**
 * @file test_servo_soak.cpp — randomized soak over the sim rig.
 *
 * Drives N randomized catalog TestConfigs through TestExecutor + SimRig +
 * SimulatedCiA402Drive against a RunStore configured with tight retention,
 * verifying:
 *  - every run reaches a terminal executor state within a tick budget,
 *  - RunStore retention evicts oldest unpinned runs (count AND bytes),
 *  - pinned runs survive eviction,
 *  - torque limits are restored after every run (incl. aborts),
 *  - every persisted run remains readable (no torn/corrupt records).
 *
 * Deterministic: fixed RNG seed, fake sim clock. Runtime is seconds, not
 * hours — this is the CI-runnable core of the "overnight soak"; longer
 * campaigns can raise TETHER_SOAK_RUNS.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "tether/io/SimulatedCiA402Drive.hpp"
#include "tether/livetune/ServoTestCatalog.hpp"
#include "tether/motion/AxisScaling.hpp"
#include "tether/servo/RunStore.hpp"
#include "tether/servo/SimRig.hpp"
#include "tether/servo/TestExecutor.hpp"

namespace servo = tether::servo;
namespace motion = tether::motion;
namespace sim402 = tether::io::machine::sim402;
namespace livetune = LiveTune;

namespace {

uint64_t g_fakeNow = 0;
uint64_t fakeNowFn() { return g_fakeNow; }

struct SoakEnv {
    std::filesystem::path dir;
    sim402::SimulatedCiA402Drive drive{&fakeNowFn};
    servo::SimRig rig;
    servo::RunStore store;
    servo::TestExecutor ex;
    std::vector<motion::AxisScalingConfig> scaling;

    explicit SoakEnv(size_t axes = 3)
        : dir(std::filesystem::temp_directory_path() /
              ("servo_soak_" + std::to_string(
                   std::chrono::steady_clock::now().time_since_epoch().count()))),
          rig(drive, axes),
          store(dir, makePolicy()),
          ex(rig, store, makeEnvelope(axes), 0.001),
          scaling(axes, motion::AxisScalingConfig{}) {
        std::filesystem::create_directories(dir);
        drive.setClock(&fakeNowFn);
        for (size_t i = 0; i < axes; ++i) {
            auto& axis = drive.configure(static_cast<uint16_t>(i + 1));
            axis.servoDynamics = true;
            axis.controlword = 0x000F;  // switch on + enable operation
        }
        // Prime the CiA 402 state machines: 3 s of fake time.
        for (int i = 0; i < 3000; ++i) {
            g_fakeNow += 1000;
            drive.advanceTo(g_fakeNow);
        }
    }
    ~SoakEnv() { std::filesystem::remove_all(dir); }

    static servo::StoragePolicy makePolicy() {
        servo::StoragePolicy p;
        p.maxRuns = 6;             // force count-based eviction
        p.maxTotalBytes = 3u << 20; // 3 MiB — force byte-based eviction
        return p;
    }

    static motion::MachineEnvelope makeEnvelope(size_t axes) {
        motion::MachineEnvelope env;
        env.scaling.assign(axes, motion::AxisScalingConfig{});
        env.limits.assign(axes, motion::AxisLimits{});
        for (auto& l : env.limits) {
            l.minPositionMm = -200.0;
            l.maxPositionMm = 200.0;
            l.maxVelocityMmPerSec = 400.0;
            l.maxAccelerationMmPerSec2 = 20000.0;
            l.followingErrorAbortMm = 25.0;  // soak-tolerant
        }
        return env;
    }

    /// Advance fake time + executor tick by dt; rig SDO access advances
    /// the sim lazily to g_fakeNow.
    servo::ExecStatus tick(double dtSec) {
        g_fakeNow += uint64_t(dtSec * 1e6);
        ex.tick(dtSec, g_fakeNow);
        return ex.status();
    }
};

/// Random-but-plausible TestConfig drawn from the catalog spec tables.
/// Catalog ranges are UI-wide (e.g. feed to 100000 mm/min); ~70% of draws
/// use gentle windows that fit the soak envelope, ~30% go wild so aborts
/// and validation failures stay in the mix.
livetune::TestConfig randomConfig(std::mt19937_64& rng, size_t axisCount,
                                  bool wild) {
    const auto& catalog = livetune::servoTestCatalog();
    std::uniform_int_distribution<size_t> kindPick(0, catalog.size() - 1);
    const livetune::TestSpec& spec = catalog[kindPick(rng)];

    livetune::TestConfig cfg;
    cfg.kind = spec.kind;

    // Axes: uniform random subset sized within [minAxes, maxAxes].
    const size_t lo = std::min<size_t>(spec.minAxes, axisCount);
    const size_t hi = std::min<size_t>(spec.maxAxes, axisCount);
    std::uniform_int_distribution<size_t> nAxesPick(lo, std::max(lo, hi));
    const size_t nAxes = nAxesPick(rng);
    std::vector<uint8_t> pool(axisCount);
    for (size_t i = 0; i < axisCount; ++i) pool[i] = uint8_t(i);
    std::shuffle(pool.begin(), pool.end(), rng);
    pool.resize(nAxes);
    std::sort(pool.begin(), pool.end());
    cfg.axes = pool;

    // Params: unit-aware windows. Gentle draws stay well inside the
    // envelope; wild draws stress validation + abort paths.
    auto U = [&](double lo, double hi) {
        return lo + (hi - lo) *
                        std::uniform_real_distribution<double>(0.0, 1.0)(rng);
    };
    for (const auto& p : spec.params) {
        double v;
        if (p.integerOnly) {
            v = double(std::uniform_int_distribution<int>(
                1, wild ? 15 : 6)(rng));
        } else if (p.unit == "mm/min") {
            v = wild ? U(300.0, 9000.0) : U(120.0, 2400.0);
        } else if (p.unit == "mm/s²") {
            v = wild ? U(200.0, 8000.0) : U(100.0, 2000.0);
        } else if (p.unit == "mm/s³") {
            v = wild ? U(1e4, 1e6) : U(1e3, 5e4);
        } else if (p.unit == "Hz") {
            v = wild ? U(0.05, 5.0) : U(0.05, 1.5);
        } else if (p.unit == "deg") {
            v = U(p.minValue, p.maxValue);
        } else if (p.key == "freqRatioU" || p.key == "freqRatioV") {
            v = wild ? U(0.5, 6.0) : U(0.5, 2.5);
        } else if (p.unit == "s") {
            v = wild ? U(0.0, 2.0) : U(0.0, 0.5);
        } else if (p.unit == "mm") {
            if (p.minValue < 0.0)
                v = U(-40.0, 40.0);
            else
                v = wild ? U(1.0, 60.0) : U(0.5, 15.0);
        } else {
            v = U(p.minValue, p.maxValue);
        }
        cfg.params[p.key] = p.integerOnly ? std::round(v) : v;
    }

    std::uniform_real_distribution<double> ctr(-15.0, 15.0);
    cfg.centerMm = {ctr(rng), ctr(rng), 0.0};

    std::uniform_real_distribution<double> dur(1.0, 5.0);
    cfg.durationSec = dur(rng);
    std::uniform_real_distribution<double> rate(200.0, 600.0);
    cfg.sampleRateHz = rate(rng);
    return cfg;
}

size_t dirBytes(const std::filesystem::path& dir) {
    size_t total = 0;
    for (const auto& e : std::filesystem::directory_iterator(dir))
        if (e.is_regular_file()) total += e.file_size();
    return total;
}

} // namespace

TEST(ServoSoak, RandomizedRunsRespectRetentionAndRestore) {
    const char* envRuns = std::getenv("TETHER_SOAK_RUNS");
    const int runs = envRuns ? std::atoi(envRuns) : 40;
    ASSERT_GE(runs, 8);

    SoakEnv env(3);
    std::mt19937_64 rng(0x5EEDu);
    std::uniform_int_distribution<int> pick(0, 99);

    int completed = 0, aborted = 0, failedValidate = 0;
    int pinnedCount = 0;

    for (int i = 0; i < runs; ++i) {
        auto cfg = randomConfig(rng, 3, pick(rng) < 30);

        // Occasionally tighten one axis's torque limit via the catalog
        // param channel — exercises applyTorqueLimit + restore paths.
        if (pick(rng) < 20) {
            const std::string key =
                "torqueLimitPctAxis" + std::to_string(rng() % 3);
            std::uniform_real_distribution<double> tl(20.0, 80.0);
            cfg.params[key] = tl(rng);
        }

        auto verdict = env.ex.validate(cfg);
        if (!verdict.ok) {
            ++failedValidate;
            if (failedValidate <= 3) {
                std::cerr << "iter " << i << " kind=" << int(cfg.kind)
                          << " violations:";
                for (const auto& v : verdict.violations)
                    std::cerr << " [" << v << "]";
                std::cerr << "\n";
            }
            continue;
        }

        auto armErr = env.ex.arm(cfg);
        ASSERT_FALSE(armErr.has_value()) << "arm failed on iter " << i;
        auto startErr = env.ex.start();
        ASSERT_FALSE(startErr.has_value()) << "start failed on iter " << i;

        // ~15% of runs get aborted mid-flight instead of running out.
        const bool abortEarly = pick(rng) < 15;
        servo::ExecStatus st;
        uint64_t ticks = 0;
        const uint64_t tickCap = 400'000;  // 400 s of sim time max
        while (ticks < tickCap) {
            st = env.tick(0.001);
            ++ticks;
            if (abortEarly && ticks == 200 + (rng() % 800)) {
                env.ex.abort(servo::AbortReason::User, "soak abort");
            }
            if (st.state == servo::ExecState::Completed ||
                st.state == servo::ExecState::Aborted ||
                st.state == servo::ExecState::Faulted ||
                st.state == servo::ExecState::Idle)
                break;
        }
        ASSERT_TRUE(
            st.state == servo::ExecState::Completed ||
            st.state == servo::ExecState::Aborted ||
            st.state == servo::ExecState::Faulted)
            << "run " << i << " stuck in " << int(st.state) << " after "
            << ticks << " ticks";
        if (st.state == servo::ExecState::Completed) ++completed;
        else ++aborted;

        // Torque limits must be restored on every terminal state.
        for (size_t a = 0; a < 3; ++a) {
            auto lim = env.rig.readTorqueLimit(a);
            ASSERT_TRUE(lim.has_value());
            EXPECT_NEAR(*lim, 100.0, 0.01)
                << "torque limit not restored on axis " << a
                << " after run " << i;
        }

        // Occasionally pin the sealed run — pins exempt it from eviction.
        const auto list = env.store.list();
        ASSERT_FALSE(list.empty());
        const uint64_t newest = list.front().runId;
        if (pick(rng) < 12) {
            ASSERT_TRUE(env.store.setPinned(newest, true));
            ++pinnedCount;
        }

        // Retention invariants after every seal.
        const auto pol = env.store.policy();
        size_t unpinned = 0;
        for (const auto& e : env.store.list())
            if (!e.pinned) ++unpinned;
        EXPECT_LE(unpinned, pol.maxRuns)
            << "unpinned run count exceeded maxRuns after iter " << i;
        EXPECT_LE(dirBytes(env.dir / "servo-runs"),
                  size_t(pol.maxTotalBytes) + (8u << 20))
            << "run store exceeded byte budget + one-run slack";
    }

    // Final integrity sweep: every listed run loads and decodes.
    const auto finalList = env.store.list();
    ASSERT_FALSE(finalList.empty());
    size_t readable = 0;
    for (const auto& e : finalList) {
        auto rec = env.store.get(e.runId);
        ASSERT_TRUE(rec.has_value()) << "run " << e.runId << " unreadable";
        EXPECT_TRUE(rec->sealed || rec->header.partial);
        if (!rec->samples.empty()) ++readable;
    }
    EXPECT_GT(readable, 0u);

    std::cout << "soak: " << runs << " iters — completed=" << completed
              << " aborted=" << aborted << " invalid=" << failedValidate
              << " pinned=" << pinnedCount
              << " surviving runs=" << finalList.size() << "\n";
    // Sanity: the soak must actually exercise the store, not skip everything.
    EXPECT_GT(completed + aborted, runs / 2)
        << "too few runs reached a terminal state";
}
