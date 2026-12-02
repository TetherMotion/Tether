/**
 * @file test_rt_platform.cpp
 * @brief Tests for CpuIsolation (runtime CPU claim allocator) and
 *        RtMemory (mlock sections + prefault + timer slack).
 *
 * Everything here is unprivileged-safe: claims are bookkeeping, mlock is
 * best-effort and only asserts when the environment permits it.
 */

#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#ifdef __linux__
#include <unistd.h>
#endif

#include "tether/platform/CpuIsolation.hpp"
#include "tether/platform/RtMemory.hpp"
#include "tether/platform/Platform.hpp"

using Tether::Platform::CpuIsolation;
using namespace Tether::Platform;

namespace {
CpuIsolation::Spec noIrqSpec() {
    CpuIsolation::Spec spec;
    spec.steer_irqs = false;   // unit tests must not rewrite host IRQ state
    return spec;
}
} // namespace

// ============================================================================
// CpuIsolation
// ============================================================================

class CpuIsolationTest : public ::testing::Test {
protected:
    void TearDown() override {
        CpuIsolation::instance().releaseAll();
    }
};

TEST_F(CpuIsolationTest, CpusetBackendDefaultsToAutoAndInactive) {
    CpuIsolation::Spec spec;
    EXPECT_EQ(spec.cpuset_backend, CpuIsolation::CpusetBackend::Auto);
    EXPECT_TRUE(spec.steer_irqs);
    EXPECT_FALSE(spec.isolate_siblings);
    EXPECT_EQ(CpuIsolation::backendName(CpuIsolation::CpusetBackend::Auto),
              std::string("auto"));
    EXPECT_EQ(CpuIsolation::backendName(CpuIsolation::CpusetBackend::CgroupV2),
              std::string("cgroup-v2"));
    EXPECT_EQ(CpuIsolation::backendName(CpuIsolation::CpusetBackend::CgroupV1),
              std::string("cgroup-v1"));
    EXPECT_FALSE(CpuIsolation::instance().activeCpusetBackend().has_value());
}

TEST_F(CpuIsolationTest, ReportsOnlineCpus) {
    auto& iso = CpuIsolation::instance();
    EXPECT_GE(iso.onlineCount(), 1);
    // Initially nothing claimed by this process (or left over).
    EXPECT_GE(iso.freeCount(), 1);
}

TEST_F(CpuIsolationTest, ClaimReturnsAValidCpu) {
    auto& iso = CpuIsolation::instance();
    if (iso.onlineCount() < 2) GTEST_SKIP() << "need >=2 CPUs for a claim";

    auto spec = noIrqSpec();
    auto c = iso.claim(spec);
    ASSERT_TRUE(c.valid());
    EXPECT_GE(c.cpu, 0);
    EXPECT_LT(c.cpu, 256);
    // The claim is visible in the registry.
    auto claimed = iso.claimedCpus();
    EXPECT_NE(std::find(claimed.begin(), claimed.end(), c.cpu),
              claimed.end());
}

TEST_F(CpuIsolationTest, NeverGrantsLastCpu) {
    auto& iso = CpuIsolation::instance();
    const int online = iso.onlineCount();
    if (online < 2) GTEST_SKIP() << "single-CPU system — nothing claimable";

    // Claim until refusal — the allocator must always refuse the last one.
    int granted = 0;
    for (int i = 0; i < online + 2; ++i) {
        auto c = iso.claim(noIrqSpec());
        if (!c.valid()) break;
        ++granted;
    }
    EXPECT_LE(granted, online - 1)
        << "allocator granted every online CPU — must keep one free";
    EXPECT_GE(iso.freeCount(), 1);
}

TEST_F(CpuIsolationTest, ExplicitRequestHonouredAndConflictDetected) {
    auto& iso = CpuIsolation::instance();
    if (iso.onlineCount() < 2) GTEST_SKIP();

    const int cpu = iso.onlineCount() - 1;  // last CPU: rarely CPU0
    auto spec = noIrqSpec();
    spec.requested_cpu = cpu;
    auto c = iso.claim(spec);
    ASSERT_TRUE(c.valid());
    EXPECT_EQ(c.cpu, cpu);

    // Second claim for the same CPU must be denied.
    auto dup = iso.claim(spec);
    EXPECT_FALSE(dup.valid());
}

TEST_F(CpuIsolationTest, SiblingReservationClaimsAndReleasesWholeCore) {
    auto& iso = CpuIsolation::instance();
    if (iso.onlineCount() < 4) GTEST_SKIP() << "need spare housekeeping CPUs";

    int target = -1;
    std::vector<int> topology;
    for (int c = 0; c < 256; ++c) {
        auto siblings = iso.threadSiblings(c);
        if (siblings.size() > 1) {
            target = c;
            topology = siblings;
            break;
        }
    }
    if (target < 0) GTEST_SKIP() << "no hyperthread siblings on this host";

    auto spec = noIrqSpec();
    spec.requested_cpu = target;
    spec.isolate_siblings = true;
    auto c = iso.claim(spec);
    ASSERT_TRUE(c.valid());
    EXPECT_EQ(c.cpu, target);
    ASSERT_FALSE(c.reserved_cpus.empty());
    EXPECT_NE(std::find(c.reserved_cpus.begin(), c.reserved_cpus.end(), target),
              c.reserved_cpus.end());

    if (iso.onlineCount() - static_cast<int>(topology.size()) >= 1) {
        for (int sib : topology) {
            EXPECT_NE(std::find(c.reserved_cpus.begin(), c.reserved_cpus.end(), sib),
                      c.reserved_cpus.end())
                << "sibling " << sib << " should be reserved when capacity allows";
        }
    }

    // Ancillary siblings are not independently claimable.
    for (int sib : c.reserved_cpus) {
        if (sib == target) continue;
        auto conflict_spec = noIrqSpec();
        conflict_spec.requested_cpu = sib;
        EXPECT_FALSE(iso.claim(conflict_spec).valid());
    }

    const auto held_before = iso.claimedCpus();
    for (int member : c.reserved_cpus) {
        EXPECT_NE(std::find(held_before.begin(), held_before.end(), member),
                  held_before.end());
    }

    iso.release(target);
    const auto held_after = iso.claimedCpus();
    for (int member : c.reserved_cpus) {
        EXPECT_EQ(std::find(held_after.begin(), held_after.end(), member),
                  held_after.end())
            << "releasing the primary must release sibling reservation " << member;
    }
}

TEST_F(CpuIsolationTest, SiblingAutoPickPrefersUncontendedPhysicalCore) {
    auto& iso = CpuIsolation::instance();
    if (iso.onlineCount() < 4) GTEST_SKIP() << "need multiple physical cores";

    // Use the first non-CPU0 logical CPU in scheduler order that has a
    // sibling.  The legacy allocator would pick this CPU first; sibling-aware
    // selection should skip it once its sibling is already occupied.
    int partial_primary = -1;
    std::vector<int> partial_core;
    for (int c = 1; c < 256; ++c) {
        auto siblings = iso.threadSiblings(c);
        if (siblings.size() > 1 && siblings.front() == c) {
            partial_primary = c;
            partial_core = siblings;
            break;
        }
    }
    if (partial_primary < 0) GTEST_SKIP() << "no suitable hyperthread siblings";

    // There must be at least one other complete physical core to prefer.
    bool another_core = false;
    for (int c = 0; c < 256; ++c) {
        auto siblings = iso.threadSiblings(c);
        if (!siblings.empty() && siblings.front() == c && siblings != partial_core) {
            another_core = true;
            break;
        }
    }
    if (!another_core) GTEST_SKIP() << "only one physical core visible";

    int blocker_cpu = -1;
    for (int sib : partial_core)
        if (sib != partial_primary) { blocker_cpu = sib; break; }
    ASSERT_GE(blocker_cpu, 0);

    auto blocker_spec = noIrqSpec();
    blocker_spec.requested_cpu = blocker_cpu;
    auto blocker = iso.claim(blocker_spec);
    ASSERT_TRUE(blocker.valid());

    auto spec = noIrqSpec();
    spec.isolate_siblings = true;
    auto c = iso.claim(spec);
    ASSERT_TRUE(c.valid());
    EXPECT_NE(c.cpu, partial_primary)
        << "sibling-aware auto-pick chose a physical core whose sibling was occupied";
    for (int member : c.reserved_cpus) {
        EXPECT_EQ(std::find(partial_core.begin(), partial_core.end(), member),
                  partial_core.end())
            << "sibling-aware auto-pick entered the partially occupied core";
    }
}

TEST_F(CpuIsolationTest, ReleaseReturnsCpuToPool) {
    auto& iso = CpuIsolation::instance();
    if (iso.onlineCount() < 2) GTEST_SKIP();

    auto c = iso.claim(noIrqSpec());
    ASSERT_TRUE(c.valid());
    const int before = iso.freeCount();
    iso.release(c.cpu);
    EXPECT_EQ(iso.freeCount(), before + 1);
    // Idempotent — releasing again is a no-op.
    iso.release(c.cpu);
    EXPECT_EQ(iso.freeCount(), before + 1);
}

TEST_F(CpuIsolationTest, ReleaseAllClearsEverything) {
    auto& iso = CpuIsolation::instance();
    if (iso.onlineCount() < 3) GTEST_SKIP();
    iso.claim(noIrqSpec());
    iso.claim(noIrqSpec());
    iso.releaseAll();
    EXPECT_TRUE(iso.claimedCpus().empty());
}

TEST_F(CpuIsolationTest, OfflineCpuRequestDenied) {
    auto& iso = CpuIsolation::instance();
    auto spec = noIrqSpec();
    spec.requested_cpu = 250;   // almost certainly not online
    // If the box genuinely has 251+ CPUs, pick one past the max instead.
    if (spec.requested_cpu < iso.onlineCount()) spec.requested_cpu = 255;
    auto c = iso.claim(spec);
    EXPECT_FALSE(c.valid());
}

// ============================================================================
// RtMemory
// ============================================================================

TEST(RtMemoryTest, PrefaultRegionIsHarmless) {
    // Unprivileged and always safe — just asserts it runs.
    auto buf = std::make_unique<uint8_t[]>(4 * 4096);
    prefaultMemory(buf.get(), 4 * 4096);
    buf[12345] = 42;
    EXPECT_EQ(buf[12345], 42);
}

TEST(RtMemoryTest, LockUnlockRegionBestEffort) {
    auto buf = std::make_unique<uint8_t[]>(4096);
    // mlock may fail without CAP_IPC_LOCK / RLIMIT_MEMLOCK — both are fine;
    // the contract is "best-effort, never fatal".
    const bool locked = lockMemory(buf.get(), 4096);
    if (locked) {
        EXPECT_TRUE(unlockMemory(buf.get(), 4096));
    }
    SUCCEED();
}

TEST(RtMemoryTest, LockAllBestEffort) {
    // Same contract — just exercise the call.
    (void)lockAllMemory();
    SUCCEED();
}

TEST(RtMemoryTest, PrefaultStackDoesNotCrash) {
    prefaultCurrentStack(64 * 1024);
    SUCCEED();
}

TEST(RtMemoryTest, TimerSlackApplies) {
    // 1ns slack — unprivileged, always succeeds on Linux.
    EXPECT_TRUE(setCurrentThreadTimerSlack(1));
}

TEST(RtMemoryTest, SchedDeadlineFallbackIsGraceful) {
    // SCHED_DEADLINE may be unavailable (policy/capability); the contract
    // is "returns false, caller falls back" — never crash.
    (void)setCurrentThreadDeadline(50'000, 100'000, 100'000);
    SUCCEED();
}

// ============================================================================
// RT-throttle probe (sched_rt_runtime_us) — drives the SchedClass::Auto
// resolution and the FIFO-on-shared-CPU warnings.
// ============================================================================

TEST(RtThrottleTest, ProbeMatchesKernelSysctl) {
    const int64_t v = rtThrottleRuntimeUs();
#ifdef __linux__
    std::ifstream f("/proc/sys/kernel/sched_rt_runtime_us");
    if (!f.is_open()) {
        // No RT throttle knob (non-RT kernel config) — probe must say so.
        EXPECT_EQ(v, -2);
        GTEST_SKIP() << "no sched_rt_runtime_us sysctl";
    }
    long long kernel = 0;
    f >> kernel;
    EXPECT_EQ(v, kernel);
#else
    EXPECT_EQ(v, -2);    // unsupported platform sentinel
#endif
}

TEST(RtThrottleTest, DisableFailsWithoutRoot) {
#ifdef __linux__
    if (geteuid() == 0) {
        // As root the write would succeed — and flip a host-global kernel
        // knob.  Never exercise the success path from a unit test.
        GTEST_SKIP() << "running as root — would mutate host sysctl";
    }
#endif
    EXPECT_FALSE(disableRtThrottle());
}
