/**
 * @file cpu_isolation_test.cpp
 * @brief Empirical scheduler-isolation test for Tether::Platform::CpuIsolation.
 *
 * The test deliberately uses an adversarial EXTERNAL process.  It pins that
 * process at the claimed CPU and runs three generated-load phases (0%, 50%
 * and 100% duty cycle) while measuring worker throughput and actual CPU
 * placement.  The noise process is forked before the cpuset is created so it
 * remains outside Tether's cgroup hierarchy.
 */

#include "tether/platform/CpuIsolation.hpp"
#include "tether/platform/IDeadlineTimer.hpp"
#include "tether/ethercat/RealtimeJitterMonitor.hpp"
#include "logging/Logger.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

#include <dirent.h>
#include <sched.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

using Tether::Platform::CpuIsolation;
using Clock = std::chrono::steady_clock;

namespace {

constexpr int kMaxCpus = 256;

enum class NoiseMode { Cpu, Memory };
enum class TestMode { CpuLoad, MemoryBandwidth, All };

struct Options {
    int cpu = -1;
    int baseline_ms = 700;
    int contend_ms = 1200;
    int cooldown_ms = 500;
    int mem_buffer_mb = 32;
    int cyclic_ms = 500;
    int cyclic_spin_us = 0;
    TestMode test_mode = TestMode::All;
    bool create_cpuset = true;
    bool steer_irqs = true;  // default: automatic best-effort steering
    bool isolate_siblings = false;
    bool report_only = false;
    CpuIsolation::CpusetBackend backend = CpuIsolation::CpusetBackend::Auto;
};

struct NoiseResult {
    int pin_rc = -1;
    int pin_errno = 0;
    int target_pin_attempts = 0;
    int target_pin_failures = 0;
    unsigned long long iterations = 0;
    unsigned long long samples[kMaxCpus] = {};
    char cgroup[160] = {};
};

struct PhaseResult {
    NoiseMode mode = NoiseMode::Cpu;
    int load_percent = 0;
    int duration_ms = 0;
    bool noise_ok = false;
    double worker_rate = 0.0;
    double retention = 0.0;
    double noise_rate = 0.0;
    unsigned long long noise_iterations = 0;
    unsigned long long noise_total = 0;
    unsigned long long noise_target = 0;
    double noise_target_fraction = 0.0;
    unsigned long long worker_total = 0;
    unsigned long long worker_target = 0;
    unsigned long long worker_off_target = 0;
    NoiseResult noise;
};

// Snapshot of one cyclic latency/jitter measurement window.  Written by the
// worker thread, published through cyclic_stats_ready (release/acquire).
struct CyclicSnapshot {
    uint64_t cycles = 0;
    uint64_t missed = 0;          // wake lateness >= one full period
    uint64_t latency_sum_ns = 0;
    uint64_t max_latency_ns = 0;
    uint32_t max_jitter_us = 0;   // EtherCAT::RealtimeJitterMonitor criteria
    uint32_t avg_jitter_us = 0;
    uint64_t jitter_warn = 0;     // |period error| > 50% of period
    uint64_t jitter_crit = 0;     // |period error| > 200% of period
};

// One cyclic latency/jitter measurement: the worker runs an absolute-timer
// periodic loop at rate_hz while the noise process applies load_percent of
// the given noise mode.
struct CyclicResult {
    NoiseMode mode = NoiseMode::Cpu;
    int load_percent = 0;
    int rate_hz = 0;
    int duration_ms = 0;
    bool noise_ok = false;
    bool measured = false;
    CyclicSnapshot stats;
    double avg_latency_us = 0.0;
    double max_latency_us = 0.0;
    unsigned long long noise_target = 0;
    unsigned long long noise_total = 0;
    unsigned long long worker_total = 0;
    unsigned long long worker_off_target = 0;
};

struct Burner {
    std::atomic<unsigned long long> iterations{0};
    std::atomic<unsigned long long> samples[kMaxCpus];
    std::string cgroup;
    std::atomic<bool> sample_enabled{true};

    // Mode machine: the main thread arms cyclic mode (period + stats reset),
    // the worker measures, then publishes into cyclic_stats.
    std::atomic<int> mode{0};  // 0 = busy burn, 1 = cyclic realtime loop
    std::atomic<uint64_t> cyclic_period_ns{0};
    std::atomic<uint64_t> cyclic_spin_ns{0};
    std::atomic<bool> cyclic_stats_ready{false};
    CyclicSnapshot cyclic_stats;

    Burner() {
        for (int i = 0; i < kMaxCpus; ++i) samples[i].store(0);
    }

    void sampleCpu() {
        if (!sample_enabled.load(std::memory_order_relaxed)) return;
        const int c = sched_getcpu();
        if (c >= 0 && c < kMaxCpus)
            samples[c].fetch_add(1, std::memory_order_relaxed);
    }

    // Periodic realtime loop built on the SAME primitives as the production
    // cyclic execution path: EtherCAT::Platform::createDeadlineTimer() /
    // createHybridDeadlineTimer() (clock_nanosleep TIMER_ABSTIME, optionally
    // with a spin tail) plus EtherCAT::RealtimeJitterMonitor criteria
    // (warning = 50% of period, critical = 200%).  Wake latency is
    // tick.woke_ns - tick.deadline_ns; overrun deadlines come from
    // tick.missed, exactly as CyclicExecutive counts them.
    void cyclicRun() {
        const uint64_t period_ns = cyclic_period_ns.load(std::memory_order_relaxed);
        if (period_ns == 0) return;
        EtherCAT::JitterConfig cfg =
            EtherCAT::JitterConfig::defaults(static_cast<uint32_t>(period_ns / 1000));
        cfg.log_interval_cycles = 0;  // stats are collected directly
        EtherCAT::RealtimeJitterMonitor mon(cfg, "iso");

        const uint64_t spin_ns = cyclic_spin_ns.load(std::memory_order_relaxed);
        std::unique_ptr<EtherCAT::Platform::IDeadlineTimer> timer =
            spin_ns > 0 ? EtherCAT::Platform::createHybridDeadlineTimer(spin_ns)
                        : EtherCAT::Platform::createDeadlineTimer();
        if (!timer || !timer->start(period_ns)) {
            cyclic_stats = CyclicSnapshot{};
            cyclic_stats_ready.store(true, std::memory_order_release);
            return;
        }

        CyclicSnapshot snap{};
        unsigned long long x = 0x9e3779b97f4a7c15ULL;
        while (mode.load(std::memory_order_relaxed) == 1 &&
               !stop.load(std::memory_order_relaxed)) {
            EtherCAT::Platform::IDeadlineTimer::Tick tick{};
            if (!timer->waitNext(tick)) break;

            const uint64_t lateness = tick.woke_ns >= tick.deadline_ns
                ? tick.woke_ns - tick.deadline_ns : 0;
            ++snap.cycles;
            snap.latency_sum_ns += lateness;
            if (lateness > snap.max_latency_ns) snap.max_latency_ns = lateness;
            snap.missed += tick.missed;
            mon.recordCycle(tick.woke_ns);
            sampleCpu();
            // A small fixed amount of per-cycle work so the loop resembles a
            // real cyclic control task rather than a pure sleeper.
            for (int i = 0; i < 256; ++i) {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
            }
            if (x == 42) std::cerr << "";
        }
        timer->requestStop();

        const EtherCAT::JitterStats js = mon.getStats();
        snap.max_jitter_us = js.max_jitter_us;
        snap.avg_jitter_us = js.avg_jitter_us;
        snap.jitter_warn = js.warning_count;
        snap.jitter_crit = js.critical_count;
        cyclic_stats = snap;
        cyclic_stats_ready.store(true, std::memory_order_release);
    }

    void run() {
        unsigned long long local = 0;
        unsigned long long x = 0x9e3779b97f4a7c15ULL;
        while (!stop.load(std::memory_order_relaxed)) {
            if (mode.load(std::memory_order_relaxed) == 1) {
                iterations.store(local, std::memory_order_relaxed);
                cyclicRun();
                continue;
            }
            for (int i = 0; i < 1024; ++i) {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                ++local;
            }
            iterations.store(local, std::memory_order_relaxed);
            sampleCpu();
            if (x == 42) std::cerr << "";   // keep the integer loop alive
        }
        iterations.store(local, std::memory_order_relaxed);
        cgroup = readFirstLine("/proc/thread-self/cgroup");
    }

    std::atomic<bool> stop{false};

    static std::string readFirstLine(const char* path) {
        std::ifstream f(path);
        std::string s;
        std::getline(f, s);
        return s;
    }
};

// Ping-pongs two large buffers with non-temporal stores so each pass reads
// data that was written around the cache hierarchy rather than retained in it.
struct MemoryBurner {
    explicit MemoryBurner(size_t size) : size_(size) {
        int flags = MAP_PRIVATE | MAP_ANONYMOUS;
#ifdef MAP_POPULATE
        flags |= MAP_POPULATE;
#endif
        front_ = mmap(nullptr, size_, PROT_READ | PROT_WRITE, flags, -1, 0);
        if (front_ == MAP_FAILED) { front_ = nullptr; return; }
        back_ = mmap(nullptr, size_, PROT_READ | PROT_WRITE, flags, -1, 0);
        if (back_ == MAP_FAILED) {
            munmap(front_, size_);
            front_ = nullptr;
            return;
        }
        madvise(front_, size_, MADV_HUGEPAGE);
        madvise(back_, size_, MADV_HUGEPAGE);
    }

    ~MemoryBurner() {
        if (front_ && front_ != MAP_FAILED) munmap(front_, size_);
        if (back_ && back_ != MAP_FAILED) munmap(back_, size_);
    }

    MemoryBurner(const MemoryBurner&) = delete;
    MemoryBurner& operator=(const MemoryBurner&) = delete;

    bool ok() const { return front_ != nullptr && back_ != nullptr; }

    unsigned long long pass() {
        char* src = static_cast<char*>(front_);
        char* dst = static_cast<char*>(back_);
#if defined(__SSE2__)
        for (size_t off = 0; off + 64 <= size_; off += 64) {
            const __m128i a0 = _mm_load_si128(
                reinterpret_cast<const __m128i*>(src + off));
            const __m128i a1 = _mm_load_si128(
                reinterpret_cast<const __m128i*>(src + off + 16));
            const __m128i a2 = _mm_load_si128(
                reinterpret_cast<const __m128i*>(src + off + 32));
            const __m128i a3 = _mm_load_si128(
                reinterpret_cast<const __m128i*>(src + off + 48));
            _mm_stream_si128(reinterpret_cast<__m128i*>(dst + off), a0);
            _mm_stream_si128(reinterpret_cast<__m128i*>(dst + off + 16), a1);
            _mm_stream_si128(reinterpret_cast<__m128i*>(dst + off + 32), a2);
            _mm_stream_si128(reinterpret_cast<__m128i*>(dst + off + 48), a3);
        }
        if (size_ % 64 != 0)
            std::memcpy(dst + (size_ / 64) * 64,
                        src + (size_ / 64) * 64,
                        size_ % 64);
        _mm_sfence();
#else
        std::memcpy(dst, src, size_);
#endif
        std::swap(front_, back_);
        return size_;
    }

    void burnUntil(Clock::time_point until, NoiseResult& result) {
        while (Clock::now() < until) {
            result.iterations += pass();
            const int cpu = sched_getcpu();
            if (cpu >= 0 && cpu < kMaxCpus)
                ++result.samples[cpu];
        }
    }

private:
    void* front_ = nullptr;
    void* back_ = nullptr;
    size_t size_ = 0;
};

std::string firstLine(const std::string& path) {
    std::ifstream f(path);
    std::string s;
    std::getline(f, s);
    return s;
}

bool exists(const std::string& path) {
    return access(path.c_str(), F_OK) == 0;
}

bool cgroupWithPrefixExists(const std::string& prefix) {
    DIR* d = opendir("/sys/fs/cgroup");
    if (!d) return false;
    bool found = false;
    while (dirent* de = readdir(d)) {
        if (prefix == de->d_name ||
            std::string(de->d_name).rfind(prefix, 0) == 0) {
            found = true;
            break;
        }
    }
    closedir(d);
    return found;
}

unsigned long long capabilityField(const char* field) {
    std::ifstream f("/proc/self/status");
    std::string key;
    while (f >> key) {
        if (key == field) {
            std::string hex;
            f >> hex;
            return std::strtoull(hex.c_str(), nullptr, 16);
        }
        std::string rest;
        std::getline(f, rest);
    }
    return 0;
}

std::string noNewPrivsState() {
    std::ifstream f("/proc/self/status");
    std::string line;
    while (std::getline(f, line)) {
        if (line.rfind("NoNewPrivs:", 0) != 0) continue;
        std::string v = line.substr(line.find(':') + 1);
        while (!v.empty() && (v.front() == ' ' || v.front() == '\t')) v.erase(v.begin());
        return v;
    }
    return "?";
}

bool hasCapDacOverride() {
    constexpr unsigned long long kCapDacOverride = 1ULL << 1;
    return (capabilityField("CapEff:") & kCapDacOverride) != 0;
}

bool capabilityEnabled(const char* field) {
    constexpr unsigned long long kCapDacOverride = 1ULL << 1;
    return (capabilityField(field) & kCapDacOverride) != 0;
}

std::string capDacState() {
    std::ostringstream out;
    out << "eff=" << (capabilityEnabled("CapEff:") ? 1 : 0)
        << " prm=" << (capabilityEnabled("CapPrm:") ? 1 : 0)
        << " inh=" << (capabilityEnabled("CapInh:") ? 1 : 0)
        << " amb=" << (capabilityEnabled("CapAmb:") ? 1 : 0)
        << " no_new_privs=" << noNewPrivsState();
    return out.str();
}

std::string affinityString() {
    cpu_set_t set;
    CPU_ZERO(&set);
    if (sched_getaffinity(0, sizeof(set), &set) != 0) return "<error>";
    std::string out;
    for (int i = 0; i < CPU_SETSIZE && i < kMaxCpus; ++i) {
        if (!CPU_ISSET(i, &set)) continue;
        if (!out.empty()) out += ',';
        out += std::to_string(i);
    }
    return out.empty() ? "<empty>" : out;
}

std::string joinCpus(const std::vector<int>& cpus) {
    std::string out;
    for (int c : cpus) {
        if (!out.empty()) out += ',';
        out += std::to_string(c);
    }
    return out.empty() ? "<none>" : out;
}

using SampleCounts = std::vector<unsigned long long>;

SampleCounts snapshotSamples(const std::atomic<unsigned long long>* samples) {
    SampleCounts out(kMaxCpus);
    for (int i = 0; i < kMaxCpus; ++i)
        out[i] = samples[i].load(std::memory_order_relaxed);
    return out;
}

SampleCounts sampleDelta(const SampleCounts& before,
                         const SampleCounts& after) {
    SampleCounts out(kMaxCpus, 0);
    for (int i = 0; i < kMaxCpus; ++i)
        out[i] = after[i] > before[i] ? after[i] - before[i] : 0;
    return out;
}

unsigned long long sumSamples(const SampleCounts& samples) {
    unsigned long long total = 0;
    for (const auto n : samples) total += n;
    return total;
}

unsigned long long sumReservedSamples(const SampleCounts& samples,
                                      const std::vector<int>& reserved,
                                      int fallback_cpu) {
    unsigned long long total = 0;
    if (reserved.empty()) {
        return fallback_cpu >= 0 && fallback_cpu < kMaxCpus
                   ? samples[fallback_cpu] : 0;
    }
    for (int cpu : reserved) {
        if (cpu >= 0 && cpu < kMaxCpus) total += samples[cpu];
    }
    return total;
}

bool writeAll(int fd, const void* data, size_t size) {
    const char* p = static_cast<const char*>(data);
    while (size) {
        const ssize_t n = write(fd, p, size);
        if (n <= 0) return false;
        p += n;
        size -= static_cast<size_t>(n);
    }
    return true;
}

bool readAll(int fd, void* data, size_t size) {
    char* p = static_cast<char*>(data);
    while (size) {
        const ssize_t n = read(fd, p, size);
        if (n <= 0) return false;
        p += n;
        size -= static_cast<size_t>(n);
    }
    return true;
}

bool sendNoiseCommand(int fd, NoiseMode mode,
                      const std::vector<int>& targets,
                      int duration_ms, int load_percent,
                      int mem_buffer_mb) {
    const std::string command = "RUN " +
        std::string(mode == NoiseMode::Memory ? "MEMORY" : "CPU") + " " +
        joinCpus(targets) + " " +
        std::to_string(duration_ms) + " " +
        std::to_string(load_percent) + " " +
        std::to_string(mem_buffer_mb) + "\n";
    return writeAll(fd, command.data(), command.size());
}

double measureRate(Burner& burner, int ms) {
    const auto t0 = Clock::now();
    const auto c0 = burner.iterations.load(std::memory_order_relaxed);
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    const auto t1 = Clock::now();
    const auto c1 = burner.iterations.load(std::memory_order_relaxed);
    const double sec = std::chrono::duration<double>(t1 - t0).count();
    return sec > 0.0 ? static_cast<double>(c1 - c0) / sec : 0.0;
}

NoiseResult burnNoise(const std::vector<int>& targets, int duration_ms,
                      int load_percent, NoiseMode mode, MemoryBurner* memory) {
    NoiseResult r;
    if (targets.empty()) return r;

    // Probe every requested target once.  On a hard isolated cpuset each
    // target outside the caller's effective cpuset fails with EINVAL; in the
    // affinity-only control case these requests succeed.
    for (size_t i = 0; i < targets.size(); ++i) {
        cpu_set_t one;
        CPU_ZERO(&one);
        CPU_SET(targets[i], &one);
        const int rc = sched_setaffinity(0, sizeof(one), &one);
        if (i == 0) {
            r.pin_rc = rc;
            r.pin_errno = rc == 0 ? 0 : errno;
        }
        ++r.target_pin_attempts;
        if (rc != 0) ++r.target_pin_failures;
    }

    // Rotate across the whole reservation group.  This makes the test
    // adversarial for the primary logical CPU and, when enabled, its
    // hyperthread siblings rather than only proving primary-CPU isolation.
    size_t target_index = 0;
    cpu_set_t first;
    CPU_ZERO(&first);
    CPU_SET(targets[0], &first);
    sched_setaffinity(0, sizeof(first), &first);
    auto next_switch = Clock::now() + std::chrono::milliseconds(10);
    auto rotate_target = [&] {
        if (targets.size() <= 1 || Clock::now() < next_switch) return;
        target_index = (target_index + 1) % targets.size();
        cpu_set_t one;
        CPU_ZERO(&one);
        CPU_SET(targets[target_index], &one);
        sched_setaffinity(0, sizeof(one), &one);
        next_switch = Clock::now() + std::chrono::milliseconds(10);
    };

    unsigned long long x = 0x243f6a8885a308d3ULL;
    const auto deadline = Clock::now() + std::chrono::milliseconds(duration_ms);
    const int clamped_load = std::clamp(load_percent, 0, 100);

    auto burn_until = [&](Clock::time_point until) {
        if (mode == NoiseMode::Memory) {
            while (memory && Clock::now() < until) {
                rotate_target();
                const auto slice_end = std::min(
                    Clock::now() + std::chrono::milliseconds(5), until);
                memory->burnUntil(slice_end, r);
            }
            return;
        }
        while (Clock::now() < until) {
            rotate_target();
            for (int i = 0; i < 1024; ++i) {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                ++r.iterations;
            }
            const int c = sched_getcpu();
            if (c >= 0 && c < kMaxCpus) ++r.samples[c];
            if (x == 42) _exit(90);   // impossible; keeps the loop observable
        }
    };

    if (clamped_load == 0) {
        while (Clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } else {
        constexpr int kCycleMs = 20;
        const int on_ms = clamped_load * kCycleMs / 100;
        while (Clock::now() < deadline) {
            const auto cycle_end = std::min(
                Clock::now() + std::chrono::milliseconds(kCycleMs), deadline);
            const auto work_end = std::min(
                Clock::now() + std::chrono::milliseconds(on_ms), cycle_end);
            burn_until(work_end);
            const auto now = Clock::now();
            if (now < cycle_end) {
                const auto off_ms = std::chrono::duration_cast<
                    std::chrono::milliseconds>(cycle_end - now).count();
                if (off_ms > 0)
                    std::this_thread::sleep_for(std::chrono::milliseconds(off_ms));
            }
        }
    }

    std::string cg = Burner::readFirstLine("/proc/thread-self/cgroup");
    strncpy(r.cgroup, cg.c_str(), sizeof(r.cgroup) - 1);
    return r;
}

bool parseNoiseMode(const std::string& text, NoiseMode& out) {
    if (text == "CPU" || text == "cpu") { out = NoiseMode::Cpu; return true; }
    if (text == "MEM" || text == "MEMORY" || text == "memory" ||
        text == "BANDWIDTH" || text == "bandwidth") {
        out = NoiseMode::Memory;
        return true;
    }
    return false;
}

void noiseChildMain(int start_fd, int result_fd) {
    std::unique_ptr<MemoryBurner> memory;
    char line[224];
    size_t len = 0;
    for (;;) {
        char ch = 0;
        const ssize_t n = read(start_fd, &ch, 1);
        if (n <= 0) return;
        if (ch == '\n') {
            line[len] = '\0';
            len = 0;
            if (std::strcmp(line, "QUIT") == 0) return;
            if (std::strncmp(line, "RUN ", 4) != 0) _exit(4);

            std::istringstream in(line + 4);
            std::string mode_text;
            std::string targets_text;
            int duration_ms = 0;
            int load_percent = 0;
            int mem_buffer_mb = 0;
            if (!(in >> mode_text >> targets_text >> duration_ms >>
                  load_percent >> mem_buffer_mb)) _exit(4);
            NoiseMode mode = NoiseMode::Cpu;
            if (!parseNoiseMode(mode_text, mode) || duration_ms <= 0 ||
                load_percent < 0 || load_percent > 100 || mem_buffer_mb <= 0)
                _exit(4);
            std::vector<int> targets;
            std::istringstream target_stream(targets_text);
            std::string token;
            while (std::getline(target_stream, token, ',')) {
                if (!token.empty()) targets.push_back(std::atoi(token.c_str()));
            }
            if (targets.empty()) _exit(5);
            if (mode == NoiseMode::Memory && !memory) {
                memory = std::make_unique<MemoryBurner>(
                    static_cast<size_t>(mem_buffer_mb) * 1024 * 1024);
                if (!memory->ok()) _exit(7);
            }

            NoiseResult result = burnNoise(targets, duration_ms, load_percent,
                                           mode, memory.get());
            if (!writeAll(result_fd, &result, sizeof(result))) _exit(6);
            continue;
        }
        if (ch == '\r') continue;
        if (len + 1 < sizeof(line)) line[len++] = ch;
    }
}

void usage(const char* argv0) {
    std::cout <<
        "usage: " << argv0 << " [options]\n"
        "  --cpu N              exact CPU to claim (default: auto-pick)\n"
        "  --backend auto|v2|v1 cpuset backend (default: auto = v2, then v1)\n"
        "  --baseline-ms N      uncontended measurement window (700)\n"
        "  --contend-ms N       duration of each 0%/50%/100% load phase (1200)\n"
        "  --cooldown-ms N      post-load measurement window (500)\n"
        "  --mode MODE          cpu, memory/bandwidth, or all (default: all)\n"
        "  --mem-buffer-mb N    per-buffer size for memory-bandwidth phases (32)\n"
        "  --cyclic-ms N        per-phase cyclic latency/jitter window (500, 0 = disable)\n"
        "  --cyclic-spin-us N   hybrid timer spin tail per cycle (0 = pure sleep)\n"
        "  --no-cpuset          disable cpuset creation (affinity-only control)\n"
        "  --isolate-siblings   reserve/isolate the CPU's hyperthread siblings too\n"
        "  --steer-irqs         explicitly enable IRQ steering (default: auto/best-effort)\n"
        "  --no-steer-irqs      disable IRQ steering/restoration\n"
        "  --report-only        always exit 0 after printing the verdict\n"
        "  -h, --help           this help\n"
        "\nHard cgroup isolation needs cgroupfs write access, normally root or\n"
        "CAP_DAC_OVERRIDE.  Direct mode:\n"
        "  runec-cpuisolate ./build/bin/cpu_isolation_test\n"
        "High-security broker mode (the test runs without CAP_DAC_OVERRIDE):\n"
        "  runec-cpuisolate tether-cpuisolate-wrapper -- ./build/bin/cpu_isolation_test\n"
        "\nThe proof test runs CPU-load and memory-bandwidth phases at 0%, 50% and\n"
        "100% generated load against the claimed CPU.  Each phase measures worker\n"
        "throughput retention and, independently, cyclic wake latency and period\n"
        "jitter of a 1/4/10 kHz realtime loop (Tether RealtimeJitterMonitor\n"
        "criteria: warning = 50% of period, critical = 200%).  Exit 0 means hard\n"
        "isolation was active and the external process executed zero times on\n"
        "the reserved CPUs; exit 2 means interference was observed or isolation\n"
        "was unavailable.\n";
}

bool parseBackend(const std::string& s, CpuIsolation::CpusetBackend& out) {
    using B = CpuIsolation::CpusetBackend;
    if (s == "auto") { out = B::Auto; return true; }
    if (s == "v2" || s == "cgroup-v2") { out = B::CgroupV2; return true; }
    if (s == "v1" || s == "cgroup-v1") { out = B::CgroupV1; return true; }
    return false;
}

bool parseTestMode(const std::string& s, TestMode& out) {
    if (s == "cpu" || s == "load") { out = TestMode::CpuLoad; return true; }
    if (s == "memory" || s == "bandwidth" || s == "mem") {
        out = TestMode::MemoryBandwidth;
        return true;
    }
    if (s == "all") { out = TestMode::All; return true; }
    return false;
}

std::string yesNo(bool value) { return value ? "yes" : "no"; }

std::string displayValue(const std::string& value) {
    return value.empty() ? "<none>" : value;
}

bool colorEnabled() {
    static const bool enabled = isatty(STDOUT_FILENO) != 0 &&
        std::getenv("NO_COLOR") == nullptr;
    return enabled;
}

std::string paint(const char* code, const std::string& text) {
    if (!colorEnabled() || !code || !*code) return text;
    return std::string("\x1b[") + code + "m" + text + "\x1b[0m";
}

std::string lowerTrimmed(const std::string& text) {
    size_t first = 0;
    while (first < text.size() && std::isspace(static_cast<unsigned char>(text[first]))) ++first;
    size_t last = text.size();
    while (last > first && std::isspace(static_cast<unsigned char>(text[last - 1]))) --last;
    std::string out;
    for (size_t i = first; i < last; ++i)
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(text[i]))));
    return out;
}

std::string colorizeCell(const std::string& text) {
    const std::string key = lowerTrimmed(text);
    if (key == "pass" || key == "ok" || key == "active" || key == "obtained" ||
        key == "clean" || key == "isolated" || key == "scheduler-isolated" ||
        key == "success")
        return paint("32", text);
    if (key == "fail" || key == "failed" || key == "unavailable" ||
        key == "interference" || key == "isolation-unavailable" ||
        key == "worker-placement-failed" || key == "noise-failed" ||
        key == "test-incomplete" || key == "deadline-missed" ||
        key == "critical-jitter" || key == "worker-off-target" ||
        key == "measurement-failed")
        return paint("31", text);
    if (key == "warn" || key == "warning" || key == "action" || key == "observed" ||
        key == "target set")
        return paint("33", text);
    if (key == "info" || key == "n/a" || key == "inactive")
        return paint("2", text);
    return text;
}

std::string formatRate(double iterations_per_second) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(3)
        << iterations_per_second / 1e6 << " M/s";
    return out.str();
}

std::string formatPercent(double fraction, int precision = 2) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(precision)
        << fraction * 100.0 << " %";
    return out.str();
}

std::string testModeName(TestMode mode) {
    switch (mode) {
        case TestMode::CpuLoad: return "cpu-load";
        case TestMode::MemoryBandwidth: return "memory-bandwidth";
        case TestMode::All: return "all";
    }
    return "unknown";
}

std::string formatNoiseRate(const PhaseResult& phase) {
    std::ostringstream out;
    if (phase.mode == NoiseMode::Memory) {
        out << std::fixed << std::setprecision(1)
            << phase.noise_rate / (1024.0 * 1024.0) << " MiB/s";
    } else {
        out << std::fixed << std::setprecision(3)
            << phase.noise_rate / 1e6 << " M iter/s";
    }
    return out.str();
}

std::string phaseActivity(const PhaseResult& phase) {
    if (!phase.noise_ok) return "<failed>";
    return formatNoiseRate(phase);
}

std::string formatCallResult(int rc, int error) {
    if (rc == 0) return "0 (success)";
    return std::to_string(rc) + " (" + strerror(error) + ")";
}

std::string interpretRetention(double ratio) {
    if (ratio >= 0.98) return "near baseline";
    if (ratio >= 0.90) return "small throughput loss";
    if (ratio >= 0.75) return "moderate throughput loss";
    return "large throughput loss";
}

std::string interpretRecovery(double ratio) {
    if (ratio >= 0.98) return "returned to baseline";
    if (ratio >= 0.90) return "mostly recovered";
    return "partially recovered";
}

size_t utf8Width(const std::string& text) {
    size_t width = 0;
    for (size_t i = 0; i < text.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if (c == 0x1B && i + 1 < text.size() && text[i + 1] == '[') {
            size_t j = i + 2;
            while (j < text.size() &&
                   !(text[j] >= '@' && text[j] <= '~')) ++j;
            i = j;
            continue;
        }
        if ((c & 0xC0) != 0x80) ++width;
    }
    return width;
}

std::string padCell(const std::string& text, size_t width, bool right_align) {
    const size_t used = utf8Width(text);
    const size_t padding = used < width ? width - used : 0;
    const std::string fill(padding, ' ');
    return right_align ? fill + text : text + fill;
}

void printHeading(const std::string& title) {
    std::cout << "\n" << paint("1;36", title) << "\n";
}

void printTable(const std::string& title,
                const std::vector<std::string>& headers,
                const std::vector<std::vector<std::string>>& rows,
                const std::vector<bool>& right_align = {}) {
    if (headers.empty()) return;

    std::vector<std::vector<std::string>> all_rows;
    all_rows.reserve(rows.size() + 1);
    all_rows.push_back(headers);
    for (const auto& row : rows) {
        std::vector<std::string> normalized(headers.size());
        for (size_t i = 0; i < headers.size(); ++i)
            normalized[i] = i < row.size() ? row[i] : "";
        all_rows.push_back(std::move(normalized));
    }

    std::vector<size_t> widths(headers.size(), 0);
    for (const auto& row : all_rows) {
        for (size_t i = 0; i < headers.size(); ++i)
            widths[i] = std::max(widths[i], utf8Width(row[i]));
    }

    auto border = [&](const char* left, const char* junction,
                      const char* right) {
        std::string line;
        line += left;
        for (size_t i = 0; i < headers.size(); ++i) {
            for (size_t j = 0; j < widths[i] + 2; ++j) line += "─";
            line += (i + 1 == headers.size() ? right : junction);
        }
        std::cout << paint("2;34", line) << '\n';
    };

    auto print_row = [&](const std::vector<std::string>& row, bool header) {
        std::cout << paint("2;34", "│");
        for (size_t i = 0; i < headers.size(); ++i) {
            const bool right = i < right_align.size() && right_align[i];
            if (header) {
                std::cout << ' ' << paint("1", padCell(row[i], widths[i], right))
                          << ' ' << paint("2;34", "│");
            } else {
                std::cout << ' ' << padCell(colorizeCell(row[i]), widths[i], right)
                          << ' ' << paint("2;34", "│");
            }
        }
        std::cout << '\n';
    };

    std::cout << '\n' << paint("1;36", title) << '\n';
    border("┌", "┬", "┐");
    print_row(all_rows.front(), true);
    border("├", "┼", "┤");
    for (size_t i = 1; i < all_rows.size(); ++i) print_row(all_rows[i], false);
    border("└", "┴", "┘");
}

std::string phaseStatus(const PhaseResult& phase, bool hard_isolated);
std::string overallVerdict(bool hard_isolated, bool worker_placement_ok,
                           unsigned long long noise_target_total);
std::string verdictExplanation(const std::string& verdict);

void printPhaseTable(NoiseMode mode, const std::vector<PhaseResult>& phases,
                     bool hard_isolated) {
    std::vector<std::vector<std::string>> rows;
    for (const auto& phase : phases) {
        if (phase.mode != mode) continue;
        rows.push_back({
            std::to_string(phase.load_percent) + " %",
            std::to_string(phase.duration_ms) + " ms",
            phaseActivity(phase),
            std::to_string(phase.noise_target),
            std::to_string(phase.noise_total),
            formatPercent(phase.noise_target_fraction),
            formatRate(phase.worker_rate),
            formatPercent(phase.retention) + " (" + interpretRetention(phase.retention) + ")",
            std::to_string(phase.worker_off_target) + "/" +
                std::to_string(phase.worker_total),
            phaseStatus(phase, hard_isolated),
        });
    }
    if (rows.empty()) return;
    printTable(mode == NoiseMode::Memory
                   ? "Memory-bandwidth load phases"
                   : "CPU-load phases",
               {"Load", "Duration", "Noise activity", "Noise on reserved",
                "Noise total", "Reserved %", "Worker rate", "Retention",
                "Worker off-target", "Result"},
               rows,
               {false, true, true, true, true, true, true, true, true, false});
}

std::string cyclicStatus(const CyclicResult& cr, bool hard_isolated);

std::string formatUs(double us, int precision = 1) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(precision) << us << " µs";
    return out.str();
}

std::string formatRateHz(int rate_hz) {
    std::ostringstream out;
    out << (rate_hz / 1000) << " kHz";
    return out.str();
}

void printCyclicTable(const std::vector<CyclicResult>& results,
                      bool hard_isolated) {
    std::vector<std::vector<std::string>> rows;
    for (const auto& cr : results) {
        rows.push_back({
            cr.mode == NoiseMode::Memory ? "memory" : "cpu",
            std::to_string(cr.load_percent) + " %",
            formatRateHz(cr.rate_hz),
            cr.measured ? std::to_string(cr.stats.cycles) : "<none>",
            cr.measured ? formatUs(cr.avg_latency_us) : "<none>",
            cr.measured ? formatUs(cr.max_latency_us) : "<none>",
            cr.measured ? std::to_string(cr.stats.missed) : "<none>",
            cr.measured ? formatUs(cr.stats.avg_jitter_us) : "<none>",
            cr.measured ? formatUs(cr.stats.max_jitter_us) : "<none>",
            cr.measured ? std::to_string(cr.stats.jitter_warn) : "<none>",
            cr.measured ? std::to_string(cr.stats.jitter_crit) : "<none>",
            cyclicStatus(cr, hard_isolated),
        });
    }
    if (rows.empty()) return;
    printTable("Cyclic latency & jitter (production deadline timer + "
               "RealtimeJitterMonitor criteria)",
               {"Noise", "Load", "Rate", "Cycles", "Avg latency", "Max latency",
                "Missed", "Avg jitter", "Max jitter", "Warn", "Crit", "Result"},
               rows,
               {false, true, true, true, true, true, true, true, true, true,
                true, false});
}

struct CapturedLog {
    Tether::Platform::LogLevel level;
    std::string tag;
    std::string message;
};

class LogCapture {
public:
    void install() {
        Tether::Platform::Logger::instance().setHandler(
            [this](Tether::Platform::LogLevel level, const char* tag,
                   const char* message) {
                if (level != Tether::Platform::LogLevel::Warn &&
                    level != Tether::Platform::LogLevel::Error) return;
                // rt_jitter per-cycle alerts are quantified in the cyclic
                // latency/jitter table; logging them again here would only
                // spam thousands of near-identical rows at high cycle rates.
                if (tag && std::string(tag) == "rt_jitter") return;
                std::lock_guard<std::mutex> lock(mutex_);
                entries_.push_back({level,
                                    tag ? tag : "",
                                    message ? message : ""});
            });
    }

    std::vector<CapturedLog> snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return entries_;
    }

private:
    mutable std::mutex mutex_;
    std::vector<CapturedLog> entries_;
};

std::string logLevelName(Tether::Platform::LogLevel level) {
    switch (level) {
        case Tether::Platform::LogLevel::Error: return "ERROR";
        case Tether::Platform::LogLevel::Warn:  return "WARN";
        case Tether::Platform::LogLevel::Info:  return "INFO";
        case Tether::Platform::LogLevel::Debug: return "DEBUG";
        case Tether::Platform::LogLevel::Verbose: return "VERBOSE";
        default: return "NONE";
    }
}

void printDiagnostics(const LogCapture& capture) {
    printHeading("Diagnostics");
    const auto entries = capture.snapshot();
    std::vector<std::vector<std::string>> rows;
    // Collapse repeated messages (e.g. per-cycle jitter-critical lines at
    // 10 kHz) into one row with a repeat count.
    for (const auto& entry : entries) {
        const std::string level = logLevelName(entry.level);
        if (!rows.empty() && rows.back()[0] == level &&
            rows.back()[1] == entry.tag && rows.back()[2] == entry.message) {
            continue;
        }
        rows.push_back({level, entry.tag, entry.message});
    }
    // Second pass: count consecutive duplicates folded above.
    std::vector<size_t> counts(rows.size(), 0);
    for (const auto& entry : entries) {
        const std::string level = logLevelName(entry.level);
        for (size_t i = 0; i < rows.size(); ++i) {
            if (rows[i][0] == level && rows[i][1] == entry.tag &&
                rows[i][2] == entry.message) {
                ++counts[i];
                break;
            }
        }
    }
    for (size_t i = 0; i < rows.size(); ++i) {
        if (counts[i] > 1)
            rows[i][2] += "  [x" + std::to_string(counts[i]) + "]";
    }
    if (rows.empty()) rows.push_back({"<none>", "", "no warnings or errors captured"});
    printTable("Warnings and errors", {"Level", "Tag", "Message"}, rows);
}

std::string passFail(bool ok) { return ok ? "pass" : "fail"; }

std::string phaseStatus(const PhaseResult& phase, bool hard_isolated) {
    if (!phase.noise_ok) return "noise-failed";
    if (!hard_isolated) return "isolation-unavailable";
    if (phase.noise_target != 0) return "interference";
    return "isolated";
}

std::string cyclicStatus(const CyclicResult& cr, bool hard_isolated) {
    if (!cr.noise_ok) return "noise-failed";
    if (!cr.measured) return "measurement-failed";
    if (!hard_isolated) return "isolation-unavailable";
    if (cr.noise_target != 0) return "interference";
    if (cr.worker_off_target != 0) return "worker-off-target";
    if (cr.stats.missed != 0) return "deadline-missed";
    if (cr.stats.jitter_crit != 0) return "critical-jitter";
    if (cr.stats.jitter_warn != 0) return "warn";
    return "pass";
}

std::string overallVerdict(bool hard_isolated, bool worker_placement_ok,
                           unsigned long long noise_target_total) {
    if (!hard_isolated) return "ISOLATION-UNAVAILABLE";
    if (!worker_placement_ok) return "WORKER-PLACEMENT-FAILED";
    if (noise_target_total != 0) return "INTERFERENCE";
    return "SCHEDULER-ISOLATED";
}

std::string verdictExplanation(const std::string& verdict) {
    if (verdict == "SCHEDULER-ISOLATED")
        return "hard isolation active; external load never executed on reserved CPUs";
    if (verdict == "ISOLATION-UNAVAILABLE")
        return "no kernel/cpuset hard isolation was obtained; results are affinity-only evidence";
    if (verdict == "WORKER-PLACEMENT-FAILED")
        return "the worker was not pinned/adopted onto the claimed CPU only";
    if (verdict == "INTERFERENCE")
        return "external load executed on a reserved CPU";
    if (verdict == "TEST-INCOMPLETE")
        return "the external noise process failed before all phases completed";
    return "inconclusive";
}

} // namespace

int main(int argc, char** argv) {
    Options opt;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto need_value = [&](const char* name) -> const char* {
            if (i + 1 >= argc) {
                std::cerr << "missing value for " << name << "\n";
                exit(64);
            }
            return argv[++i];
        };
        if (a == "--cpu") opt.cpu = std::atoi(need_value("--cpu"));
        else if (a == "--backend") {
            const std::string b = need_value("--backend");
            if (!parseBackend(b, opt.backend)) {
                std::cerr << "unknown backend '" << b << "'\n";
                return 64;
            }
        }
        else if (a == "--baseline-ms") opt.baseline_ms = std::atoi(need_value("--baseline-ms"));
        else if (a == "--contend-ms") opt.contend_ms = std::atoi(need_value("--contend-ms"));
        else if (a == "--cooldown-ms") opt.cooldown_ms = std::atoi(need_value("--cooldown-ms"));
        else if (a == "--mode") {
            const std::string m = need_value("--mode");
            if (!parseTestMode(m, opt.test_mode)) {
                std::cerr << "unknown mode '" << m << "'\n";
                return 64;
            }
        }
        else if (a == "--mem-buffer-mb") opt.mem_buffer_mb = std::atoi(need_value("--mem-buffer-mb"));
        else if (a == "--cyclic-ms") opt.cyclic_ms = std::atoi(need_value("--cyclic-ms"));
        else if (a == "--cyclic-spin-us") opt.cyclic_spin_us = std::atoi(need_value("--cyclic-spin-us"));
        else if (a == "--no-cyclic") opt.cyclic_ms = 0;
        else if (a == "--no-cpuset") opt.create_cpuset = false;
        else if (a == "--isolate-siblings") opt.isolate_siblings = true;
        else if (a == "--steer-irqs") opt.steer_irqs = true;
        else if (a == "--no-steer-irqs") opt.steer_irqs = false;
        else if (a == "--report-only") opt.report_only = true;
        else if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
        else {
            std::cerr << "unknown option: " << a << "\n";
            usage(argv[0]);
            return 64;
        }
    }
    if (opt.cpu >= kMaxCpus || opt.baseline_ms <= 0 ||
        opt.contend_ms <= 0 || opt.cooldown_ms < 0 ||
        opt.mem_buffer_mb <= 0 || opt.mem_buffer_mb > 1024 ||
        opt.cyclic_ms < 0 || opt.cyclic_spin_us < 0) {
        std::cerr << "invalid numeric option\n";
        return 64;
    }

    LogCapture log_capture;
    log_capture.install();

    const char* wrapper_env = std::getenv("TETHER_CPUISOLATION_WRAPPER");
    const bool wrapper_mode = wrapper_env && std::string(wrapper_env) == "1";

    printHeading("cpu_isolation_test");
    printTable("Environment", {"Property", "Value"}, {
        {"Process ID", std::to_string(getpid())},
        {"Effective UID", std::to_string(geteuid())},
        {"CAP_DAC_OVERRIDE", yesNo(hasCapDacOverride())},
        {"Privilege mode", wrapper_mode ? "brokered (tether-cpuisolate-wrapper)"
                                        : "direct"},
        {"Test mode", testModeName(opt.test_mode)},
        {"Memory buffer", std::to_string(opt.mem_buffer_mb) + " MiB per buffer"},
        {"Online CPUs", firstLine("/sys/devices/system/cpu/online")},
        {"Kernel-isolated CPUs", displayValue(firstLine("/sys/devices/system/cpu/isolated"))},
        {"Initial affinity", affinityString()},
        {"cgroup v1 cpuset", exists("/sys/fs/cgroup/cpuset") ? "present" : "absent"},
        {"cgroup v2 controllers", displayValue(firstLine("/sys/fs/cgroup/cgroup.controllers"))},
        {"Process cgroup", displayValue(Burner::readFirstLine("/proc/thread-self/cgroup"))},
    });

    // Create pipes and fork the adversary BEFORE claiming.  Consequently the
    // noise process is not part of this process's cgroup migration and is a
    // genuine external task.
    int start_pipe[2] = {-1, -1};
    int result_pipe[2] = {-1, -1};
    if (pipe(start_pipe) != 0 || pipe(result_pipe) != 0) {
        std::cerr << "pipe failed: " << strerror(errno) << "\n";
        return 1;
    }
    const pid_t noise_pid = fork();
    if (noise_pid < 0) {
        std::cerr << "fork failed: " << strerror(errno) << "\n";
        return 1;
    }
    if (noise_pid == 0) {
        close(start_pipe[1]);
        close(result_pipe[0]);
        noiseChildMain(start_pipe[0], result_pipe[1]);
        _exit(0);
    }

    close(start_pipe[0]);
    close(result_pipe[1]);

    CpuIsolation& iso = CpuIsolation::instance();
    CpuIsolation::Spec spec;
    spec.requested_cpu = opt.cpu;
    spec.create_cpuset = opt.create_cpuset;
    spec.cpuset_backend = opt.backend;
    spec.steer_irqs = opt.steer_irqs;
    spec.isolate_siblings = opt.isolate_siblings;

    // Auto-picking happens in claim().  The already-forked noise child waits
    // for the actual CPU and duration through the start pipe, so auto mode is
    // exact as well.
    auto claim = iso.claim(spec);
    if (!claim.valid()) {
        std::cerr << "ERROR: no CPU claim granted\n";
        const char quit[] = "QUIT\n";
        (void)!write(start_pipe[1], quit, sizeof(quit) - 1);
        kill(noise_pid, SIGKILL);
        waitpid(noise_pid, nullptr, 0);
        printTable("Claim", {"Property", "Value", "Status"}, {
            {"CPU claim", "none", "unavailable"},
            {"Isolation", "not obtained", "fail"},
        });
        printDiagnostics(log_capture);
        return 1;
    }

    const std::string reserved_text = claim.reserved_cpus.empty()
        ? std::to_string(claim.cpu)
        : joinCpus(claim.reserved_cpus);
    const std::string backend_text = claim.cpuset_backend
        ? CpuIsolation::backendName(*claim.cpuset_backend)
        : "none";
    printTable("Claim", {"Property", "Value", "Status"}, {
        {"Claimed CPU", std::to_string(claim.cpu), "obtained"},
        {"Reserved CPUs", reserved_text, "target set"},
        {"Topology siblings", joinCpus(CpuIsolation::instance().threadSiblings(claim.cpu)), "info"},
        {"Kernel isolated", yesNo(claim.kernel_isolated), passFail(claim.kernel_isolated)},
        {"cpuset isolated", yesNo(claim.cpuset_isolated), passFail(claim.cpuset_isolated)},
        {"cpuset backend", backend_text, claim.cpuset_isolated ? "active" : "unavailable"},
        {"IRQ steering", yesNo(claim.irqs_steered), claim.irqs_steered ? "active" : "inactive"},
        {"Hard isolated", yesNo(claim.hardIsolated()), passFail(claim.hardIsolated())},
    });

    Burner burner;
    std::atomic<bool> worker_adopted{false};
    std::atomic<int> worker_pin_rc{-1};
    std::atomic<int> worker_pin_errno{0};
    std::string worker_affinity;
    std::thread worker([&] {
        cpu_set_t one;
        CPU_ZERO(&one);
        CPU_SET(claim.cpu, &one);
        const bool adopted = iso.adoptCurrentThread(claim.cpu);
        const int pin_rc = sched_setaffinity(0, sizeof(one), &one);
        worker_adopted.store(adopted);
        worker_pin_rc.store(pin_rc);
        worker_pin_errno.store(pin_rc == 0 ? 0 : errno);
        worker_affinity = affinityString();
        burner.run();
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const SampleCounts worker_start = snapshotSamples(burner.samples);
    const double baseline = measureRate(burner, opt.baseline_ms);

    std::vector<int> noise_targets{claim.cpu};
    for (int member : claim.reserved_cpus) {
        if (member != claim.cpu &&
            std::find(noise_targets.begin(), noise_targets.end(), member) == noise_targets.end())
            noise_targets.push_back(member);
    }

    std::vector<NoiseMode> noise_modes;
    switch (opt.test_mode) {
        case TestMode::CpuLoad: noise_modes.push_back(NoiseMode::Cpu); break;
        case TestMode::MemoryBandwidth: noise_modes.push_back(NoiseMode::Memory); break;
        case TestMode::All:
            noise_modes.push_back(NoiseMode::Cpu);
            noise_modes.push_back(NoiseMode::Memory);
            break;
    }

    std::vector<PhaseResult> phases;
    phases.reserve(noise_modes.size() * 3);
    std::vector<CyclicResult> cyclic_results;
    bool noise_process_ok = true;
    for (NoiseMode mode : noise_modes) {
        for (int load_percent : {0, 50, 100}) {
            PhaseResult phase;
            phase.mode = mode;
            phase.load_percent = load_percent;
            phase.duration_ms = opt.contend_ms;
            const SampleCounts worker_before = snapshotSamples(burner.samples);

            if (!sendNoiseCommand(start_pipe[1], mode, noise_targets,
                                  opt.contend_ms, load_percent,
                                  opt.mem_buffer_mb)) {
                phase.noise_ok = false;
                phases.push_back(phase);
                noise_process_ok = false;
                break;
            }
            phase.worker_rate = measureRate(burner, opt.contend_ms);

            NoiseResult noise;
            phase.noise_ok = readAll(result_pipe[0], &noise, sizeof(noise));
            if (!phase.noise_ok) {
                phases.push_back(phase);
                noise_process_ok = false;
                break;
            }
            phase.noise = noise;
            phase.noise_iterations = noise.iterations;
            const double seconds = opt.contend_ms / 1000.0;
            phase.noise_rate = seconds > 0.0
                ? static_cast<double>(noise.iterations) / seconds : 0.0;

            SampleCounts noise_counts(kMaxCpus, 0);
            for (int i = 0; i < kMaxCpus; ++i) noise_counts[i] = noise.samples[i];
            phase.noise_total = sumSamples(noise_counts);
            phase.noise_target = sumReservedSamples(noise_counts,
                                                    claim.reserved_cpus,
                                                    claim.cpu);
            phase.noise_target_fraction = phase.noise_total
                ? static_cast<double>(phase.noise_target) / phase.noise_total
                : 0.0;

            const SampleCounts worker_after = snapshotSamples(burner.samples);
            const SampleCounts worker_delta = sampleDelta(worker_before, worker_after);
            phase.worker_total = sumSamples(worker_delta);
            phase.worker_target = claim.cpu >= 0 && claim.cpu < kMaxCpus
                ? worker_delta[claim.cpu] : 0;
            phase.worker_off_target = phase.worker_total - phase.worker_target;
            phase.retention = baseline > 0.0 ? phase.worker_rate / baseline : 0.0;
            phases.push_back(phase);

            // Independent of throughput: cyclic wake-latency/jitter proof at
            // 1/4/10 kHz under the same adversarial load.  The worker switches
            // from the busy burn loop to the production deadline-timer loop
            // for the measurement window.
            for (int rate_hz : {1000, 4000, 10000}) {
                if (opt.cyclic_ms <= 0 || !noise_process_ok) break;
                CyclicResult cr;
                cr.mode = mode;
                cr.load_percent = load_percent;
                cr.rate_hz = rate_hz;
                cr.duration_ms = opt.cyclic_ms;

                burner.cyclic_stats_ready.store(false, std::memory_order_release);
                burner.cyclic_period_ns.store(
                    static_cast<uint64_t>(1000000000ULL / rate_hz),
                    std::memory_order_relaxed);
                burner.cyclic_spin_ns.store(
                    static_cast<uint64_t>(opt.cyclic_spin_us) * 1000ULL,
                    std::memory_order_relaxed);
                const SampleCounts cyc_before = snapshotSamples(burner.samples);
                burner.mode.store(1, std::memory_order_release);

                const bool sent = sendNoiseCommand(start_pipe[1], mode,
                                                   noise_targets, opt.cyclic_ms,
                                                   load_percent,
                                                   opt.mem_buffer_mb);
                std::this_thread::sleep_for(std::chrono::milliseconds(opt.cyclic_ms));
                burner.mode.store(0, std::memory_order_release);

                bool got_stats = false;
                for (int w = 0; w < 500 && !got_stats; ++w) {
                    if (burner.cyclic_stats_ready.load(std::memory_order_acquire)) {
                        got_stats = true;
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }

                NoiseResult cyc_noise;
                cr.noise_ok = sent &&
                    readAll(result_pipe[0], &cyc_noise, sizeof(cyc_noise));
                if (!cr.noise_ok) {
                    cyclic_results.push_back(cr);
                    noise_process_ok = false;
                    break;
                }

                if (got_stats) {
                    cr.measured = true;
                    cr.stats = burner.cyclic_stats;
                    cr.avg_latency_us = cr.stats.cycles
                        ? static_cast<double>(cr.stats.latency_sum_ns) /
                              cr.stats.cycles / 1000.0
                        : 0.0;
                    cr.max_latency_us = cr.stats.max_latency_ns / 1000.0;
                }

                SampleCounts cyc_noise_counts(kMaxCpus, 0);
                for (int i = 0; i < kMaxCpus; ++i)
                    cyc_noise_counts[i] = cyc_noise.samples[i];
                cr.noise_total = sumSamples(cyc_noise_counts);
                cr.noise_target = sumReservedSamples(cyc_noise_counts,
                                                     claim.reserved_cpus,
                                                     claim.cpu);
                const SampleCounts cyc_after = snapshotSamples(burner.samples);
                const SampleCounts cyc_delta = sampleDelta(cyc_before, cyc_after);
                cr.worker_total = sumSamples(cyc_delta);
                const unsigned long long cyc_target =
                    claim.cpu >= 0 && claim.cpu < kMaxCpus
                        ? cyc_delta[claim.cpu] : 0;
                cr.worker_off_target = cr.worker_total - cyc_target;
                cyclic_results.push_back(cr);
            }
            if (!noise_process_ok) break;
        }
        if (!noise_process_ok) break;
    }

    const char quit[] = "QUIT\n";
    (void)!write(start_pipe[1], quit, sizeof(quit) - 1);
    close(start_pipe[1]);

    int noise_status = 0;
    waitpid(noise_pid, &noise_status, 0);
    close(result_pipe[0]);
    if (!WIFEXITED(noise_status) || WEXITSTATUS(noise_status) != 0)
        noise_process_ok = false;

    double cooldown = 0.0;
    if (opt.cooldown_ms > 0) cooldown = measureRate(burner, opt.cooldown_ms);

    burner.stop.store(true);
    worker.join();

    const SampleCounts worker_end = snapshotSamples(burner.samples);
    const SampleCounts worker_all_delta = sampleDelta(worker_start, worker_end);
    const unsigned long long worker_total_all = sumSamples(worker_all_delta);
    const unsigned long long worker_target_all = claim.cpu >= 0 && claim.cpu < kMaxCpus
        ? worker_all_delta[claim.cpu] : 0;
    const unsigned long long worker_off_target_all = worker_total_all - worker_target_all;
    const double recovery = baseline > 0.0 && cooldown > 0.0
        ? cooldown / baseline : 0.0;

    unsigned long long noise_target_total = 0;
    unsigned long long noise_total_all = 0;
    unsigned long long noise_pin_attempts = 0;
    unsigned long long noise_pin_failures = 0;
    unsigned long long phase_worker_off_target = 0;
    double min_retention = 1.0;
    bool have_retention = false;
    size_t completed_phases = 0;
    std::string last_noise_cgroup;
    for (const auto& phase : phases) {
        if (!phase.noise_ok) continue;
        ++completed_phases;
        noise_target_total += phase.noise_target;
        noise_total_all += phase.noise_total;
        phase_worker_off_target += phase.worker_off_target;
        noise_pin_attempts += phase.noise.target_pin_attempts;
        noise_pin_failures += phase.noise.target_pin_failures;
        if (phase.noise.cgroup[0] != '\0') last_noise_cgroup = phase.noise.cgroup;
        if (phase.retention > 0.0) {
            min_retention = std::min(min_retention, phase.retention);
            have_retention = true;
        }
    }
    if (!have_retention) min_retention = 0.0;

    // Cyclic latency/jitter aggregates — noise landing on reserved CPUs
    // during cyclic windows is the same interference evidence as during
    // throughput windows, so it feeds the same verdict counters.
    size_t cyclic_measured = 0;
    unsigned long long cyclic_missed_total = 0;
    unsigned long long cyclic_crit_total = 0;
    unsigned long long cyclic_warn_total = 0;
    double cyclic_worst_max_latency_us = 0.0;
    double cyclic_worst_avg_jitter_us = 0.0;
    for (const auto& cr : cyclic_results) {
        if (!cr.noise_ok) continue;
        noise_target_total += cr.noise_target;
        noise_total_all += cr.noise_total;
        phase_worker_off_target += cr.worker_off_target;
        if (!cr.measured) continue;
        ++cyclic_measured;
        cyclic_missed_total += cr.stats.missed;
        cyclic_crit_total += cr.stats.jitter_crit;
        cyclic_warn_total += cr.stats.jitter_warn;
        cyclic_worst_max_latency_us =
            std::max(cyclic_worst_max_latency_us, cr.max_latency_us);
        cyclic_worst_avg_jitter_us =
            std::max(cyclic_worst_avg_jitter_us,
                     static_cast<double>(cr.stats.avg_jitter_us));
    }

    const bool worker_placement_ok =
        worker_pin_rc.load() == 0 &&
        (!claim.cpuset_isolated || worker_adopted.load()) &&
        worker_off_target_all == 0;
    const std::string verdict = !noise_process_ok
        ? "TEST-INCOMPLETE"
        : overallVerdict(claim.hardIsolated(), worker_placement_ok,
                         noise_target_total);
    const bool pass = noise_process_ok && claim.hardIsolated() &&
                      worker_placement_ok && noise_target_total == 0;

    printTable("Throughput", {"Metric", "Value", "Interpretation"}, {
        {"Baseline worker rate", formatRate(baseline), "uncontended reference"},
        {"Cooldown worker rate",
         opt.cooldown_ms > 0 ? formatRate(cooldown) : "<disabled>",
         interpretRecovery(recovery)},
        {"Minimum load retention",
         formatPercent(min_retention), interpretRetention(min_retention)},
    });

    printTable("Worker placement", {"Check", "Value", "Status"}, {
        {"adoptCurrentThread", yesNo(worker_adopted.load()),
         claim.cpuset_isolated ? passFail(worker_adopted.load()) : "n/a"},
        {"sched_setaffinity", formatCallResult(worker_pin_rc.load(),
                                               worker_pin_errno.load()),
         passFail(worker_pin_rc.load() == 0)},
        {"Worker affinity",
         worker_affinity.empty() ? "<unread>" : worker_affinity, "info"},
        {"Worker final cgroup",
         burner.cgroup.empty() ? "<unread>" : burner.cgroup, "info"},
        {"Worker samples on claimed CPU", std::to_string(worker_target_all), "info"},
        {"Worker samples off claimed CPU",
         std::to_string(worker_off_target_all) + "/" + std::to_string(worker_total_all),
         passFail(worker_off_target_all == 0)},
    });

    printPhaseTable(NoiseMode::Cpu, phases, claim.hardIsolated());
    printPhaseTable(NoiseMode::Memory, phases, claim.hardIsolated());
    printCyclicTable(cyclic_results, claim.hardIsolated());

    printTable("External noise process", {"Property", "Value", "Status"}, {
        {"Protocol", "RUN <mode> <cpus> <ms> <load%> <mem-mb>", "ok"},
        {"Phases completed", std::to_string(completed_phases) + "/" +
            std::to_string(phases.size()), passFail(noise_process_ok)},
        {"Target pin attempts", std::to_string(noise_pin_attempts), "info"},
        {"Target pin failures", std::to_string(noise_pin_failures), "observed"},
        {"Reserved-CPU samples", std::to_string(noise_target_total),
         passFail(noise_target_total == 0)},
        {"All-CPU samples", std::to_string(noise_total_all), "info"},
        {"Phase worker off-target", std::to_string(phase_worker_off_target), "info"},
        {"Last noise cgroup", last_noise_cgroup.empty() ? "<none>" : last_noise_cgroup, "info"},
    });

    std::vector<std::vector<std::string>> assessment_rows = {
        {"Isolation obtained", yesNo(claim.hardIsolated()), passFail(claim.hardIsolated())},
        {"cpuset backend", backend_text, claim.cpuset_isolated ? "active" : "unavailable"},
        {"Worker placement", worker_placement_ok ? "pass" : "fail", passFail(worker_placement_ok)},
        {"External load on reserved CPUs", std::to_string(noise_target_total),
         passFail(noise_target_total == 0)},
        {"Noise process", noise_process_ok ? "clean" : "failed", passFail(noise_process_ok)},
        {"Throughput under load", formatPercent(min_retention) + " (" +
            interpretRetention(min_retention) + ")",
         min_retention >= 0.90 ? "pass" : "warn"},
        {"Verdict", verdict, verdict == "SCHEDULER-ISOLATED" ? "pass" : "fail"},
        {"Interpretation", verdictExplanation(verdict), "info"},
    };
    if (!cyclic_results.empty()) {
        const std::string cyclic_scope = std::to_string(cyclic_measured) + "/" +
            std::to_string(cyclic_results.size()) + " windows measured";
        assessment_rows.push_back({"Cyclic windows (1/4/10 kHz)", cyclic_scope,
            cyclic_measured == cyclic_results.size() ? "pass" : "fail"});
        assessment_rows.push_back({"Deadline misses",
            std::to_string(cyclic_missed_total),
            passFail(cyclic_missed_total == 0)});
        assessment_rows.push_back({"Critical jitter cycles (>200% period)",
            std::to_string(cyclic_crit_total),
            passFail(cyclic_crit_total == 0)});
        assessment_rows.push_back({"Warning jitter cycles (>50% period)",
            std::to_string(cyclic_warn_total),
            cyclic_warn_total == 0 ? "pass" : "warn"});
        assessment_rows.push_back({"Worst wake latency",
            formatUs(cyclic_worst_max_latency_us),
            cyclic_worst_max_latency_us < 100.0 ? "pass" :
            cyclic_worst_max_latency_us < 500.0 ? "warn" : "fail"});
        assessment_rows.push_back({"Worst avg jitter (EWMA)",
            formatUs(cyclic_worst_avg_jitter_us), "info"});
    }
    if (!claim.hardIsolated() && opt.create_cpuset) {
        assessment_rows.push_back({"Availability hint",
            "cpuset isolation unavailable; use sudo/runec-cpuisolate or --no-cpuset for affinity-only control",
            "action"});
    }
    if (pass && min_retention < 0.90) {
        assessment_rows.push_back({"Contention warning",
            "no reserved-CPU interference, but throughput loss suggests SMT/IRQ/frequency/cache/memory contention",
            "warn"});
    }
    printTable("Isolation assessment", {"Metric", "Value", "Status"}, assessment_rows);

    iso.release(claim.cpu);
    const char* wrapper_suffix = std::getenv("TETHER_CPUISOLATION_V2_SUFFIX");
    const std::string suffix = wrapper_suffix && *wrapper_suffix
        ? std::string(wrapper_suffix) + "_"
        : std::to_string(getpid()) + "_";
    const bool rt_left = cgroupWithPrefixExists("tether_v2_rt_" + suffix);
    const bool hk_left = cgroupWithPrefixExists("tether_v2_hk_" + suffix);
    printTable("Cleanup", {"Property", "Value"}, {
        {"v2 isolated cgroup left", yesNo(rt_left)},
        {"v2 housekeeping cgroup left", yesNo(hk_left)},
        {"Process cgroup", displayValue(Burner::readFirstLine("/proc/thread-self/cgroup"))},
        {"Affinity", affinityString()},
        {"Root cpuset effective", displayValue(firstLine("/sys/fs/cgroup/cpuset.cpus.effective"))},
        {"Root cpuset isolated", displayValue(firstLine("/sys/fs/cgroup/cpuset.cpus.isolated"))},
        {"Active backend", iso.activeCpusetBackend()
            ? CpuIsolation::backendName(*iso.activeCpusetBackend()) : "none"},
        {"CAP_DAC_OVERRIDE", capDacState()},
    });
    printDiagnostics(log_capture);

    if (!noise_process_ok) return 1;
    return (pass || opt.report_only) ? 0 : 2;
}
