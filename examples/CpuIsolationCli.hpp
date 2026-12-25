#pragma once

/**
 * Shared high-level --cpu-isolation CLI support for Tether examples.
 *
 * Syntax:
 *   --cpu-isolation auto      pick unused high-numbered CPUs automatically
 *   --cpu-isolation 7         use CPU 7 for the primary RT thread
 *   --cpu-isolation 7,6,5     distribute RT threads round-robin over the list
 *
 * The option enables cgroup cpuset creation and best-effort IRQ steering.
 * Hyperthread-sibling reservation is deliberately NOT enabled here.
 */

#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <argparse/argparse.hpp>

#include "logging/Logger.hpp"
#include "tether/platform/CpuIsolation.hpp"
#include "tether/platform/Platform.hpp"

namespace TetherExamples {

class CpuIsolationCli {
public:
    static void addArgument(argparse::ArgumentParser& program) {
        program.add_argument("--cpu-isolation")
            .default_value(std::string{})
            .help("High-level CPU isolation: 'auto' preferring high-numbered "
                  "unused CPUs, or a CPU/comma-separated CPU list such as "
                  "'7' or '7,6'.  Realtime threads are distributed over the "
                  "selected CPUs; cgroup cpuset isolation and best-effort IRQ "
                  "steering are enabled.  Hyperthread siblings are not "
                  "reserved implicitly.");
    }

    static CpuIsolationCli parse(const argparse::ArgumentParser& program,
                                 const char* tag) {
        return fromText(program.get<std::string>("--cpu-isolation"), tag);
    }

    static CpuIsolationCli fromText(const std::string& text, const char* tag) {
        CpuIsolationCli out;
        out.text_ = text;
        out.tag_ = tag;
        if (out.text_.empty()) return out;
        if (out.text_ == "auto") {
            out.automatic_ = true;
            return out;
        }
        std::stringstream ss(out.text_);
        std::string item;
        while (std::getline(ss, item, ',')) {
            if (item.empty()) continue;
            try {
                size_t pos = 0;
                const int cpu = std::stoi(item, &pos);
                if (pos != item.size() || cpu < 0 || cpu > 255) {
                    TETHER_LOGW(tag, "--cpu-isolation: invalid CPU '{}'", item);
                    continue;
                }
                if (std::find(out.requested_.begin(), out.requested_.end(), cpu)
                        == out.requested_.end())
                    out.requested_.push_back(cpu);
            } catch (...) {
                TETHER_LOGW(tag, "--cpu-isolation: invalid CPU '{}'", item);
            }
        }
        return out;
    }

    bool enabled() const { return automatic_ || !requested_.empty(); }
    bool active() const { return !assigned_.empty(); }

    /**Claim enough CPUs for role_count RT roles and enable cpuset isolation. */
    bool configure(size_t role_count) {
        if (!enabled() || role_count == 0) return false;
        auto& iso = Tether::Platform::CpuIsolation::instance();
        std::vector<int> cpus = requested_;
        if (automatic_) cpus = chooseAutomatic(role_count);
        if (cpus.empty()) {
            TETHER_LOGW(tag_, "--cpu-isolation: no usable CPU selected");
            return false;
        }

        for (int cpu : cpus) {
            Tether::Platform::CpuIsolation::Spec spec;
            spec.requested_cpu = cpu;
            spec.create_cpuset = true;
            spec.steer_irqs = true;
            spec.isolate_siblings = false;  // explicit high-level CLI contract
            auto claim = iso.claim(spec);
            if (claim.valid()) {
                assigned_.push_back(claim.cpu);
                hard_isolated_ = hard_isolated_ || claim.hardIsolated();
            } else {
                TETHER_LOGW(tag_, "--cpu-isolation: CPU {} claim failed", cpu);
            }
        }
        if (assigned_.empty()) return false;
        TETHER_LOGI(tag_, "CPU isolation roles distributed over [{}]{}",
                    join(assigned_), hard_isolated_ ? " (hard cpuset isolation)" :
                    " (cpuset unavailable — affinity fallback)");
        return true;
    }

    /**CPU assigned to RT role index; roles round-robin over claimed CPUs. */
    int cpuForRole(size_t role) const {
        if (assigned_.empty()) return -1;
        return assigned_[role % assigned_.size()];
    }

    /**Move the calling thread into the cpuset when possible, then pin it. */
    bool adoptAndPinCurrentThread(size_t role) const {
        const int cpu = cpuForRole(role);
        if (cpu < 0) return false;
        auto& iso = Tether::Platform::CpuIsolation::instance();
        iso.adoptCurrentThread(cpu);
        if (!Tether::Platform::setCurrentThreadAffinity(cpu)) {
            TETHER_LOGW(tag_, "CPU isolation: failed to pin thread role {} to CPU {}",
                        role, cpu);
            return false;
        }
        TETHER_LOGI(tag_, "CPU isolation: thread role {} pinned to CPU {}", role, cpu);
        return true;
    }

private:
    static std::vector<int> parseList(const std::string& text) {
        std::vector<int> out;
        std::stringstream ss(text);
        std::string item;
        while (std::getline(ss, item, ',')) {
            if (item.empty()) continue;
            const auto dash = item.find('-');
            try {
                if (dash == std::string::npos) out.push_back(std::stoi(item));
                else {
                    const int a = std::stoi(item.substr(0, dash));
                    const int b = std::stoi(item.substr(dash + 1));
                    for (int c = a; c <= b && c - a < 4096; ++c) out.push_back(c);
                }
            } catch (...) {}
        }
        return out;
    }

    static bool contains(const std::vector<int>& v, int c) {
        return std::find(v.begin(), v.end(), c) != v.end();
    }

    std::vector<int> chooseAutomatic(size_t count) const {
        auto& iso = Tether::Platform::CpuIsolation::instance();
        auto online = iso.onlineCpus();
        const auto claimed = iso.claimedCpus();
        const auto boot_isolated = iso.isolatedCpus();
        std::vector<int> cgroup_isolated;
        std::ifstream f("/sys/fs/cgroup/cpuset.cpus.isolated");
        std::string line;
        if (std::getline(f, line)) cgroup_isolated = parseList(line);

        // Prefer high CPU numbers and CPUs that are not already isolated.
        // CPU0 is used only as a last resort; keep at least one CPU unclaimed.
        std::vector<int> result;
        auto pass = [&](bool skip_cpu0, bool skip_isolated) {
            for (auto it = online.rbegin(); it != online.rend() && result.size() < count; ++it) {
                const int c = *it;
                if (skip_cpu0 && c == 0) continue;
                if (contains(claimed, c) || contains(result, c)) continue;
                if (skip_isolated && (contains(boot_isolated, c) || contains(cgroup_isolated, c)))
                    continue;
                if (online.size() - claimed.size() - result.size() <= 1) break;
                result.push_back(c);
            }
        };
        pass(true, true);
        pass(true, false);
        pass(false, false);
        return result;
    }

    static std::string join(const std::vector<int>& cpus) {
        std::ostringstream out;
        for (size_t i = 0; i < cpus.size(); ++i) {
            if (i) out << ',';
            out << cpus[i];
        }
        return out.str();
    }

    std::string text_;
    const char* tag_ = "cpu_iso_cli";
    bool automatic_ = false;
    bool hard_isolated_ = false;
    std::vector<int> requested_;
    std::vector<int> assigned_;
};

} // namespace TetherExamples
