/**
 * @file tether_cpuisolate_wrapper.cpp
 * @brief Privilege-separating CPU-isolation broker for Tether applications.
 *
 * Intended launch form:
 *   runec-cpuisolate tether-cpuisolate-wrapper [--cap-options] -- app [args]
 *
 * The wrapper is deliberately small.  It keeps CAP_DAC_OVERRIDE in the parent
 * broker, pre-creates the cgroup pair, services only the cgroup/IRQ operations
 * Tether actually needs, and executes the application without CAP_DAC_OVERRIDE.
 */

#include "../src/platform/LinuxCapabilities.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <map>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace {

namespace LC = Tether::Platform::LinuxCapabilities;

struct Options {
    bool pass_net_raw = true;
    bool pass_net_admin = true;
    bool pass_sys_nice = true;
    bool verbose = false;
    const char* program = nullptr;
    char** program_argv = nullptr;
};

class ScopedBrokerCaps {
public:
    ScopedBrokerCaps() {
        for (int cap : {CAP_DAC_OVERRIDE, CAP_NET_RAW, CAP_NET_ADMIN, CAP_SYS_NICE})
            if (LC::permitted(cap)) LC::setEffective(cap, true);
    }
    ~ScopedBrokerCaps() {
        for (int cap : {CAP_NET_RAW, CAP_NET_ADMIN, CAP_SYS_NICE, CAP_DAC_OVERRIDE})
            LC::setEffective(cap, false);
    }
};

bool writeFile(const std::string& path, const std::string& value, int* err = nullptr) {
    if (err) *err = 0;
    const int fd = ::open(path.c_str(), O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        if (err) *err = errno;
        return false;
    }
    const ssize_t n = ::write(fd, value.data(), value.size());
    const int write_errno = errno;
    const int close_rc = ::close(fd);
    const int close_errno = errno;
    if (n != static_cast<ssize_t>(value.size())) {
        if (err) *err = n < 0 ? write_errno : EIO;
        return false;
    }
    if (close_rc != 0) {
        if (err) *err = close_errno;
        return false;
    }
    return true;
}

bool readFirstLine(const std::string& path, std::string& out) {
    std::ifstream f(path);
    if (!f) return false;
    std::getline(f, out);
    return true;
}

std::string trim(std::string s) {
    while (!s.empty() && (s.back() == '\n' || s.back() == '\r' ||
                          s.back() == ' ' || s.back() == '\t'))
        s.pop_back();
    return s;
}

bool writeAll(int fd, const std::string& s) {
    const char* p = s.data();
    size_t left = s.size();
    while (left) {
        const ssize_t n = ::write(fd, p, left);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        p += n;
        left -= static_cast<size_t>(n);
    }
    return true;
}

bool validCpuList(const std::string& s) {
    if (s.empty() || s.size() > 128) return false;
    for (char c : s)
        if ((c < '0' || c > '9') && c != ',' && c != '-') return false;
    return true;
}

std::vector<int> parseCpuList(const std::string& text) {
    std::vector<int> out;
    std::stringstream ss(text);
    std::string item;
    while (std::getline(ss, item, ',')) {
        if (item.empty()) continue;
        const auto dash = item.find('-');
        try {
            if (dash == std::string::npos) {
                out.push_back(std::stoi(item));
            } else {
                const int first = std::stoi(item.substr(0, dash));
                const int last = std::stoi(item.substr(dash + 1));
                if (first <= last && last - first < 4096)
                    for (int c = first; c <= last; ++c) out.push_back(c);
            }
        } catch (...) {
        }
    }
    return out;
}

std::string errText(int err, const char* what) {
    return "ERR " + std::to_string(err) + " " + what + ": " + strerror(err) + "\n";
}

volatile sig_atomic_t stop_requested = 0;
void onStopSignal(int sig) { stop_requested = sig; }

struct Broker {
    pid_t child = -1;
    int sock = -1;
    std::string suffix;
    std::string hk;
    std::string rt;
    std::string original_cgroup;
    std::map<int, std::string> irq_originals;
    bool verbose = false;

    bool pathsReady() const { return !hk.empty() && !rt.empty(); }

    bool enterCgroup(int& err) {
        ScopedBrokerCaps caps;
        return writeFile(hk + "/cgroup.procs", std::to_string(child), &err);
    }

    bool restoreProcess(int& err) {
        ScopedBrokerCaps caps;
        std::string target = original_cgroup.empty() || original_cgroup == "/"
            ? "/sys/fs/cgroup" : "/sys/fs/cgroup" + original_cgroup;
        if (writeFile(target + "/cgroup.procs", std::to_string(child), &err))
            return true;
        const int first = err;
        if (writeFile("/sys/fs/cgroup/cgroup.procs", std::to_string(child), &err))
            return true;
        if (err == 0) err = first;
        return false;
    }

    bool adoptThread(long tid, int& err) {
        if (tid <= 0 || tid != static_cast<long>(static_cast<int>(tid))) {
            err = EINVAL;
            return false;
        }
        const std::string task = "/proc/" + std::to_string(child) + "/task/" +
                                 std::to_string(tid);
        struct stat st{};
        if (::stat(task.c_str(), &st) != 0) {
            err = ESRCH;
            return false;
        }
        ScopedBrokerCaps caps;
        return writeFile(rt + "/cgroup.threads", std::to_string(tid), &err);
    }

    bool releaseCgroup(bool restore_process, int& err) {
        bool ok = true;
        int first_err = 0;
        {
            ScopedBrokerCaps caps;
            std::ifstream threads(rt + "/cgroup.threads");
            long tid = 0;
            while (threads >> tid) {
                int e = 0;
                if (!writeFile(hk + "/cgroup.threads", std::to_string(tid), &e) && !first_err)
                    first_err = e;
            }
            int e = 0;
            if (!writeFile(rt + "/cpuset.cpus.partition", "member", &e) && !first_err)
                first_err = e;
            std::string online;
            if (readFirstLine("/sys/devices/system/cpu/online", online) &&
                !writeFile(hk + "/cpuset.cpus", trim(online), &e) && !first_err)
                first_err = e;
        }
        if (restore_process) {
            int e = 0;
            if (!restoreProcess(e) && !first_err) first_err = e;
        }
        if (first_err) {
            err = first_err;
            ok = false;
        }
        return ok;
    }

    bool steerIrqs(const std::string& mask, int& steered, int& failed, int& err) {
        steered = failed = 0;
        err = 0;
        ScopedBrokerCaps caps;
        const std::string base = "/proc/irq/";
        DIR* dir = opendir(base.c_str());
        if (!dir) {
            err = errno;
            return false;
        }
        while (dirent* de = readdir(dir)) {
            if (de->d_name[0] < '0' || de->d_name[0] > '9') continue;
            const int irq = std::atoi(de->d_name);
            const std::string path = base + de->d_name + "/smp_affinity_list";
            std::string original;
            if (!readFirstLine(path, original)) continue;
            int e = 0;
            if (writeFile(path, mask, &e)) {
                if (!irq_originals.count(irq)) irq_originals[irq] = trim(original);
                ++steered;
            } else {
                ++failed;
                if (!err) err = e;
            }
        }
        closedir(dir);
        return steered > 0;
    }

    bool restoreIrqs(int& restored, int& failed, int& err) {
        restored = failed = 0;
        err = 0;
        ScopedBrokerCaps caps;
        for (const auto& [irq, mask] : irq_originals) {
            int e = 0;
            if (writeFile("/proc/irq/" + std::to_string(irq) + "/smp_affinity_list", mask, &e))
                ++restored;
            else {
                ++failed;
                if (!err) err = e;
            }
        }
        irq_originals.clear();
        return failed == 0;
    }

    void finalCleanup() {
        int err = 0;
        releaseCgroup(false, err);
        int restored = 0, failed = 0;
        restoreIrqs(restored, failed, err);
        ScopedBrokerCaps caps;
        if (::rmdir(rt.c_str()) != 0 && errno != ENOENT && verbose)
            std::cerr << "tether-cpuisolate-wrapper: rmdir " << rt << ": " << strerror(errno) << "\n";
        if (::rmdir(hk.c_str()) != 0 && errno != ENOENT && verbose)
            std::cerr << "tether-cpuisolate-wrapper: rmdir " << hk << ": " << strerror(errno) << "\n";
    }

    std::string handle(const std::string& line) {
        std::istringstream in(line);
        std::string cmd;
        in >> cmd;
        if (cmd == "PING") return "OK\n";
        if (!pathsReady()) return errText(EINVAL, "broker not initialized");
        if (cmd == "ENTER") {
            int err = 0;
            return enterCgroup(err) ? "OK\n" : errText(err ? err : EIO, "enter cgroup");
        }
        if (cmd == "ADOPT") {
            long tid = 0;
            in >> tid;
            int err = 0;
            return adoptThread(tid, err) ? "OK\n" : errText(err ? err : EIO, "adopt thread");
        }
        if (cmd == "RELEASE") {
            int err = 0;
            return releaseCgroup(true, err) ? "OK\n" : errText(err ? err : EIO, "release cgroup");
        }
        if (cmd == "STEER") {
            std::string mask;
            in >> mask;
            if (!validCpuList(mask)) return errText(EINVAL, "invalid cpu mask");
            // IRQ steering is real delegated host privilege.  Do not allow
            // the application to aim interrupts at the isolated RT cpuset;
            // the broker validates this instead of trusting the mask blindly.
            std::string isolated_text;
            if (readFirstLine(rt + "/cpuset.cpus", isolated_text)) {
                const auto isolated = parseCpuList(trim(isolated_text));
                for (int c : parseCpuList(mask))
                    if (std::find(isolated.begin(), isolated.end(), c) != isolated.end())
                        return errText(EINVAL, "irq mask overlaps isolated cpuset");
            }
            int steered = 0, failed = 0, err = 0;
            const bool ok = steerIrqs(mask, steered, failed, err);
            if (!ok && steered == 0)
                return errText(err ? err : EIO, "steer irqs");
            return "OK " + std::to_string(steered) + " " + std::to_string(failed) + "\n";
        }
        if (cmd == "RESTORE_IRQS") {
            int restored = 0, failed = 0, err = 0;
            restoreIrqs(restored, failed, err);
            return "OK " + std::to_string(restored) + " " + std::to_string(failed) + "\n";
        }
        return errText(EINVAL, "unknown command");
    }
};

void usage(const char* argv0) {
    std::cerr <<
        "usage: " << argv0 << " [options] -- <program> [args...]\n"
        "options:\n"
        "  --no-net-raw     do not pass CAP_NET_RAW to the application\n"
        "  --no-net-admin   do not pass CAP_NET_ADMIN to the application\n"
        "  --no-sys-nice    do not pass CAP_SYS_NICE to the application\n"
        "  --verbose        print wrapper diagnostics\n"
        "\nThe application never receives CAP_DAC_OVERRIDE.  The wrapper parent\n"
        "keeps it and brokers only Tether cgroup/IRQ operations.\n";
}

bool configureProcessCaps(const std::vector<int>& caps) {
    if (!LC::setExact(caps)) return false;
    LC::clearAmbient();
    for (int cap : caps)
        if (!LC::raiseAmbient(cap)) return false;
    return true;
}

} // namespace

int main(int argc, char** argv) {
    Options opt;
    int i = 1;
    for (; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--") { ++i; break; }
        if (a == "--no-net-raw") opt.pass_net_raw = false;
        else if (a == "--no-net-admin") opt.pass_net_admin = false;
        else if (a == "--no-sys-nice") opt.pass_sys_nice = false;
        else if (a == "--verbose") opt.verbose = true;
        else if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
        else if (!a.empty() && a[0] == '-') { usage(argv[0]); return 64; }
        else break;
    }
    if (i >= argc) {
        usage(argv[0]);
        return 64;
    }
    opt.program = argv[i];
    opt.program_argv = argv + i;

    if (!LC::permitted(CAP_DAC_OVERRIDE)) {
        std::cerr << "tether-cpuisolate-wrapper: CAP_DAC_OVERRIDE missing; launch via runec-cpuisolate or root\n";
        return 1;
    }

    // Enable cpuset below the v2 root and pre-create the per-process pair.
    {
        ScopedBrokerCaps caps;
        std::string subtree;
        if (readFirstLine("/sys/fs/cgroup/cgroup.subtree_control", subtree) &&
            subtree.find("cpuset") == std::string::npos) {
            int err = 0;
            if (!writeFile("/sys/fs/cgroup/cgroup.subtree_control", "+cpuset", &err)) {
                std::cerr << "tether-cpuisolate-wrapper: cannot enable cpuset: " << strerror(err) << "\n";
                return 1;
            }
        }
    }

    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
    Broker broker;
    broker.verbose = opt.verbose;
    broker.suffix = std::to_string(static_cast<long long>(::getpid())) + "_" +
                    std::to_string(static_cast<long long>(ns / 1000000000)) + "_" +
                    std::to_string(static_cast<long long>(ns % 1000000000));
    broker.hk = "/sys/fs/cgroup/tether_v2_hk_" + broker.suffix;
    broker.rt = "/sys/fs/cgroup/tether_v2_rt_" + broker.suffix;
    std::string self_cg;
    if (readFirstLine("/proc/self/cgroup", self_cg) && self_cg.rfind("0::", 0) == 0)
        broker.original_cgroup = self_cg.substr(3);

    auto cleanup_pair = [&] {
        ::rmdir(broker.rt.c_str());
        ::rmdir(broker.hk.c_str());
    };
    {
        ScopedBrokerCaps caps;
        const bool hk_ok = ::mkdir(broker.hk.c_str(), 0755) == 0;
        const bool rt_ok = hk_ok && ::mkdir(broker.rt.c_str(), 0755) == 0;
        if (!hk_ok || !rt_ok) {
            std::cerr << "tether-cpuisolate-wrapper: cannot create cgroup pair: " << strerror(errno) << "\n";
            cleanup_pair();
            return 1;
        }
        int err = 0;
        if (!writeFile(broker.hk + "/cgroup.type", "threaded", &err) ||
            !writeFile(broker.rt + "/cgroup.type", "threaded", &err)) {
            std::cerr << "tether-cpuisolate-wrapper: cannot make cgroups threaded: " << strerror(err) << "\n";
            cleanup_pair();
            return 1;
        }
    }

    int sv[2] = {-1, -1};
    if (::socketpair(AF_UNIX, SOCK_STREAM, 0, sv) != 0) {
        std::cerr << "tether-cpuisolate-wrapper: socketpair failed: " << strerror(errno) << "\n";
        cleanup_pair();
        return 1;
    }
    // The application end must survive execve.
    ::fcntl(sv[1], F_SETFD, ::fcntl(sv[1], F_GETFD) & ~FD_CLOEXEC);

    broker.child = ::fork();
    if (broker.child < 0) {
        std::cerr << "tether-cpuisolate-wrapper: fork failed: " << strerror(errno) << "\n";
        ::close(sv[0]);
        ::close(sv[1]);
        cleanup_pair();
        return 1;
    }

    if (broker.child == 0) {
        ::close(sv[0]);
        std::vector<int> caps;
        if (opt.pass_net_raw) caps.push_back(CAP_NET_RAW);
        if (opt.pass_net_admin) caps.push_back(CAP_NET_ADMIN);
        if (opt.pass_sys_nice) caps.push_back(CAP_SYS_NICE);
        if (!configureProcessCaps(caps)) {
            std::cerr << "tether-cpuisolate-wrapper: failed to configure application capabilities\n";
            _exit(127);
        }
        LC::dropBounding(CAP_DAC_OVERRIDE);
        LC::lowerAmbient(CAP_DAC_OVERRIDE);
        // Prevent later execs (including a cap-enabled launcher) from
        // acquiring privileges the filtered application does not already
        // have.  This is the strong boundary; PR_CAPBSET_DROP is merely an
        // additional best-effort layer when CAP_SETPCAP happens to exist.
        if (::prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) != 0) {
            std::cerr << "tether-cpuisolate-wrapper: PR_SET_NO_NEW_PRIVS failed\n";
            _exit(127);
        }
        ::setenv("TETHER_CPUISOLATION_BROKER_FD", std::to_string(sv[1]).c_str(), 1);
        ::setenv("TETHER_CPUISOLATION_V2_SUFFIX", broker.suffix.c_str(), 1);
        ::setenv("TETHER_CPUISOLATION_WRAPPER", "1", 1);
        ::execvp(opt.program, opt.program_argv);
        std::cerr << "tether-cpuisolate-wrapper: exec " << opt.program << " failed: " << strerror(errno) << "\n";
        _exit(127);
    }

    ::close(sv[1]);
    broker.sock = sv[0];

    // The application is a same-uid descendant.  Prevent it from using the
    // ptrace-family interfaces to turn the broker into a confused deputy;
    // the brokered command protocol is the intended interface.
    if (::prctl(PR_SET_DUMPABLE, 0, 0, 0, 0) != 0 && opt.verbose)
        std::cerr << "tether-cpuisolate-wrapper: PR_SET_DUMPABLE failed: " << strerror(errno) << "\n";

    // Keep the application's capability set in the broker's permitted set.
    // cpuset migration internally performs scheduler/security checks which
    // require the migrating task's privileges to be a superset of the target
    // thread's privileges.  The broker is the small trusted process, so those
    // capabilities stay permitted but are effective only inside ScopedDac
    // operation blocks; ambient inheritance is cleared because the broker
    // never execs another program.
    LC::clearAmbient();
    for (int cap : {CAP_DAC_OVERRIDE, CAP_NET_RAW, CAP_NET_ADMIN, CAP_SYS_NICE})
        LC::setEffective(cap, false);

    struct sigaction sa{};
    sa.sa_handler = onStopSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, nullptr);
    sigaction(SIGINT, &sa, nullptr);

    std::string input;
    bool child_exited = false;
    int child_status = 0;
    while (!stop_requested) {
        const pid_t rc = ::waitpid(broker.child, &child_status, WNOHANG);
        if (rc == broker.child) {
            child_exited = true;
            break;
        }
        pollfd pfd{broker.sock, POLLIN | POLLHUP | POLLERR, 0};
        const int pr = ::poll(&pfd, 1, 200);
        if (pr < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (pr == 0) continue;
        if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) break;
        if (pfd.revents & POLLIN) {
            char buf[1024];
            const ssize_t n = ::read(broker.sock, buf, sizeof(buf));
            if (n <= 0) break;
            input.append(buf, static_cast<size_t>(n));
            if (input.size() > 16384) {
                std::cerr << "tether-cpuisolate-wrapper: broker command too long\n";
                break;
            }
            size_t pos = 0;
            while ((pos = input.find('\n')) != std::string::npos) {
                const std::string line = input.substr(0, pos);
                input.erase(0, pos + 1);
                if (!writeAll(broker.sock, broker.handle(line)))
                    break;
            }
        }
    }

    if (!child_exited && !stop_requested) {
        // The control socket can close slightly before the child becomes
        // waitable, and a malicious/buggy application may even close it while
        // continuing to run.  The broker's lifetime is the child's lifetime.
        pid_t wr;
        do {
            wr = ::waitpid(broker.child, &child_status, 0);
        } while (wr < 0 && errno == EINTR && !stop_requested);
        if (wr == broker.child) child_exited = true;
    }
    broker.finalCleanup();

    if (stop_requested) return 128 + stop_requested;
    if (child_exited) {
        if (WIFEXITED(child_status)) return WEXITSTATUS(child_status);
        if (WIFSIGNALED(child_status)) return 128 + WTERMSIG(child_status);
    }
    return 0;
}
