#pragma once

// Minimal Linux capability helpers used internally by the CPU-isolation
// runtime and the privilege-separating launcher.  They intentionally use the
// capget/capset syscalls directly so Tether does not gain a libcap dependency.

#ifdef __linux__

#include <linux/capability.h>
#include <linux/prctl.h>
#include <sys/prctl.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cstdint>
#include <vector>

namespace Tether::Platform::LinuxCapabilities {

struct Sets {
    uint64_t effective = 0;
    uint64_t permitted = 0;
    uint64_t inheritable = 0;
};

inline bool get(Sets& out) {
    __user_cap_header_struct hdr{};
    hdr.version = _LINUX_CAPABILITY_VERSION_3;
    hdr.pid = 0;
    __user_cap_data_struct data[2]{};
    if (::syscall(SYS_capget, &hdr, data) != 0) return false;
    out.effective = static_cast<uint64_t>(data[0].effective) |
                    (static_cast<uint64_t>(data[1].effective) << 32);
    out.permitted = static_cast<uint64_t>(data[0].permitted) |
                    (static_cast<uint64_t>(data[1].permitted) << 32);
    out.inheritable = static_cast<uint64_t>(data[0].inheritable) |
                      (static_cast<uint64_t>(data[1].inheritable) << 32);
    return true;
}

inline bool set(const Sets& sets) {
    __user_cap_header_struct hdr{};
    hdr.version = _LINUX_CAPABILITY_VERSION_3;
    hdr.pid = 0;
    __user_cap_data_struct data[2]{};
    data[0].effective = static_cast<__u32>(sets.effective);
    data[1].effective = static_cast<__u32>(sets.effective >> 32);
    data[0].permitted = static_cast<__u32>(sets.permitted);
    data[1].permitted = static_cast<__u32>(sets.permitted >> 32);
    data[0].inheritable = static_cast<__u32>(sets.inheritable);
    data[1].inheritable = static_cast<__u32>(sets.inheritable >> 32);
    return ::syscall(SYS_capset, &hdr, data) == 0;
}

inline bool contains(uint64_t mask, int cap) {
    return cap >= 0 && cap < 64 && ((mask >> cap) & 1ULL) != 0;
}

inline bool effective(int cap) {
    Sets s;
    return get(s) && contains(s.effective, cap);
}

inline bool permitted(int cap) {
    Sets s;
    return get(s) && contains(s.permitted, cap);
}

inline bool setInheritable(int cap, bool enabled) {
    if (cap < 0 || cap >= 64) return false;
    Sets s;
    if (!get(s)) return false;
    if (enabled) s.inheritable |= (1ULL << cap);
    else s.inheritable &= ~(1ULL << cap);
    return set(s);
}

inline bool setEffective(int cap, bool enabled) {
    if (cap < 0 || cap >= 64) return false;
    Sets s;
    if (!get(s)) return false;
    if (enabled) s.effective |= (1ULL << cap);
    else s.effective &= ~(1ULL << cap);
    return set(s);
}

inline bool setExact(const std::vector<int>& caps) {
    Sets next;
    for (int cap : caps) {
        if (cap < 0 || cap >= 64) return false;
        const uint64_t bit = 1ULL << cap;
        next.effective |= bit;
        next.permitted |= bit;
        next.inheritable |= bit;
    }
    return set(next);
}

inline bool clearAmbient() {
    return ::prctl(PR_CAP_AMBIENT, PR_CAP_AMBIENT_CLEAR_ALL, 0, 0, 0) == 0;
}

inline bool lowerAmbient(int cap) {
    return ::prctl(PR_CAP_AMBIENT, PR_CAP_AMBIENT_LOWER, cap, 0, 0) == 0;
}

inline bool raiseAmbient(int cap) {
    return ::prctl(PR_CAP_AMBIENT, PR_CAP_AMBIENT_RAISE, cap, 0, 0) == 0;
}

inline bool dropBounding(int cap) {
    return ::prctl(PR_CAPBSET_DROP, cap, 0, 0, 0) == 0;
}

} // namespace Tether::Platform::LinuxCapabilities

#endif // __linux__
