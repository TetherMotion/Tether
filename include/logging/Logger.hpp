#pragma once

#include <atomic>
#include <cstdint>
#include <cstdarg>
#include <cstdio>
#include <format>
#include <functional>
#include <string>
#include <string_view>
#include <algorithm>
#include <mutex>
#include <utility>
#include <vector>

namespace Tether {
namespace Platform {

//=============================================================================
// Log Levels
//=============================================================================

enum class LogLevel {
    None = 0,
    Error = 1,
    Warn = 2,
    Info = 3,
    Debug = 4,
    Verbose = 5
};

//=============================================================================
// Logging Interface
//=============================================================================

/**
 * @brief Platform-independent logging interface
 *
 * Default implementation uses printf. Can be overridden for ESP-IDF, etc.
 */
class Logger {
public:
    static Logger& instance();

    void setLevel(LogLevel level) {
        std::lock_guard<std::mutex> lock(mutex_);
        level_ = level;
        level_fast_.store(level, std::memory_order_relaxed);
    }
    LogLevel getLevel() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return level_;
    }

    // Lock-free level check for the TETHER_LOGx macros: without it every
    // call site pays the std::format/vformat cost even when the message
    // would be filtered out — which matters on realtime paths that log
    // per cycle or per queued move.
    bool isEnabled(LogLevel level) const {
        return level_fast_.load(std::memory_order_relaxed) >= level;
    }

    void log(LogLevel level, const char* tag, const char* format, ...);
    void logv(LogLevel level, const char* tag, const char* format, va_list args);
    void logFormatted(LogLevel level, const char* tag, std::string_view message);

    using LogHandler = std::function<void(LogLevel, const char*, const char*)>;
    void setHandler(LogHandler handler) {
        std::lock_guard<std::mutex> lock(mutex_);
        handler_ = std::move(handler);
    }
    using HandlerId = size_t;
    HandlerId addHandler(LogHandler handler);
    void removeHandler(HandlerId id);

    // Enable or disable printing ISO8601-like timestamps on console output
    // (default: enabled). This affects the default printf-based output only
    // and does not modify messages delivered to a custom handler.
    void setTimestampEnabled(bool enabled) {
        std::lock_guard<std::mutex> lock(mutex_);
        timestampEnabled_ = enabled;
    }
    bool isTimestampEnabled() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return timestampEnabled_;
    }

private:
    Logger() = default;
    LogLevel level_ = LogLevel::Info;
    std::atomic<LogLevel> level_fast_{LogLevel::Info};
    LogHandler handler_;
    std::vector<std::pair<HandlerId, LogHandler>> handlers_;
    HandlerId nextHandlerId_ = 1;
    bool timestampEnabled_ = true;
    mutable std::mutex mutex_;
};

// Helper that wraps std::vformat so the TETHER_LOGx macros can accept
// runtime format strings. Arguments are taken by value (to support packed
// bitfields and rvalues) and referenced by std::make_format_args.
template <typename... Args>
inline std::string logFormat(const char* fmt, Args... args) {
    return std::vformat(fmt, std::make_format_args(args...));
}

// Convenience macros matching ESP-IDF style (std::format-style, runtime vformat)
#ifndef TETHER_LOGE
#define TETHER_LOGE(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Error)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Error, tag, \
                Tether::Platform::logFormat(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif
#ifndef TETHER_LOGW
#define TETHER_LOGW(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Warn)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Warn, tag, \
                Tether::Platform::logFormat(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif
#ifndef TETHER_LOGI
#define TETHER_LOGI(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Info)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Info, tag, \
                Tether::Platform::logFormat(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif
#ifndef TETHER_LOGD
#define TETHER_LOGD(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Debug)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Debug, tag, \
                Tether::Platform::logFormat(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif
#ifndef TETHER_LOGV
#define TETHER_LOGV(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Verbose)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Verbose, tag, \
                Tether::Platform::logFormat(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif

// Compile-time validated std::format variants. These give compile-time
// format checking and better optimization for simple call sites, but they
// cannot be used inside lambdas that are stored in std::function (because
// std::format's format_string constructor is consteval and would cause
// immediate-escalation of the lambda's operator()).
#ifndef TETHER_LOGE_FMT
#define TETHER_LOGE_FMT(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Error)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Error, tag, \
                std::format(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif
#ifndef TETHER_LOGW_FMT
#define TETHER_LOGW_FMT(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Warn)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Warn, tag, \
                std::format(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif
#ifndef TETHER_LOGI_FMT
#define TETHER_LOGI_FMT(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Info)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Info, tag, \
                std::format(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif
#ifndef TETHER_LOGD_FMT
#define TETHER_LOGD_FMT(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Debug)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Debug, tag, \
                std::format(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif
#ifndef TETHER_LOGV_FMT
#define TETHER_LOGV_FMT(tag, fmt, ...) \
    do { \
        if (Tether::Platform::Logger::instance().isEnabled( \
                Tether::Platform::LogLevel::Verbose)) \
            Tether::Platform::Logger::instance().logFormatted( \
                Tether::Platform::LogLevel::Verbose, tag, \
                std::format(fmt __VA_OPT__(,) __VA_ARGS__)); \
    } while (0)
#endif

static inline void log_buffer_hex(const char* tag, const void* buffer, size_t len, LogLevel lvl) {
    const uint8_t* b = static_cast<const uint8_t*>(buffer);
    const size_t per_line = 16;
    for (size_t off = 0; off < len; off += per_line) {
        size_t chunk = std::min(per_line, len - off);
        std::string s;
        s.reserve(chunk * 3);
        for (size_t i = 0; i < chunk; ++i) {
            char tmp[4];
            std::snprintf(tmp, sizeof(tmp), "%02X ", b[off + i]);
            s += tmp;
        }
        switch (lvl) {
            case LogLevel::Error: TETHER_LOGE(tag, "{}", s); break;
            case LogLevel::Warn:  TETHER_LOGW(tag, "{}", s); break;
            case LogLevel::Info:  TETHER_LOGI(tag, "{}", s); break;
            case LogLevel::Debug: TETHER_LOGD(tag, "{}", s); break;
            case LogLevel::Verbose: TETHER_LOGV(tag, "{}", s); break;
            default: TETHER_LOGD(tag, "{}", s); break;
        }
    }
}

static inline void log_buffer_hex_level(const char* tag, const void* buffer, size_t len, int level) {
    LogLevel lvl = LogLevel::Debug;
    switch (level) {
        case 1: lvl = LogLevel::Error; break;
        case 2: lvl = LogLevel::Warn; break;
        case 3: lvl = LogLevel::Info; break;
        case 4: lvl = LogLevel::Debug; break;
        case 5: lvl = LogLevel::Verbose; break;
        default: lvl = LogLevel::Debug; break;
    }
    log_buffer_hex(tag, buffer, len, lvl);
}

#ifndef TETHER_LOG_BUFFER_HEX
#define TETHER_LOG_BUFFER_HEX(tag, buffer, len) Tether::Platform::log_buffer_hex(tag, buffer, len, Tether::Platform::LogLevel::Debug)
#endif
#ifndef TETHER_LOG_BUFFER_HEX_LEVEL
#define TETHER_LOG_BUFFER_HEX_LEVEL(tag, buffer, len, level) Tether::Platform::log_buffer_hex_level(tag, buffer, len, level)
#endif

}  // namespace Platform
}  // namespace Tether
