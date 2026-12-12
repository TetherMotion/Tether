/**
 * @file PosixSerial.hpp
 * @brief Shared POSIX serial-port configuration and bounded I/O helpers.
 *
 * This is the single termios implementation for Tether serial users.  It
 * deliberately uses cfsetispeed()/cfsetospeed(): the B* values are speed_t
 * constants, not portable c_cflag bit patterns.
 *
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0
 */
#pragma once

#include <cstdint>
#include <cstddef>
#include <span>
#include <string>
#include <termios.h>

namespace tether::automation {

enum class SerialParity : uint8_t { None, Even, Odd };
enum class SerialStopBits : uint8_t { One, Two };
enum class SerialParityCheck : uint8_t { Passthrough, Drop, Mark };

struct PosixSerialConfig {
    uint32_t baud = 9600;
    uint8_t data_bits = 8;
    SerialParity parity = SerialParity::None;
    SerialStopBits stop_bits = SerialStopBits::One;
    bool rts_cts = false;
    bool xon_xoff = false;
    SerialParityCheck parity_check = SerialParityCheck::Passthrough;
    bool allow_parity_fallback = false;
    bool rs485 = false;
    bool rs485_rts_on_send = true;
    bool rs485_rts_after_send = false;
    uint32_t rs485_delay_rts_before_send_us = 0;
    uint32_t rs485_delay_rts_after_send_us = 0;
};

/**Open a serial device nonblocking and apply cfg. Returns -1 on failure. */
int openPosixSerial(const char* path, const PosixSerialConfig& cfg,
                    std::string* error = nullptr);
/**Apply cfg to a termios structure without touching a device.
   Exposed so frame-format decisions are unit-testable independently of
   pseudo-terminal drivers that silently force CS8/no-parity. */
bool applyPosixSerialConfig(termios& tio, const PosixSerialConfig& cfg,
                            std::string* error = nullptr);
/**Apply cfg to an already-open serial fd. */
bool configurePosixSerial(int fd, const PosixSerialConfig& cfg,
                          std::string* error = nullptr);
/**Enable/disable driver-controlled RS485 mode on an already-open fd. */
bool configurePosixRs485(int fd, bool enable, const PosixSerialConfig& cfg,
                         std::string* error = nullptr);
/**Map common baud rates to termios constants; returns true when exact. */
bool posixBaudConstant(uint32_t baud, unsigned long* speed_constant);

enum class PosixWaitResult : uint8_t { Ready, Timeout, Error };
/**Detailed bounded poll helper. events is POLLIN/POLLOUT or a bitmask. */
PosixWaitResult posixPollFd(int fd, short events, int timeout_ms);
/**Bounded poll helper. events is POLLIN/POLLOUT or a bitmask. */
bool posixWaitFd(int fd, short events, int timeout_ms);
/**Write all bytes, waiting up to timeout_ms whenever the fd blocks. */
bool posixWriteAll(int fd, const uint8_t* data, size_t len, int timeout_ms,
                   int* error_number = nullptr);
/**Read exactly len bytes, waiting up to timeout_ms whenever the fd blocks. */
bool posixReadExact(int fd, uint8_t* data, size_t len, int timeout_ms,
                    int* error_number = nullptr);

inline bool posixWriteAll(int fd, std::span<const uint8_t> bytes,
                          int timeout_ms, int* error_number = nullptr) {
    return posixWriteAll(fd, bytes.data(), bytes.size(), timeout_ms, error_number);
}
inline bool posixReadExact(int fd, std::span<uint8_t> bytes,
                           int timeout_ms, int* error_number = nullptr) {
    return posixReadExact(fd, bytes.data(), bytes.size(), timeout_ms, error_number);
}

} // namespace tether::automation
