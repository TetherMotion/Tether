/**
 * @file SerialTransport.cpp
 * @brief Serial transport implementations.
 * @copyright Copyright (C) 2025-2026 Tether Authors
 */
#include "tether/io/SerialTransport.hpp"
#include "tether/automation/PosixSerial.hpp"

#if !defined(ESP_PLATFORM)
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>
#include <poll.h>
#include <cerrno>
#include <cstring>
#endif

namespace tether { namespace io {

// ---------------------------------------------------------------------------
// SerialTransport
// ---------------------------------------------------------------------------

SerialTransport::SerialTransport(std::unique_ptr<ISerialDriver> driver)
    : driver_(std::move(driver)) {}

SerialTransport::~SerialTransport() {
    close();
}

bool SerialTransport::send(const uint8_t* data, size_t len) {
    if (!driver_ || !driver_->isOpen()) return false;
    size_t sent = 0;
    while (sent < len) {
        size_t n = driver_->write(data + sent, len - sent);
        if (n == 0) return false;
        sent += n;
    }
    return true;
}

size_t SerialTransport::receive(uint8_t* buf, size_t maxLen, uint32_t timeoutMs) {
    if (!driver_ || !driver_->isOpen()) return 0;
    return driver_->read(buf, maxLen, timeoutMs);
}

void SerialTransport::close() {
    if (driver_) driver_->close();
}

bool SerialTransport::isConnected() const {
    return driver_ && driver_->isOpen();
}

// ---------------------------------------------------------------------------
// PosixSerialDriver
// ---------------------------------------------------------------------------

#if !defined(ESP_PLATFORM)

PosixSerialDriver::~PosixSerialDriver() {
    close();
}

bool PosixSerialDriver::open(const char* port, uint32_t baudRate) {
    tether::automation::PosixSerialConfig cfg;
    cfg.baud = baudRate;
    cfg.data_bits = 8;
    cfg.parity = tether::automation::SerialParity::None;
    cfg.stop_bits = tether::automation::SerialStopBits::One;
    fd_ = tether::automation::openPosixSerial(port, cfg, nullptr);
    return fd_ >= 0;
}

void PosixSerialDriver::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

size_t PosixSerialDriver::write(const uint8_t* data, size_t len) {
    if (fd_ < 0) return 0;
    ssize_t n = ::write(fd_, data, len);
    return (n > 0) ? static_cast<size_t>(n) : 0;
}

size_t PosixSerialDriver::read(uint8_t* buf, size_t maxLen, uint32_t timeoutMs) {
    if (fd_ < 0) return 0;

    // timeoutMs == 0 is a non-blocking poll per the Transport contract.
    if (!tether::automation::posixWaitFd(fd_, POLLIN, static_cast<int>(timeoutMs)))
        return 0;

    ssize_t n = ::read(fd_, buf, maxLen);
    return (n > 0) ? static_cast<size_t>(n) : 0;
}

bool PosixSerialDriver::isOpen() const {
    return fd_ >= 0;
}

#endif // !ESP_PLATFORM

}} // namespace tether::io
