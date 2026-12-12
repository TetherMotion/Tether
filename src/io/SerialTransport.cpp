/**
 * @file SerialTransport.cpp
 * @brief Serial transport implementations.
 * @copyright Copyright (C) 2025-2026 Tether Authors
 */
#include "tether/io/SerialTransport.hpp"

#if !defined(ESP_PLATFORM)
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>
#include <sys/ioctl.h>
#include <cerrno>
#include <cstring>
#endif

#if defined(__linux__)
// Kernel UAPI termios2 layout (stable ABI, asm-generic/termbits.h). The
// legacy TCSETS termios has no c_ispeed/c_ospeed fields, so arbitrary baud
// rates can only round-trip through TCGETS2/TCSETS2 — cfsetspeed()/
// cfsetospeed() reject non-B* rates on glibc < 2.42. The tag name matches
// the kernel's so the TCGETS2/TCSETS2 ioctl macros resolve to the same
// 44-byte ABI. Defined locally because <asm/termbits.h> conflicts with
// glibc's struct termios.
struct termios2 {
    tcflag_t c_iflag;
    tcflag_t c_oflag;
    tcflag_t c_cflag;
    tcflag_t c_lflag;
    cc_t c_line;
    cc_t c_cc[19];
    speed_t c_ispeed;
    speed_t c_ospeed;
};

#ifndef BOTHER
// BOTHER selects c_ispeed/c_ospeed for non-standard baud rates. On Linux
// BOTHER == CBAUDEX; both live only in kernel headers glibc does not
// expose via <termios.h>.
#ifndef CBAUDEX
#define CBAUDEX 000000010000
#endif
#define BOTHER CBAUDEX
#endif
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

static speed_t baudToSpeed(uint32_t baud) {
    switch (baud) {
        case 9600:    return B9600;
        case 19200:   return B19200;
        case 38400:   return B38400;
        case 57600:   return B57600;
        case 115200:  return B115200;
        case 230400:  return B230400;
        case 460800:  return B460800;
        case 921600:  return B921600;
        case 1000000: return B1000000;
        case 1500000: return B1500000;
        case 2000000: return B2000000;
        case 3000000: return B3000000;
        default:      return B0;  // sentinel: use cfsetspeed for non-standard rates
    }
}

bool PosixSerialDriver::open(const char* port, uint32_t baudRate) {
    fd_ = ::open(port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) return false;

    // Clear non-blocking after open
    int flags = fcntl(fd_, F_GETFL, 0);
    fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);

    struct termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    speed_t spd = baudToSpeed(baudRate);
    const bool customBaud = (spd == B0);
    if (customBaud) {
        // Non-standard baud rate (e.g. 250000 for Klipper). cfsetspeed()
        // rejects non-B* rates on glibc < 2.42; the termios2 ioctl path
        // below carries the real rate. c_cflag baud bits are fixed there.
    } else {
        cfsetospeed(&tty, spd);
        cfsetispeed(&tty, spd);
    }

    // 8N1
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    tty.c_cflag |= (CLOCAL | CREAD);

    // Raw mode
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
    tty.c_oflag &= ~OPOST;
    tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);

    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 1;  // 100ms timeout

#if defined(__linux__) && defined(TCSETS2)
    if (customBaud) {
        struct termios2 t2 {};
        if (::ioctl(fd_, TCGETS2, &t2) != 0) {
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        t2.c_iflag = tty.c_iflag;
        t2.c_oflag = tty.c_oflag;
        t2.c_lflag = tty.c_lflag;
        t2.c_line = tty.c_line;
        std::memcpy(t2.c_cc, tty.c_cc, sizeof(t2.c_cc));
        t2.c_cflag =
            (tty.c_cflag & ~static_cast<tcflag_t>(CBAUD)) | BOTHER;
        t2.c_ispeed = baudRate;
        t2.c_ospeed = baudRate;
        if (::ioctl(fd_, TCSETS2, &t2) != 0) {
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        return true;
    }
#endif
    if (customBaud) {
        // Non-Linux fallback: no portable way to express arbitrary baud.
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    return true;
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

    // timeoutMs == 0 is a non-blocking poll per the Transport contract;
    // select() with a zero timeval implements both cases.
    {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fd_, &readfds);
        struct timeval tv;
        tv.tv_sec = timeoutMs / 1000;
        tv.tv_usec = (timeoutMs % 1000) * 1000;
        int sel = ::select(fd_ + 1, &readfds, nullptr, nullptr, &tv);
        if (sel <= 0) return 0;
    }

    ssize_t n = ::read(fd_, buf, maxLen);
    return (n > 0) ? static_cast<size_t>(n) : 0;
}

bool PosixSerialDriver::isOpen() const {
    return fd_ >= 0;
}

#endif // !ESP_PLATFORM

}} // namespace tether::io
