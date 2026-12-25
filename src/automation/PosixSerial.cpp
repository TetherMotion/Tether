#include "tether/automation/PosixSerial.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <chrono>
#include <termios.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/serial.h>
#endif

namespace tether::automation {

namespace detail {
bool setLinuxCustomBaud(int fd, uint32_t baud, std::string* error);
}

namespace {

void errnoString(const char* op, std::string* error) {
    if (!error) return;
    *error = op;
    *error += ": ";
    *error += std::strerror(errno);
}

speed_t baudConstantOrZero(uint32_t baud) {
    switch (baud) {
        case 50: return B50; case 75: return B75; case 110: return B110;
        case 134: return B134; case 150: return B150; case 200: return B200;
        case 300: return B300; case 600: return B600; case 1200: return B1200;
        case 1800: return B1800; case 2400: return B2400; case 4800: return B4800;
        case 9600: return B9600; case 19200: return B19200; case 38400: return B38400;
#ifdef B57600
        case 57600: return B57600;
#endif
#ifdef B115200
        case 115200: return B115200;
#endif
#ifdef B230400
        case 230400: return B230400;
#endif
#ifdef B460800
        case 460800: return B460800;
#endif
#ifdef B500000
        case 500000: return B500000;
#endif
#ifdef B576000
        case 576000: return B576000;
#endif
#ifdef B921600
        case 921600: return B921600;
#endif
#ifdef B1000000
        case 1000000: return B1000000;
#endif
#ifdef B1152000
        case 1152000: return B1152000;
#endif
#ifdef B1500000
        case 1500000: return B1500000;
#endif
#ifdef B2000000
        case 2000000: return B2000000;
#endif
#ifdef B2500000
        case 2500000: return B2500000;
#endif
#ifdef B3000000
        case 3000000: return B3000000;
#endif
#ifdef B3500000
        case 3500000: return B3500000;
#endif
#ifdef B4000000
        case 4000000: return B4000000;
#endif
        default: return B0;
    }
}

} // namespace

bool posixBaudConstant(uint32_t baud, unsigned long* speed_constant) {
    const speed_t s = baudConstantOrZero(baud);
    if (s == B0) return false;
    if (speed_constant) *speed_constant = static_cast<unsigned long>(s);
    return true;
}

bool applyPosixSerialConfig(termios& tio, const PosixSerialConfig& cfg,
                            std::string* error) {
    ::cfmakeraw(&tio);

    const speed_t speed = baudConstantOrZero(cfg.baud);
    if (speed == B0) {
        if (error) *error = "unsupported baud rate " + std::to_string(cfg.baud);
        return false;
    }
    /* Never OR B* into c_cflag: they are inputs to these setters, not
       portable c_cflag bit patterns. */
    ::cfsetispeed(&tio, speed);
    ::cfsetospeed(&tio, speed);

    tio.c_cflag &= ~CSIZE;
    switch (cfg.data_bits) {
        case 5: tio.c_cflag |= CS5; break;
        case 6: tio.c_cflag |= CS6; break;
        case 7: tio.c_cflag |= CS7; break;
        case 8: tio.c_cflag |= CS8; break;
        default:
            if (error) *error = "unsupported serial data bits " + std::to_string(cfg.data_bits);
            return false;
    }
    switch (cfg.parity) {
        case SerialParity::None:
            tio.c_cflag &= ~(PARENB | PARODD);
            break;
        case SerialParity::Even:
            tio.c_cflag |= PARENB;
            tio.c_cflag &= ~PARODD;
            break;
        case SerialParity::Odd:
            tio.c_cflag |= PARENB | PARODD;
            break;
    }
    if (cfg.stop_bits == SerialStopBits::Two) tio.c_cflag |= CSTOPB;
    else                                      tio.c_cflag &= ~CSTOPB;
#ifdef CRTSCTS
    if (cfg.rts_cts) tio.c_cflag |= CRTSCTS;
    else             tio.c_cflag &= ~CRTSCTS;
#endif
    if (cfg.xon_xoff) tio.c_iflag |= IXON | IXOFF;

    /* Input-side parity/framing checking is orthogonal to generating the
       parity bit and important for diagnostic serial links. */
    tio.c_iflag &= ~(INPCK | IGNPAR | PARMRK);
    if (cfg.parity != SerialParity::None) {
        switch (cfg.parity_check) {
            case SerialParityCheck::Passthrough: break;
            case SerialParityCheck::Drop:
                tio.c_iflag |= INPCK | IGNPAR;
                break;
            case SerialParityCheck::Mark:
                tio.c_iflag |= INPCK | PARMRK;
                break;
        }
    }
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    return true;
}

bool configurePosixRs485(int fd, bool enable, const PosixSerialConfig& cfg,
                         std::string* error) {
#ifdef __linux__
    serial_rs485 rs{};
    if (enable) {
        rs.flags = SER_RS485_ENABLED;
        if (cfg.rs485_rts_on_send) rs.flags |= SER_RS485_RTS_ON_SEND;
        if (cfg.rs485_rts_after_send) rs.flags |= SER_RS485_RTS_AFTER_SEND;
        rs.delay_rts_before_send = cfg.rs485_delay_rts_before_send_us;
        rs.delay_rts_after_send = cfg.rs485_delay_rts_after_send_us;
    }
    if (::ioctl(fd, TIOCSRS485, &rs) != 0) {
        errnoString("TIOCSRS485", error);
        return false;
    }
    return true;
#else
    (void)fd; (void)enable; (void)cfg;
    if (error) *error = "RS485 mode unsupported on this platform";
    return false;
#endif
}

bool configurePosixSerial(int fd, const PosixSerialConfig& cfg,
                          std::string* error) {
    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
        errnoString("tcgetattr", error);
        return false;
    }
    const bool custom_baud = baudConstantOrZero(cfg.baud) == B0;
    PosixSerialConfig termios_cfg = cfg;
    if (custom_baud) termios_cfg.baud = 115200;  // valid placeholder until termios2 below
    if (!applyPosixSerialConfig(tio, termios_cfg, error)) return false;

    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
        /* Ptys and virtual serial ports often cannot generate parity.  Some
           drivers report EINVAL on the read-back mismatch; callers that opt
           into fallback keep the data path and diagnose the missing parity
           by reading the resulting termios themselves. */
        if (!(cfg.allow_parity_fallback && errno == EINVAL &&
              cfg.parity != SerialParity::None)) {
            errnoString("tcsetattr", error);
            return false;
        }
        tio.c_cflag &= ~(PARENB | PARODD);
        if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
            errnoString("tcsetattr parity fallback", error);
            return false;
        }
    }
    if (custom_baud && !detail::setLinuxCustomBaud(fd, cfg.baud, error))
        return false;

    if (cfg.rs485 && !configurePosixRs485(fd, true, cfg, error))
        return false;
    return true;
}

int openPosixSerial(const char* path, const PosixSerialConfig& cfg,
                    std::string* error) {
    const int fd = ::open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        errnoString("open serial device", error);
        return -1;
    }
    if (!configurePosixSerial(fd, cfg, error)) {
        const int saved = errno;
        ::close(fd);
        errno = saved;
        return -1;
    }
    return fd;
}

namespace {




int remainingMs(std::chrono::steady_clock::time_point deadline,
                int timeout_ms) {
    if (timeout_ms < 0) return -1;
    const auto remain = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now()).count();
    return static_cast<int>(remain);
}

template <typename Io>
bool ioExact(int fd, uint8_t* data, size_t len, int timeout_ms,
             int* error_number, short events, bool zero_is_no_data, Io io) {
    if (len == 0) return true;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(timeout_ms < 0 ? 0 : timeout_ms);
    size_t off = 0;
    while (off < len) {
        const ssize_t n = io(fd, data + off, len - off);
        if (n > 0) {
            off += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        /* POSIX permits a nonblocking tty read to report either EAGAIN or
           0 when no data is available.  Treat 0 as no-data only for reads;
           for writes a zero-length progress indication is an I/O error. */
        if ((n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) ||
            (n == 0 && zero_is_no_data)) {
            const int remain = remainingMs(deadline, timeout_ms);
            if (remain == 0) {
                if (error_number) *error_number = ETIMEDOUT;
                return false;
            }
            const PosixWaitResult wr = posixPollFd(fd, events, remain);
            if (wr == PosixWaitResult::Ready) continue;
            if (error_number)
                *error_number = wr == PosixWaitResult::Timeout ? ETIMEDOUT : errno;
            return false;
        }
        if (error_number) *error_number = n < 0 ? errno : EIO;
        return false;
    }
    return true;
}

} // namespace

PosixWaitResult posixPollFd(int fd, short events, int timeout_ms) {
    for (;;) {
        pollfd p{fd, events, 0};
        const int rc = ::poll(&p, 1, timeout_ms);
        if (rc < 0 && errno == EINTR) continue;
        if (rc < 0) return PosixWaitResult::Error;
        if (rc == 0) return PosixWaitResult::Timeout;
        return (p.revents & (events | POLLERR | POLLHUP)) != 0
                   ? PosixWaitResult::Ready : PosixWaitResult::Timeout;
    }
}

bool posixWaitFd(int fd, short events, int timeout_ms) {
    return posixPollFd(fd, events, timeout_ms) == PosixWaitResult::Ready;
}

bool posixWriteAll(int fd, const uint8_t* data, size_t len, int timeout_ms,
                   int* error_number) {
    return ioExact(fd, const_cast<uint8_t*>(data), len, timeout_ms, error_number,
                   POLLOUT, false, [](int f, uint8_t* p, size_t n) {
                       return ::write(f, p, n);
                   });
}

bool posixReadExact(int fd, uint8_t* data, size_t len, int timeout_ms,
                    int* error_number) {
    return ioExact(fd, data, len, timeout_ms, error_number,
                   POLLIN, true, [](int f, uint8_t* p, size_t n) {
                       return ::read(f, p, n);
                   });
}

} // namespace tether::automation
