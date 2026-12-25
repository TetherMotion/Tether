#include "tether/modbus/link/SerialPortLink.hpp"
#include "tether/automation/PosixSerial.hpp"

#if !defined(ESP_PLATFORM)

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/serial.h>
#endif

namespace tether::modbus {
namespace {

ModbusError sysErr(std::string what, int e) {
    return ModbusError::transport(what + ": " + std::strerror(e), e);
}

} // namespace

SerialPortLink::SerialPortLink(SerialConfig cfg, OpenOpts opts)
    : cfg_(std::move(cfg)), opts_(opts) {}

SerialPortLink::~SerialPortLink() { close(); }

Expected<void> SerialPortLink::applyTermios(int fd, const SerialConfig& c,
                                            const OpenOpts& o) {
    tether::automation::PosixSerialConfig pc;
    pc.baud = c.baud;
    pc.data_bits = c.dataBits;
    pc.parity = c.parity == Parity::Even ? tether::automation::SerialParity::Even
              : c.parity == Parity::Odd  ? tether::automation::SerialParity::Odd
                                         : tether::automation::SerialParity::None;
    pc.stop_bits = c.stopBits == StopBits::Two
                       ? tether::automation::SerialStopBits::Two
                       : tether::automation::SerialStopBits::One;
    pc.rts_cts = c.flow == FlowControl::RtsCts;
    pc.xon_xoff = c.flow == FlowControl::XonXoff;
    pc.parity_check =
        o.parityCheck == ParityCheck::Drop ? tether::automation::SerialParityCheck::Drop :
        o.parityCheck == ParityCheck::Mark ? tether::automation::SerialParityCheck::Mark :
                                             tether::automation::SerialParityCheck::Passthrough;
    /* Historical behavior: virtual serial ports that cannot generate parity
       still provide a byte stream, with parityApplied() reporting the
       fallback after read-back. */
    pc.allow_parity_fallback = true;

    std::string error;
    if (!tether::automation::configurePosixSerial(fd, pc, &error))
        return err(ModbusError::config(error));
    return {};
}

Expected<void> SerialPortLink::setRts(bool on) {
#ifdef TIOCMBIS
    int status;
    if (::ioctl(fd_, TIOCMGET, &status) != 0)
        return err(sysErr("TIOCMGET", errno));
    if (on) status |= TIOCM_RTS; else status &= ~TIOCM_RTS;
    if (::ioctl(fd_, TIOCMSET, &status) != 0)
        return err(sysErr("TIOCMSET", errno));
    return {};
#else
    (void)on;
    return err(ModbusError::unsupported("RTS control unavailable"));
#endif
}

Expected<void> SerialPortLink::openOnce() {
    int flags = O_RDWR | O_NOCTTY | O_NONBLOCK;
    fd_ = ::open(cfg_.device.c_str(), flags);
    if (fd_ < 0) return err(sysErr("open " + cfg_.device, errno));
    if (opts_.exclusive) {
        if (::ioctl(fd_, TIOCEXCL) != 0) {
            const int e = errno;
            ::close(fd_); fd_ = -1;
            return err(sysErr("TIOCEXCL", e));
        }
    }
    if (auto e = applyTermios(fd_, cfg_, opts_); !e) {
        ::close(fd_); fd_ = -1;
        return err(e.error());
    }
    ::tcflush(fd_, TCIOFLUSH);
    unmarker_ = ParityUnmarker{};

    // Read back what the driver actually accepted. PARENB may be dropped
    // on parity-less ports (ptys, virtual ports) — parityApplied_ reports
    // that for diagnostics. Un-marking keys off INPCK|PARMRK instead:
    // when those are set the tty PARMRK-escapes the input stream
    // (literal 0xFF arrives doubled even without PARENB), so un-marking
    // is required for plain data integrity, not just error marking.
    termios rb{};
    const bool gotRb = ::tcgetattr(fd_, &rb) == 0;
    parityApplied_ = cfg_.parity == Parity::None ||
                     (gotRb && (rb.c_cflag & PARENB));
    unmarkActive_ = gotRb &&
                    (rb.c_iflag & (INPCK | PARMRK)) == (INPCK | PARMRK);

#ifdef __linux__
    if (opts_.rs485) {
        serial_rs485 rs{};
        rs.flags = SER_RS485_ENABLED | SER_RS485_RTS_ON_SEND;
        if (opts_.rs485DelayUs > 0) {
            rs.flags |= SER_RS485_RTS_AFTER_SEND;
            rs.delay_rts_after_send = uint32_t(opts_.rs485DelayUs);
        }
        ::ioctl(fd_, TIOCSRS485, &rs); // best-effort; manual_rts falls back
    }
#endif
    // Return to blocking-with-poll semantics (fd stays O_NONBLOCK; we poll).
    return {};
}

Expected<void> SerialPortLink::open() {
    if (fd_ >= 0) return {};
    return openOnce();
}

void SerialPortLink::close() {
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

bool SerialPortLink::isOpen() const { return fd_ >= 0; }

Expected<void> SerialPortLink::write(std::span<const uint8_t> bytes,
                                     int timeoutMs) {
    if (fd_ < 0) return err(ModbusError::transport("not open"));
    if (opts_.rtsBefore) {
        if (auto e = setRts(true); !e) return e;
        if (opts_.rs485DelayUs > 0)
            ::usleep(uint32_t(opts_.rs485DelayUs));
    }
    int writeErr = 0;
    if (!tether::automation::posixWriteAll(fd_, bytes, timeoutMs, &writeErr)) {
        if (opts_.rtsBefore) (void)setRts(false);
        if (writeErr == ETIMEDOUT)
            return err(ModbusError::timedOut("serial write timeout"));
        return err(sysErr("serial write", writeErr));
    }
    ::tcdrain(fd_);
    if (opts_.rtsBefore) {
        if (opts_.rs485DelayUs > 0)
            ::usleep(uint32_t(opts_.rs485DelayUs));
        (void)setRts(false);
    }
    if (tap_) tap_(true, bytes);
    return {};
}

Expected<size_t> SerialPortLink::read(std::span<uint8_t> buf, int timeoutMs) {
    if (fd_ < 0) return err<size_t>(ModbusError::transport("not open"));
    const auto wr = tether::automation::posixPollFd(fd_, POLLIN, timeoutMs);
    if (wr == tether::automation::PosixWaitResult::Error)
        return err<size_t>(sysErr("poll", errno));
    if (wr == tether::automation::PosixWaitResult::Timeout)
        return size_t{0};
    const ssize_t n = ::read(fd_, buf.data(), buf.size());
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return size_t{0};
        return err<size_t>(sysErr("serial read", errno));
    }
    if (n == 0) return size_t{0};
    if (unmarkActive_) {
        // PARMRK mode: strip FF 00 <err-byte> marks / collapse FF FF.
        const std::vector<uint8_t> marked(buf.begin(), buf.begin() + n);
        std::vector<uint8_t> clean;
        parityMarkedErrors_ += unmarker_.feed(marked, clean);
        if (clean.empty()) return size_t{0};
        const size_t out = std::min(clean.size(), buf.size());
        std::copy_n(clean.begin(), out, buf.begin());
        if (tap_) tap_(false, buf.subspan(0, out));
        return out;
    }
    if (tap_) tap_(false, buf.subspan(0, size_t(n)));
    return size_t(n);
}

Expected<void> SerialPortLink::flush(Flush f) {
    if (fd_ < 0) return err(ModbusError::transport("not open"));
    switch (f) {
        case Flush::Rx:   ::tcflush(fd_, TCIFLUSH); break;
        case Flush::Tx:   ::tcflush(fd_, TCOFLUSH); break;
        case Flush::Both: ::tcflush(fd_, TCIOFLUSH); break;
    }
    return {};
}

Expected<size_t> SerialPortLink::drain() {
    if (fd_ < 0) return err<size_t>(ModbusError::transport("not open"));
    int avail = 0;
    if (::ioctl(fd_, FIONREAD, &avail) != 0)
        return err<size_t>(sysErr("FIONREAD", errno));
    if (avail <= 0) return size_t{0};
    std::vector<uint8_t> tmp; tmp.resize(size_t(avail));
    const ssize_t n = ::read(fd_, tmp.data(), tmp.size());
    return n > 0 ? size_t(n) : size_t{0};
}

LinkInfo SerialPortLink::info() const {
    return {"serial:" + cfg_.describe(), cfg_.describe(),
            LinkKind::Serial, true, true};
}

int SerialPortLink::fd() const { return fd_; }

Expected<SerialPortLink::SerialErrorCounters>
SerialPortLink::serialErrors() const {
#ifdef TIOCGICOUNT
    if (fd_ < 0) return err<SerialErrorCounters>(
        ModbusError::transport("not open"));
    struct serial_icounter_struct ic{};
    if (::ioctl(fd_, TIOCGICOUNT, &ic) != 0)
        return err<SerialErrorCounters>(sysErr("TIOCGICOUNT", errno));
    SerialErrorCounters c;
    c.frame = ic.frame;
    c.parity = ic.parity;
    c.overrun = ic.overrun;
    c.brk = ic.brk;
    return c;
#else
    return err<SerialErrorCounters>(
        ModbusError::unsupported("serial error counters unavailable"));
#endif
}

Expected<std::unique_ptr<ILink>>
makeSerialLink(const SerialConfig& cfg, const OpenOpts& opts) {
    return std::make_unique<SerialPortLink>(cfg, opts);
}

} // namespace tether::modbus

#endif // !ESP_PLATFORM
