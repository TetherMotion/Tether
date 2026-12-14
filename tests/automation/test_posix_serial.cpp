#include <gtest/gtest.h>
#include "tether/automation/PosixSerial.hpp"

#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <string>

using namespace tether::automation;

namespace {

struct PtyPair {
    int masterFd = -1;
    std::string slavePath;

    static PtyPair create() {
        PtyPair pair;
        int slaveFd = -1;
        char name[128]{};
        if (::openpty(&pair.masterFd, &slaveFd, name, nullptr, nullptr) != 0) {
            pair.masterFd = -1;
            return pair;
        }
        pair.slavePath = name;
        ::close(slaveFd);
        return pair;
    }
    ~PtyPair() {
        if (masterFd >= 0) ::close(masterFd);
    }
};

struct FdGuard {
    int fd = -1;
    ~FdGuard() { if (fd >= 0) ::close(fd); }
};

} // namespace

TEST(AutomationPosixSerial, OpenConfiguresAndRoundTripsBytes) {
    auto pty = PtyPair::create();
    ASSERT_GE(pty.masterFd, 0);

    PosixSerialConfig cfg;
    cfg.baud = 115200;
    cfg.data_bits = 8;
    cfg.parity = SerialParity::None;
    cfg.stop_bits = SerialStopBits::One;

    FdGuard serial;
    std::string error;
    serial.fd = openPosixSerial(pty.slavePath.c_str(), cfg, &error);
    ASSERT_GE(serial.fd, 0) << error;

    termios tio{};
    ASSERT_EQ(::tcgetattr(serial.fd, &tio), 0);
    EXPECT_EQ(::cfgetispeed(&tio), B115200);
    EXPECT_EQ(::cfgetospeed(&tio), B115200);
    EXPECT_EQ(tio.c_cflag & CSIZE, CS8);
    EXPECT_EQ(tio.c_cflag & PARENB, 0);
    EXPECT_EQ(tio.c_cflag & CSTOPB, 0);

    const uint8_t out[] = {1, 2, 3, 0xFE};
    int e = 0;
    ASSERT_TRUE(posixWriteAll(serial.fd, out, sizeof(out), 100, &e)) << e;
    uint8_t masterBuf[8]{};
    ASSERT_EQ(::read(pty.masterFd, masterBuf, sizeof(masterBuf)), 4);
    EXPECT_EQ(std::memcmp(masterBuf, out, sizeof(out)), 0);

    const uint8_t in[] = {9, 8, 7};
    ASSERT_EQ(::write(pty.masterFd, in, sizeof(in)), 3);
    uint8_t got[3]{};
    ASSERT_TRUE(posixReadExact(serial.fd, got, sizeof(got), 100, &e)) << e;
    EXPECT_EQ(std::memcmp(got, in, sizeof(in)), 0);
}

TEST(AutomationPosixSerial, ConfiguresParityDataAndStopBits) {
    PosixSerialConfig cfg;
    cfg.baud = 9600;
    cfg.data_bits = 7;
    cfg.parity = SerialParity::Even;
    cfg.stop_bits = SerialStopBits::Two;

    termios tio{};
    std::string error;
    ASSERT_TRUE(applyPosixSerialConfig(tio, cfg, &error)) << error;
    EXPECT_EQ(::cfgetispeed(&tio), B9600);
    EXPECT_EQ(::cfgetospeed(&tio), B9600);
    EXPECT_EQ(tio.c_cflag & CSIZE, CS7);
    EXPECT_NE(tio.c_cflag & PARENB, 0);
    EXPECT_EQ(tio.c_cflag & PARODD, 0);
    EXPECT_NE(tio.c_cflag & CSTOPB, 0);

    cfg.data_bits = 9;
    EXPECT_FALSE(applyPosixSerialConfig(tio, cfg, &error));
}

TEST(AutomationPosixSerial, RejectsUnsupportedBaudAndInvalidPath) {
    PosixSerialConfig cfg;
    cfg.baud = 12345;
    std::string error;
    EXPECT_EQ(openPosixSerial("/dev/null", cfg, &error), -1);
    EXPECT_FALSE(error.empty());

    cfg.baud = 115200;
    EXPECT_EQ(openPosixSerial("/definitely/not/a/serial/device", cfg, &error), -1);
}

TEST(AutomationPosixSerial, ReadExactUsesOneOverallDeadline) {
    auto pty = PtyPair::create();
    ASSERT_GE(pty.masterFd, 0);

    PosixSerialConfig cfg;
    cfg.baud = 115200;
    FdGuard serial;
    serial.fd = openPosixSerial(pty.slavePath.c_str(), cfg, nullptr);
    ASSERT_GE(serial.fd, 0);

    const uint8_t one = 42;
    ASSERT_EQ(::write(pty.masterFd, &one, 1), 1);
    uint8_t got[4]{};
    int e = 0;
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(posixReadExact(serial.fd, got, sizeof(got), 60, &e));
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start).count();
    EXPECT_EQ(e, ETIMEDOUT);
    EXPECT_LT(elapsed, 180);
    EXPECT_EQ(got[0], one);
}

TEST(AutomationPosixSerial, EmptyIoAndZeroTimeoutBehavior) {
    auto pty = PtyPair::create();
    ASSERT_GE(pty.masterFd, 0);
    PosixSerialConfig cfg;
    cfg.baud = 115200;
    FdGuard serial;
    serial.fd = openPosixSerial(pty.slavePath.c_str(), cfg, nullptr);
    ASSERT_GE(serial.fd, 0);

    EXPECT_TRUE(posixReadExact(serial.fd, nullptr, 0, 0, nullptr));
    EXPECT_TRUE(posixWriteAll(serial.fd, nullptr, 0, 0, nullptr));

    uint8_t byte = 0;
    int e = 0;
    EXPECT_FALSE(posixReadExact(serial.fd, &byte, 1, 0, &e));
}
