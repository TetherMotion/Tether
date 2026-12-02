/**
 * @file test_cyclic_channel.cpp
 * @brief Unit + integration tests for the cyclic wire channel.
 *
 * Coverage:
 *  - ICyclicChannel default txSendParts implementation (iovec staging).
 *  - cyclicChannelBpfProgram: exported instruction words, both filters.
 *  - Userspace cBPF interpreter over the *production* program bytes —
 *    exhaustive truth-table incl. boundary indexes and short frames.
 *  - Real kernel BPF execution: SO_ATTACH_FILTER on an AF_UNIX
 *    SOCK_DGRAM socketpair (unprivileged) — proves the exact program
 *    bytes are accepted by and behave correctly in the kernel's BPF
 *    interpreter.
 *  - LinuxSocketChannel over a caller-provided fd (unix dgram pair):
 *    rxPoll / rxHold / rxRelease / bank exhaustion / drop counter.
 *  - Live AF_PACKET tests on the loopback interface (skipped without
 *    CAP_NET_RAW): two-socket BPF demux + ring channel RX/TX.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <deque>
#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "tether/ethercat/CyclicChannel.hpp"
#include "tether/ethercat/LogicalAddressManager.hpp"
#include "tether/ethercat/Master.hpp"
#include "tether/ethercat/PDOManager.hpp"
#include "tether/ethercat/Types.hpp"
#include "ethercat/raw/CyclicDatapath.hpp"
#include "ethercat/raw/SlaveRegistry.hpp"

#ifdef __linux__
#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/filter.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

using namespace EtherCAT;

namespace {

#ifdef __linux__

// ============================================================================
// Userspace cBPF interpreter — the *exact* instruction subset our programs
// use.  Runs the production bytes, not a reimplementation of the policy.
// Kernel semantics: an out-of-bounds BPF_ABS load rejects the packet
// (filter returns 0 for the whole program).
// ============================================================================

uint32_t runBpf(const sock_filter* prog, size_t n,
                const uint8_t* pkt, size_t len)
{
    uint32_t a = 0;
    size_t pc = 0;
    while (pc < n) {
        const sock_filter& in = prog[pc];
        const uint16_t cls = in.code & 0x07;
        switch (cls) {
        case BPF_LD: {
            const uint32_t k = in.k;
            const uint16_t sz = in.code & 0x18;
            const size_t need = (sz == BPF_B) ? 1 : (sz == BPF_H) ? 2 : 4;
            if ((in.code & 0xe0) != BPF_ABS || k + need > len)
                return 0;                       // OOB → kernel drops packet
            if (sz == BPF_B)      a = pkt[k];
            else if (sz == BPF_H) a = (pkt[k] << 8) | pkt[k + 1];
            else                  a = (pkt[k] << 24) | (pkt[k+1] << 8)
                                    | (pkt[k+2] << 16) | pkt[k+3];
            ++pc;
            break;
        }
        case BPF_JMP: {
            const uint16_t op = in.code & 0xf0;
            bool taken = false;
            if (op == BPF_JEQ)      taken = (a == in.k);
            else if (op == BPF_JGE) taken = (a >= in.k);
            else if (op == BPF_JGT) taken = (a >  in.k);
            else if (op == BPF_JA) { pc += in.k + 1; break; }  // kernel: pc += k
            pc += taken ? (in.jt + 1) : (in.jf + 1);
            break;
        }
        case BPF_RET:
            return in.k;
        default:
            ADD_FAILURE() << "unsupported insn class " << cls;
            return 0;
        }
    }
    return 0;
}

/// Minimal EtherCAT frame: [dst 6][src 6][0x88A4][ecat hdr][cmd][idx]...
std::vector<uint8_t> makeEcatFrame(uint8_t idx, uint16_t ethertype = 0x88A4,
                                   size_t len = 60)
{
    std::vector<uint8_t> f(len, 0);
    if (len > 13) { f[12] = ethertype >> 8; f[13] = ethertype & 0xFF; }
    if (len > 14) f[14] = 0x10;
    if (len > 16) f[16] = 0x0C;             // cmd = LRW (arbitrary)
    if (len > 17) f[17] = idx;
    return f;
}

/// 802.1Q-tagged EtherCAT frame: [dst 6][src 6][0x8100][TCI][inner-et]
/// [ecat hdr][cmd][idx @21]... — Q15 demux path.
std::vector<uint8_t> makeVlanEcatFrame(uint8_t idx,
                                       uint16_t inner_et = 0x88A4,
                                       size_t len = 64)
{
    std::vector<uint8_t> f(len, 0);
    if (len > 13) { f[12] = 0x81; f[13] = 0x00; }
    if (len > 15) { f[14] = 0x00; f[15] = 0x01; }        // TCI: VLAN 1
    if (len > 17) { f[16] = inner_et >> 8; f[17] = inner_et & 0xFF; }
    if (len > 18) f[18] = 0x10;
    if (len > 20) f[20] = 0x0C;
    if (len > 21) f[21] = idx;
    return f;
}

#endif // __linux__

} // anonymous namespace

#ifdef __linux__

// ============================================================================
// BPF program structure
// ============================================================================

TEST(CyclicBpf, ProgramShape) {
    CyclicBpfInsn prog[16];
    ASSERT_EQ(cyclicChannelBpfProgram(true, prog, 16), kCyclicBpfInsnCount);
    ASSERT_EQ(cyclicChannelBpfProgram(false, prog, 16), kCyclicBpfInsnCount);
    // Too-small buffer must return 0 without writing.
    EXPECT_EQ(cyclicChannelBpfProgram(true, prog, 3), 0u);
    EXPECT_EQ(cyclicChannelBpfProgram(true, nullptr, 0), 0u);
}

TEST(CyclicBpf, InsnLayoutMatchesSockFilter) {
    static_assert(sizeof(CyclicBpfInsn) == sizeof(sock_filter));
    EXPECT_EQ(offsetof(CyclicBpfInsn, code), offsetof(sock_filter, code));
    EXPECT_EQ(offsetof(CyclicBpfInsn, jt),   offsetof(sock_filter, jt));
    EXPECT_EQ(offsetof(CyclicBpfInsn, jf),   offsetof(sock_filter, jf));
    EXPECT_EQ(offsetof(CyclicBpfInsn, k),    offsetof(sock_filter, k));
}

TEST(CyclicBpf, CyclicFilterAcceptsOnlyFastpathIdx) {
    // The accept range is the whole fastpath band 0x9C..0xFF — rotating
    // pool (0x9C..0xDF, 0xF0..0xFD), PDO-slice idxes (0xE0..0xEF) and the
    // DC-timepoint idx 0xFF — EXCEPT 0xFE fire-and-forget, whose echoes
    // must stay on the async parser.  Async allocIdx() never reaches
    // 0x9C, so first-idx demux stays exact.
    CyclicBpfInsn prog[16];
    ASSERT_EQ(cyclicChannelBpfProgram(true, prog, 16), kCyclicBpfInsnCount);
    const auto* f = reinterpret_cast<const sock_filter*>(prog);

    for (uint8_t idx : {0x9C, 0x9D, 0xA0, 0xDF,
                        0xE0, 0xE1, 0xE7, 0xEF,          // PDO-slice band
                        0xF0, 0xF7, 0xF8, 0xFA, 0xFD,
                        0xFF}) {                         // DC timepoint
        auto frame = makeEcatFrame(idx);
        EXPECT_NE(runBpf(f, kCyclicBpfInsnCount, frame.data(), frame.size()), 0u)
            << "idx 0x" << std::hex << (int)idx;
    }
    for (uint8_t idx : {0x00, 0x01, 0x7F, 0x9B, 0xFE}) {
        auto frame = makeEcatFrame(idx);
        EXPECT_EQ(runBpf(f, kCyclicBpfInsnCount, frame.data(), frame.size()), 0u)
            << "idx 0x" << std::hex << (int)idx;
    }
}

TEST(CyclicBpf, AsyncFilterRejectsOnlyFastpathIdx) {
    CyclicBpfInsn prog[16];
    ASSERT_EQ(cyclicChannelBpfProgram(false, prog, 16), kCyclicBpfInsnCount);
    const auto* f = reinterpret_cast<const sock_filter*>(prog);

    for (uint8_t idx : {0x9C, 0xB0, 0xDF, 0xE0, 0xE7, 0xEF,
                        0xF0, 0xF7, 0xF8, 0xFD, 0xFF}) {
        auto frame = makeEcatFrame(idx);
        EXPECT_EQ(runBpf(f, kCyclicBpfInsnCount, frame.data(), frame.size()), 0u);
    }
    for (uint8_t idx : {0x00, 0x42, 0x9B, 0xFE}) {
        auto frame = makeEcatFrame(idx);
        EXPECT_NE(runBpf(f, kCyclicBpfInsnCount, frame.data(), frame.size()), 0u);
    }
}

TEST(CyclicBpf, NonEtherCatEtherTypes) {
    CyclicBpfInsn progA[16], progB[16];
    cyclicChannelBpfProgram(true, progA, 16);
    const auto* cyc = reinterpret_cast<const sock_filter*>(progA);
    cyclicChannelBpfProgram(false, progB, 16);
    const auto* asy = reinterpret_cast<const sock_filter*>(progB);

    for (uint16_t et : {0x0800, 0x8100, 0x0001, 0xFFFF}) {
        auto frame = makeEcatFrame(cyclicPoolWireIdx(0), et);
        EXPECT_EQ(runBpf(cyc, kCyclicBpfInsnCount, frame.data(), frame.size()), 0u)
            << "et 0x" << std::hex << et;
        EXPECT_NE(runBpf(asy, kCyclicBpfInsnCount, frame.data(), frame.size()), 0u)
            << "et 0x" << std::hex << et;
    }
}

TEST(CyclicBpf, ShortFramesRejectedOnBoth) {
    // Kernel semantics: an out-of-bounds ABS load fails the whole filter →
    // the packet is rejected for that socket.  Malformed <18-byte frames
    // therefore land on NEITHER socket.
    CyclicBpfInsn progA[16], progB[16];
    cyclicChannelBpfProgram(true, progA, 16);
    const auto* cyc = reinterpret_cast<const sock_filter*>(progA);
    cyclicChannelBpfProgram(false, progB, 16);
    const auto* asy = reinterpret_cast<const sock_filter*>(progB);

    for (size_t len : {0u, 10u, 13u, 14u, 16u, 17u}) {
        auto frame = makeEcatFrame(cyclicPoolWireIdx(0), 0x88A4, len);
        EXPECT_EQ(runBpf(cyc, kCyclicBpfInsnCount, frame.data(), frame.size()), 0u)
            << "len " << len;
        // Async also drops ECAT-short frames; <14B drops before the
        // ethertype check even runs.
        EXPECT_EQ(runBpf(asy, kCyclicBpfInsnCount, frame.data(), frame.size()), 0u)
            << "len " << len;
    }
    // A ≥14-byte frame with a non-ECAT ethertype IS accepted by the async
    // filter (the OOB idx load is never reached).
    auto vlan = makeEcatFrame(0, 0x8100, 18);
    EXPECT_EQ(runBpf(cyc, kCyclicBpfInsnCount, vlan.data(), vlan.size()), 0u);
    EXPECT_NE(runBpf(asy, kCyclicBpfInsnCount, vlan.data(), vlan.size()), 0u);
}

TEST(CyclicBpf, VlanTaggedCyclicIdxDemux) {
    // Q15: 802.1Q-tagged EtherCAT — inner EtherType at [16:18], first
    // datagram idx at byte 21.  Cyclic idxes must reach socket A, async
    // idxes socket B, VLAN-non-ECAT socket B.
    CyclicBpfInsn progA[16], progB[16];
    cyclicChannelBpfProgram(true, progA, 16);
    const auto* cyc = reinterpret_cast<const sock_filter*>(progA);
    cyclicChannelBpfProgram(false, progB, 16);
    const auto* asy = reinterpret_cast<const sock_filter*>(progB);

    for (uint8_t idx : {0x9C, 0xB0, 0xDF, 0xE0, 0xE7, 0xEF,
                        0xF0, 0xF7, 0xF8, 0xFD, 0xFF}) {
        auto frame = makeVlanEcatFrame(idx);
        EXPECT_NE(runBpf(cyc, kCyclicBpfInsnCount, frame.data(),
                         frame.size()), 0u)
            << "vlan fastpath idx 0x" << std::hex << (int)idx;
        EXPECT_EQ(runBpf(asy, kCyclicBpfInsnCount, frame.data(),
                         frame.size()), 0u)
            << "vlan fastpath idx 0x" << std::hex << (int)idx;
    }
    for (uint8_t idx : {0x00, 0x42, 0x9B, 0xFE}) {
        auto frame = makeVlanEcatFrame(idx);
        EXPECT_EQ(runBpf(cyc, kCyclicBpfInsnCount, frame.data(),
                         frame.size()), 0u)
            << "vlan async idx 0x" << std::hex << (int)idx;
        EXPECT_NE(runBpf(asy, kCyclicBpfInsnCount, frame.data(),
                         frame.size()), 0u)
            << "vlan async idx 0x" << std::hex << (int)idx;
    }
    // VLAN wrapper around a non-ECAT payload → socket B only.
    auto nonEcat = makeVlanEcatFrame(cyclicPoolWireIdx(0), /*inner_et=*/0x0800);
    EXPECT_EQ(runBpf(cyc, kCyclicBpfInsnCount, nonEcat.data(),
                     nonEcat.size()), 0u);
    EXPECT_NE(runBpf(asy, kCyclicBpfInsnCount, nonEcat.data(),
                     nonEcat.size()), 0u);
    // Truncated VLAN frame (< 22 B) faults the idx load → rejected on A.
    auto trunc = makeVlanEcatFrame(cyclicPoolWireIdx(0), 0x88A4, 21);
    EXPECT_EQ(runBpf(cyc, kCyclicBpfInsnCount, trunc.data(),
                     trunc.size()), 0u);
}

// ============================================================================
// Real kernel BPF execution — SO_ATTACH_FILTER on AF_UNIX SOCK_DGRAM.
// The kernel verifier accepts the program and the in-kernel interpreter
// runs it per datagram on payload bytes.  Proves the exact production
// instruction stream works in the real BPF engine.
// ============================================================================

TEST(CyclicBpfKernel, UnixSocketpairRunsCyclicProgramInKernel) {
    int sv[2] = {-1, -1};
    ASSERT_EQ(socketpair(AF_UNIX, SOCK_DGRAM, 0, sv), 0);

    CyclicBpfInsn prog[16];
    ASSERT_EQ(cyclicChannelBpfProgram(true, prog, 16), kCyclicBpfInsnCount);
    sock_fprog fp{static_cast<unsigned short>(kCyclicBpfInsnCount),
                       reinterpret_cast<sock_filter*>(prog)};
    ASSERT_EQ(setsockopt(sv[1], SOL_SOCKET, SO_ATTACH_FILTER,
                       &fp, sizeof(fp)), 0)
        << "kernel refused cyclic BPF: " << strerror(errno);

    auto sendDgram = [&](uint16_t et, uint8_t idx, size_t len = 60) {
        std::vector<uint8_t> d(len, 0);
        if (len > 13) { d[12] = et >> 8; d[13] = et & 0xFF; }
        if (len > 17) d[17] = idx;
        ASSERT_EQ(send(sv[0], d.data(), d.size(), 0), (ssize_t)d.size());
    };
    auto received = [&]() -> bool {
        uint8_t buf[2048];
        pollfd pfd{sv[1], POLLIN, 0};
        if (poll(&pfd, 1, 50) <= 0) return false;
        return recv(sv[1], buf, sizeof(buf), 0) > 0;
    };

    sendDgram(0x88A4, cyclicPoolWireIdx(0));  EXPECT_TRUE(received());
    sendDgram(0x88A4, cyclicPoolWireIdx(5));  EXPECT_TRUE(received());
    sendDgram(0x88A4, 0xE0);  EXPECT_TRUE(received());   // slice pool
    sendDgram(0x88A4, 0xEF);  EXPECT_TRUE(received());
    sendDgram(0x88A4, 0xF0);  EXPECT_TRUE(received());   // pool band
    sendDgram(0x88A4, 0xF7);  EXPECT_TRUE(received());
    sendDgram(0x88A4, 0xDF);  EXPECT_TRUE(received());   // pool top of low band
    sendDgram(0x88A4, 0x9B);  EXPECT_FALSE(received());  // async ceiling
    sendDgram(0x88A4, 0xFE);  EXPECT_FALSE(received());  // fire-and-forget → async
    sendDgram(0x88A4, 0x00);  EXPECT_FALSE(received());
    sendDgram(0x88A4, 0xFF);  EXPECT_TRUE(received());   // DC timepoint
    sendDgram(0x0800, cyclicPoolWireIdx(0));  EXPECT_FALSE(received());   // non-ECAT
    sendDgram(0x88A4, cyclicPoolWireIdx(0), 17); EXPECT_FALSE(received()); // ECAT-short → OOB

    close(sv[0]); close(sv[1]);
}

TEST(CyclicBpfKernel, UnixSocketpairRunsAsyncProgramInKernel) {
    int sv[2] = {-1, -1};
    ASSERT_EQ(socketpair(AF_UNIX, SOCK_DGRAM, 0, sv), 0);

    CyclicBpfInsn prog[16];
    cyclicChannelBpfProgram(false, prog, 16);
    sock_fprog fp{static_cast<unsigned short>(kCyclicBpfInsnCount),
                       reinterpret_cast<sock_filter*>(prog)};
    ASSERT_EQ(setsockopt(sv[1], SOL_SOCKET, SO_ATTACH_FILTER,
                       &fp, sizeof(fp)), 0);

    auto sendDgram = [&](uint16_t et, uint8_t idx, size_t len = 60) {
        std::vector<uint8_t> d(len, 0);
        if (len > 13) { d[12] = et >> 8; d[13] = et & 0xFF; }
        if (len > 17) d[17] = idx;
        ASSERT_EQ(send(sv[0], d.data(), d.size(), 0), (ssize_t)d.size());
    };
    auto received = [&]() -> bool {
        uint8_t buf[2048];
        pollfd pfd{sv[1], POLLIN, 0};
        if (poll(&pfd, 1, 50) <= 0) return false;
        return recv(sv[1], buf, sizeof(buf), 0) > 0;
    };

    sendDgram(0x88A4, cyclicPoolWireIdx(0));  EXPECT_FALSE(received());
    sendDgram(0x88A4, 0xE0);  EXPECT_FALSE(received());  // slice pool
    sendDgram(0x88A4, 0xEF);  EXPECT_FALSE(received());
    sendDgram(0x88A4, 0xF7);  EXPECT_FALSE(received());  // pool band
    sendDgram(0x88A4, 0xDF);  EXPECT_FALSE(received());  // in-band now
    sendDgram(0x88A4, 0x9B);  EXPECT_TRUE(received());   // async ceiling
    sendDgram(0x88A4, 0x42);  EXPECT_TRUE(received());
    sendDgram(0x88A4, 0xFE);  EXPECT_TRUE(received());   // fire-and-forget
    sendDgram(0x88A4, 0xFF);  EXPECT_FALSE(received());  // DC → cyclic
    sendDgram(0x0800, cyclicPoolWireIdx(0));  EXPECT_TRUE(received());    // non-ECAT
    sendDgram(0x8100, cyclicPoolWireIdx(0));  EXPECT_TRUE(received());    // VLAN → async
    sendDgram(0x88A4, cyclicPoolWireIdx(0), 17); EXPECT_FALSE(received()); // OOB → drop

    close(sv[0]); close(sv[1]);
}

// ============================================================================
// LinuxSocketChannel over a caller-provided fd (unix dgram pair)
// ============================================================================

class SocketChannelTest : public ::testing::Test {
protected:
    int peer_ = -1;
    std::unique_ptr<ICyclicChannel> ch_;

    void SetUp() override {
        int sv[2];
        ASSERT_EQ(socketpair(AF_UNIX, SOCK_DGRAM, 0, sv), 0);
        peer_ = sv[0];
        ch_ = createCyclicSocketChannelForFd(sv[1], 0);
        ASSERT_NE(ch_, nullptr);
        EXPECT_STREQ(ch_->backendName(), "socket");
        EXPECT_FALSE(ch_->zeroCopy());
        EXPECT_EQ(ch_->fd(), sv[1]);
    }
    void TearDown() override {
        ch_.reset();
        close(peer_);
    }
    void sendDgram(const uint8_t* d, size_t n) {
        ASSERT_EQ(send(peer_, d, n, 0), (ssize_t)n);
    }
};

TEST_F(SocketChannelTest, RxPollDeliversDatagrams) {
    const uint8_t d[32] = {0xDE, 0xAD};
    sendDgram(d, sizeof(d));
    CyclicFrameView v[8];
    const int n = ch_->rxPoll(v, 8, 100'000);
    ASSERT_EQ(n, 1);
    EXPECT_EQ(v[0].frame[0], 0xDE);
    EXPECT_EQ(v[0].frame[1], 0xAD);
    EXPECT_EQ(v[0].frame_len, 32u);
    EXPECT_NE(v[0].stamp_ns, 0u);
    EXPECT_EQ(ch_->droppedRx(), 0u);
}

TEST_F(SocketChannelTest, RxPollTimeoutReturnsZero) {
    CyclicFrameView v[8];
    auto t0 = std::chrono::steady_clock::now();
    EXPECT_EQ(ch_->rxPoll(v, 8, 30'000'000), 0);
    auto dt = std::chrono::steady_clock::now() - t0;
    EXPECT_GE(std::chrono::duration_cast<std::chrono::microseconds>(dt).count(),
              25'000LL);
}

TEST_F(SocketChannelTest, RxPollNonblockingReturnsImmediately) {
    CyclicFrameView v[8];
    EXPECT_EQ(ch_->rxPoll(v, 8, 0), 0);
}

TEST_F(SocketChannelTest, BankExhaustionDefersAndCounts) {
    const uint8_t d[8] = {};
    for (int i = 0; i < 6; ++i) sendDgram(d, sizeof(d));
    CyclicFrameView v[8];
    // Bank depth is 4 → first 4 emitted; the poll then hits bank-full and
    // counts one deferral; remaining datagrams stay queued in the kernel.
    const int n = ch_->rxPoll(v, 8, 50'000'000);
    EXPECT_EQ(n, 4);
    EXPECT_EQ(ch_->droppedRx(), 1u);

    // Release one view → its bank slot recycles on the next poll.
    ch_->rxRelease(v[0].cookie);
    CyclicFrameView v2[8];
    EXPECT_EQ(ch_->rxPoll(v2, 8, 50'000'000), 2);  // the two still queued
    EXPECT_EQ(ch_->droppedRx(), 1u);
}

TEST_F(SocketChannelTest, HeldSlotIsNotRecycled) {
    const uint8_t d1[8] = {0x01};
    const uint8_t d2[8] = {0x02};
    sendDgram(d1, sizeof(d1));
    CyclicFrameView v[8];
    ASSERT_EQ(ch_->rxPoll(v, 8, 50'000'000), 1);
    ch_->rxHold(v[0].cookie);               // pin past the next poll
    sendDgram(d2, sizeof(d2));
    CyclicFrameView v2[8];
    EXPECT_EQ(ch_->rxPoll(v2, 8, 50'000'000), 1);
    EXPECT_EQ(v[0].frame[0], 0x01);         // held view still valid
    EXPECT_EQ(v2[0].frame[0], 0x02);
    ch_->rxRelease(v[0].cookie);
    // Releasing an already-free cookie must be a safe no-op (clamped at 0).
    ch_->rxRelease(v[0].cookie);
    sendDgram(d1, sizeof(d1));
    EXPECT_EQ(ch_->rxPoll(v2, 8, 50'000'000), 1);
}

TEST_F(SocketChannelTest, OutOfRangeCookieIsIgnored) {
    ch_->rxHold(9999);
    ch_->rxRelease(9999);
    CyclicFrameView v[8];
    EXPECT_EQ(ch_->rxPoll(v, 8, 0), 0);     // no crash, nothing pending
}

TEST_F(SocketChannelTest, TxAcquireAndCommitFailOnUnixFd) {
    // sendto(sockaddr_ll) on AF_UNIX → EINVAL: exercises the failure path.
    uint8_t* buf = ch_->txAcquire();
    ASSERT_NE(buf, nullptr);
    EXPECT_GE(ch_->txCapacity(), 60u);
    std::memset(buf, 0, 64);
    EXPECT_FALSE(ch_->txCommitFrame(60));
}

TEST_F(SocketChannelTest, TxSendPartsFailsCleanlyOnUnixFd) {
    CyclicTxParts p{};
    uint8_t hdr[26] = {}; uint8_t pay[4] = {1,2,3,4};
    p.header = hdr; p.header_len = 26;
    p.payload = pay; p.payload_len = 4;
    p.wkc = 7;
    EXPECT_FALSE(ch_->txSendParts(p));      // sendmsg fails on unix fd
}

TEST_F(SocketChannelTest, DefaultTxSendPartsStagesBuffer) {
    // Exercise the base-class staging impl on a minimal subclass.
    struct DefaultChannel : ICyclicChannel {
        uint8_t buf[1600] = {};
        int commits = 0; uint32_t last_len = 0;
        uint8_t* txAcquire() override { return buf; }
        size_t txCapacity() const override { return sizeof(buf); }
        bool txCommitFrame(uint32_t n) override {
            ++commits; last_len = n; return true;
        }
        int rxPoll(CyclicFrameView*, int, uint32_t) override { return 0; }
        void rxHold(uint32_t) override {}
        void rxRelease(uint32_t) override {}
        int fd() const override { return -1; }
        bool zeroCopy() const override { return false; }
        const char* backendName() const override { return "test"; }
    } d;
    CyclicTxParts p{};
    uint8_t hdr[26] = {}; hdr[0] = 0xEE; hdr[25] = 0x99;
    uint8_t pay[4] = {0x11, 0x22, 0x33, 0x44};
    p.header = hdr; p.header_len = 26;
    p.payload = pay; p.payload_len = 4;
    p.wkc = 0xBEEF;
    ASSERT_TRUE(d.txSendParts(p));
    EXPECT_EQ(d.commits, 1);
    EXPECT_EQ(d.last_len, 26u + 4u + 2u);
    EXPECT_EQ(d.buf[0], 0xEE);
    EXPECT_EQ(d.buf[25], 0x99);
    EXPECT_EQ(d.buf[26], 0x11);
    EXPECT_EQ(d.buf[29], 0x44);
    EXPECT_EQ(d.buf[30], 0xEF);             // wkc little-endian
    EXPECT_EQ(d.buf[31], 0xBE);
}

TEST_F(SocketChannelTest, DefaultTxSendPartsRejectsOversize) {
    struct SmallChannel : ICyclicChannel {
        uint8_t buf[32];
        uint8_t* txAcquire() override { return buf; }
        size_t txCapacity() const override { return sizeof(buf); }
        bool txCommitFrame(uint32_t) override { return true; }
        int rxPoll(CyclicFrameView*, int, uint32_t) override { return 0; }
        void rxHold(uint32_t) override {}
        void rxRelease(uint32_t) override {}
        int fd() const override { return -1; }
        bool zeroCopy() const override { return false; }
        const char* backendName() const override { return "s"; }
    } s;
    CyclicTxParts p{};
    uint8_t dummy[40] = {};
    p.header = dummy; p.header_len = 26;
    p.payload = dummy; p.payload_len = 16;   // 26+16+2 > 32
    EXPECT_FALSE(s.txSendParts(p));
}

TEST_F(SocketChannelTest, DefaultTxSendPartsAcquireFail) {
    struct NullAcquire : ICyclicChannel {
        uint8_t* txAcquire() override { return nullptr; }
        size_t txCapacity() const override { return 64; }
        bool txCommitFrame(uint32_t) override { return true; }
        int rxPoll(CyclicFrameView*, int, uint32_t) override { return 0; }
        void rxHold(uint32_t) override {}
        void rxRelease(uint32_t) override {}
        int fd() const override { return -1; }
        bool zeroCopy() const override { return false; }
        const char* backendName() const override { return "n"; }
    } n;
    CyclicTxParts p{};
    uint8_t hdr[26] = {};
    p.header = hdr; p.header_len = 26;
    EXPECT_FALSE(n.txSendParts(p));
}

TEST_F(SocketChannelTest, NullPayloadOmitsIovec) {
    struct DefaultChannel : ICyclicChannel {
        uint8_t buf[1600] = {};
        int commits = 0; uint32_t last_len = 0;
        uint8_t* txAcquire() override { return buf; }
        size_t txCapacity() const override { return sizeof(buf); }
        bool txCommitFrame(uint32_t n) override {
            ++commits; last_len = n; return true;
        }
        int rxPoll(CyclicFrameView*, int, uint32_t) override { return 0; }
        void rxHold(uint32_t) override {}
        void rxRelease(uint32_t) override {}
        int fd() const override { return -1; }
        bool zeroCopy() const override { return false; }
        const char* backendName() const override { return "t"; }
    } d;
    CyclicTxParts p{};
    uint8_t hdr[26] = {}; hdr[5] = 0x55;
    p.header = hdr; p.header_len = 26;
    p.payload = nullptr; p.payload_len = 0;
    p.wkc = 0x1234;
    ASSERT_TRUE(d.txSendParts(p));
    EXPECT_EQ(d.last_len, 28u);              // header + wkc only
    EXPECT_EQ(d.buf[26], 0x34);
}

// ============================================================================
// Master-level cyclic datapath: software deposit, channel view publish,
// mixed-frame routing.  Uses the MasterCyclicTestAccess friend seam.
// ============================================================================

namespace EtherCAT {
/// Defined in Master.hpp via friend — grants access to cyclic_channel_ and
/// dispatchChannelFrame for tests.
struct MasterCyclicTestAccess {
    static void setChannel(Master& m, std::unique_ptr<ICyclicChannel> ch) {
        m.datapath_->channel_ = std::move(ch);
    }
    static void dispatch(Master& m, const CyclicFrameView& v) {
        m.dispatchChannelFrame(v);
    }
    static void setRxSpinNs(Master& m, uint32_t ns) {
        m.datapath_->rx_spin_ns_ = ns;
    }
    static void setSlotSpinNs(Master& m, uint32_t ns) {
        m.datapath_->slot_spin_ns_ = ns;
    }
    static void setSlotWaitFallback(
        Master& m, Master::CyclicLoopConfig::SlotWaitFallback f) {
        m.datapath_->slot_wait_fallback_ = f;
    }
    static int cyclicWaiters(Master& m) {
        return m.datapath_->waiters_.load(std::memory_order_acquire);
    }
    static size_t cyclicTaskCount(Master& m, TaskPhase p) {
        return m.cyclic_loop_ ? m.cyclic_loop_->taskCount(p) : 0;
    }
    static uint64_t cyclicCollectCalls(Master& m) {
        return m.datapath_->collect_calls_.load(std::memory_order_relaxed);
    }
    static uint32_t exchangeQuiesced(Master& m) {
        return m.datapath_->exchange_quiesced_.load(std::memory_order_relaxed);
    }
    static void setDiscoveredSlaveCount(Master& m, uint16_t n) {
        m.slaves_->discovered_count.store(n, std::memory_order_release);
    }
    /// Bake a TX VLAN tag into subsequently-built header templates —
    /// mirrors what CyclicDatapath::setup() does under VLAN encapsulation.
    static void setTxVlan(Master& m, uint16_t vid) {
        m.datapath_->tx_vlan_       = vid;
        m.datapath_->tx_prefix_len_ = vid ? 30 : 26;
    }
    static uint32_t payloadOffset(Master& m) {
        return m.datapath_->payloadOffset();
    }
};
} // namespace EtherCAT

namespace {

/// Scripted channel for Master tests — records rxHold/rxRelease and serves
/// an owned TX staging buffer.
class StubChannel : public ICyclicChannel {
public:
    std::atomic<int> holds{0};
    uint8_t tx_buf[1600] = {};
    int     tx_send_parts_calls = 0;
    CyclicTxParts last_parts{};
    uint8_t hdr_copy[64] = {};   // header points into a dead stack buffer
    bool    send_parts_result = true;

    // Scriptable RX queue: queued frames are served by rxPoll() as views
    // into owned storage; rx_pending_val forces rxPending() true.
    struct RxFrame { std::array<uint8_t, 1600> data{}; size_t len = 0;
                     uint32_t cookie = 0; };
    std::deque<RxFrame> rxq;
    /// Stable pool the views point into — deque elements die on pop,
    /// so served frames are copied here to keep views valid.
    RxFrame served[16] = {};
    bool rx_pending_val = false;
    int  rx_poll_calls  = 0;

    uint8_t* txAcquire() override { return tx_buf; }
    size_t   txCapacity() const override { return sizeof(tx_buf); }
    bool     txCommitFrame(uint32_t) override { return true; }
    bool     txSendParts(const CyclicTxParts& p) override {
        ++tx_send_parts_calls;
        last_parts = p;
        std::memcpy(hdr_copy, p.header,
                    std::min<size_t>(p.header_len, sizeof(hdr_copy)));
        last_parts.header = hdr_copy;
        return send_parts_result;
    }
    int  rxPoll(CyclicFrameView* views, int max_views,
                uint32_t) override {
        ++rx_poll_calls;
        int n = 0;
        while (n < max_views && n < 16 && !rxq.empty()) {
            served[n]          = rxq.front();
            rxq.pop_front();
            views[n].frame     = served[n].data.data();
            views[n].frame_len = served[n].len;
            views[n].cookie    = served[n].cookie;
            ++n;
        }
        return n;
    }
    bool rxPending() const override {
        return rx_pending_val || !rxq.empty();
    }
    void rxHold(uint32_t)   override { holds.fetch_add(1); }
    void rxRelease(uint32_t) override { holds.fetch_sub(1); }
    int  fd() const override { return -1; }
    bool zeroCopy() const override { return true; }
    const char* backendName() const override { return "stub"; }
};

/// Build a wire-format EtherCAT frame with one datagram.
/// Returns frame length (>=60).  `gen` stamps lenFlags res-bit 13 — the
/// echoed send generation the stale-deposit guard checks.
size_t buildEcatFrame(uint8_t* f, uint8_t cmd, uint8_t idx,
                      uint16_t adp, uint16_t ado,
                      const uint8_t* payload, uint16_t datalen,
                      uint16_t wkc, bool more = false, uint8_t gen = 0)
{
    std::memset(f, 0, 14);
    f[12] = 0x88; f[13] = 0xA4;
    const uint16_t ecat_len = static_cast<uint16_t>(10 + datalen + 2);
    f[14] = ecat_len & 0xFF;
    f[15] = ((ecat_len >> 8) & 0x07) | 0x10;      // type=1
    f[16] = cmd;
    f[17] = idx;
    std::memcpy(f + 18, &adp, 2);
    std::memcpy(f + 20, &ado, 2);
    const uint16_t len_flags = (datalen & 0x07FF) | (more ? 0x8000 : 0)
                             | ((gen & 1) << 13);
    std::memcpy(f + 22, &len_flags, 2);
    std::memset(f + 24, 0, 2);                    // irq
    if (datalen) std::memcpy(f + 26, payload, datalen);
    std::memcpy(f + 26 + datalen, &wkc, 2);
    size_t len = 26 + datalen + 2;
    return len < 60 ? 60 : len;
}

/// Same as buildEcatFrame but wrapped in an 802.1Q tag — everything past
/// the Ethernet header shifts 4 bytes deeper (Q15).
size_t buildVlanEcatFrame(uint8_t* f, uint8_t cmd, uint8_t idx,
                          uint16_t adp, uint16_t ado,
                          const uint8_t* payload, uint16_t datalen,
                          uint16_t wkc, bool more = false)
{
    std::memset(f, 0, 18);
    f[12] = 0x81; f[13] = 0x00;                    // outer: 802.1Q
    f[14] = 0x00; f[15] = 0x01;                    // TCI: VLAN 1
    f[16] = 0x88; f[17] = 0xA4;                    // inner: EtherCAT
    const uint16_t ecat_len = static_cast<uint16_t>(10 + datalen + 2);
    f[18] = ecat_len & 0xFF;
    f[19] = ((ecat_len >> 8) & 0x07) | 0x10;       // type=1
    f[20] = cmd;
    f[21] = idx;
    std::memcpy(f + 22, &adp, 2);
    std::memcpy(f + 24, &ado, 2);
    const uint16_t len_flags = (datalen & 0x07FF) | (more ? 0x8000 : 0);
    std::memcpy(f + 26, &len_flags, 2);
    std::memset(f + 28, 0, 2);                     // irq
    if (datalen) std::memcpy(f + 30, payload, datalen);
    std::memcpy(f + 30 + datalen, &wkc, 2);
    size_t len = 30 + datalen + 2;
    return len < 60 ? 60 : len;
}

} // anonymous namespace

class MasterCyclicTest : public ::testing::Test {
protected:
    Master master_;
    NetworkInterface iface_{};
    uint8_t mac_[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
    /// Optional tap on every transmitted frame (set before traffic starts).
    std::function<bool(const uint8_t*, size_t)> send_hook_;

    void SetUp() override {
        iface_.send = [this](const uint8_t* f, size_t n) {
            return send_hook_ ? send_hook_(f, n) : true;
        };
        master_.start(iface_, mac_);
    }
    void TearDown() override { master_.stop(); }
};

TEST_F(MasterCyclicTest, SoftwareDepositCopyPath) {
    // Inject a cyclic response through the public frame entry — the parser
    // deposits into slot 0 by copy (no channel → channel=nullptr).
    uint8_t frame[128];
    const uint8_t pay[4] = {0x11, 0x22, 0x33, 0x44};
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0x1234, 0x5678,
                                    pay, 4, 3);
    master_.handleRxFrame(frame, n);

    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(0, /*token=*/0, 0, view));
    EXPECT_EQ(view.datalen, 4u);
    EXPECT_EQ(view.wkc, 3u);
    EXPECT_EQ(view.adp, 0x1234u);
    EXPECT_EQ(view.ado, 0x5678u);
    ASSERT_NE(view.payload, nullptr);
    EXPECT_EQ(view.payload[0], 0x11);
    EXPECT_EQ(view.payload[3], 0x44);
    EXPECT_EQ(view.channel, nullptr);   // copy path — no channel view
}

TEST_F(MasterCyclicTest, LegacyWaitCyclicSlotAndToken) {
    // Deposit into slot 1, then read it back through the RxDatagram
    // compatibility overload — same wait, materialized copy.
    uint8_t frame[128];
    const uint8_t pay[3] = {0xDE, 0xAD, 0xBEEF & 0xFF};
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(1), 0xAAAA, 0xBBBB,
                                    pay, 3, 5);
    master_.handleRxFrame(frame, n);

    // Token reflects the published sequence; out-of-range slot → 0.
    EXPECT_GT(master_.cyclicSlotToken(1), 0u);
    EXPECT_EQ(master_.cyclicSlotToken(0xFF), 0u);

    RxDatagram out{};
    ASSERT_TRUE(master_.waitCyclicSlot(1, /*token=*/0, 0, out));
    EXPECT_EQ(out.idx, kCyclicSlotBaseIdx + 1);
    EXPECT_EQ(out.adp, 0xAAAAu);
    EXPECT_EQ(out.ado, 0xBBBBu);
    EXPECT_EQ(out.datalen, 3u);
    EXPECT_EQ(out.wkc, 5u);
    EXPECT_EQ(out.data[0], 0xDE);
    EXPECT_EQ(out.data[1], 0xAD);
}

TEST_F(MasterCyclicTest, AsyncIdxDoesNotDepositCyclicSlot) {
    uint8_t frame[128];
    const uint8_t pay[4] = {0xAA};
    const size_t n = buildEcatFrame(frame, 0x07, 0x42, 0, 0, pay, 4, 1);
    master_.handleRxFrame(frame, n);

    CyclicSlotView view{};
    // Slot 0 seq unchanged → wait on token=0 times out fast.
    EXPECT_FALSE(master_.waitCyclicSlotView(0, 0, 1'000'000, view));
}

TEST_F(MasterCyclicTest, ChannelViewPublishPath) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    uint8_t frame[128];
    const uint8_t pay[6] = {9, 8, 7, 6, 5, 4};
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(2), 1, 2, pay, 6, 2);
    CyclicFrameView v{};
    v.frame = frame; v.frame_len = n; v.cookie = 7;
    MasterCyclicTestAccess::dispatch(master_, v);

    // The datagram (idx 0x9E → pool pos 2) published as a view into `frame`.
    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(2, 0, 0, view));
    EXPECT_EQ(view.payload, frame + 26);        // zero-copy — same buffer
    EXPECT_EQ(view.datalen, 6u);
    EXPECT_EQ(view.cookie, 7u);
    EXPECT_EQ(view.channel, stubp);
    EXPECT_EQ(stubp->holds.load(), 1);          // one slot holds the cookie

    // Second publish on the same slot releases the old cookie.
    MasterCyclicTestAccess::dispatch(master_, v);
    EXPECT_EQ(stubp->holds.load(), 1);          // still exactly one hold
}

TEST_F(MasterCyclicTest, MixedFrameGoesToParser) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    // Two datagrams in one frame: cyclic 0x9C then async 0x42.
    uint8_t frame[256];
    const uint8_t pay[4] = {1, 2, 3, 4};
    size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0, 0, pay, 4, 1,
                              /*more=*/true);
    // Append second datagram at offset 44 (26+4+2=32 → next dg at 32... wait
    // build: hdr 26 + data 4 + wkc 2 = 32; second dg hdr starts at 32).
    const size_t off = 26 + 4 + 2;
    frame[off + 0] = 0x07;                       // cmd FPRD-ish
    frame[off + 1] = 0x42;                       // async idx
    std::memset(frame + off + 2, 0, 8);          // adp/ado/len/irq
    const uint16_t lf = 4;
    std::memcpy(frame + off + 6, &lf, 2);
    const uint16_t wkc2 = 1;
    std::memcpy(frame + off + 10 + 4, &wkc2, 2);
    // Fix the ecat-len field to cover both datagrams.
    const uint16_t ecat_len = static_cast<uint16_t>(10 + 4 + 2 + 10 + 4 + 2);
    frame[14] = ecat_len & 0xFF;
    frame[15] = ((ecat_len >> 8) & 0x07) | 0x10;
    n = off + 10 + 4 + 2;

    CyclicFrameView v{};
    v.frame = frame; v.frame_len = n; v.cookie = 3;
    MasterCyclicTestAccess::dispatch(master_, v);

    // The cyclic datagram was deposited by the PARSER (copy path), not by
    // view publish — the channel hold count stays 0.
    EXPECT_EQ(stubp->holds.load(), 0);
    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(0, 0, 0, view));
    EXPECT_EQ(view.channel, nullptr);            // copy-mode deposit
    EXPECT_EQ(view.datalen, 4u);
    EXPECT_EQ(view.payload[0], 1);
}

TEST_F(MasterCyclicTest, ShortChannelFrameIgnored) {
    auto stub = std::make_unique<StubChannel>();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    uint8_t frame[16] = {};
    CyclicFrameView v{};
    v.frame = frame; v.frame_len = 10; v.cookie = 0;
    MasterCyclicTestAccess::dispatch(master_, v);   // must not crash/publish
    CyclicSlotView view{};
    EXPECT_FALSE(master_.waitCyclicSlotView(0, 0, 1'000'000, view));
}

TEST_F(MasterCyclicTest, SendCyclicDatagramUsesChannelParts) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    const uint8_t pay[8] = {0xAB};
    ASSERT_TRUE(master_.sendCyclicDatagram(Command::LRW, 0, 0, 0x0001,
                                           pay, 8, true));
    EXPECT_EQ(stubp->tx_send_parts_calls, 1);
    EXPECT_EQ(stubp->last_parts.header_len, 26u);
    EXPECT_EQ(stubp->last_parts.payload_len, 8u);
    EXPECT_EQ(stubp->last_parts.payload, pay);
    // The staged header must carry idx 0x9C at offset 17.
    EXPECT_EQ(stubp->last_parts.header[17], cyclicPoolWireIdx(0));
}

TEST_F(MasterCyclicTest, NoChannelAcquireAndFrameSendFail) {
    EXPECT_EQ(master_.acquireCyclicTxFrame(), nullptr);
    EXPECT_FALSE(master_.sendCyclicFrame(60));
}

TEST_F(MasterCyclicTest, WaitTimeoutAndCancel) {
    CyclicSlotView view{};
    auto t0 = std::chrono::steady_clock::now();
    EXPECT_FALSE(master_.waitCyclicSlotView(1, 0, 5'000'000, view));
    auto dt = std::chrono::steady_clock::now() - t0;
    EXPECT_GE(std::chrono::duration_cast<std::chrono::milliseconds>(dt).count(), 4);

    master_.requestCancel();
    EXPECT_FALSE(master_.waitCyclicSlotView(1, 0, 500'000'000, view));
    master_.clearCancel();
}

TEST_F(MasterCyclicTest, WaitCyclicSlotOutOfRange) {
    CyclicSlotView view{};
    EXPECT_FALSE(master_.waitCyclicSlotView(0xFF, 0, 0, view));
}

TEST_F(MasterCyclicTest, ExpiredWaitStillDrainsChannel) {
    // A frame sitting in the ring past its deadline must still be
    // drained and deposited — otherwise late replies wedge the ring
    // (tp_drops → 100%) on links whose RTT exceeds the RX budget.
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    uint8_t frame[128];
    const uint8_t pay[4] = {1, 2, 3, 4};
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0, 0, pay, 4, 2);
    StubChannel::RxFrame rx{};
    rx.len = n;
    std::memcpy(rx.data.data(), frame, n);
    rx.cookie = 42;
    stubp->rxq.push_back(rx);

    CyclicSlotView view{};
    // timeout_ns = 0 — deadline already expired on entry.
    EXPECT_TRUE(master_.waitCyclicSlotView(0, /*token=*/0, 0, view));
    EXPECT_TRUE(stubp->rxq.empty());          // ring slot released
    EXPECT_GT(stubp->rx_poll_calls, 0);
    EXPECT_EQ(view.wkc, 2u);
    EXPECT_EQ(view.datalen, 4u);
}

TEST_F(MasterCyclicTest, ExpiredMaskWaitDrainsUnmatchedFrames) {
    // Waiting on slot 0 while a frame for slot 3 is ring-resident and the
    // deadline is already expired: the wait must return 0 (nothing for
    // slot 0) but still drain the ring and deposit the stray frame.
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    uint8_t frame[128];
    const uint8_t pay[2] = {0xAA, 0xBB};
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(3), 0, 0, pay, 2, 1);
    StubChannel::RxFrame rx{};
    rx.len = n;
    std::memcpy(rx.data.data(), frame, n);
    rx.cookie = 7;
    stubp->rxq.push_back(rx);

    const uint64_t tok = master_.cyclicSlotToken(0);
    const uint64_t tok3 = master_.cyclicSlotToken(3);
    CyclicSlotView views[1];
    const uint32_t arrived =
        master_.waitCyclicSlotMask(0x1, &tok, 0, views);
    EXPECT_EQ(arrived, 0u);                   // no reply for slot 0
    EXPECT_TRUE(stubp->rxq.empty());          // ring still drained
    EXPECT_GT(master_.cyclicSlotToken(3), tok3);           // deposit done
}

TEST_F(MasterCyclicTest, SatisfiedMaskWaitStillDrainsChannel) {
    // Slot already satisfied before the wait — the entry drain must still
    // consume unrelated ring-resident frames instead of early-returning
    // and leaving them to fill the ring.
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    // Pre-deposit slot 0 via the public frame entry — the wait token is
    // the pre-send seq, so capture it BEFORE the deposit.
    const uint64_t tok = master_.cyclicSlotToken(0);
    uint8_t frame[128];
    const uint8_t pay[4] = {9, 9, 9, 9};
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0, 0, pay, 4, 1);
    master_.handleRxFrame(frame, n);

    // Queue an unrelated cyclic frame (slot 1) in the stub ring.
    uint8_t frame2[128];
    const size_t n2 = buildEcatFrame(frame2, 0x0C, cyclicPoolWireIdx(1), 0, 0, pay, 4, 1);
    StubChannel::RxFrame rx{};
    rx.len = n2;
    std::memcpy(rx.data.data(), frame2, n2);
    rx.cookie = 9;
    stubp->rxq.push_back(rx);

    const uint64_t tok1 = master_.cyclicSlotToken(1);
    CyclicSlotView views[1];
    const uint32_t arrived =
        master_.waitCyclicSlotMask(0x1, &tok, 1'000'000, views);
    EXPECT_EQ(arrived, 0x1u);
    EXPECT_TRUE(stubp->rxq.empty());                     // drained anyway
    EXPECT_GT(master_.cyclicSlotToken(1), tok1);         // deposited
}

TEST_F(MasterCyclicTest, ComposeCyclicHeaderLayout) {
    uint8_t frame[64] = {};
    master_.composeCyclicHeader(frame, Command::LRW, 2, 0x1111, 0x2222,
                                8, true);
    EXPECT_EQ(frame[12], 0x88);
    EXPECT_EQ(frame[13], 0xA4);
    EXPECT_EQ(frame[16], 0x0C);          // LRW
    EXPECT_EQ(frame[17], cyclicPoolWireIdx(2));          // pos 2 → 0x9E
    uint16_t adp, ado;
    std::memcpy(&adp, frame + 18, 2);
    std::memcpy(&ado, frame + 20, 2);
    EXPECT_EQ(adp, 0x1111);
    EXPECT_EQ(ado, 0x2222);
}

// ============================================================================
// PDO-slice slot bank — separate pipeline from the cyclic slots
// ============================================================================

TEST_F(MasterCyclicTest, SliceIdxDepositsToSliceSlot) {
    // idx 0xE0 → slice slot 0; a cyclic-slot wait must NOT see it.
    uint8_t frame[128];
    const uint8_t pay[4] = {0x11, 0x22, 0x33, 0x44};
    const size_t n = buildEcatFrame(frame, 0x0C, 0xE0, 0x1234, 0x5678,
                                    pay, 4, 3);
    master_.handleRxFrame(frame, n);

    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitSliceSlotView(0, /*token=*/0, 0, view));
    EXPECT_EQ(view.datalen, 4u);
    EXPECT_EQ(view.wkc, 3u);
    EXPECT_EQ(view.adp, 0x1234u);
    EXPECT_EQ(view.payload[0], 0x11);
    EXPECT_EQ(view.payload[3], 0x44);

    // Cyclic slot 0 stayed empty — independent mailbox.
    EXPECT_EQ(master_.cyclicSlotToken(0), 0u);
}

TEST_F(MasterCyclicTest, SliceAndCyclicSlotsAreIndependent) {
    uint8_t frame[128];
    const uint8_t pay[2] = {0xAA, 0xBB};

    // Deposit on slice slot 5 (0xE5) and cyclic pool pos 2 (0x9E).
    size_t n = buildEcatFrame(frame, 0x0C, 0xE5, 1, 2, pay, 2, 1);
    master_.handleRxFrame(frame, n);
    n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(2), 3, 4, pay, 2, 2);
    master_.handleRxFrame(frame, n);

    // Slice wait sees only the 0xE5 deposit; cyclic wait only 0x9E.
    CyclicSlotView v{};
    ASSERT_TRUE(master_.waitSliceSlotView(5, 0, 0, v));
    EXPECT_EQ(v.adp, 1u);
    ASSERT_TRUE(master_.waitCyclicSlotView(2, 0, 0, v));
    EXPECT_EQ(v.adp, 3u);
    // Tokens moved independently.
    EXPECT_GT(master_.sliceSlotToken(5), 0u);
    EXPECT_EQ(master_.sliceSlotToken(0), 0u);
    EXPECT_GT(master_.cyclicSlotToken(2), 0u);
    EXPECT_EQ(master_.cyclicSlotToken(0), 0u);
}

TEST_F(MasterCyclicTest, SliceIdxOutOfRangeWaitsFail) {
    CyclicSlotView v{};
    EXPECT_FALSE(master_.waitSliceSlotView(16, 0, 0, v));   // > last slice
    EXPECT_EQ(master_.sliceSlotToken(16), 0u);
}

TEST_F(MasterCyclicTest, MaskWaitPropagatesDepositGen) {
    // Regression: waitMaskImpl's fill path must copy slot.gen — without
    // it a gen-1 response looks stale and is retried/dropped every other
    // cycle.
    uint8_t frame[128];
    const uint8_t pay[4] = {0x77};
    size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0, 0, pay, 4, 1,
                              /*more=*/false, /*gen=*/1);
    master_.handleRxFrame(frame, n);
    CyclicSlotView views[8]{};
    const uint64_t tokens[8] = {};
    const uint32_t arrived =
        master_.waitCyclicSlotMask(0x1, tokens, 0, views);
    EXPECT_EQ(arrived, 0x1u);
    EXPECT_EQ(views[0].gen, 1u);

    // Same through the slice-slot mask — gen must survive there too.
    n = buildEcatFrame(frame, 0x0C, 0xE4, 0, 0, pay, 4, 1,
                       /*more=*/false, /*gen=*/1);
    master_.handleRxFrame(frame, n);
    CyclicSlotView sviews[16]{};
    const uint64_t stokens[16] = {};
    const uint32_t sarrived =
        master_.waitSliceSlotMask(1u << 4, stokens, 0, sviews);
    EXPECT_EQ(sarrived, 1u << 4);
    EXPECT_EQ(sviews[4].gen, 1u);
}

TEST_F(MasterCyclicTest, GapIdxDepositIsDropped) {
    // 0xFE is inside the band numerically but excluded from the fastpath
    // (fire-and-forget echoes belong to the async parser) — a deposit
    // must be rejected, not banked into a neighbour's mailbox.
    uint8_t frame[128];
    const uint8_t pay[4] = {0x99};
    const size_t n = buildEcatFrame(frame, 0x0C, 0xFE, 0, 0, pay, 4, 1);
    master_.handleRxFrame(frame, n);
    for (int s = 0; s < 16; ++s) EXPECT_EQ(master_.sliceSlotToken(s), 0u);
    for (int s = 0; s < 6; ++s) EXPECT_EQ(master_.cyclicSlotToken(s), 0u);
}

TEST_F(MasterCyclicTest, SendSliceDatagramUsesReservedIdx) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    const uint8_t pay[4] = {0x01};
    ASSERT_TRUE(master_.sendSliceDatagram(Command::LRW, /*slice_slot=*/3,
                                          0x0042, 0x0001, pay, 4, true));
    EXPECT_EQ(stubp->tx_send_parts_calls, 1);
    EXPECT_EQ(stubp->last_parts.header_len, 26u);
    // Wire idx = 0xE0 + slot → 0xE3 at byte 17.
    EXPECT_EQ(stubp->last_parts.header[17], 0xE3);
    // Out-of-range slice slot refuses.
    EXPECT_FALSE(master_.sendSliceDatagram(Command::LRW, 16, 0, 0,
                                           pay, 4, true));
}

// ============================================================================
// Baked header templates — one key-checked bake, then a ≤32 B copy per send
// ============================================================================

TEST_F(MasterCyclicTest, HeaderTemplateContentUntagged) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    const uint8_t pay[8] = {0xAB};
    ASSERT_TRUE(master_.sendCyclicDatagram(Command::LRW, 0, 0x1234, 0x5678,
                                           pay, 8, true));
    const uint8_t* h = stubp->hdr_copy;
    EXPECT_EQ(stubp->last_parts.header_len, 26u);
    // dst MAC (EtherCAT broadcast) + src MAC.
    EXPECT_EQ(h[0], 0x01); EXPECT_EQ(h[1], 0x01); EXPECT_EQ(h[2], 0x05);
    EXPECT_EQ(h[6], 0x02); EXPECT_EQ(h[11], 0x01);
    // EtherType + ECAT frame header.
    EXPECT_EQ(h[12], 0x88); EXPECT_EQ(h[13], 0xA4);
    EXPECT_EQ(h[15] & 0xF0, 0x10);                   // type = 1
    // Datagram header: cmd, wire idx, adp/ado, lenFlags.
    EXPECT_EQ(h[16], 0x0C);                          // LRW
    EXPECT_EQ(h[17], cyclicPoolWireIdx(0));            // pool pos 0 → 0x9C
    EXPECT_EQ(h[18], 0x34); EXPECT_EQ(h[19], 0x12);  // adp le
    EXPECT_EQ(h[20], 0x78); EXPECT_EQ(h[21], 0x56);  // ado le
    uint16_t lf;
    std::memcpy(&lf, h + 22, 2);
    EXPECT_EQ(lf & 0x07FFu, 8u);                     // datalen
    EXPECT_TRUE(lf & 0x4000u);                       // roundtrip (circ.)
    EXPECT_FALSE(lf & 0x8000u);                      // no more-datagrams
}

TEST_F(MasterCyclicTest, HeaderTemplateTogglesOnlyGenBit) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    const uint8_t pay[4] = {0x5A};
    ASSERT_TRUE(master_.sendCyclicDatagram(Command::LRW, 0, 0, 0x0001,
                                           pay, 4, true));
    uint8_t first[26];
    std::memcpy(first, stubp->hdr_copy, 26);

    ASSERT_TRUE(master_.sendCyclicDatagram(Command::LRW, 0, 0, 0x0001,
                                           pay, 4, true));
    // Byte-identical except lenFlags bit 13 (send generation).
    for (int i = 0; i < 26; ++i) {
        if (i == 22 || i == 23) continue;
        EXPECT_EQ(first[i], stubp->hdr_copy[i]) << "byte " << i;
    }
    uint16_t lf0, lf1;
    std::memcpy(&lf0, first + 22, 2);
    std::memcpy(&lf1, stubp->hdr_copy + 22, 2);
    EXPECT_NE((lf0 >> 13) & 1u, (lf1 >> 13) & 1u) << "gen must toggle";
    EXPECT_EQ(lf0 & ~0x2000u, lf1 & ~0x2000u);

    // Third send toggles back — the two baked variants alternate.
    ASSERT_TRUE(master_.sendCyclicDatagram(Command::LRW, 0, 0, 0x0001,
                                           pay, 4, true));
    EXPECT_EQ(std::memcmp(first, stubp->hdr_copy, 26), 0);
}

TEST_F(MasterCyclicTest, HeaderTemplateRebakesOnKeyChange) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    const uint8_t pay[4] = {0x5A};
    ASSERT_TRUE(master_.sendCyclicDatagram(Command::LRW, 0, 0, 0x0001,
                                           pay, 4, true));
    EXPECT_EQ(stubp->hdr_copy[20], 0x01);   // ado = 0x0001

    // Same slot, different ado → the template re-bakes (still correct).
    ASSERT_TRUE(master_.sendCyclicDatagram(Command::LRW, 0, 0, 0x0002,
                                           pay, 4, true));
    EXPECT_EQ(stubp->hdr_copy[20], 0x02);
}

TEST_F(MasterCyclicTest, HeaderTemplateBakesVlanTag) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    MasterCyclicTestAccess::setTxVlan(master_, 1999);

    const uint8_t pay[4] = {0x5A};
    ASSERT_TRUE(master_.sendCyclicDatagram(Command::LRW, 0, 0, 0x0001,
                                           pay, 4, true));
    const uint8_t* h = stubp->hdr_copy;
    EXPECT_EQ(stubp->last_parts.header_len, 30u);
    // Inline 802.1Q tag: TPID, TCI=1999 (0x07CF), inner EtherType.
    EXPECT_EQ(h[12], 0x81); EXPECT_EQ(h[13], 0x00);
    EXPECT_EQ(h[14], 0x07); EXPECT_EQ(h[15], 0xCF);
    EXPECT_EQ(h[16], 0x88); EXPECT_EQ(h[17], 0xA4);
    // Datagram header shifted +4: cmd@20, idx@21.
    EXPECT_EQ(h[20], 0x0C);
    EXPECT_EQ(h[21], cyclicPoolWireIdx(0));
    EXPECT_EQ(MasterCyclicTestAccess::payloadOffset(master_), 30u);
}

TEST_F(MasterCyclicTest, ComposeHeaderBakesVlanTagToo) {
    MasterCyclicTestAccess::setTxVlan(master_, 100);
    uint8_t frame[64] = {};
    master_.composeCyclicHeader(frame, Command::LRW, 1, 0, 0, 4, true);
    EXPECT_EQ(frame[12], 0x81); EXPECT_EQ(frame[13], 0x00);
    EXPECT_EQ(frame[14], 0x00); EXPECT_EQ(frame[15], 0x64);   // VID 100
    EXPECT_EQ(frame[16], 0x88); EXPECT_EQ(frame[17], 0xA4);
    EXPECT_EQ(frame[21], cyclicPoolWireIdx(1));   // pool pos 1 → 0x9D
}

// ============================================================================
// Live AF_PACKET tests on loopback — auto-skipped without CAP_NET_RAW
// ============================================================================

static bool haveCapNetRaw() {
    int s = socket(AF_PACKET, SOCK_RAW, htons(0x88A4));
    if (s >= 0) { close(s); return true; }
    return false;
}

// ============================================================================
// Unified wait path: eventfd wake, bounded drain, spin phase, fallbacks
// ============================================================================

TEST_F(MasterCyclicTest, DepositWakesBlockedWaiterViaEventfd) {
    // A waiter blocked in waitCyclicSlotView must be woken by a deposit
    // arriving on another thread — the eventfd path covers the case where
    // no wire fd is pollable.
    std::atomic<bool> got{false};
    CyclicSlotView view{};
    std::thread waiter([&] {
        got = master_.waitCyclicSlotView(3, 0, 2'000'000'000u, view);
    });
    // Give the waiter a moment to register + block.
    for (int i = 0; i < 200 &&
         MasterCyclicTestAccess::cyclicWaiters(master_) == 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_EQ(MasterCyclicTestAccess::cyclicWaiters(master_), 1);

    const uint8_t pay[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    uint8_t frame[128];
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(3), 1, 1, pay, 4, 2);
    master_.handleRxFrame(frame, n);

    waiter.join();
    ASSERT_TRUE(got);
    EXPECT_EQ(view.datalen, 4u);
    EXPECT_EQ(view.payload[0], 0xDE);
    EXPECT_EQ(MasterCyclicTestAccess::cyclicWaiters(master_), 0);
}

TEST_F(MasterCyclicTest, WaiterRegisteredBeforeBlockingNoMissedDeposit) {
    // Deposit BEFORE the wait starts: the seq fast-path returns it without
    // ever registering a waiter.
    const uint8_t pay[2] = {0x01};
    uint8_t frame[128];
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0, 0, pay, 2, 1);
    master_.handleRxFrame(frame, n);

    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(0, 0, 1'000'000, view));
    EXPECT_EQ(view.datalen, 2u);
    EXPECT_EQ(MasterCyclicTestAccess::cyclicWaiters(master_), 0);
}

TEST_F(MasterCyclicTest, BoundedDrainLeavesQueuedFrames) {
    // iface_.receive software path: >8 queued frames per wake must not all
    // be consumed in one drain — POLLIN stays asserted for the rest.
    // Restart the master with a receive callback that serves a queue.
    master_.stop();

    std::deque<std::pair<std::array<uint8_t, 1600>, size_t>> q;
    for (int i = 0; i < 20; ++i) {
        std::pair<std::array<uint8_t, 1600>, size_t> f;
        const uint8_t pay[2] = {static_cast<uint8_t>(i), 0};
        f.second = buildEcatFrame(f.first.data(), 0x07,
                                  static_cast<uint8_t>(0x10 + i),  // async idx
                                  0, 0, pay, 2, 1);
        q.push_back(std::move(f));
    }
    // Socketpair as the fake wire fd: writing a byte makes POLLIN fire.
    int sv[2] = {-1, -1};
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv), 0);
    const char kick = 'K';
    ASSERT_EQ(::write(sv[0], &kick, 1), 1);

    NetworkInterface iface2{};
    iface2.send = iface_.send;
    iface2.native_handle = reinterpret_cast<void*>(
        static_cast<intptr_t>(sv[1]));
    iface2.receive = [&q](uint8_t* buf, size_t max, size_t* out) -> bool {
        if (q.empty()) { *out = 0; return false; }
        auto& f = q.front();
        const size_t n = std::min(f.second, max);
        std::memcpy(buf, f.first.data(), n);
        *out = n;
        q.pop_front();
        return true;
    };
    master_.start(iface2, mac_);
    master_.clearCancel();  // stop() leaves cancel set; restart clears it

    // A wait on an unfilled slot drains at most 8 frames per wake, then
    // keeps polling — the queued async frames are consumed over several
    // iterations rather than one unbounded drain.  Timeout is generous;
    // the key assertion is that the wait bounded the drain.
    CyclicSlotView view{};
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_FALSE(master_.waitCyclicSlotView(0, 0, 30'000'000, view));
    const auto el = std::chrono::steady_clock::now() - t0;
    EXPECT_LT(el, std::chrono::seconds(2));
    // The 20 queued async frames were drained in ≤8-frame batches across
    // the repeated POLLIN wakeups — POLLIN stays asserted on the pending
    // kick byte so all of them arrive before the deadline.
    EXPECT_TRUE(q.empty());
    ::close(sv[0]);
    ::close(sv[1]);
}

TEST_F(MasterCyclicTest, SpinPhaseDrainsChannelWithoutBlocking) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    MasterCyclicTestAccess::setRxSpinNs(master_, 10'000'000u);  // 10 ms

    // Queue a cyclic frame on the stub — rxPending() true → the spin
    // phase exits early into rxPoll → dispatch → deposit → read.
    StubChannel::RxFrame f;
    const uint8_t pay[4] = {0xA5, 0xA5, 0xA5, 0xA5};
    f.len = buildEcatFrame(f.data.data(), 0x0C, cyclicPoolWireIdx(0), 0, 0, pay, 4, 1);
    f.cookie = 9;
    stubp->rxq.push_back(f);

    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(0, 0, 500'000'000u, view));
    EXPECT_GT(stubp->rx_poll_calls, 0);
    EXPECT_EQ(view.datalen, 4u);
    EXPECT_EQ(view.payload[0], 0xA5);
    // Channel-sourced view — holds the cookie.
    EXPECT_EQ(view.channel, stubp);
    EXPECT_EQ(view.cookie, 9u);
    EXPECT_EQ(stubp->holds.load(), 1);
}

TEST_F(MasterCyclicTest, SpinPhaseHonoursDeadlineWhenNothingArrives) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    stubp->rx_pending_val = true;   // pending but never delivers a frame
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    MasterCyclicTestAccess::setRxSpinNs(master_, 10'000'000u);

    CyclicSlotView view{};
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_FALSE(master_.waitCyclicSlotView(0, 0, 15'000'000, view));
    const auto el = std::chrono::steady_clock::now() - t0;
    EXPECT_GE(el, std::chrono::milliseconds(13));
    EXPECT_LT(el, std::chrono::seconds(2));
}

TEST_F(MasterCyclicTest, CancelDuringChannelSpinWait) {
    auto stub = std::make_unique<StubChannel>();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    MasterCyclicTestAccess::setRxSpinNs(master_, 5'000'000u);

    std::atomic<bool> got{true};
    CyclicSlotView view{};
    std::thread waiter([&] {
        got = master_.waitCyclicSlotView(1, 0, 500'000'000u, view);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    master_.requestCancel();
    waiter.join();
    EXPECT_FALSE(got);
    master_.clearCancel();
}

TEST_F(MasterCyclicTest, TimestampOnChannelFrameView) {
    // dispatchChannelFrame stamps the deposit — the slot view carries a
    // monotonic timestamp (0 only when the frame came pre-stamped).
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    const uint8_t pay[2] = {0x77};
    uint8_t frame[128];
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0, 0, pay, 2, 1);
    CyclicFrameView v{};
    v.frame = frame; v.frame_len = n; v.cookie = 1;
    v.stamp_ns = 123456789;   // pre-stamped channel frames keep their stamp
    MasterCyclicTestAccess::dispatch(master_, v);

    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(0, 0, 0, view));
    EXPECT_EQ(view.stamp_ns, 123456789u);
    (void)stubp;
}

TEST_F(MasterCyclicTest, SocketChannelTimestampsViaRecvmsg) {
    // The socket backend stamps each received frame — via SCM_TIMESTAMPNS
    // when the kernel provides it, else a monotonic fallback.
    int sv[2] = {-1, -1};
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv), 0);
    auto ch = createCyclicSocketChannelForFd(sv[1], 0);
    ASSERT_NE(ch, nullptr);

    const uint8_t pay[8] = {1, 2, 3, 4};
    ASSERT_EQ(::send(sv[0], pay, sizeof(pay), 0), (ssize_t)sizeof(pay));

    CyclicFrameView v[2];
    const int n = ch->rxPoll(v, 2, 200'000'000);
    ASSERT_GE(n, 1);
    EXPECT_GT(v[0].stamp_ns, 0u);
    // Sanity: stamp is plausibly "now" (within the last minute).
    timespec ts{};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    const uint64_t now = static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ull
                       + ts.tv_nsec;
    EXPECT_LE(v[0].stamp_ns, now);
    EXPECT_GT(v[0].stamp_ns, now - 60'000'000'000ull);
    ::close(sv[0]);
}

// ============================================================================
// Ring backend over injected memory — exercises walkRing / cursors /
// hold-release / slot recycling / TX acquire-commit / deferred-kick
// without CAP_NET_RAW.  The socketpair fd supplies the TX kick and the
// pollable fd; the "kernel" is simulated by flagging tpacket2_hdr slots.
// ============================================================================

class RingChannelMemoryTest : public ::testing::Test {
protected:
    static constexpr uint32_t kRxN = 8;
    static constexpr uint32_t kTxN = 4;
    static constexpr uint32_t kFrameSize =
        TPACKET_ALIGN(TPACKET2_HDRLEN + 1600);

    int sv_[2] = {-1, -1};
    std::unique_ptr<uint8_t[]> rx_mem_, tx_mem_;
    std::unique_ptr<ICyclicChannel> ch_;

    static void emitOn(tpacket2_hdr* h, const uint8_t* frame, uint16_t len,
                       uint32_t sec = 1, uint32_t nsec = 500) {
        h->tp_mac     = TPACKET2_HDRLEN;
        h->tp_net     = static_cast<uint16_t>(h->tp_mac + 14);
        h->tp_len     = len;
        h->tp_snaplen = len;
        h->tp_sec     = sec;
        h->tp_nsec    = nsec;
        std::memcpy(reinterpret_cast<uint8_t*>(h) + TPACKET2_HDRLEN,
                    frame, len);
        __sync_synchronize();          // payload before status, like the NIC
        __atomic_store_n(&h->tp_status, TP_STATUS_USER, __ATOMIC_RELEASE);
    }

    void SetUp() override {
        ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv_), 0);
        rx_mem_ = std::make_unique<uint8_t[]>(kFrameSize * kRxN);
        tx_mem_ = std::make_unique<uint8_t[]>(kFrameSize * kTxN);
        std::memset(rx_mem_.get(), 0, kFrameSize * kRxN);
        std::memset(tx_mem_.get(), 0, kFrameSize * kTxN);
        ch_ = createCyclicRingChannelForMemory(
            sv_[0], 1,
            rx_mem_.get(), kFrameSize, kRxN,
            tx_mem_.get(), kFrameSize, kTxN, 0);
        ASSERT_TRUE(ch_);
        EXPECT_STREQ(ch_->backendName(), "ring");
        EXPECT_TRUE(ch_->zeroCopy());
    }
    void TearDown() override {
        ch_.reset();                    // channel closes its fd
        ::close(sv_[0]); ::close(sv_[1]);
    }

    tpacket2_hdr* rxSlot(uint32_t i) {
        return reinterpret_cast<tpacket2_hdr*>(rx_mem_.get() + i * kFrameSize);
    }
    tpacket2_hdr* txSlot(uint32_t i) {
        return reinterpret_cast<tpacket2_hdr*>(tx_mem_.get() + i * kFrameSize);
    }
    void emitRx(uint32_t i, const uint8_t* frame, uint16_t len,
                uint32_t sec = 1, uint32_t nsec = 500) {
        emitOn(rxSlot(i), frame, len, sec, nsec);
    }
};

TEST_F(RingChannelMemoryTest, EmitsUserSlotWithKernelStamp) {
    const uint8_t payload[60] = {0xAB};
    emitRx(0, payload, sizeof(payload), /*sec*/7, /*nsec*/123456789);
    CyclicFrameView v[4];
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1);
    EXPECT_EQ(v[0].frame_len, 60u);
    EXPECT_EQ(v[0].frame[0], 0xAB);
    EXPECT_EQ(v[0].cookie, 0u);
    EXPECT_EQ(v[0].stamp_ns, 7'000'000'000ull + 123456789ull);
    EXPECT_EQ(v[0].frame, reinterpret_cast<const uint8_t*>(rxSlot(0)) +
                          TPACKET2_HDRLEN);
}

TEST_F(RingChannelMemoryTest, ConsumedSlotRecycledOnNextWalk) {
    const uint8_t payload[64] = {0x11};
    emitRx(0, payload, sizeof(payload));
    CyclicFrameView v[4];
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1);
    // Consumed but possibly-still-referenced: stays USER until next walk.
    EXPECT_EQ(rxSlot(0)->tp_status & TP_STATUS_USER,
              static_cast<uint32_t>(TP_STATUS_USER));
    EXPECT_EQ(ch_->rxPoll(v, 4, 0), 0);   // walk recycles it
    EXPECT_EQ(rxSlot(0)->tp_status & TP_STATUS_USER, 0u);
    EXPECT_FALSE(ch_->rxPending());
}

TEST_F(RingChannelMemoryTest, HoldPinsSlotUntilRelease) {
    const uint8_t payload[64] = {0x22};
    emitRx(0, payload, sizeof(payload));
    CyclicFrameView v[4];
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1);
    ch_->rxHold(v[0].cookie);
    EXPECT_EQ(ch_->rxPoll(v, 4, 0), 0);   // held → not recycled
    EXPECT_EQ(rxSlot(0)->tp_status & TP_STATUS_USER,
              static_cast<uint32_t>(TP_STATUS_USER));
    ch_->rxRelease(v[0].cookie);          // last hold + consumed → kernel
    EXPECT_EQ(rxSlot(0)->tp_status & TP_STATUS_USER, 0u);
    EXPECT_FALSE(ch_->rxPending());
}

TEST_F(RingChannelMemoryTest, ReleasedSlotReemittedAfterRefill) {
    // Regression: rxRelease used to set tp_status=KERNEL but leave
    // rx_consumed_ set — walkRing then skipped the slot forever, so every
    // ring frame was emitted exactly once and the ring wedged at capacity
    // (dispatched == ring size, tp_drops climbing at send rate).
    const uint8_t p1[64] = {0x44}, p2[64] = {0x55};
    emitRx(0, p1, sizeof(p1));
    CyclicFrameView v[4];
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1);
    ch_->rxHold(v[0].cookie);
    ch_->rxRelease(v[0].cookie);          // free path via rxRelease
    EXPECT_EQ(rxSlot(0)->tp_status & TP_STATUS_USER, 0u);

    emitRx(0, p2, sizeof(p2), 2, 700);    // kernel refills the same slot
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1);   // must re-emit, not skip
    EXPECT_EQ(v[0].frame[0], 0x55);
    EXPECT_EQ(v[0].stamp_ns, 2'000'000'000ull + 700ull);
}

TEST_F(RingChannelMemoryTest, DoubleReleaseClampedAtZero) {
    const uint8_t payload[64] = {0x33};
    emitRx(0, payload, sizeof(payload));
    CyclicFrameView v[4];
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1);
    ch_->rxRelease(v[0].cookie);          // release with no hold: clamp
    ch_->rxRelease(v[0].cookie);          // double release: still clamped
    EXPECT_EQ(ch_->rxPoll(v, 4, 0), 0);   // recycled cleanly next walk
    EXPECT_EQ(rxSlot(0)->tp_status & TP_STATUS_USER, 0u);
}

// ============================================================================
// Blocked (padded) ring layout — the real kernel geometry
// ============================================================================
//
// The kernel rounds tp_block_size up to a page multiple, so when
// fpb*frame_size < block_size every block ends in dead padding and frame i
// sits at (i/fpb)*block_size + (i%fpb)*frame_size.  A flat i*frame_size
// walk only ever sees the first block's frames: the ring wedges full and
// the kernel drops every subsequent packet — the field failure where
// tp_drops climbed at exactly the cyclic send rate while rxPoll emitted
// nothing.

class RingChannelBlockedTest : public ::testing::Test {
protected:
    static constexpr uint32_t kFrameSize = 1536, kBlockSize = 4096,
                              kFpb = 2, kRxBlocks = 4, kRxN = kFpb * kRxBlocks,
                              kTxBlocks = 2, kTxN = kFpb * kTxBlocks;

    static tpacket2_hdr* slotAt(uint8_t* mem, uint32_t i,
                                uint32_t block_size = kBlockSize,
                                uint32_t frame_size = kFrameSize) {
        return reinterpret_cast<tpacket2_hdr*>(
            mem + (i / kFpb) * block_size + (i % kFpb) * frame_size);
    }

    static void emitOn(tpacket2_hdr* h, const uint8_t* frame, uint16_t len) {
        h->tp_mac     = TPACKET2_HDRLEN;
        h->tp_net     = static_cast<uint16_t>(h->tp_mac + 14);
        h->tp_len     = len;
        h->tp_snaplen = len;
        std::memcpy(reinterpret_cast<uint8_t*>(h) + TPACKET2_HDRLEN,
                    frame, len);
        __sync_synchronize();
        __atomic_store_n(&h->tp_status, TP_STATUS_USER, __ATOMIC_RELEASE);
    }

    tpacket2_hdr* rxSlot(uint32_t i) { return slotAt(rx_mem_.get(), i); }
    tpacket2_hdr* txSlot(uint32_t i) { return slotAt(tx_mem_.get(), i); }
    void emitRx(uint32_t i, const uint8_t* f, uint16_t len) {
        emitOn(rxSlot(i), f, len);
    }

    void SetUp() override {
        ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv_), 0);
        rx_mem_ = std::make_unique<uint8_t[]>(kBlockSize * kRxBlocks);
        tx_mem_ = std::make_unique<uint8_t[]>(kBlockSize * kTxBlocks);
        std::memset(rx_mem_.get(), 0, kBlockSize * kRxBlocks);
        std::memset(tx_mem_.get(), 0, kBlockSize * kTxBlocks);
        ch_ = createCyclicRingChannelForMemory(
            sv_[0], 1,
            rx_mem_.get(), kFrameSize, kRxN,
            tx_mem_.get(), kFrameSize, kTxN, 0,
            kBlockSize, kFpb, kBlockSize, kFpb);
        ASSERT_TRUE(ch_);
    }
    void TearDown() override {
        ch_.reset();
        ::close(sv_[0]); ::close(sv_[1]);
    }

    int sv_[2] = {-1, -1};
    std::unique_ptr<uint8_t[]> rx_mem_, tx_mem_;
    std::unique_ptr<EtherCAT::ICyclicChannel> ch_;
};

TEST_F(RingChannelBlockedTest, FramesPastBlockPaddingAreFound) {
    const uint8_t payload[64] = {0x77};
    for (uint32_t i = 0; i < kRxN; ++i)
        emitRx(i, payload, sizeof(payload));

    CyclicFrameView v[kRxN];
    ASSERT_EQ(ch_->rxPoll(v, kRxN, 0), static_cast<int>(kRxN));
    for (uint32_t i = 0; i < kRxN; ++i) {
        EXPECT_EQ(v[i].cookie, i);
        EXPECT_EQ(v[i].frame_len, sizeof(payload));
        EXPECT_EQ(v[i].frame[0], 0x77);
    }
    // Second walk retires the consumed slots back to the kernel.
    EXPECT_EQ(ch_->rxPoll(v, kRxN, 0), 0);
    for (uint32_t i = 0; i < kRxN; ++i)
        EXPECT_EQ(rxSlot(i)->tp_status & TP_STATUS_USER, 0u) << "slot " << i;
    EXPECT_FALSE(ch_->rxPending());
}

TEST_F(RingChannelBlockedTest, PendingSeesFrameInLaterBlock) {
    const uint8_t payload[64] = {0x55};
    emitRx(6, payload, sizeof(payload));   // block 3, second frame
    EXPECT_TRUE(ch_->rxPending());
    CyclicFrameView v[4];
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1);
    EXPECT_EQ(v[0].cookie, 6u);
}

TEST_F(RingChannelBlockedTest, HoldPinsFrameInLaterBlock) {
    const uint8_t payload[64] = {0x42};
    for (uint32_t i = 0; i < kRxN; ++i)
        emitRx(i, payload, sizeof(payload));
    CyclicFrameView v[kRxN];
    ASSERT_EQ(ch_->rxPoll(v, kRxN, 0), static_cast<int>(kRxN));
    ch_->rxHold(5);                        // cookie 5 → block 2, frame 1
    EXPECT_EQ(ch_->rxPoll(v, kRxN, 0), 0); // retire sweep
    for (uint32_t i = 0; i < kRxN; ++i) {
        const bool user = (rxSlot(i)->tp_status & TP_STATUS_USER) != 0;
        EXPECT_EQ(user, i == 5) << "slot " << i;
    }
    ch_->rxRelease(5);
    EXPECT_EQ(ch_->rxPoll(v, kRxN, 0), 0); // retires on next walk
    EXPECT_EQ(rxSlot(5)->tp_status & TP_STATUS_USER, 0u);
}

TEST_F(RingChannelBlockedTest, TxAcquireFindsSlotsPastPadding) {
    constexpr uint32_t kTxOff = TPACKET2_HDRLEN - sizeof(struct sockaddr_ll);
    for (uint32_t i = 0; i < kTxN; ++i) {
        uint8_t* dst = ch_->txAcquire();
        ASSERT_NE(dst, nullptr) << "slot " << i;
        EXPECT_EQ(dst, reinterpret_cast<uint8_t*>(txSlot(i)) + kTxOff);
        ASSERT_TRUE(ch_->txCommitFrame(60));
        EXPECT_EQ(txSlot(i)->tp_status,
                  static_cast<uint32_t>(TP_STATUS_SEND_REQUEST));
    }
    EXPECT_EQ(ch_->txAcquire(), nullptr);  // ring full
}

// Fill→drain cycles across several blocks: the walk must keep finding
// frames after wraparound, not just on the first pass.
TEST_F(RingChannelBlockedTest, RepeatedFillDrainCycles) {
    const uint8_t payload[64] = {0x99};
    CyclicFrameView v[4];
    for (int round = 0; round < 6; ++round) {
        emitRx(round % kRxN, payload, sizeof(payload));
        ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1) << "round " << round;
        EXPECT_EQ(v[0].cookie, static_cast<uint32_t>(round % kRxN));
        EXPECT_EQ(ch_->rxPoll(v, 4, 0), 0);   // retire consumed slot
    }
}

TEST_F(RingChannelMemoryTest, CursorResumesAfterLastEmitted) {
    const uint8_t payload[64] = {0x44};
    for (uint32_t i = 0; i < 4; ++i) emitRx(i, payload, sizeof(payload));
    CyclicFrameView v[2];
    ASSERT_EQ(ch_->rxPoll(v, 2, 0), 2);
    EXPECT_EQ(v[0].cookie, 0u);
    EXPECT_EQ(v[1].cookie, 1u);
    ASSERT_EQ(ch_->rxPoll(v, 2, 0), 2);
    EXPECT_EQ(v[0].cookie, 2u);
    EXPECT_EQ(v[1].cookie, 3u);
}

TEST_F(RingChannelMemoryTest, RxPendingTracksDeliverable) {
    const uint8_t payload[64] = {0x55};
    EXPECT_FALSE(ch_->rxPending());
    emitRx(3, payload, sizeof(payload));
    EXPECT_TRUE(ch_->rxPending());
    CyclicFrameView v[4];
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1);
    EXPECT_EQ(v[0].cookie, 3u);
    EXPECT_FALSE(ch_->rxPending());       // consumed ≠ pending
}

TEST_F(RingChannelMemoryTest, TxAcquireCommitCycle) {
    // The kernel reads SOCK_RAW TX frames at the fixed offset
    // tp_hdrlen - sizeof(sockaddr_ll) (= 32), not TPACKET2_HDRLEN.
    constexpr uint32_t kTxOff = TPACKET2_HDRLEN - sizeof(struct sockaddr_ll);
    uint8_t* dst = ch_->txAcquire();
    ASSERT_NE(dst, nullptr);
    EXPECT_EQ(dst, tx_mem_.get() + kTxOff);   // slot 0 data area
    std::memset(dst, 0x5A, 42);
    EXPECT_TRUE(ch_->txCommitFrame(42));   // pads to 60; kick on socketpair
    EXPECT_EQ(txSlot(0)->tp_status,
              static_cast<uint32_t>(TP_STATUS_SEND_REQUEST));
    EXPECT_EQ(txSlot(0)->tp_len, 60u);
    EXPECT_EQ(txSlot(0)->tp_mac, static_cast<uint16_t>(kTxOff));
    EXPECT_EQ(ch_->txDeferred(), 0u);
}

TEST_F(RingChannelMemoryTest, TxRingExhaustionReturnsNull) {
    for (uint32_t i = 0; i < kTxN; ++i) {
        ASSERT_NE(ch_->txAcquire(), nullptr) << "slot " << i;
        ASSERT_TRUE(ch_->txCommitFrame(60));
    }
    EXPECT_EQ(ch_->txAcquire(), nullptr);   // all SEND_REQUEST
    CyclicTxParts p{};  uint8_t h[16] = {};
    p.header = h; p.header_len = sizeof(h);
    EXPECT_FALSE(ch_->txSendParts(p));
    // Kernel drains the ring → slot reusable, cursor resumes past it.
    __atomic_store_n(&txSlot(kTxN - 1)->tp_status, TP_STATUS_AVAILABLE,
                     __ATOMIC_RELEASE);
    EXPECT_NE(ch_->txAcquire(), nullptr);
}

TEST_F(RingChannelMemoryTest, TxCommitWithoutAcquireFails) {
    EXPECT_FALSE(ch_->txCommitFrame(60));
    // …and after a real commit, a stray second commit also fails.
    ASSERT_NE(ch_->txAcquire(), nullptr);
    ASSERT_TRUE(ch_->txCommitFrame(60));
    EXPECT_FALSE(ch_->txCommitFrame(60));
}

TEST_F(RingChannelMemoryTest, DeferredKickCountedOnEagain) {
    // Fill the peer's receive queue so the TX kick hits EAGAIN — the
    // frame stays queued and the deferral is counted, not hidden.
    int rcvbuf = 2304;
    ::setsockopt(sv_[1], SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    int sends = 0;
    while (sends < 200'000 &&
           ::send(sv_[0], "", 0, MSG_DONTWAIT) >= 0) ++sends;
    if (sends >= 200'000)
        GTEST_SKIP() << "peer queue never filled — cannot force EAGAIN";
    ASSERT_NE(ch_->txAcquire(), nullptr);
    EXPECT_TRUE(ch_->txCommitFrame(60));
    EXPECT_GE(ch_->txDeferred(), 1u);
    EXPECT_EQ(txSlot(0)->tp_status,
              static_cast<uint32_t>(TP_STATUS_SEND_REQUEST));
}

TEST_F(RingChannelMemoryTest, PollTimeoutHonoursDeadline) {
    const auto t0 = std::chrono::steady_clock::now();
    CyclicFrameView v[2];
    EXPECT_EQ(ch_->rxPoll(v, 2, 20'000'000), 0);
    const auto el = std::chrono::steady_clock::now() - t0;
    EXPECT_GE(el, std::chrono::milliseconds(15));
    EXPECT_LT(el, std::chrono::seconds(2));
}

TEST_F(RingChannelMemoryTest, SpinObservesLateDelivery) {
    // A slot surfaced during the spin window is collected without any
    // wire activity — the pure-memory rxPending() sees the DMA write.
    int sv2[2] = {-1, -1};
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv2), 0);
    auto mem2 = std::make_unique<uint8_t[]>(kFrameSize * kRxN);
    std::memset(mem2.get(), 0, kFrameSize * kRxN);
    auto ch2 = createCyclicRingChannelForMemory(
        sv2[0], 1, mem2.get(), kFrameSize, kRxN,
        nullptr, 0, 0, /*rx_spin_ns*/60'000'000);
    ASSERT_TRUE(ch2);

    const uint8_t payload[60] = {0x66};
    std::thread producer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        emitOn(reinterpret_cast<tpacket2_hdr*>(mem2.get()),
               payload, sizeof(payload), 2, 42);
    });
    CyclicFrameView v[1];
    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_EQ(ch2->rxPoll(v, 1, 200'000'000), 1);
    const auto el = std::chrono::steady_clock::now() - t0;
    producer.join();
    EXPECT_EQ(v[0].stamp_ns, 2'000'000'000ull + 42ull);
    EXPECT_LT(el, std::chrono::milliseconds(100));  // spin exit ≪ timeout
    ch2.reset();
    ::close(sv2[0]); ::close(sv2[1]);
}

TEST_F(MasterCyclicTest, VlanTaggedCyclicFrameDepositsSlot) {
    // Q15: a VLAN-wrapped cyclic datagram through the full parse path must
    // land in its slot — the parser skips the 4-byte tag.
    auto stub = std::make_unique<StubChannel>();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    uint8_t frame[128];
    const uint8_t pay[4] = {0x42, 0x43, 0x44, 0x45};
    const size_t n = buildVlanEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0x1111, 0x2222,
                                        pay, 4, 7);
    master_.handleRxFrame(frame, n);

    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(0, 0, 1'000'000, view));
    EXPECT_EQ(view.datalen, 4u);
    EXPECT_EQ(view.wkc, 7u);
    EXPECT_EQ(view.adp, 0x1111u);
    EXPECT_EQ(view.payload[0], 0x42);
}

TEST_F(MasterCyclicTest, VlanTaggedChannelFrameDepositsSlot) {
    // Q15: the channel fast path (dispatchChannelFrame) must also find the
    // shifted EtherCAT header under a VLAN tag.
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    uint8_t frame[128];
    const uint8_t pay[3] = {0x9A, 0x9B, 0x9C};
    const size_t n = buildVlanEcatFrame(frame, 0x0C, cyclicPoolWireIdx(1), 0x3333, 0x4444,
                                        pay, 3, 2);
    CyclicFrameView v{};
    v.frame = frame; v.frame_len = n; v.cookie = 11;
    MasterCyclicTestAccess::dispatch(master_, v);

    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(1, 0, 0, view));
    EXPECT_EQ(view.datalen, 3u);
    EXPECT_EQ(view.payload[1], 0x9B);
    EXPECT_EQ(view.cookie, 11u);   // zero-copy view preserved
    (void)stubp;
}

TEST_F(MasterCyclicTest, PiggybackIdxDoesNotDepositSlot) {
    // Q14: a frame whose first datagram carries the piggyback idx (0xFE)
    // must NOT deposit into a cyclic slot — it goes through the normal
    // parser as async traffic.
    auto stub = std::make_unique<StubChannel>();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    uint8_t frame[128];
    const uint8_t pay[2] = {0x01, 0x02};
    const size_t n = buildEcatFrame(frame, 0x07, kPiggybackIdx,
                                    0, 0, pay, 2, 1);
    CyclicFrameView v{};
    v.frame = frame; v.frame_len = n; v.cookie = 5;
    MasterCyclicTestAccess::dispatch(master_, v);

    CyclicSlotView view{};
    for (uint8_t s = 0; s < 6; ++s)
        EXPECT_FALSE(master_.waitCyclicSlotView(s, 0, 0, view))
            << "slot " << (int)s;
}

TEST_F(MasterCyclicTest, WaitCyclicSlotMaskAllArrive) {
    // Q3: one wait over a multi-slot mask — every published slot fills.
    uint8_t f0[128], f2[128];
    const uint8_t p0[2] = {0xA0, 0x01};
    const uint8_t p2[2] = {0xA2, 0x03};
    master_.handleRxFrame(f0, buildEcatFrame(f0, 0x0C, cyclicPoolWireIdx(0), 1, 0, p0, 2, 1));
    master_.handleRxFrame(f2, buildEcatFrame(f2, 0x0C, cyclicPoolWireIdx(2), 2, 0, p2, 2, 2));

    CyclicSlotView views[6]{};
    uint64_t tokens[6]{};
    const uint32_t arrived =
        master_.waitCyclicSlotMask(0b101, tokens, 1'000'000, views);
    EXPECT_EQ(arrived, 0b101u);
    ASSERT_NE(views[0].payload, nullptr);
    EXPECT_EQ(views[0].datalen, 2u);
    EXPECT_EQ(views[0].payload[0], 0xA0);
    ASSERT_NE(views[2].payload, nullptr);
    EXPECT_EQ(views[2].datalen, 2u);
    EXPECT_EQ(views[2].wkc, 2u);
    EXPECT_EQ(views[1].payload, nullptr);   // untouched — not in mask
}

TEST_F(MasterCyclicTest, WaitCyclicSlotMaskPartialOnTimeout) {
    // Only slot 0 published — the mask wait must return just the arrived
    // bits, and the shared deadline bounds the whole wait.
    uint8_t f0[128];
    const uint8_t p0[1] = {0x77};
    master_.handleRxFrame(f0, buildEcatFrame(f0, 0x0C, cyclicPoolWireIdx(0), 0, 0, p0, 1, 1));

    CyclicSlotView views[6]{};
    uint64_t tokens[6]{};
    const auto t0 = std::chrono::steady_clock::now();
    const uint32_t arrived =
        master_.waitCyclicSlotMask(0b101, tokens, 10'000'000, views);
    const auto el = std::chrono::steady_clock::now() - t0;
    EXPECT_EQ(arrived, 0b001u);
    EXPECT_EQ(views[0].datalen, 1u);
    EXPECT_LT(el, std::chrono::seconds(2));
}

TEST_F(MasterCyclicTest, NoFdYieldFallbackWakesOnDeposit) {
    // Q22 Yield: stub channel has fd()=-1 and no notify eventfd exists
    // (no cyclic loop started) — the wait falls to the bounded poll loop
    // and must still observe a deposit from another thread.
    auto stub = std::make_unique<StubChannel>();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    MasterCyclicTestAccess::setSlotWaitFallback(
        master_, Master::CyclicLoopConfig::SlotWaitFallback::Yield);

    const uint8_t pay[2] = {0x5A, 0x5B};
    std::thread pub([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        uint8_t frame[128];
        const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0, 0, pay, 2, 3);
        master_.handleRxFrame(frame, n);
    });
    CyclicSlotView view{};
    EXPECT_TRUE(master_.waitCyclicSlotView(0, 0, 500'000'000u, view));
    pub.join();
    EXPECT_EQ(view.datalen, 2u);
    EXPECT_EQ(view.payload[0], 0x5A);
}

TEST_F(MasterCyclicTest, NoFdSpinFallbackWakesOnDeposit) {
    // Q22 Spin: same path, tight re-check cadence instead of yield.
    auto stub = std::make_unique<StubChannel>();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    MasterCyclicTestAccess::setSlotWaitFallback(
        master_, Master::CyclicLoopConfig::SlotWaitFallback::Spin);

    const uint8_t pay[2] = {0xC1, 0xC2};
    std::thread pub([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        uint8_t frame[128];
        const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(1), 0, 0, pay, 2, 4);
        master_.handleRxFrame(frame, n);
    });
    CyclicSlotView view{};
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_TRUE(master_.waitCyclicSlotView(1, 0, 500'000'000u, view));
    const auto el = std::chrono::steady_clock::now() - t0;
    pub.join();
    EXPECT_EQ(view.payload[1], 0xC2);
    EXPECT_LT(el, std::chrono::milliseconds(400));  // spin sees it fast
}

TEST_F(MasterCyclicTest, NoFdFallbackTimeoutBoundsWait) {
    // With nothing arriving both fallbacks must honour the deadline.
    auto stub = std::make_unique<StubChannel>();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    for (auto f : {Master::CyclicLoopConfig::SlotWaitFallback::Yield,
                   Master::CyclicLoopConfig::SlotWaitFallback::Spin}) {
        MasterCyclicTestAccess::setSlotWaitFallback(master_, f);
        CyclicSlotView view{};
        const auto t0 = std::chrono::steady_clock::now();
        EXPECT_FALSE(master_.waitCyclicSlotView(3, 0, 8'000'000, view));
        const auto el = std::chrono::steady_clock::now() - t0;
        EXPECT_GE(el, std::chrono::milliseconds(5));
        EXPECT_LT(el, std::chrono::seconds(2));
    }
}

TEST_F(MasterCyclicTest, SlotSpinPhaseObservesDeposit) {
    // Q11: slot_spin_ns spins on the slot seq directly — a deposit during
    // the window is observed without waiting for the ppoll wake.
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    MasterCyclicTestAccess::setSlotSpinNs(master_, 60'000'000u);  // 60 ms

    const uint8_t pay[2] = {0x11, 0x22};
    std::thread pub([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
        uint8_t frame[128];
        const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(0), 0, 0, pay, 2, 1);
        master_.handleRxFrame(frame, n);
    });
    CyclicSlotView view{};
    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_TRUE(master_.waitCyclicSlotView(0, 0, 500'000'000u, view));
    const auto el = std::chrono::steady_clock::now() - t0;
    pub.join();
    EXPECT_EQ(view.payload[0], 0x11);
    EXPECT_LT(el, std::chrono::milliseconds(400));
    (void)stubp;
}

TEST_F(MasterCyclicTest, CollectPhaseClampedAfterExchange) {
    // Q2: collect_phase = Exchange is invalid (it IS the send point) —
    // clamped to PostExchange with a warning.
    Master::CyclicLoopConfig cfg{};
    cfg.cycle_period_us = 1000;
    cfg.exchange_placement = Master::ExchangePlacement::Split;
    cfg.collect_phase = TaskPhase::Exchange;   // → clamps PostExchange
    ASSERT_TRUE(master_.startCyclicLoop(cfg));
    EXPECT_EQ(MasterCyclicTestAccess::cyclicTaskCount(
                  master_, TaskPhase::PostExchange), 1u);
    EXPECT_EQ(MasterCyclicTestAccess::cyclicTaskCount(
                  master_, TaskPhase::Diagnostics), 0u);
    master_.stopCyclicLoop();
}

TEST_F(MasterCyclicTest, CollectPhaseUserSelected) {
    // Q2: a later phase is honored — MotionControl collect overlaps the
    // PostExchange gap.
    Master::CyclicLoopConfig cfg{};
    cfg.cycle_period_us = 1000;
    cfg.exchange_placement = Master::ExchangePlacement::Split;
    cfg.collect_phase = TaskPhase::MotionControl;
    ASSERT_TRUE(master_.startCyclicLoop(cfg));
    EXPECT_EQ(MasterCyclicTestAccess::cyclicTaskCount(
                  master_, TaskPhase::MotionControl), 1u);
    EXPECT_EQ(MasterCyclicTestAccess::cyclicTaskCount(
                  master_, TaskPhase::PostExchange), 0u);
    master_.stopCyclicLoop();
}

TEST_F(MasterCyclicTest, SplitLatePinsDiagnosticsRegardless) {
    // SplitLate ignores collect_phase entirely — Diagnostics is the point.
    Master::CyclicLoopConfig cfg{};
    cfg.cycle_period_us = 1000;
    cfg.exchange_placement = Master::ExchangePlacement::SplitLate;
    cfg.collect_phase = TaskPhase::MotionControl;   // ignored
    ASSERT_TRUE(master_.startCyclicLoop(cfg));
    EXPECT_EQ(MasterCyclicTestAccess::cyclicTaskCount(
                  master_, TaskPhase::Diagnostics), 1u);
    EXPECT_EQ(MasterCyclicTestAccess::cyclicTaskCount(
                  master_, TaskPhase::MotionControl), 0u);
    master_.stopCyclicLoop();
}

TEST_F(MasterCyclicTest, CollectRunsBeforeMotionInSharedPhase) {
    // collect_phase = MotionControl must run collect BEFORE the motion
    // task — in-phase order is registration order, and only
    // collect→motion hands the controller this cycle's inputs.
    Master::CyclicLoopConfig cfg{};
    cfg.cycle_period_us = 200;
    cfg.exchange_placement = Master::ExchangePlacement::Split;
    cfg.collect_phase = TaskPhase::MotionControl;
    cfg.motion_in_loop = true;

    std::atomic<uint64_t> motion_calls{0};
    std::atomic<bool>     violation{false};
    master_.setMotionControlCallback([&](double) {
        const uint64_t n = motion_calls.fetch_add(1) + 1;
        // Collect must already have run in THIS cycle — i.e. the collect
        // counter is at least the number of this motion call.
        if (MasterCyclicTestAccess::cyclicCollectCalls(master_) < n) {
            violation.store(true);
        }
        return true;
    });
    ASSERT_TRUE(master_.startCyclicLoop(cfg));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    master_.stopCyclicLoop();
    EXPECT_GE(motion_calls.load(), 10u);
    EXPECT_FALSE(violation.load());
}

TEST_F(MasterCyclicTest, AtomicPlacementRegistersNoCollectTask) {
    // Atomic: send+collect fused — no separate collect task at all.
    Master::CyclicLoopConfig cfg{};
    cfg.cycle_period_us = 1000;
    cfg.exchange_placement = Master::ExchangePlacement::Atomic;
    ASSERT_TRUE(master_.startCyclicLoop(cfg));
    for (TaskPhase p : {TaskPhase::PostExchange, TaskPhase::MotionControl,
                        TaskPhase::Diagnostics})
        EXPECT_EQ(MasterCyclicTestAccess::cyclicTaskCount(master_, p), 0u);
    master_.stopCyclicLoop();
}

// ============================================================================
// Exchange suspension — recovery handshake (audit follow-up)
// ============================================================================

TEST_F(MasterCyclicTest, SuspendWithNoLoopIsTriviallyQuiesced) {
    EXPECT_TRUE(master_.suspendCyclicExchange(20'000));
    EXPECT_FALSE(master_.cyclicExchangeSuspended());   // nothing to hold
}

TEST_F(MasterCyclicTest, SuspendGatesExchangeWhileLoopKeepsRunning) {
    // While suspended, the exchange/collect tasks hit the gate at entry
    // (quiesced bumps every pass) and no wire send runs — the rest of the
    // executive keeps ticking.
    std::atomic<uint64_t> sends{0};
    send_hook_ = [&](const uint8_t*, size_t) {
        sends.fetch_add(1, std::memory_order_relaxed);
        return true;
    };
    std::atomic<uint64_t> motion_ticks{0};
    master_.setMotionControlCallback([&](double) {
        motion_ticks.fetch_add(1, std::memory_order_relaxed);
        return true;
    });

    Master::CyclicLoopConfig cfg{};
    cfg.cycle_period_us = 200;
    cfg.motion_in_loop = true;
    ASSERT_TRUE(master_.startCyclicLoop(cfg));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    ASSERT_TRUE(master_.suspendCyclicExchange(50'000));
    EXPECT_TRUE(master_.cyclicExchangeSuspended());

    const uint64_t s0 = sends.load();
    const uint64_t m0 = motion_ticks.load();
    const uint32_t q0 =
        MasterCyclicTestAccess::exchangeQuiesced(master_);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    EXPECT_EQ(sends.load(), s0);            // wire work gated
    EXPECT_GT(motion_ticks.load(), m0);     // loop still alive
    EXPECT_GT(MasterCyclicTestAccess::exchangeQuiesced(master_), q0);

    master_.resumeCyclicExchange();
    EXPECT_FALSE(master_.cyclicExchangeSuspended());
    master_.stopCyclicLoop();
}

TEST_F(MasterCyclicTest, SuspendFromLoopThreadTimesOutAndReleases) {
    // A suspend issued from inside a loop task can never observe a quiesce
    // bump (the single thread is busy) — it must time out, release the
    // flag, and let the loop continue.
    std::atomic<bool>     suspend_result{true};
    std::atomic<uint64_t> ticks{0};
    master_.setMotionControlCallback([&](double) {
        if (ticks.fetch_add(1, std::memory_order_relaxed) == 5) {
            suspend_result.store(
                master_.suspendCyclicExchange(5'000));   // 5 ms
        }
        return true;
    });
    Master::CyclicLoopConfig cfg{};
    cfg.cycle_period_us = 200;
    cfg.motion_in_loop = true;
    ASSERT_TRUE(master_.startCyclicLoop(cfg));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    EXPECT_FALSE(suspend_result.load());
    EXPECT_FALSE(master_.cyclicExchangeSuspended());   // released
    const uint64_t t0 = ticks.load();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_GT(ticks.load(), t0);                        // loop recovered
    master_.stopCyclicLoop();
}

// ============================================================================
// Stale-deposit guard through the REAL transport adapter — regression for
// cyclicSlotGen not being forwarded by MasterPDOTransport (pending.gen
// would read 0 while the wire echoes the toggled bit → alternating misses).
// ============================================================================

TEST_F(MasterCyclicTest, GenBitRejectsStaleDepositEndToEnd) {
    auto& lam = master_.logicalAddressManager();
    lam.init();
    PDO::SlaveConfig configs[PDO::kMaxPDOSlaves] = {};
    configs[0].configured = true;
    configs[0].sm[2] = PDO::SyncManagerConfig::process_output(0x1800, 8);
    configs[0].rxpdo_size = 8;
    configs[0].sm[3] = PDO::SyncManagerConfig::process_input(0x1C00, 8);
    configs[0].txpdo_size = 8;
    ASSERT_TRUE(lam.buildAddressMap(configs, 1));

    auto& pdo = master_.pdo();
    pdo.init();
    pdo.mapping().add_rxpdo(0, 8);
    pdo.mapping().add_txpdo(0, 8);

    // Capture the gen stamped into the outgoing LRW datagram's lenFlags
    // bit 13 plus the trailing LRD counter datagram's idx + payload —
    // collect now waits on BOTH and fails if the counter echo is absent.
    uint8_t  sent_gen = 0xFF;
    uint8_t  sent_cnt_idx = 0xFF;
    uint8_t  sent_cnt[8] = {};
    send_hook_ = [&](const uint8_t* f, size_t n) {
        if (n >= 24) {
            const uint16_t lf = static_cast<uint16_t>(f[22] | (f[23] << 8));
            sent_gen = static_cast<uint8_t>((lf >> 13) & 1u);
            const size_t len1 = lf & 0x07FFu;
            const size_t d2 = 16 + 10 + len1 + 2;   // next datagram hdr
            if (n >= d2 + 18 && f[d2] == 0x0A) {    // LRD counter trailer
                sent_cnt_idx = f[d2 + 1];
                std::memcpy(sent_cnt, f + d2 + 10, 8);
            }
        }
        return true;
    };

    // Cycle 1: send stamps the toggled gen; the transport's gen accessor
    // (through the IPDOTransport adapter) must report the same bit.
    ASSERT_TRUE(pdo.cyclicSend(nullptr, 5'000));
    ASSERT_NE(sent_gen, 0xFF);
    EXPECT_EQ(master_.cyclicSlotGen(0), sent_gen);

    // Deposit a response echoing the PREVIOUS generation — a stale deposit
    // surviving an earlier timeout.  collect consumes it, finds no fresh
    // response in the remaining deadline, and reports the miss honestly.
    uint8_t stale_frame[128];
    const uint8_t pay[16] = {};
    const size_t ns = buildEcatFrame(stale_frame, 0x0C, cyclicPoolWireIdx(0), 0, 0,
                                     pay, 16, 3, false, sent_gen ^ 1);
    master_.handleRxFrame(stale_frame, ns);

    EXPECT_FALSE(pdo.cyclicCollect(nullptr));
    EXPECT_EQ(lam.getStats().stale_responses, 1u);
    EXPECT_EQ(lam.getStats().timeout_errors, 1u);

    // Cycle 2: pool positions rotate (LRW → pos 2, counter → pos 3); a
    // deposit echoing the CURRENT gen on the new position is accepted —
    // the stale deposit above must not have poisoned pos 0 either.
    ASSERT_TRUE(pdo.cyclicSend(nullptr, 5'000));
    uint8_t fresh_frame[128];
    const size_t nf = buildEcatFrame(fresh_frame, 0x0C, cyclicPoolWireIdx(2), 0, 0,
                                     pay, 16, 3, false, sent_gen);
    master_.handleRxFrame(fresh_frame, nf);
    // The trailing LRD counter datagram must be answered too — echo the
    // counter bytes the send hook captured, on its own pool idx.
    ASSERT_NE(sent_cnt_idx, 0xFF);
    uint8_t cnt_frame[128];
    const size_t nc = buildEcatFrame(cnt_frame, 0x0A, sent_cnt_idx, 0, 0,
                                     sent_cnt, 8, 0, false, sent_gen);
    master_.handleRxFrame(cnt_frame, nc);
    EXPECT_TRUE(pdo.cyclicCollect(nullptr));
    EXPECT_EQ(lam.getStats().stale_responses, 1u);   // unchanged
    EXPECT_EQ(lam.getStats().success, 1u);
}

/// A response that lands AFTER its own wait timed out is not dropped —
/// it deposits into the position's own mailbox, where a later harvest
/// (or the staleness checks against it) still sees it.
TEST_F(MasterCyclicTest, LateDepositLandsInOwnMailbox) {
    const uint64_t tok = master_.cyclicSlotToken(5);
    CyclicSlotView view{};
    EXPECT_FALSE(master_.waitCyclicSlotView(5, tok, 0, view));   // nothing

    uint8_t frame[128];
    const uint8_t pay[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    const size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(5),
                                    0, 0, pay, 4, 1);
    master_.handleRxFrame(frame, n);

    // The late deposit is retained and consumable with the same token.
    ASSERT_TRUE(master_.waitCyclicSlotView(5, tok, 0, view));
    ASSERT_NE(view.payload, nullptr);
    EXPECT_EQ(view.payload[0], 0xDE);
}

/// One waitCyclicPool call harvests arrivals spread across the whole
/// non-contiguous pool: the 0x9C..0xDF band, the 0xF0..0xFD band past
/// the slice slots, and the dedicated DC position at 0xFF.
TEST_F(MasterCyclicTest, PoolWaitSpansWholeRotatingRange) {
    const uint8_t poses[4] = {0, 67, 81, kCyclicDcPoolPos};
    uint64_t toks[4];
    for (int i = 0; i < 4; ++i)
        toks[i] = master_.cyclicSlotToken(poses[i]);

    uint8_t frame[128];
    for (int i = 0; i < 4; ++i) {
        const uint8_t pay[1] = {static_cast<uint8_t>(0x40 + i)};
        const size_t n = buildEcatFrame(frame, 0x0C,
                                        cyclicPoolWireIdx(poses[i]),
                                        0, 0, pay, 1,
                                        static_cast<uint16_t>(i + 1));
        master_.handleRxFrame(frame, n);
    }

    CyclicSlotView views[4]{};
    bool arrived[4]{};
    EXPECT_EQ(master_.waitCyclicPool(poses, toks, 4, 0, views, arrived),
              4u);
    for (int i = 0; i < 4; ++i) {
        ASSERT_TRUE(arrived[i]) << "pos " << static_cast<int>(poses[i]);
        ASSERT_NE(views[i].payload, nullptr);
        EXPECT_EQ(views[i].payload[0], 0x40 + i);
    }
}

/// Re-arming a position (sending on it) disturbs no other mailbox — the
/// pool only invalidates the position currently being sent.
TEST_F(MasterCyclicTest, ReArmDisturbsNoOtherMailbox) {
    uint8_t frame[128];
    const uint8_t p3[1] = {0x33};
    const uint8_t p7[1] = {0x77};
    const uint64_t tok3 = master_.cyclicSlotToken(3);
    const uint64_t tok7 = master_.cyclicSlotToken(7);

    // Consume a pos-3 deposit (its seq token advances past tok3).
    size_t n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(3),
                              0, 0, p3, 1, 1);
    master_.handleRxFrame(frame, n);
    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(3, tok3, 0, view));
    const uint64_t tok3_post = master_.cyclicSlotToken(3);

    // Re-arm position 3 — position 7's seq token must not move.
    ASSERT_TRUE(master_.sendCyclicDatagram(Command::LRW, 3, 0, 0,
                                           p3, 1, true));
    EXPECT_EQ(master_.cyclicSlotToken(3), tok3_post);
    EXPECT_EQ(master_.cyclicSlotToken(7), tok7);

    // A deposit on position 7 is still delivered independently.
    n = buildEcatFrame(frame, 0x0C, cyclicPoolWireIdx(7), 0, 0, p7, 1, 1);
    master_.handleRxFrame(frame, n);
    const uint8_t poses[2] = {3, 7};
    const uint64_t toks[2] = {tok3_post, tok7};
    CyclicSlotView views[2]{};
    bool arrived[2]{};
    EXPECT_EQ(master_.waitCyclicPool(poses, toks, 2, 0, views, arrived),
              1u);
    EXPECT_FALSE(arrived[0]);     // pos-3 deposit already consumed
    ASSERT_TRUE(arrived[1]);
    ASSERT_NE(views[1].payload, nullptr);
    EXPECT_EQ(views[1].payload[0], 0x77);
}

// ============================================================================
// drainWire / drainWireBatch — batched recvmmsg backlog dequeue
//
// AF_UNIX SOCK_DGRAM socketpairs give a real fd whose datagrams
// recvmmsg dequeues one message boundary at a time — the same seam the
// kernel-BPF tests use, no privileges required.  Each test owns a local
// Master so iface_.receive/native_handle are set before start().
// ============================================================================

#ifdef __linux__
namespace {

struct DrainMaster {
    int fds[2] = {-1, -1};
    Master master;
    NetworkInterface iface{};
    uint8_t mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};

    void open() { ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, fds), 0); }
    void start() { master.start(iface, mac); }

    /// Queue @p count deposit frames (one per pool position, starting at
    /// @p first_pos) on the socketpair's write end.
    void inject(int first_pos, int count) {
        for (int i = 0; i < count; ++i) {
            uint8_t frame[128];
            const uint8_t pay[2] = {static_cast<uint8_t>(first_pos + i),
                                    0x5A};
            const size_t n = buildEcatFrame(
                frame, 0x0C, cyclicPoolWireIdx(first_pos + i),
                0, 0, pay, 2, 1);
            ASSERT_EQ(::send(fds[0], frame, n, 0),
                      static_cast<ssize_t>(n));
        }
    }

    /// Verify every position in [first_pos, first_pos+count) received
    /// its deposit — proves each drained frame ran handleRxFrame().
    void expectDeposited(int first_pos, int count) {
        for (int i = 0; i < count; ++i) {
            CyclicSlotView view{};
            ASSERT_TRUE(master.waitCyclicSlotView(
                            first_pos + i, /*token=*/0, 0, view))
                << "pos " << first_pos + i;
            ASSERT_NE(view.payload, nullptr);
            EXPECT_EQ(view.payload[0], first_pos + i);
        }
    }

    /// A scripted receive path: frames served one per call, then empty.
    void scriptReceive(std::initializer_list<int> positions) {
        auto scripted = std::make_shared<
            std::deque<std::vector<uint8_t>>>();
        for (int pos : positions) {
            std::vector<uint8_t> f(128);
            const uint8_t pay[2] = {static_cast<uint8_t>(pos), 0x5A};
            const size_t n = buildEcatFrame(
                f.data(), 0x0C, cyclicPoolWireIdx(pos), 0, 0, pay, 2, 1);
            f.resize(n);
            scripted->push_back(std::move(f));
        }
        iface.receive = [scripted](uint8_t* b, size_t m, size_t* n) {
            if (scripted->empty()) return false;
            *n = std::min(m, scripted->front().size());
            std::memcpy(b, scripted->front().data(), *n);
            scripted->pop_front();
            return true;
        };
    }

    ~DrainMaster() {
        master.stop();
        for (int fd : fds) if (fd >= 0) ::close(fd);
    }
};

} // namespace

/// recvmmsg fast path: a queued backlog is dequeued batched and every
/// frame is parsed into its own pool mailbox.
TEST_F(MasterCyclicTest, DrainWireBatchDrainsBacklog) {
    DrainMaster d;
    d.open();
    d.iface.native_handle =
        reinterpret_cast<void*>(static_cast<intptr_t>(d.fds[1]));
    d.iface.receive =
        [](uint8_t*, size_t, size_t*) { return false; };   // unused fast path
    d.start();

    d.inject(0, 5);
    EXPECT_EQ(d.master.drainWire(64), 5);
    d.expectDeposited(0, 5);
}

/// max_frames caps the drain — the remainder stays queued for the next
/// call (each still lands in its own mailbox).
TEST_F(MasterCyclicTest, DrainWireBatchRespectsMaxFrames) {
    DrainMaster d;
    d.open();
    d.iface.native_handle =
        reinterpret_cast<void*>(static_cast<intptr_t>(d.fds[1]));
    d.iface.receive =
        [](uint8_t*, size_t, size_t*) { return false; };
    d.start();

    d.inject(0, 10);
    EXPECT_EQ(d.master.drainWire(4), 4);
    d.expectDeposited(0, 4);
    EXPECT_EQ(d.master.drainWire(64), 6);   // rest of the backlog
    d.expectDeposited(4, 6);
}

/// A backlog larger than one kDrainBatch recvmmsg() call drains over
/// several syscalls until the queue reports empty.
TEST_F(MasterCyclicTest, DrainWireBatchSpansMultipleSyscalls) {
    DrainMaster d;
    d.open();
    d.iface.native_handle =
        reinterpret_cast<void*>(static_cast<intptr_t>(d.fds[1]));
    d.iface.receive =
        [](uint8_t*, size_t, size_t*) { return false; };
    d.start();

    d.inject(0, 40);   // > kDrainBatch (32) → at least two recvmmsg calls
    EXPECT_EQ(d.master.drainWire(64), 40);
    d.expectDeposited(0, 40);
}

/// An empty queue dequeues nothing and returns 0 (EAGAIN path).
TEST_F(MasterCyclicTest, DrainWireBatchEmptyQueue) {
    DrainMaster d;
    d.open();
    d.iface.native_handle =
        reinterpret_cast<void*>(static_cast<intptr_t>(d.fds[1]));
    d.iface.receive =
        [](uint8_t*, size_t, size_t*) { return false; };
    d.start();

    EXPECT_EQ(d.master.drainWire(64), 0);
}

/// Without a receive hook drainWire is a no-op even when a socket fd is
/// present — the guard precedes the batch path.
TEST_F(MasterCyclicTest, DrainWireNoReceiveReturnsZero) {
    DrainMaster d;
    d.open();
    d.iface.native_handle =
        reinterpret_cast<void*>(static_cast<intptr_t>(d.fds[1]));
    // no iface.receive
    d.start();

    d.inject(0, 3);
    EXPECT_EQ(d.master.drainWire(64), 0);
}

/// A native handle that is not a usable socket fails recvmmsg and falls
/// back to the per-frame receive path — no frames lost either way.
TEST_F(MasterCyclicTest, DrainWireUnusableFdFallsBackToReceive) {
    DrainMaster d;
    d.open();
    ::close(d.fds[0]);
    d.fds[0] = -1;
    d.iface.native_handle =
        reinterpret_cast<void*>(static_cast<intptr_t>(d.fds[1]));
    ::close(d.fds[1]);                     // now a stale (bad) fd
    d.fds[1] = -1;
    d.scriptReceive({0, 1, 2});
    d.start();

    EXPECT_EQ(d.master.drainWire(64), 3);
    d.expectDeposited(0, 3);
}

/// No native handle at all → the per-frame receive path drains.
TEST_F(MasterCyclicTest, DrainWireNoNativeHandleUsesReceive) {
    DrainMaster d;
    d.open();
    ::close(d.fds[0]); d.fds[0] = -1;
    ::close(d.fds[1]); d.fds[1] = -1;      // socketpair unused
    d.scriptReceive({0, 1});
    d.start();

    EXPECT_EQ(d.master.drainWire(64), 2);
    d.expectDeposited(0, 2);
}
#endif // __linux__

// ============================================================================
// Convenience API: lowLatency() preset, CyclicLoopGuard RAII, dc_config
// auto-init, and start-time validation of silent misconfigurations.
// ============================================================================

TEST_F(MasterCyclicTest, LowLatencyPreset) {
    const auto cfg = Master::CyclicLoopConfig::lowLatency(500);
    EXPECT_EQ(cfg.cycle_period_us, 500u);
    EXPECT_EQ(cfg.exchange_placement, Master::ExchangePlacement::Split);
    EXPECT_TRUE(cfg.cpu_isolation.enabled);
    EXPECT_TRUE(cfg.cpu_isolation.steer_irqs);  // automatic best-effort default
    EXPECT_FALSE(cfg.cpu_isolation.isolate_siblings);  // hyperthread core reservation is opt-in
    EXPECT_EQ(cfg.wire_mode, CyclicWireMode::Auto);
    EXPECT_FALSE(cfg.dc_config.has_value());
    // Default arg is 1 kHz.
    EXPECT_EQ(Master::CyclicLoopConfig::lowLatency().cycle_period_us, 1000u);
}

TEST_F(MasterCyclicTest, ScopedGuardStopsLoopOnScopeExit) {
    {
        auto guard = master_.startCyclicLoopScoped(
            Master::CyclicLoopConfig::lowLatency(500));
        ASSERT_TRUE(static_cast<bool>(guard));
        EXPECT_TRUE(master_.isCyclicLoopRunning());
    }   // destructor stops the loop
    EXPECT_FALSE(master_.isCyclicLoopRunning());
}

TEST_F(MasterCyclicTest, ScopedGuardMoveTransfersOwnership) {
    Master::CyclicLoopGuard guard;
    {
        auto inner = master_.startCyclicLoopScoped(
            Master::CyclicLoopConfig::lowLatency(500));
        ASSERT_TRUE(static_cast<bool>(inner));
        guard = std::move(inner);              // move-assign
        EXPECT_FALSE(static_cast<bool>(inner));
        EXPECT_TRUE(static_cast<bool>(guard));
    }
    EXPECT_TRUE(master_.isCyclicLoopRunning());  // still owned by `guard`

    Master::CyclicLoopGuard moved(std::move(guard));  // move-construct
    EXPECT_FALSE(static_cast<bool>(guard));
    EXPECT_TRUE(master_.isCyclicLoopRunning());

    moved.stop();                              // explicit stop
    EXPECT_FALSE(master_.isCyclicLoopRunning());
    moved.stop();                              // idempotent
    EXPECT_FALSE(static_cast<bool>(moved));
}

TEST_F(MasterCyclicTest, EmptyGuardIsSafe) {
    Master::CyclicLoopGuard g;
    EXPECT_FALSE(static_cast<bool>(g));
    g.stop();   // must not crash
}

TEST_F(MasterCyclicTest, DcConfigAutoInitializesAndSyncs) {
    // Fake one DC-capable slave: readRegister(DCSysTime) returns non-zero,
    // every other register access succeeds instantly (no wire waits).
    master_.setAprdTestCallback(
        [](uint16_t, uint16_t ado, void* out, uint16_t len, unsigned int) {
            if (out && len) std::memset(out, 0, len);
            if (ado == 0x0910 && out && len >= 1) {   // DCSysTime
                static_cast<uint8_t*>(out)[0] = 0x42;  // non-zero → capable
            }
            return true;
        });
    master_.setApwrTestCallback(
        [](uint16_t, uint16_t, const void*, uint16_t, unsigned int) {
            return true;
        });
    MasterCyclicTestAccess::setDiscoveredSlaveCount(master_, 1);

    // Count DC sync frames on the wire: BWR (cmd 0x08) to DCSysTime 0x0910.
    std::atomic<int> sync_frames{0};
    send_hook_ = [&sync_frames](const uint8_t* f, size_t n) {
        if (n >= 26 && f[16] == 0x08 && f[20] == 0x10 && f[21] == 0x09) {
            ++sync_frames;
        }
        return true;
    };

    auto cfg = Master::CyclicLoopConfig::lowLatency(500);
    cfg.sync_interval_cycles = 1;                  // sync every cycle
    cfg.dc_config = DC::DCConfig::defaults();      // implies DC sync

    auto guard = master_.startCyclicLoopScoped(cfg);
    ASSERT_TRUE(static_cast<bool>(guard));

    // dc_config initialized DC itself — no manual init call was made.
    EXPECT_TRUE(master_.dc().isInitialized());

    // The executive's dedicated DC task emits sync frames autonomously.
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(3);
    while (sync_frames.load() == 0 &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    EXPECT_GT(sync_frames.load(), 0);
}

TEST_F(MasterCyclicTest, DcConfigWithNoSlavesDegradesGracefully) {
    // dc_config set but nothing discovered: init is skipped, a warning is
    // logged, and the loop still starts — the DC task idles quietly.
    auto cfg = Master::CyclicLoopConfig::lowLatency(500);
    cfg.dc_config = DC::DCConfig::defaults();
    auto guard = master_.startCyclicLoopScoped(cfg);
    ASSERT_TRUE(static_cast<bool>(guard));
    EXPECT_TRUE(master_.isCyclicLoopRunning());
    EXPECT_FALSE(master_.dc().isInitialized());
}

TEST_F(MasterCyclicTest, StartCyclicLoopStopsLegacyDcLoop) {
    // Bring up the legacy DC realtime loop on a fake DC-capable slave,
    // then start the cyclic loop — the legacy loop (a second PDO stream)
    // must be stopped while the DC instance stays initialized for the
    // executive's own sync task.
    master_.setAprdTestCallback(
        [](uint16_t, uint16_t ado, void* out, uint16_t len, unsigned int) {
            if (out && len) std::memset(out, 0, len);
            if (ado == 0x0910 && out && len >= 1) {
                static_cast<uint8_t*>(out)[0] = 0x42;
            }
            return true;
        });
    master_.setApwrTestCallback(
        [](uint16_t, uint16_t, const void*, uint16_t, unsigned int) {
            return true;
        });
    MasterCyclicTestAccess::setDiscoveredSlaveCount(master_, 1);

    ASSERT_TRUE(master_.dc().init(DC::DCConfig::defaults(), 1));
    ASSERT_TRUE(master_.dc().start());
    ASSERT_EQ(master_.dc().getState(), DC::DCState::Running);

    ASSERT_TRUE(master_.startCyclicLoop(
        Master::CyclicLoopConfig::lowLatency(500)));

    // Legacy loop stopped; DC instance retained for the cyclic DC task.
    EXPECT_NE(master_.dc().getState(), DC::DCState::Running);
    EXPECT_TRUE(master_.dc().isInitialized());
    master_.stopCyclicLoop();
}

TEST_F(MasterCyclicTest, ValidationWarningsDoNotBlockStart) {
    // Loud warnings, graceful start: motion_in_loop with no callback and
    // SplitLate + motion are flagged but must not fail startup.
    Master::CyclicLoopConfig cfg{};
    cfg.cycle_period_us = 500;
    cfg.motion_in_loop = true;                   // no callback registered
    cfg.exchange_placement = Master::ExchangePlacement::SplitLate;
    ASSERT_TRUE(master_.startCyclicLoop(cfg));
    EXPECT_TRUE(master_.isCyclicLoopRunning());
    master_.stopCyclicLoop();
}

TEST_F(MasterCyclicTest, CyclicHealthReportCoversLoopAndLam) {
    // No loop, no PDO manager → zeroed report, early-return paths.
    auto h0 = master_.cyclicHealth();
    EXPECT_EQ(h0.cycles, 0u);

    Master::CyclicLoopConfig cfg{};
    cfg.cycle_period_us = 2000;
    ASSERT_TRUE(master_.startCyclicLoop(cfg));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto h1 = master_.cyclicHealth();
    EXPECT_GE(h1.cycles, 1u);
    master_.stopCyclicLoop();

    // pdoForSlave() forces the PDO manager (and its
    // LogicalAddressManager) into existence so the LAM-stats block of
    // cyclicHealth() runs too.
    (void)master_.pdoForSlave(0);
    (void)master_.cyclicHealth();
}

// ============================================================================
// CyclicDatapath_wait — wait-path internals: bounds, fallbacks, rxPoll,
// spin arm, cancel drain
// ============================================================================

TEST_F(MasterCyclicTest, WaitCyclicPoolArgAndBoundsRejects) {
    uint8_t pos[4] = {0, 1, 2, 3};
    uint64_t tok[4] = {0, 0, 0, 0};
    CyclicSlotView views[4]{};
    bool arrived[4] = {false};

    // Null / zero-count rejections.
    EXPECT_EQ(master_.waitCyclicPool(nullptr, tok, 4, 0, views, arrived), 0);
    EXPECT_EQ(master_.waitCyclicPool(pos, nullptr, 4, 0, views, arrived), 0);
    EXPECT_EQ(master_.waitCyclicPool(pos, tok, 4, 0, nullptr, arrived), 0);
    EXPECT_EQ(master_.waitCyclicPool(pos, tok, 4, 0, views, nullptr), 0);
    EXPECT_EQ(master_.waitCyclicPool(pos, tok, 0, 0, views, arrived), 0);

    // count beyond the pool bound, and a position beyond the DC slot.
    uint8_t pos_big[kCyclicDcPoolPos + 2]{};
    uint64_t tok_big[kCyclicDcPoolPos + 2]{};
    CyclicSlotView vbig[kCyclicDcPoolPos + 2]{};
    bool abig[kCyclicDcPoolPos + 2]{};
    EXPECT_EQ(master_.waitCyclicPool(pos_big, tok_big,
                                     kCyclicDcPoolPos + 2, 0, vbig, abig), 0);
    pos[0] = kCyclicDcPoolPos + 1;   // > kCyclicDcPoolPos → reject
    EXPECT_EQ(master_.waitCyclicPool(pos, tok, 4, 0, views, arrived), 0);
}

TEST_F(MasterCyclicTest, SlotWaitFallbackYieldArm) {
    MasterCyclicTestAccess::setSlotWaitFallback(
        master_, Master::CyclicLoopConfig::SlotWaitFallback::Yield);
    CyclicSlotView view{};
    // The wait blocks while slot seq == token (no NEW deposit).  Passing
    // the slot's current seq therefore waits the full budget — a token
    // the seq never equals (e.g. 12345) is "already changed" and returns
    // immediately instead.
    EXPECT_FALSE(master_.waitCyclicSlotView(0, master_.cyclicSlotToken(0),
                                            /*timeout_ns=*/5'000'000, view));
}

TEST_F(MasterCyclicTest, WaitDispatchViaChannelRxPoll) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    // Queue one pool reply for the wait loop's rxPoll to dispatch.
    StubChannel::RxFrame rf{};
    const uint8_t pay[4] = {0xAA, 0xBB, 0xCC, 0xDD};
    rf.len = buildEcatFrame(rf.data.data(), 0x0C, cyclicPoolWireIdx(2),
                            0x1111, 0x2222, pay, 4, 3);
    rf.cookie = 5;
    stubp->rxq.push_back(rf);

    CyclicSlotView view{};
    ASSERT_TRUE(master_.waitCyclicSlotView(2, /*token=*/0,
                                           /*timeout_ns=*/50'000'000, view));
    EXPECT_EQ(view.datalen, 4u);
    EXPECT_EQ(view.adp, 0x1111u);
    EXPECT_GT(stubp->rx_poll_calls, 0);
}

TEST_F(MasterCyclicTest, WaitPoolSpinThenRxPollServes) {
    auto stub = std::make_unique<StubChannel>();
    StubChannel* stubp = stub.get();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));
    MasterCyclicTestAccess::setSlotSpinNs(master_, 100'000);

    StubChannel::RxFrame rf{};
    const uint8_t pay[2] = {0x5A, 0xA5};
    rf.len = buildEcatFrame(rf.data.data(), 0x0C, cyclicPoolWireIdx(0),
                            0x3333, 0x4444, pay, 2, 1);
    stubp->rxq.push_back(rf);

    uint8_t pos[1] = {0};
    // Token = the slot's CURRENT sequence — the wait only completes once
    // the rxPoll-dispatched frame bumps it.
    uint64_t tok[1] = {master_.cyclicSlotToken(0)};
    CyclicSlotView views[1]{};
    bool arrived[1] = {false};
    const uint8_t got = master_.waitCyclicPool(
        pos, tok, 1, 50'000'000, views, arrived);
    EXPECT_EQ(got, 1u);
    EXPECT_TRUE(arrived[0]);
    EXPECT_EQ(views[0].datalen, 2u);
}

TEST_F(MasterCyclicTest, WaitPoolCancelDrainsChannel) {
    auto stub = std::make_unique<StubChannel>();
    MasterCyclicTestAccess::setChannel(master_, std::move(stub));

    master_.requestCancel();
    uint8_t pos[1] = {0};
    uint64_t tok[1] = {master_.cyclicSlotToken(0)};
    CyclicSlotView views[1]{};
    bool arrived[1] = {false};
    const uint8_t got = master_.waitCyclicPool(
        pos, tok, 1, 50'000'000, views, arrived);
    EXPECT_EQ(got, 0u);
    EXPECT_FALSE(arrived[0]);
    master_.clearCancel();
}

// ============================================================================
// RingChannelV3MemoryTest — TPACKET_V3 block-mode prototype (Q17).
// Synthetic ring = tpacket_block_desc array; each block chains tpacket3_hdr
// frames via tp_next_offset.  Cookies are (block << 16 | pkt).
// ============================================================================

class RingChannelV3MemoryTest : public ::testing::Test {
protected:
    static constexpr uint32_t kBlocks     = 4;
    static constexpr uint32_t kBlockSize  = 4096;

    int sv_[2] = {-1, -1};
    std::unique_ptr<uint8_t[]> rx_mem_;
    std::unique_ptr<ICyclicChannel> ch_;

    /// Write `count` frames into block `b`, chained via tp_next_offset,
    /// each carrying `frame` (same payload for all — the test varies the
    /// cookie/stamp, not the bytes).  Marks the block TP_STATUS_USER last.
    void emitBlock(uint32_t b, const uint8_t* frame, uint16_t len,
                   uint32_t count, uint32_t sec = 1, uint32_t nsec = 7) {
        auto* bd = reinterpret_cast<tpacket_block_desc*>(
            rx_mem_.get() + b * kBlockSize);
        uint8_t* base = reinterpret_cast<uint8_t*>(bd);
        const uint32_t stride =
            TPACKET_ALIGN(TPACKET3_HDRLEN + len);
        uint32_t off = TPACKET_ALIGN(sizeof(tpacket_block_desc));
        tpacket3_hdr* prev = nullptr;
        for (uint32_t i = 0; i < count; ++i, off += stride) {
            auto* h = reinterpret_cast<tpacket3_hdr*>(base + off);
            std::memset(h, 0, sizeof(*h));
            h->tp_next_offset = 0;
            h->tp_sec    = sec;
            h->tp_nsec   = nsec + i;
            h->tp_snaplen = len;
            h->tp_len    = len;
            h->tp_mac    = TPACKET3_HDRLEN;
            std::memcpy(reinterpret_cast<uint8_t*>(h) + TPACKET3_HDRLEN,
                        frame, len);
            if (prev) prev->tp_next_offset = stride;
            prev = h;
        }
        bd->version = TPACKET_V3;
        bd->hdr.bh1.num_pkts            = count;
        bd->hdr.bh1.offset_to_first_pkt =
            TPACKET_ALIGN(sizeof(tpacket_block_desc));
        bd->hdr.bh1.blk_len             = kBlockSize;
        __sync_synchronize();
        __atomic_store_n(&bd->hdr.bh1.block_status, TP_STATUS_USER,
                         __ATOMIC_RELEASE);
    }

    tpacket_block_desc* block(uint32_t b) {
        return reinterpret_cast<tpacket_block_desc*>(
            rx_mem_.get() + b * kBlockSize);
    }

    void SetUp() override {
        ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv_), 0);
        rx_mem_ = std::make_unique<uint8_t[]>(kBlockSize * kBlocks);
        std::memset(rx_mem_.get(), 0, kBlockSize * kBlocks);
        ch_ = createCyclicRingChannelV3ForMemory(
            sv_[0], 1, rx_mem_.get(), kBlockSize, kBlocks);
        ASSERT_TRUE(ch_);
    }
    void TearDown() override {
        ch_.reset();
        ::close(sv_[0]); ::close(sv_[1]);
    }
};

TEST_F(RingChannelV3MemoryTest, EmitsAllFramesInBlock) {
    const uint8_t payload[60] = {0xAB};
    emitBlock(0, payload, sizeof(payload), 3);

    CyclicFrameView v[4];
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_EQ(v[i].frame_len, sizeof(payload));
        EXPECT_EQ(v[i].frame[0], 0xAB);
        EXPECT_EQ(v[i].stamp_ns, 1'000'000'000ull + 7u + i);
        EXPECT_EQ(v[i].cookie >> 16, 0u);
        EXPECT_EQ(v[i].cookie & 0xFFFF, static_cast<uint32_t>(i));
    }
    // Fully emitted → consumed; next poll frees the block.
    EXPECT_EQ(ch_->rxPoll(v, 4, 0), 0);
    EXPECT_EQ(block(0)->hdr.bh1.block_status & TP_STATUS_USER, 0u);
}

TEST_F(RingChannelV3MemoryTest, HeldFramePinsWholeBlock) {
    const uint8_t payload[60] = {0xCD};
    emitBlock(1, payload, sizeof(payload), 2);

    CyclicFrameView v[4];
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 2);
    ch_->rxHold(v[0].cookie);
    // Even with both frames emitted the block stays USER while held.
    EXPECT_EQ(ch_->rxPoll(v, 4, 0), 0);
    EXPECT_EQ(block(1)->hdr.bh1.block_status & TP_STATUS_USER,
              static_cast<uint32_t>(TP_STATUS_USER));
    ch_->rxRelease(v[0].cookie);
    EXPECT_EQ(block(1)->hdr.bh1.block_status & TP_STATUS_USER, 0u);
}

TEST_F(RingChannelV3MemoryTest, MaxViewsCutResumesRemainingFrames) {
    const uint8_t payload[60] = {0xEF};
    emitBlock(2, payload, sizeof(payload), 3);

    CyclicFrameView v[2];
    ASSERT_EQ(ch_->rxPoll(v, 2, 0), 2);      // cut at max_views
    EXPECT_EQ(v[1].cookie & 0xFFFF, 1u);
    // Block still USER, not consumed — the third frame resumes here.
    ASSERT_EQ(ch_->rxPoll(v, 2, 0), 1);
    EXPECT_EQ(v[0].cookie, (2u << 16) | 2u);
    EXPECT_EQ(ch_->rxPoll(v, 2, 0), 0);      // now drained → retired
}

TEST_F(RingChannelV3MemoryTest, SweepCoversMultipleBlocks) {
    const uint8_t payload[60] = {0x11};
    emitBlock(0, payload, sizeof(payload), 1);
    emitBlock(3, payload, sizeof(payload), 2);

    CyclicFrameView v[8];
    ASSERT_EQ(ch_->rxPoll(v, 8, 0), 3);
    EXPECT_EQ(v[0].cookie >> 16, 0u);
    EXPECT_EQ(v[1].cookie >> 16, 3u);
    EXPECT_EQ(v[2].cookie >> 16, 3u);
    EXPECT_EQ(v[2].cookie & 0xFFFF, 1u);
}

TEST_F(RingChannelV3MemoryTest, KernelBlocksSkipped) {
    CyclicFrameView v[4];
    EXPECT_EQ(ch_->rxPoll(v, 4, 0), 0);      // all TP_STATUS_KERNEL
    const uint8_t payload[60] = {0x22};
    emitBlock(1, payload, sizeof(payload), 1);
    ASSERT_EQ(ch_->rxPoll(v, 4, 0), 1);
    EXPECT_EQ(v[0].cookie >> 16, 1u);
}

class LivePacketTest : public ::testing::Test {
protected:
    unsigned ifindex_ = 0;
    void SetUp() override {
        if (!haveCapNetRaw())
            GTEST_SKIP() << "CAP_NET_RAW unavailable — skipping live test";
        ifindex_ = if_nametoindex("lo");
        ASSERT_NE(ifindex_, 0u);
    }
    int makePacketSock(unsigned ifindex, bool cyclic_filter,
                       uint16_t proto = 0x88A4) {
        int s = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
        if (s < 0) return -1;
        const bool ok = cyclic_filter
            ? cyclicChannelAttachCyclicFilter(s)
            : cyclicChannelAttachAsyncFilter(s);
        if (!ok) { close(s); return -1; }
        int one = 1;
        setsockopt(s, SOL_PACKET, PACKET_IGNORE_OUTGOING, &one, sizeof(one));
        sockaddr_ll ll{};
        ll.sll_family   = AF_PACKET;
        ll.sll_ifindex  = (int)ifindex;
        ll.sll_protocol = htons(proto);
        if (bind(s, (sockaddr*)&ll, sizeof(ll)) != 0) { close(s); return -1; }
        return s;
    }
};

TEST_F(LivePacketTest, KernelDemuxOnLoopback) {
    // Two sockets on lo with opposite filters: an EtherCAT frame with a
    // cyclic idx must appear ONLY on the cyclic socket.  The async socket
    // is bound to ETH_P_ALL like a real async socket so non-ECAT traffic
    // also reaches it.
    int cyc = makePacketSock(ifindex_, true, 0x88A4);
    int asy = makePacketSock(ifindex_, false, ETH_P_ALL);
    ASSERT_GE(cyc, 0); ASSERT_GE(asy, 0);

    int tx = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    ASSERT_GE(tx, 0);

    auto sendFrame = [&](uint8_t idx, uint16_t et = 0x88A4) {
        uint8_t f[60] = {};
        std::memset(f, 0xFF, 6);             // dst broadcast
        f[12] = et >> 8; f[13] = et & 0xFF;
        f[14] = 0x20;                         // ecat len low (arbitrary)
        f[16] = 0x0C; f[17] = idx;
        sockaddr_ll ll{};
        ll.sll_family  = AF_PACKET;
        ll.sll_ifindex = (int)ifindex_;
        ll.sll_halen   = 6;
        std::memset(ll.sll_addr, 0xFF, 6);
        ASSERT_EQ(sendto(tx, f, sizeof(f), 0, (sockaddr*)&ll, sizeof(ll)),
                  (ssize_t)sizeof(f));
    };
    // Loopback carries ambient traffic (ND/ARP/other suite frames) on an
    // ETH_P_ALL socket, so "did we receive anything" is not a valid demux
    // check — inspect the received frame's idx + ethertype instead.  Returns
    // the number of received frames whose datagram idx equals `want_idx` and
    // whose ethertype is EtherCAT (or `any` when want_idx<0).
    auto countIdx = [&](int fd, int want_idx, int window_ms) {
        int n = 0;
        uint8_t b[2048];
        const auto end = std::chrono::steady_clock::now() +
                         std::chrono::milliseconds(window_ms);
        while (std::chrono::steady_clock::now() < end) {
            pollfd p{fd, POLLIN, 0};
            if (poll(&p, 1, 20) <= 0) continue;
            ssize_t len = recv(fd, b, sizeof(b), 0);
            if (len <= 18) continue;
            if (want_idx < 0) { ++n; continue; }
            if (b[12] == 0x88 && b[13] == 0xA4 && b[17] == want_idx) ++n;
        }
        return n;
    };
    // A received frame is a cyclic ECAT datagram iff ethertype 0x88A4 and
    // idx in the fastpath band (0x9C..0xFF minus 0xFE).
    auto countCyclic = [&](int fd, int window_ms) {
        int n = 0;
        uint8_t b[2048];
        const auto end = std::chrono::steady_clock::now() +
                         std::chrono::milliseconds(window_ms);
        while (std::chrono::steady_clock::now() < end) {
            pollfd p{fd, POLLIN, 0};
            if (poll(&p, 1, 20) <= 0) continue;
            ssize_t len = recv(fd, b, sizeof(b), 0);
            if (len > 18 && b[12] == 0x88 && b[13] == 0xA4 &&
                isFastPathIdx(b[17])) ++n;
        }
        return n;
    };
    // Drain ambient traffic so stale frames don't skew the assertions.
    countIdx(cyc, -1, 120); countIdx(asy, -1, 120);

    sendFrame(cyclicPoolWireIdx(0));            // pool bottom → cyclic socket only
    EXPECT_EQ(countIdx(cyc, cyclicPoolWireIdx(0), 300), 1);
    EXPECT_EQ(countCyclic(asy, 300), 0);

    sendFrame(0x42);                          // async idx → async socket only
    EXPECT_EQ(countIdx(cyc, 0x42, 300), 0);
    EXPECT_EQ(countIdx(asy, 0x42, 300), 1);

    sendFrame(kDcTimeIdx);                    // top of band → cyclic socket
    EXPECT_EQ(countIdx(cyc, kDcTimeIdx, 300), 1);
    EXPECT_EQ(countCyclic(asy, 300), 0);

    sendFrame(0xFE);        // fire-and-forget — in-band but → async parser
    EXPECT_EQ(countCyclic(cyc, 300), 0);
    EXPECT_EQ(countIdx(asy, 0xFE, 300), 1);

    sendFrame(cyclicPoolWireIdx(0), 0x0800);                  // cyclic idx but non-ECAT type
    EXPECT_EQ(countCyclic(cyc, 300), 0);
    EXPECT_EQ(countIdx(asy, -1, 300) >= 1, true);  // async sees non-ECAT frame

    close(tx); close(cyc); close(asy);
}

TEST_F(LivePacketTest, RingChannelRxAndTx) {
    int s = socket(AF_PACKET, SOCK_RAW, htons(0x88A4));
    ASSERT_GE(s, 0);
    int one = 1;
    setsockopt(s, SOL_PACKET, PACKET_IGNORE_OUTGOING, &one, sizeof(one));
    sockaddr_ll ll{};
    ll.sll_family   = AF_PACKET;
    ll.sll_ifindex  = (int)ifindex_;
    ll.sll_protocol = htons(0x88A4);
    ASSERT_EQ(bind(s, (sockaddr*)&ll, sizeof(ll)), 0);

    auto ch = createCyclicRingChannelForFd(s, (int)ifindex_, 16, 8);
    ASSERT_NE(ch, nullptr);
    EXPECT_TRUE(ch->zeroCopy());
    EXPECT_STREQ(ch->backendName(), "ring");

    // TX: compose + commit a cyclic frame in a ring slot — lo loops it
    // back and the RX ring should surface it.
    uint8_t* f = ch->txAcquire();
    ASSERT_NE(f, nullptr);
    EXPECT_GT(ch->txCapacity(), 60u);
    std::memset(f, 0, 60);
    std::memset(f, 0xFF, 6);
    f[12] = 0x88; f[13] = 0xA4; f[16] = 0x0C; f[17] = cyclicPoolWireIdx(0);
    ASSERT_TRUE(ch->txCommitFrame(60));

    CyclicFrameView v[4];
    int n = ch->rxPoll(v, 4, 500'000'000);
    ASSERT_GE(n, 1);
    bool saw = false;
    for (int i = 0; i < n; ++i)
        if (v[i].frame_len >= 18 && v[i].frame[17] == cyclicPoolWireIdx(0)) saw = true;
    EXPECT_TRUE(saw);
    ch->rxRelease(v[0].cookie);
}

TEST_F(LivePacketTest, FactoryAutoOnLoopback) {
    CyclicChannelConfig cfg;
    cfg.ifindex   = (int)ifindex_;
    cfg.wire_mode = CyclicWireMode::Auto;
    auto ch = createCyclicChannel(cfg);
    ASSERT_NE(ch, nullptr);
    uint8_t* f = ch->txAcquire();
    EXPECT_NE(f, nullptr);
}

// Runs unprivileged — ifindex is validated before any socket is created.
TEST(CyclicChannelFactory, InvalidIfindexFails) {
    CyclicChannelConfig cfg;
    cfg.ifindex = 0;
    EXPECT_EQ(createCyclicChannel(cfg), nullptr);
    cfg.ifindex = -5;
    EXPECT_EQ(createCyclicChannel(cfg), nullptr);
}

// The kernel accepts SO_ATTACH_FILTER on any socket — attaching the public
// cyclic/async programs to an AF_UNIX pair exercises the real attach path
// (the same setsockopt AF_PACKET uses) without CAP_NET_RAW.
TEST(CyclicChannelFactory, AttachFiltersOnUnixFd) {
    int sv[2];
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv), 0);
    EXPECT_TRUE(cyclicChannelAttachCyclicFilter(sv[0]));
    EXPECT_TRUE(cyclicChannelAttachAsyncFilter(sv[1]));
    ::close(sv[0]);
    ::close(sv[1]);
}

TEST(CyclicChannelFactory, AttachFiltersRejectBadFd) {
    EXPECT_FALSE(cyclicChannelAttachCyclicFilter(-1));
    EXPECT_FALSE(cyclicChannelAttachAsyncFilter(-1));
}

// A valid async_fd gets its mirror filter attached regardless of privilege;
// the cyclic socket open then fails unprivileged but succeeds under runec.
TEST(CyclicChannelFactory, AsyncFdAttachThenSocketOpen) {
    int sv[2];
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv), 0);
    CyclicChannelConfig cfg;
    cfg.ifindex  = 1;              // lo exists
    cfg.async_fd = sv[0];
    auto ch = createCyclicChannel(cfg);
    if (haveCapNetRaw()) {
        EXPECT_NE(ch, nullptr);   // socket open succeeded under runec
    } else {
        EXPECT_EQ(ch, nullptr);   // unprivileged: open fails after attach
    }
    ::close(sv[0]);
    ::close(sv[1]);
}

TEST(CyclicChannelFactory, PacketRingModeResultByPrivilege) {
    CyclicChannelConfig cfg;
    cfg.ifindex   = 1;
    cfg.wire_mode = CyclicWireMode::PacketRing;
    auto ch = createCyclicChannel(cfg);
    if (haveCapNetRaw()) {
        ASSERT_NE(ch, nullptr);            // PACKET_MMAP ring succeeded
        EXPECT_TRUE(ch->zeroCopy());
    } else {
        EXPECT_EQ(ch, nullptr);
    }
}

TEST(CyclicChannelFactory, AutoModeResultByPrivilege) {
    CyclicChannelConfig cfg;
    cfg.ifindex   = 1;
    cfg.wire_mode = CyclicWireMode::Auto;
    auto ch = createCyclicChannel(cfg);
    // Under CAP_NET_RAW the ring backend is created; without it, open fails.
    if (haveCapNetRaw()) {
        ASSERT_NE(ch, nullptr);
        EXPECT_TRUE(ch->zeroCopy());
    } else {
        EXPECT_EQ(ch, nullptr);
    }
}

TEST(CyclicChannelFactory, SocketChannelForFdRejectsBadFd) {
    EXPECT_EQ(createCyclicSocketChannelForFd(-1, 1), nullptr);
}

// PACKET_RX_RING on a non-packet socket fails setsockopt — the channel
// teardown owns and closes the fd, so only the peer is closed here.
TEST(CyclicChannelFactory, RingChannelForFdFailsOnNonPacketSocket) {
    int sv[2];
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv), 0);
    EXPECT_EQ(createCyclicRingChannelForFd(sv[0], 1, 4, 2), nullptr);
    ::close(sv[1]);
}

TEST(CyclicChannelFactory, RingChannelForMemoryRejectsBadArgs) {
    int sv[2];
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv), 0);
    alignas(4096) static uint8_t ring[4096 * 8];
    EXPECT_EQ(createCyclicRingChannelForMemory(-1, 1, ring, 2048, 4,
                                               ring, 2048, 4), nullptr);
    EXPECT_EQ(createCyclicRingChannelForMemory(sv[0], 1, nullptr, 2048, 4,
                                               ring, 2048, 4), nullptr);
    EXPECT_EQ(createCyclicRingChannelForMemory(sv[0], 1, ring, 0, 4,
                                               ring, 2048, 4), nullptr);
    EXPECT_EQ(createCyclicRingChannelForMemory(sv[0], 1, ring, 2048, 0,
                                               ring, 2048, 4), nullptr);
    ::close(sv[0]);
    ::close(sv[1]);
}

TEST_F(LivePacketTest, AsyncFilterAttachViaConfig) {
    // The factory attaches the mirror filter to async_fd when provided.
    int asy = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    ASSERT_GE(asy, 0);
    CyclicChannelConfig cfg;
    cfg.ifindex  = (int)ifindex_;
    cfg.async_fd = asy;
    auto ch = createCyclicChannel(cfg);
    ASSERT_NE(ch, nullptr);
    // The async socket now carries the mirror filter: send a cyclic frame
    // and verify socket B does NOT see it.
    uint8_t* f = ch->txAcquire();
    ASSERT_NE(f, nullptr);
    std::memset(f, 0, 60);
    std::memset(f, 0xFF, 6);
    f[12] = 0x88; f[13] = 0xA4; f[16] = 0x0C; f[17] = cyclicPoolWireIdx(1);
    ASSERT_TRUE(ch->txCommitFrame(60));

    // Cyclic socket receives; async (filtered) must not.
    CyclicFrameView v[4];
    EXPECT_GE(ch->rxPoll(v, 4, 500'000'000), 1);
    uint8_t b[2048];
    pollfd p{asy, POLLIN, 0};
    if (poll(&p, 1, 300) > 0) {
        // Any frame arriving must not be the cyclic one.
        ssize_t n = recv(asy, b, sizeof(b), 0);
        if (n >= 18) EXPECT_NE(b[17], cyclicPoolWireIdx(1));
    }
    close(asy);
}

#endif // __linux__
