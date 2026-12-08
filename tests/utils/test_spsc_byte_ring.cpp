// test_spsc_byte_ring.cpp — unit tests for Tether::Utils::SPSCByteRing.

#include <gtest/gtest.h>

#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "tether/utils/SPSCByteRing.hpp"

using Tether::Utils::SPSCByteRing;

namespace {

std::vector<std::vector<uint8_t>> drainAll(auto& ring) {
    std::vector<std::vector<uint8_t>> out;
    ring.drain([&](std::span<const uint8_t> rec) {
        out.emplace_back(rec.begin(), rec.end());
    });
    return out;
}

std::vector<uint8_t> bytes(std::initializer_list<uint8_t> v) { return v; }

} // namespace

TEST(SPSCByteRingTest, StaticEmptyOnConstruction) {
    SPSCByteRing<64> ring;
    EXPECT_TRUE(ring.empty());
    EXPECT_EQ(ring.usedBytes(), 0u);
    EXPECT_EQ(ring.dropped(), 0u);
    EXPECT_EQ(ring.capacity(), 64u);
    int seen = 0;
    EXPECT_EQ(ring.drain([&](std::span<const uint8_t>) { ++seen; }), 0u);
}

TEST(SPSCByteRingTest, DynamicCapacityRoundedToMultipleOf4) {
    SPSCByteRing<0> ring(101);
    EXPECT_EQ(ring.capacity(), 100u);
    SPSCByteRing<0> tiny(7);   // below minimum: unusable
    EXPECT_EQ(tiny.capacity(), 0u);
    EXPECT_FALSE(tiny.push("abc", 3));
}

TEST(SPSCByteRingTest, PushDrainRoundtrip) {
    SPSCByteRing<128> ring;
    const std::string a = "hello";
    const std::string b = "world!";
    ASSERT_TRUE(ring.push(a.data(), a.size()));
    ASSERT_TRUE(ring.push(b.data(), b.size()));

    auto got = drainAll(ring);
    ASSERT_EQ(got.size(), 2u);
    EXPECT_EQ(std::string(got[0].begin(), got[0].end()), "hello");
    EXPECT_EQ(std::string(got[1].begin(), got[1].end()), "world!");
    EXPECT_TRUE(ring.empty());
}

TEST(SPSCByteRingTest, VariableSizesAndAlignment) {
    SPSCByteRing<256> ring;
    // Odd lengths exercise the align4 padding.
    for (size_t len = 1; len <= 17; len += 3) {
        std::vector<uint8_t> payload(len);
        for (size_t i = 0; i < len; ++i) payload[i] = static_cast<uint8_t>(len);
        ASSERT_TRUE(ring.push(payload.data(), len)) << "len=" << len;
    }
    auto got = drainAll(ring);
    ASSERT_EQ(got.size(), 6u);
    size_t expectLen = 1;
    for (const auto& rec : got) {
        EXPECT_EQ(rec.size(), expectLen);
        for (uint8_t v : rec) EXPECT_EQ(v, static_cast<uint8_t>(expectLen));
        expectLen += 3;
    }
}

TEST(SPSCByteRingTest, FullRingDropsAndCounts) {
    SPSCByteRing<32> ring;  // 32 bytes: one 24-byte record (4+align4(20)=24) fills most
    std::vector<uint8_t> big(20, 0xAA);
    ASSERT_TRUE(ring.push(big.data(), big.size()));
    // Remaining free: 8 bytes — a 4-byte payload record (4+4=8) still fits.
    std::vector<uint8_t> small(4, 0xBB);
    ASSERT_TRUE(ring.push(small.data(), small.size()));
    // Now full: next push of any size drops.
    EXPECT_FALSE(ring.push(small.data(), small.size()));
    EXPECT_EQ(ring.dropped(), 1u);

    auto got = drainAll(ring);
    ASSERT_EQ(got.size(), 2u);
    // Slots released — producing works again.
    EXPECT_TRUE(ring.push(small.data(), small.size()));
}

TEST(SPSCByteRingTest, OversizedRecordRejected) {
    SPSCByteRing<32> ring;
    std::vector<uint8_t> huge(100, 0x01);
    EXPECT_FALSE(ring.push(huge.data(), huge.size()));
    EXPECT_TRUE(ring.empty());
}

TEST(SPSCByteRingTest, ZeroLengthRejected) {
    SPSCByteRing<32> ring;
    EXPECT_FALSE(ring.push("x", 0));
    EXPECT_TRUE(ring.empty());
}

TEST(SPSCByteRingTest, WrapAroundPreservesOrder) {
    // 64-byte ring, records of 12 payload bytes -> stride 16 each.
    // After 3 records (48 bytes) the 4th needs 16 contiguous but only 16
    // remain — exactly fits.  Drain one, then force a wrap scenario.
    SPSCByteRing<64> ring;
    std::vector<uint8_t> payload(12);
    for (uint64_t seq = 0; seq < 30; ++seq) {
        // Keep the ring half full across many wraps.
        for (int i = 0; i < 2; ++i) {
            payload[0] = static_cast<uint8_t>(seq * 2 + i);
            ASSERT_TRUE(ring.push(payload.data(), payload.size()));
        }
        auto got = drainAll(ring);
        ASSERT_EQ(got.size(), 2u);
        EXPECT_EQ(got[0][0], static_cast<uint8_t>(seq * 2));
        EXPECT_EQ(got[1][0], static_cast<uint8_t>(seq * 2 + 1));
    }
}

TEST(SPSCByteRingTest, WrapPaddingIsSkipped) {
    // Construct a situation where a wrap sentinel must be written:
    // fill the ring so the head lands near the end with a non-multiple
    // gap, then push a record that only fits at offset 0.
    SPSCByteRing<64> ring;
    // stride for len=13: 4+16=20. Push two: head at 40.
    std::vector<uint8_t> a(13, 0xA0);
    ASSERT_TRUE(ring.push(a.data(), a.size()));
    ASSERT_TRUE(ring.push(a.data(), a.size()));
    // Drain both: tail at 40, free = 64.
    drainAll(ring);
    // Push len=8 (stride 4+8=12): head at 52. Push len=1 (stride 4+4=8):
    // head at 60.
    std::vector<uint8_t> b(8, 0xB0);
    std::vector<uint8_t> c(1, 0xC0);
    ASSERT_TRUE(ring.push(b.data(), b.size()));
    ASSERT_TRUE(ring.push(c.data(), c.size()));
    // Now head at 60. A len=8 record (stride 12) doesn't fit contiguously
    // (only 4 bytes left) -> sentinel in the last 4 bytes, record at 0.
    std::vector<uint8_t> d(8, 0xD0);
    ASSERT_TRUE(ring.push(d.data(), d.size()));

    auto got = drainAll(ring);
    ASSERT_EQ(got.size(), 3u);
    EXPECT_EQ(got[0], b);
    EXPECT_EQ(got[1], c);
    EXPECT_EQ(got[2], d);
    EXPECT_TRUE(ring.empty());
}

TEST(SPSCByteRingTest, ProduceInPlaceCommitsActualLength) {
    SPSCByteRing<64> ring;
    size_t actual = 0;
    ASSERT_TRUE(ring.produce(32, [](uint8_t* payload) -> size_t {
        payload[0] = 1;
        payload[1] = 2;
        payload[2] = 3;
        return 3;  // less than the 32 reserved
    }, &actual));
    EXPECT_EQ(actual, 3u);

    auto got = drainAll(ring);
    ASSERT_EQ(got.size(), 1u);
    EXPECT_EQ(got[0], bytes({1, 2, 3}));
}

TEST(SPSCByteRingTest, ProduceDroppedWhenFullDoesNotInvokeFill) {
    SPSCByteRing<16> ring;
    std::vector<uint8_t> x(8, 0x11);
    ASSERT_TRUE(ring.push(x.data(), x.size()));   // stride 12 of 16
    bool invoked = false;
    EXPECT_FALSE(ring.produce(8, [&](uint8_t*) -> size_t {
        invoked = true;
        return 8;
    }));
    EXPECT_FALSE(invoked);
    EXPECT_EQ(ring.dropped(), 1u);
}

TEST(SPSCByteRingTest, DynamicFlavourRoundtrip) {
    SPSCByteRing<0> ring(1024);
    const std::string msg = "dynamic backing store";
    ASSERT_TRUE(ring.push(msg.data(), msg.size()));
    auto got = drainAll(ring);
    ASSERT_EQ(got.size(), 1u);
    EXPECT_EQ(std::string(got[0].begin(), got[0].end()), msg);
}

TEST(SPSCByteRingTest, ResetClearsState) {
    SPSCByteRing<64> ring;
    std::vector<uint8_t> x(8, 0x77);
    ASSERT_TRUE(ring.push(x.data(), x.size()));
    ring.push(x.data(), 0);  // rejected, no drop count change
    ring.reset();
    EXPECT_TRUE(ring.empty());
    EXPECT_EQ(ring.dropped(), 0u);
    EXPECT_TRUE(ring.push(x.data(), x.size()));
    EXPECT_EQ(drainAll(ring).size(), 1u);
}

TEST(SPSCByteRingTest, ConcurrentProducerConsumer) {
    SPSCByteRing<256> ring;
    constexpr uint64_t kRecords = 20000;
    std::atomic<bool> done{false};
    std::atomic<uint64_t> sum{0};

    std::thread consumer([&] {
        uint64_t expect = 0;
        uint64_t localSum = 0;
        while (!done.load(std::memory_order_acquire) || !ring.empty()) {
            ring.drain([&](std::span<const uint8_t> rec) {
                uint64_t v = 0;
                ASSERT_GE(rec.size(), sizeof(v));
                std::memcpy(&v, rec.data(), sizeof(v));
                // FIFO order per producer: sequence must be monotone.
                EXPECT_EQ(v, expect);
                ++expect;
                localSum += v;
            });
        }
        sum.store(localSum, std::memory_order_release);
    });

    for (uint64_t i = 0; i < kRecords; ++i) {
        // Spin until the record fits — drops are expected under pressure
        // but for the order check we need every record, so retry.
        while (!ring.push(&i, sizeof(i)))
            std::this_thread::yield();
    }
    done.store(true, std::memory_order_release);
    consumer.join();

    const uint64_t want = (kRecords - 1) * kRecords / 2;
    EXPECT_EQ(sum.load(), want);
}
