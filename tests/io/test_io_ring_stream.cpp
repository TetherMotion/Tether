/**
 * @file test_io_ring_stream.cpp
 * @brief Tests for ring-buffered stream sources in the IO session:
 *        schema binding, row projection, exclusive acquire, capacity-1
 *        best-effort semantics, and NoStream entry exclusion.
 */
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <array>
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include "tether/io/Session.hpp"
#include "tether/io/RingStreamSource.hpp"
#include "tether/io/SchemaCatalog.hpp"
#include "tether/io/SchemaDigest.hpp"
#include "SLIPStream/Buffer.hpp"

using namespace tether::io;

// ---------------------------------------------------------------------------
// Mock transport (same shape as test_io_session.cpp's MockTransport)
// ---------------------------------------------------------------------------
class MockTransport : public ITransport {
public:
    bool send(const uint8_t* data, size_t len) override {
        std::lock_guard<std::mutex> lock(mutex_);
        txData_.insert(txData_.end(), data, data + len);
        return true;
    }

    size_t receive(uint8_t* buf, size_t maxLen, uint32_t timeoutMs) override {
        // Honor timeoutMs like a real transport: returning instantly on
        // empty rxData_ makes Session::run() busy-spin at 100% CPU for the
        // whole test — under parallel sanitizer ctest runs that starvation
        // is what flakes session tests into timeouts.
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(timeoutMs);
        for (;;) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!rxData_.empty()) {
                    size_t n = std::min(maxLen, rxData_.size());
                    std::memcpy(buf, rxData_.data(), n);
                    rxData_.erase(rxData_.begin(), rxData_.begin() + n);
                    return n;
                }
            }
            if (timeoutMs == 0 || !connected_.load(std::memory_order_relaxed) ||
                std::chrono::steady_clock::now() >= deadline) {
                return 0;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    void close() override { connected_.store(false, std::memory_order_relaxed); }
    bool isConnected() const override { return connected_.load(std::memory_order_relaxed); }

    void injectSlipMessage(const uint8_t* msg, size_t len) {
        size_t encLen = SLIPStream::encoded_length(msg, len);
        std::vector<uint8_t> enc(encLen);
        SLIPStream::encode_packet(msg, len, enc.data(), enc.size());
        std::lock_guard<std::mutex> lock(mutex_);
        rxData_.insert(rxData_.end(), enc.begin(), enc.end());
    }

    /// Decode and return all complete SLIP packets currently in txData_.
    /// libSLIPspeed frames are "...payload... 0xC0" (possibly preceded by a
    /// leading 0xC0); the decoder requires the END byte to be included.
    std::vector<std::vector<uint8_t>> drainTxPackets() {
        std::vector<std::vector<uint8_t>> out;
        std::lock_guard<std::mutex> lock(mutex_);
        size_t pos = 0;
        while (pos < txData_.size()) {
            size_t end = pos;
            while (end < txData_.size() && txData_[end] != 0xC0) ++end;
            if (end >= txData_.size()) break;          // incomplete packet
            const uint8_t* frame = txData_.data() + pos;
            const size_t frameLen = end + 1 - pos;     // include END
            pos = end + 1;
            size_t decLen = SLIPStream::decoded_length(frame, frameLen);
            if (decLen == SLIPStream::DECODE_ERROR || decLen == 0) continue;
            std::vector<uint8_t> dec(decLen);
            size_t wrote = SLIPStream::decode_packet(frame, frameLen,
                                                      dec.data(), dec.size());
            if (wrote != SLIPStream::DECODE_ERROR && wrote > 0) {
                dec.resize(wrote);
                out.push_back(std::move(dec));
            }
        }
        txData_.erase(txData_.begin(), txData_.begin() + static_cast<ptrdiff_t>(pos));
        return out;
    }

    std::atomic<bool> connected_{true};

private:
    mutable std::mutex mutex_;
    std::vector<uint8_t> rxData_;
    std::vector<uint8_t> txData_;
};

static void injectV6Handshake(MockTransport& transport) {
    std::array<uint8_t, 512> hello{};
    BufWriter helloWriter(hello.data(), hello.size());
    helloWriter.putU8(static_cast<uint8_t>(MessageType::ClientHello));
    encodeClientHelloV6(helloWriter, {});
    transport.injectSlipMessage(hello.data(), helloWriter.pos);

    std::array<uint8_t, 32> commit{};
    BufWriter commitWriter(commit.data(), commit.size());
    commitWriter.putU8(static_cast<uint8_t>(MessageType::SchemaCommit));
    encodeSchemaCommitV6(commitWriter, {1});
    transport.injectSlipMessage(commit.data(), commitWriter.pos);
}

// ---------------------------------------------------------------------------
// Test ring source: 3 fields (u16, u32, i8) over a small ring
// ---------------------------------------------------------------------------
struct __attribute__((packed)) TestRow {
    uint64_t ts_us;
    uint16_t field_a;   // entry id 0x1001
    uint32_t field_b;   // entry id 0x1002
    int8_t   field_c;   // entry id 0x1003
};

static constexpr uint64_t kIdA = 0x1001;
static constexpr uint64_t kIdB = 0x1002;
static constexpr uint64_t kIdC = 0x1003;

template <size_t Cap>
using TestRingSource = SpscRingStreamSource<TestRow, Cap>;

static std::unique_ptr<TestRingSource<8>> makeSource() {
    auto src = std::make_unique<TestRingSource<8>>();
    src->setSchema({kIdA, kIdB, kIdC}, {2, 4, 1});
    return src;
}

// ---------------------------------------------------------------------------
// Fixture: registry with 3 ring-backed signals + 1 plain polled signal
// ---------------------------------------------------------------------------
class RingStreamTest : public ::testing::Test {
protected:
    void SetUp() override {
        registry_.addSignal({
            kIdA, "test.a", "field a", "test", ValueType::U16,
            [](void* d) { uint16_t v = 0xAAAA; std::memcpy(d, &v, 2); }
        });
        registry_.addSignal({
            kIdB, "test.b", "field b", "test", ValueType::U32,
            [](void* d) { uint32_t v = 0xBBBBBBBB; std::memcpy(d, &v, 4); }
        });
        registry_.addSignal({
            kIdC, "test.c", "field c", "test", ValueType::I8,
            [](void* d) { int8_t v = -7; std::memcpy(d, &v, 1); }
        });
        registry_.addSignal({
            kIdOther, "test.other", "not in ring", "test", ValueType::U8,
            [](void* d) { uint8_t v = 0x55; std::memcpy(d, &v, 1); }
        });
        // SDO-style entry: readable but excluded from streams.
        ParamEntry p;
        p.id = kIdSdo; p.name = "test.sdo"; p.group = "test";
        p.valueType = ValueType::U16;
        p.readFn = [](void* d) { uint16_t v = 0x1234; std::memcpy(d, &v, 2); };
        p.extraFlags = EntryFlags::NoStream;
        registry_.addParam(std::move(p));

        src_ = makeSource();
        ringSources_.push_back(src_.get());
    }

    /// Build a ConfigureStreamReq body for the given entry ids.
    static std::vector<uint8_t> configureStreamMsg(
        const std::vector<uint64_t>& ids, uint32_t intervalMs = 1,
        uint32_t chunk = 8, uint32_t skip = 0, uint8_t trig = 0) {
        std::vector<uint8_t> msg(64 + ids.size() * 8);
        BufWriter w(msg.data(), msg.size());
        w.putU8(static_cast<uint8_t>(MessageType::ConfigureStream));
        w.putU8(trig);
        w.putU32(intervalMs);
        w.putU32(chunk);
        w.putU32(skip);
        w.putU64(0);                       // triggerEntryId
        w.putU32(static_cast<uint32_t>(ids.size()));
        for (uint64_t id : ids) w.putU64(id);
        w.putU32(0);                       // filter count
        msg.resize(w.pos);
        return msg;
    }

    static std::vector<uint8_t> startStreamMsg() {
        return { static_cast<uint8_t>(MessageType::StartStream) };
    }

    /// Real steady-clock µs timestamp for the session's pacing/timing.
    static uint64_t realNowUs() {
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count());
    }

    /// RAII: stop the session + join its thread even when a test fails.
    struct SessionRunner {
        std::thread thread;
        Session* session = nullptr;
        ~SessionRunner() {
            if (session) session->requestStop();
            if (thread.joinable()) thread.join();
        }
    };

    /// Self-contained asynchronous session against the fixture registry.
    /// The destructor stops and joins the worker before the transport or
    /// session objects are torn down.
    struct SessionHarness {
        std::unique_ptr<MockTransport> transportOwner;
        MockTransport* transport = nullptr;
        std::unique_ptr<Session> session;
        std::thread thread;

        SessionHarness(Registry& registry,
                       const std::vector<IRingStreamSource*>* sources,
                       const std::vector<uint64_t>& entryIds,
                       uint32_t chunk = 2,
                       bool start = true) {
            transportOwner = std::make_unique<MockTransport>();
            transport = transportOwner.get();
            auto cfg = configureStreamMsg(entryIds, /*intervalMs*/1, chunk);
            injectV6Handshake(*transport);
            transport->injectSlipMessage(cfg.data(), cfg.size());
            if (start) {
                auto startMsg = startStreamMsg();
                transport->injectSlipMessage(startMsg.data(), startMsg.size());
            }
            session = std::make_unique<Session>(
                std::move(transportOwner), registry, realNowUs, nullptr,
                nullptr, nullptr, nullptr, nullptr, nullptr,
                Framing::Slip, sources);
            thread = std::thread([this] { session->run(); });
        }

        ~SessionHarness() { stop(); }

        void stop() {
            if (session) session->requestStop();
            if (thread.joinable()) thread.join();
        }
    };

    template <typename Pred>
    static bool waitFor(Pred&& pred,
                        std::chrono::milliseconds timeout =
                            std::chrono::milliseconds(500)) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (pred()) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return pred();
    }

    /// Drain TX packets into `seen` until pred matches one of them.  Packets
    /// are retained even on timeout so callers can classify everything that
    /// arrived before the expected response.
    template <typename Pred>
    static bool waitForTxPacket(MockTransport* transport,
                                Pred&& pred,
                                std::vector<std::vector<uint8_t>>& seen,
                                std::chrono::milliseconds timeout =
                                    std::chrono::milliseconds(500)) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            for (auto& packet : transport->drainTxPackets()) {
                const bool matched = pred(packet);
                seen.push_back(std::move(packet));
                if (matched) return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return false;
    }

    static bool isErrorPacket(const std::vector<uint8_t>& packet,
                              ErrorCode code) {
        if (packet.size() < 5 ||
            packet[0] != static_cast<uint8_t>(MessageType::Error))
            return false;
        BufReader r(packet.data(), packet.size());
        r.getU8();
        return r.getU32() == static_cast<uint32_t>(code);
    }

    static bool hasErrorPacket(
        const std::vector<std::vector<uint8_t>>& packets, ErrorCode code) {
        return std::any_of(packets.begin(), packets.end(), [&](const auto& p) {
            return isErrorPacket(p, code);
        });
    }

    static bool isPacketType(const std::vector<uint8_t>& packet,
                             MessageType type) {
        return !packet.empty() && packet[0] == static_cast<uint8_t>(type);
    }

    static bool hasPacketType(
        const std::vector<std::vector<uint8_t>>& packets, MessageType type) {
        return std::any_of(packets.begin(), packets.end(), [&](const auto& p) {
            return isPacketType(p, type);
        });
    }

    /// Terminal packet for a configure+start attempt: the expected
    /// StreamNotConfigured error after a rejected configure, or the incorrect
    /// ConfigureAck/StreamData outcome if the configure unexpectedly succeeds.
    static bool isConfigureStartOutcome(const std::vector<uint8_t>& packet) {
        return isErrorPacket(packet, ErrorCode::StreamNotConfigured) ||
               isPacketType(packet, MessageType::ConfigureAck) ||
               isPacketType(packet, MessageType::StreamData);
    }

    static constexpr uint64_t kIdOther = 0x2001;
    static constexpr uint64_t kIdSdo   = 0x3001;

    Registry registry_;
    std::unique_ptr<TestRingSource<8>> src_;
    std::vector<IRingStreamSource*> ringSources_;
};

// ---------------------------------------------------------------------------
// Unit-level ring source behaviour
// ---------------------------------------------------------------------------

TEST_F(RingStreamTest, SourceSchemaAndExclusiveAcquire) {
    EXPECT_EQ(src_->rowSize(), sizeof(TestRow));
    ASSERT_EQ(src_->schemaEntryIds().size(), 3u);
    EXPECT_EQ(src_->schemaEntryIds()[0], kIdA);
    EXPECT_TRUE(src_->tryAcquire());
    EXPECT_FALSE(src_->tryAcquire());      // second session must fail
    src_->release();
    EXPECT_TRUE(src_->tryAcquire());
    src_->release();
}

TEST_F(RingStreamTest, SourceProduceGateAndDrain) {
    // Inactive: produce() is a no-op.
    EXPECT_FALSE(src_->produce([](TestRow& r) { r.field_a = 1; }));
    src_->start();
    EXPECT_TRUE(src_->active());
    for (int i = 0; i < 4; ++i) {
        EXPECT_TRUE(src_->produce([&](TestRow& r) {
            r.ts_us = 100 + i;
            r.field_a = static_cast<uint16_t>(i);
            r.field_b = static_cast<uint32_t>(i * 10);
            r.field_c = static_cast<int8_t>(-i);
        }));
    }
    std::vector<TestRow> rows;
    EXPECT_EQ(src_->drainRows([&](const uint8_t* row, size_t) {
        TestRow copy;
        std::memcpy(&copy, row, sizeof(copy));
        rows.push_back(copy);
    }, 4), 4u);
    ASSERT_EQ(rows.size(), 4u);
    EXPECT_EQ(rows[0].ts_us, 100u);
    EXPECT_EQ(rows[3].field_b, 30u);
    // Bounded drain leaves nothing behind.
    EXPECT_EQ(src_->drainRows([](const uint8_t*, size_t) {}, 4), 0u);
    src_->stop();
    EXPECT_FALSE(src_->active());
}

TEST_F(RingStreamTest, SourceCapacityOneIsBestEffort) {
    SpscRingStreamSource<TestRow, 1> src({kIdA}, {2});
    src.start();
    EXPECT_TRUE(src.produce([](TestRow& r) { r.ts_us = 1; r.field_a = 1; }));
    // Ring full: second row dropped, counted.
    EXPECT_FALSE(src.produce([](TestRow& r) { r.ts_us = 2; r.field_a = 2; }));
    EXPECT_EQ(src.dropped(), 1u);
    auto drainOne = [&]() -> uint64_t {
        uint64_t got = 0;
        size_t n = src.drainRows([&](const uint8_t* row, size_t) {
            TestRow copy;
            std::memcpy(&copy, row, sizeof(copy));
            got = copy.ts_us;
        }, 1);
        return n ? got : 0;
    };
    EXPECT_EQ(drainOne(), 1u);
    // After drain the producer can write again.
    EXPECT_TRUE(src.produce([](TestRow& r) { r.ts_us = 3; r.field_a = 3; }));
    EXPECT_EQ(drainOne(), 3u);
    src.stop();
}

// ---------------------------------------------------------------------------
// Session-level ring streaming
// ---------------------------------------------------------------------------

TEST_F(RingStreamTest, SessionStreamsRingRows) {
    auto transport = std::make_unique<MockTransport>();
    MockTransport* tp = transport.get();

    auto cfg = configureStreamMsg({kIdA, kIdB}, /*intervalMs*/1, /*chunk*/2);
    auto start = startStreamMsg();
    injectV6Handshake(*tp);
    tp->injectSlipMessage(cfg.data(), cfg.size());
    tp->injectSlipMessage(start.data(), start.size());

    auto session = std::make_unique<Session>(
        std::move(transport), registry_, realNowUs, nullptr, nullptr,
        nullptr, nullptr, nullptr, nullptr,
        Framing::Slip, &ringSources_);
    SessionRunner runner;
    runner.session = session.get();
    runner.thread = std::thread([&] { session->run(); });

    // Wait for the stream to bind + start, then produce rows.
    for (int i = 0; i < 200 && !src_->active(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_TRUE(src_->active());

    // 7 rows with chunk=2: three full chunks flush immediately, the last
    // row relies on the producer-quiet partial-chunk flush.
    for (int i = 0; i < 7; ++i) {
        src_->produce([&](TestRow& r) {
            r.ts_us = 9000 + i;
            r.field_a = static_cast<uint16_t>(100 + i);
            r.field_b = static_cast<uint32_t>(200 + i);
            r.field_c = static_cast<int8_t>(i);
        });
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    session->requestStop();
    runner.thread.join();
    runner.session = nullptr;
    EXPECT_FALSE(src_->active());          // released on session end
    EXPECT_FALSE(src_->acquired());

    auto pkts = tp->drainTxPackets();
    // Expect at least: ConfigureAck + one StreamData with our rows.
    bool sawAck = false, sawData = false;
    uint32_t totalRows = 0;
    uint64_t expectedIdx = 0;
    for (auto& p : pkts) {
        BufReader r(p.data(), p.size());
        uint8_t type = r.getU8();
        if (type == static_cast<uint8_t>(MessageType::ConfigureAck))
            sawAck = true;
        else if (type == static_cast<uint8_t>(MessageType::StreamData)) {
            sawData = true;
            r.getU32();                    // specId
            uint32_t rows = r.getU32();
            totalRows += rows;
            // Row: u64 ts + u16 a + u32 b (subset projection: c excluded)
            for (uint32_t i = 0; i < rows; ++i) {
                uint64_t ts = r.getU64();
                uint16_t a = r.getU16();
                uint32_t b = r.getU32();
                // Must be the producer timestamp (9000..9006 in order), not
                // the session's real-clock timestamp (~1e15).
                EXPECT_EQ(ts, 9000u + expectedIdx);
                EXPECT_EQ(b, static_cast<uint32_t>(a + 100));
                ++expectedIdx;
            }
        }
    }
    EXPECT_TRUE(sawAck);
    EXPECT_TRUE(sawData);
    EXPECT_EQ(totalRows, 7u);
}

TEST_F(RingStreamTest, BusyCoveringSourceSkipsToEquivalentPoolSource) {
    // Servers may offer a pool of equivalent ring sources so concurrent
    // sessions can ring-stream the same schema. With the first source owned
    // by session 1, a second session configuring the same stream must bind
    // the spare source instead of failing with ResourceBusy.
    auto src2 = makeSource();
    ringSources_.push_back(src2.get());

    auto cfg = configureStreamMsg({kIdA, kIdB}, /*intervalMs*/1, /*chunk*/2);
    auto start = startStreamMsg();

    auto transport1 = std::make_unique<MockTransport>();
    MockTransport* tp1 = transport1.get();
    injectV6Handshake(*tp1);
    tp1->injectSlipMessage(cfg.data(), cfg.size());
    tp1->injectSlipMessage(start.data(), start.size());
    auto session1 = std::make_unique<Session>(
        std::move(transport1), registry_, realNowUs, nullptr, nullptr,
        nullptr, nullptr, nullptr, nullptr,
        Framing::Slip, &ringSources_);
    SessionRunner runner1;
    runner1.session = session1.get();
    runner1.thread = std::thread([&] { session1->run(); });
    for (int i = 0; i < 200 && !src_->active(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_TRUE(src_->active());

    auto transport2 = std::make_unique<MockTransport>();
    MockTransport* tp2 = transport2.get();
    injectV6Handshake(*tp2);
    tp2->injectSlipMessage(cfg.data(), cfg.size());
    tp2->injectSlipMessage(start.data(), start.size());
    auto session2 = std::make_unique<Session>(
        std::move(transport2), registry_, realNowUs, nullptr, nullptr,
        nullptr, nullptr, nullptr, nullptr,
        Framing::Slip, &ringSources_);
    SessionRunner runner2;
    runner2.session = session2.get();
    runner2.thread = std::thread([&] { session2->run(); });
    for (int i = 0; i < 200 && !src2->active(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_TRUE(src2->active());

    // Both sessions receive their rows from their own source.
    src_->produce([&](TestRow& r) {
        r.ts_us = 1000; r.field_a = 1; r.field_b = 2; r.field_c = 3;
    });
    src2->produce([&](TestRow& r) {
        r.ts_us = 2000; r.field_a = 4; r.field_b = 5; r.field_c = 6;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    session1->requestStop();
    runner1.thread.join();
    runner1.session = nullptr;
    session2->requestStop();
    runner2.thread.join();
    runner2.session = nullptr;

    auto rowsFrom = [](MockTransport* tp) {
        std::vector<uint64_t> ts;
        for (auto& p : tp->drainTxPackets()) {
            BufReader r(p.data(), p.size());
            if (r.getU8() != static_cast<uint8_t>(MessageType::StreamData))
                continue;
            r.getU32();                    // specId
            uint32_t rows = r.getU32();
            for (uint32_t i = 0; i < rows; ++i)
                ts.push_back(r.getU64());
        }
        return ts;
    };
    EXPECT_EQ(rowsFrom(tp1), std::vector<uint64_t>{1000});
    EXPECT_EQ(rowsFrom(tp2), std::vector<uint64_t>{2000});
}

TEST_F(RingStreamTest, SingleBusyCoveringSourceReturnsResourceBusy) {
    SessionHarness first(registry_, &ringSources_, {kIdA, kIdB});
    ASSERT_TRUE(waitFor([&] { return src_->active(); }));

    // Configure and start the same stream on a second session.  The correct
    // sequence is ResourceBusy for ConfigureStream followed by
    // StreamNotConfigured for StartStream; an ack or data means the busy
    // source was silently bypassed.
    SessionHarness second(registry_, &ringSources_, {kIdA, kIdB});
    std::vector<std::vector<uint8_t>> packets;
    ASSERT_TRUE(waitForTxPacket(
        second.transport,
        [](const auto& packet) { return isConfigureStartOutcome(packet); },
        packets));
    EXPECT_TRUE(hasErrorPacket(packets, ErrorCode::ResourceBusy));
    EXPECT_FALSE(hasPacketType(packets, MessageType::ConfigureAck));
    EXPECT_FALSE(hasPacketType(packets, MessageType::StreamData));
    EXPECT_TRUE(src_->active());
}

TEST_F(RingStreamTest, ExhaustedEquivalentPoolReturnsResourceBusy) {
    auto src2 = makeSource();
    ringSources_.push_back(src2.get());

    SessionHarness first(registry_, &ringSources_, {kIdA, kIdB});
    ASSERT_TRUE(waitFor([&] { return src_->active(); }));
    SessionHarness second(registry_, &ringSources_, {kIdA, kIdB});
    ASSERT_TRUE(waitFor([&] { return src2->active(); }));

    SessionHarness third(registry_, &ringSources_, {kIdA, kIdB});
    std::vector<std::vector<uint8_t>> packets;
    ASSERT_TRUE(waitForTxPacket(
        third.transport,
        [](const auto& packet) { return isConfigureStartOutcome(packet); },
        packets));
    EXPECT_TRUE(hasErrorPacket(packets, ErrorCode::ResourceBusy));
    EXPECT_FALSE(hasPacketType(packets, MessageType::ConfigureAck));
    EXPECT_FALSE(hasPacketType(packets, MessageType::StreamData));
    EXPECT_TRUE(src_->active());
    EXPECT_TRUE(src2->active());
}

TEST_F(RingStreamTest, BusyCoveringSourceDoesNotBlockPollingFallback) {
    SessionHarness ringOwner(registry_, &ringSources_, {kIdA, kIdB});
    ASSERT_TRUE(waitFor([&] { return src_->active(); }));

    // kIdOther is not covered by the busy ring source.  That ownership must
    // not matter for an uncovered configuration: it still uses polling.
    SessionHarness polled(registry_, &ringSources_, {kIdOther},
                          /*chunk*/1);
    std::vector<std::vector<uint8_t>> packets;
    ASSERT_TRUE(waitForTxPacket(
        polled.transport,
        [](const auto& packet) {
            return isPacketType(packet, MessageType::StreamData);
        },
        packets));
    EXPECT_TRUE(hasPacketType(packets, MessageType::ConfigureAck));
    EXPECT_FALSE(hasErrorPacket(packets, ErrorCode::ResourceBusy));
    EXPECT_TRUE(src_->active());
}

TEST_F(RingStreamTest, SessionFallsBackToPollingForUncoveredEntries) {
    auto transport = std::make_unique<MockTransport>();
    MockTransport* tp = transport.get();

    // kIdOther is not in the ring schema -> normal polling path.
    auto cfgMsg = configureStreamMsg({kIdOther});
    auto startMsg = startStreamMsg();
    injectV6Handshake(*tp);
    tp->injectSlipMessage(cfgMsg.data(), cfgMsg.size());
    tp->injectSlipMessage(startMsg.data(), startMsg.size());

    auto session = std::make_unique<Session>(
        std::move(transport), registry_,
        realNowUs,
        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
        Framing::Slip, &ringSources_);
    SessionRunner runner;
    runner.session = session.get();
    runner.thread = std::thread([&] { session->run(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    EXPECT_FALSE(src_->acquired());        // ring not bound
    EXPECT_FALSE(src_->active());

    session->requestStop();
    runner.thread.join();
    runner.session = nullptr;

    auto pkts = tp->drainTxPackets();
    bool sawData = false;
    for (auto& p : pkts) {
        if (p.empty()) continue;
        BufReader r(p.data(), p.size());
        if (r.getU8() == static_cast<uint8_t>(MessageType::StreamData))
            sawData = true;                // polled rows still stream
    }
    EXPECT_TRUE(sawData);
}

TEST_F(RingStreamTest, NoStreamEntriesAreExcludedFromCollectPlan) {
    auto transport = std::make_unique<MockTransport>();
    MockTransport* tp = transport.get();

    // Stream contains the NoStream SDO param plus a normal signal:
    // the SDO entry resolves out of the collect plan entirely.
    auto cfgMsg = configureStreamMsg({kIdSdo, kIdA});
    auto startMsg = startStreamMsg();
    injectV6Handshake(*tp);
    tp->injectSlipMessage(cfgMsg.data(), cfgMsg.size());
    tp->injectSlipMessage(startMsg.data(), startMsg.size());

    auto session = std::make_unique<Session>(
        std::move(transport), registry_,
        realNowUs,
        nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
        Framing::Slip, &ringSources_);
    SessionRunner runner;
    runner.session = session.get();
    runner.thread = std::thread([&] { session->run(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    session->requestStop();
    runner.thread.join();
    runner.session = nullptr;

    auto pkts = tp->drainTxPackets();
    bool sawAck = false;
    uint32_t resolved = 0xFFFFFFFF;
    for (auto& p : pkts) {
        if (p.empty()) continue;
        BufReader r(p.data(), p.size());
        if (r.getU8() == static_cast<uint8_t>(MessageType::ConfigureAck)) {
            sawAck = true;
            r.getU32();                    // specId
            resolved = r.getU32();         // resolved entry count
        }
    }
    EXPECT_TRUE(sawAck);
    EXPECT_EQ(resolved, 1u);               // only kIdA made it into the plan
}

// ---------------------------------------------------------------------------
// VarRingStreamSource — variable-sized rows
// ---------------------------------------------------------------------------

TEST(VarRingStreamSourceTest, StaticProduceDrainRoundtrip) {
    VarRingStreamSource<256> src({kIdB, kIdC}, {4, 0});
    EXPECT_EQ(src.rowSize(), 0u);  // variable rows: no fixed stride
    src.start();

    const char* msg = "abc";
    ASSERT_TRUE(src.produce(32, [&](RingRowWriter& w) {
        w.timestamp(777);
        uint32_t v = 42;
        w.putFixed(&v, sizeof(v));
        w.putVar(msg, 3);
    }));

    std::vector<uint8_t> row;
    size_t rowLen = 0;
    ASSERT_EQ(src.drainRows([&](const uint8_t* r, size_t len) {
        row.assign(r, r + len);
        rowLen = len;
    }, 1), 1u);
    // Layout: u64 ts + u32 fixed + varint(3) + "abc"
    ASSERT_EQ(rowLen, 8 + 4 + 1 + 3);
    uint64_t ts = 0;
    std::memcpy(&ts, row.data(), 8);
    EXPECT_EQ(ts, 777u);
    uint32_t v = 0;
    std::memcpy(&v, row.data() + 8, 4);
    EXPECT_EQ(v, 42u);
    EXPECT_EQ(row[12], 3);  // varint length prefix
    EXPECT_EQ(std::memcmp(row.data() + 13, "abc", 3), 0);
    src.stop();
}

TEST(VarRingStreamSourceTest, DynamicFlavourRoundtrip) {
    VarRingStreamSource<0> src(1024);
    src.setSchema({kIdC}, {0});
    src.start();
    ASSERT_TRUE(src.produce(32, [](RingRowWriter& w) {
        w.timestamp(1);
        const char* s = "dynamic";
        w.putVar(s, 7);
    }));
    size_t len = 0;
    EXPECT_EQ(src.drainRows([&](const uint8_t*, size_t l) { len = l; }, 1), 1u);
    EXPECT_EQ(len, 8 + 1 + 7u);
    src.stop();
}

TEST(VarRingStreamSourceTest, ProduceGatedWhileInactive) {
    VarRingStreamSource<128> src({kIdB}, {4});
    EXPECT_FALSE(src.produce(16, [](RingRowWriter& w) { w.timestamp(1); }));
}

TEST(VarRingStreamSourceTest, WriterOverflowAbortsAndCounts) {
    VarRingStreamSource<128> src({kIdC}, {0});
    src.start();
    // Reserve 12 bytes: timestamp alone is 8, the var field does not fit.
    EXPECT_FALSE(src.produce(12, [](RingRowWriter& w) {
        w.timestamp(1);
        const char* s = "toolong";
        w.putVar(s, 7);
    }));
    EXPECT_EQ(src.dropped(), 1u);
    // Nothing committed.
    EXPECT_EQ(src.drainRows([](const uint8_t*, size_t) {}, 4), 0u);
    src.stop();
}

TEST(VarRingStreamSourceTest, VariableRowSizesCoexist) {
    VarRingStreamSource<256> src({kIdC}, {0});
    src.start();
    for (size_t len = 1; len <= 5; ++len) {
        ASSERT_TRUE(src.produce(32, [&](RingRowWriter& w) {
            w.timestamp(100 + len);
            std::vector<uint8_t> payload(len, static_cast<uint8_t>(len));
            w.putVar(payload.data(), len);
        }));
    }
    std::vector<size_t> lens;
    ASSERT_EQ(src.drainRows([&](const uint8_t*, size_t l) {
        lens.push_back(l);
    }, 8), 5u);
    // varint(<=5) is 1 byte: row = 8 + 1 + len
    for (size_t i = 0; i < 5; ++i)
        EXPECT_EQ(lens[i], 8 + 1 + (i + 1));
    src.stop();
}

// ---------------------------------------------------------------------------
// Session-level: variable rows end-to-end
// ---------------------------------------------------------------------------

namespace {

/// Registry entries for variable-row streaming: fixed u32 + variable string.
constexpr uint64_t kIdStr = 0x4001;

void addVariableEntries(Registry& registry) {
    SignalEntry s;
    s.id          = kIdStr;
    s.name        = "test.str";
    s.description = "variable string";
    s.group       = "test";
    s.valueType   = ValueType::String;
    s.maxValueSize = 64;
    s.varReadFn   = [](void* d, size_t maxLen) -> size_t {
        const char* v = "polled";
        const size_t n = std::min(maxLen, size_t(6));
        std::memcpy(d, v, n);
        return n;
    };
    registry.addSignal(std::move(s));
}

} // namespace

TEST_F(RingStreamTest, SessionStreamsVariableRingRows) {
    addVariableEntries(registry_);
    VarRingStreamSource<1024> vsrc({kIdB, kIdStr}, {4, 0});
    ringSources_.push_back(&vsrc);

    auto transport = std::make_unique<MockTransport>();
    MockTransport* tp = transport.get();

    auto cfg = configureStreamMsg({kIdB, kIdStr}, /*intervalMs*/1, /*chunk*/2);
    auto start = startStreamMsg();
    injectV6Handshake(*tp);
    tp->injectSlipMessage(cfg.data(), cfg.size());
    tp->injectSlipMessage(start.data(), start.size());

    auto session = std::make_unique<Session>(
        std::move(transport), registry_, realNowUs, nullptr, nullptr,
        nullptr, nullptr, nullptr, nullptr,
        Framing::Slip, &ringSources_);
    SessionRunner runner;
    runner.session = session.get();
    runner.thread = std::thread([&] { session->run(); });

    for (int i = 0; i < 200 && !vsrc.active(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_TRUE(vsrc.active());

    // 3 rows with different string lengths -> variable-sized rows.
    const char* strings[3] = {"hi", "hello", "x"};
    for (int i = 0; i < 3; ++i) {
        vsrc.produce(64, [&](RingRowWriter& w) {
            w.timestamp(8000 + i);
            uint32_t v = static_cast<uint32_t>(1000 + i);
            w.putFixed(&v, sizeof(v));
            w.putVar(strings[i], std::strlen(strings[i]));
        });
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    session->requestStop();
    runner.thread.join();
    runner.session = nullptr;

    auto pkts = tp->drainTxPackets();
    uint32_t totalRows = 0;
    uint32_t expectedIdx = 0;
    bool sawData = false;
    for (auto& p : pkts) {
        BufReader r(p.data(), p.size());
        if (r.getU8() != static_cast<uint8_t>(MessageType::StreamData))
            continue;
        sawData = true;
        r.getU32();  // specId
        const uint32_t rows = r.getU32();
        totalRows += rows;
        for (uint32_t i = 0; i < rows; ++i) {
            const uint64_t ts = r.getU64();
            const uint32_t b  = r.getU32();
            const uint32_t slen = r.getVarint();
            std::string s;
            for (uint32_t c = 0; c < slen; ++c)
                s.push_back(static_cast<char>(r.getU8()));
            EXPECT_EQ(ts, 8000u + expectedIdx);
            EXPECT_EQ(b, 1000u + expectedIdx);
            EXPECT_EQ(s, strings[expectedIdx]);
            ++expectedIdx;
        }
    }
    EXPECT_TRUE(sawData);
    EXPECT_EQ(totalRows, 3u);
    EXPECT_EQ(expectedIdx, 3u);
}

TEST_F(RingStreamTest, FixedRingFieldForVariableEntryGetsVarintPrefix) {
    // The AS715N rx_image case: a Binary (variable-classed) entry whose
    // payload size is invariant.  A fixed-size ring field matching
    // maxValueSize binds, and the session prepends the constant varint
    // prefix so the wire format is identical to the polled path.
    constexpr uint64_t kIdImg = 0x5001;
    SignalEntry img;
    img.id          = kIdImg;
    img.name        = "test.image";
    img.description = "fixed-size binary image";
    img.group       = "test";
    img.valueType   = ValueType::Binary;
    img.maxValueSize = 4;
    img.varReadFn   = [](void* d, size_t maxLen) -> size_t {
        if (maxLen < 4) return 0;
        std::memcpy(d, "\xAA\xBB\xCC\xDD", 4);
        return 4;
    };
    registry_.addSignal(std::move(img));

    // Typed fixed-row source: ts + u16 a + 4-byte image blob.
    struct __attribute__((packed)) ImgRow {
        uint64_t ts_us;
        uint16_t field_a;
        uint8_t  image[4];
    };
    SpscRingStreamSource<ImgRow, 8> isrc({kIdA, kIdImg}, {2, 4});
    ringSources_.push_back(&isrc);

    auto transport = std::make_unique<MockTransport>();
    MockTransport* tp = transport.get();

    auto cfg = configureStreamMsg({kIdA, kIdImg}, /*intervalMs*/1, /*chunk*/2);
    auto start = startStreamMsg();
    injectV6Handshake(*tp);
    tp->injectSlipMessage(cfg.data(), cfg.size());
    tp->injectSlipMessage(start.data(), start.size());

    auto session = std::make_unique<Session>(
        std::move(transport), registry_, realNowUs, nullptr, nullptr,
        nullptr, nullptr, nullptr, nullptr,
        Framing::Slip, &ringSources_);
    SessionRunner runner;
    runner.session = session.get();
    runner.thread = std::thread([&] { session->run(); });

    for (int i = 0; i < 200 && !isrc.active(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_TRUE(isrc.active());

    for (int i = 0; i < 2; ++i) {
        isrc.produce([&](ImgRow& r) {
            r.ts_us   = 7000 + i;
            r.field_a = static_cast<uint16_t>(50 + i);
            r.image[0] = static_cast<uint8_t>(0x10 + i);
            r.image[1] = 0x20;
            r.image[2] = 0x30;
            r.image[3] = 0x40;
        });
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    session->requestStop();
    runner.thread.join();
    runner.session = nullptr;

    auto pkts = tp->drainTxPackets();
    uint32_t totalRows = 0;
    bool sawData = false;
    for (auto& p : pkts) {
        BufReader r(p.data(), p.size());
        if (r.getU8() != static_cast<uint8_t>(MessageType::StreamData))
            continue;
        sawData = true;
        r.getU32();
        const uint32_t rows = r.getU32();
        totalRows += rows;
        for (uint32_t i = 0; i < rows; ++i) {
            EXPECT_EQ(r.getU64(), 7000u + i);
            EXPECT_EQ(r.getU16(), static_cast<uint16_t>(50 + i));
            // Variable entry: varint length prefix + content, exactly like
            // the polled wire format.
            EXPECT_EQ(r.getVarint(), 4u);
            EXPECT_EQ(r.getU8(), static_cast<uint8_t>(0x10 + i));
            EXPECT_EQ(r.getU8(), 0x20);
            EXPECT_EQ(r.getU8(), 0x30);
            EXPECT_EQ(r.getU8(), 0x40);
        }
    }
    EXPECT_TRUE(sawData);
    EXPECT_EQ(totalRows, 2u);
}

TEST_F(RingStreamTest, SchemaFixedLayoutEntryBindsWithoutMaxValueSize) {
#if TETHER_IO_SCHEMA_ENABLED
    // Packed struct { F64, F64 } — fixed wire size 16 by schema, with NO
    // maxValueSize hint on the entry: the binding must derive the size
    // from fixedWireSizeOf() through the schema catalog.
    SchemaGraph graph;
    SchemaNode f64node;
    f64node.key = {};
    f64node.key[15] = 1;
    f64node.kind = SchemaKind::Scalar;
    f64node.scalarType = ValueType::F64;
    f64node.name = "f64";
    graph.nodes.push_back(f64node);

    SchemaNode structNode;
    structNode.key = {};
    structNode.key[15] = 2;
    structNode.kind = SchemaKind::Struct;
    structNode.structEncoding = StructEncoding::Packed;
    structNode.name = "pair";
    for (uint32_t k = 1; k <= 2; ++k) {
        SchemaField field;
        field.key = k;
        field.schema = f64node.ref();
        field.name = "v" + std::to_string(k);
        structNode.fields.push_back(field);
    }
    graph.nodes.push_back(structNode);
    resolveSchemaDigests(graph);

    SchemaCatalog catalog;
    ASSERT_TRUE(catalog.install(graph, buildSchemaManifest(graph)));
    const auto slot = catalog.slotForKey(structNode.key);
    ASSERT_TRUE(slot.has_value());

    constexpr uint64_t kIdPair = 0x6001;
    SignalEntry pair;
    pair.id          = kIdPair;
    pair.name        = "test.pair";
    pair.description = "schema-typed packed struct";
    pair.group       = "test";
    pair.valueType   = ValueType::Struct;   // variable-classed, no size hint
    pair.maxValueSize = 0;
    pair.schema      = structNode.ref();
    pair.schemaSlot  = *slot;
    registry_.addSignal(std::move(pair));

    struct __attribute__((packed)) PairRow {
        uint64_t ts_us;
        double   v1;
        double   v2;
    };
    SpscRingStreamSource<PairRow, 8> psrc({kIdPair}, {16});
    ringSources_.push_back(&psrc);

    auto transport = std::make_unique<MockTransport>();
    MockTransport* tp = transport.get();

    auto cfg = configureStreamMsg({kIdPair}, /*intervalMs*/1, /*chunk*/1);
    auto start = startStreamMsg();
    injectV6Handshake(*tp);
    tp->injectSlipMessage(cfg.data(), cfg.size());
    tp->injectSlipMessage(start.data(), start.size());

    auto session = std::make_unique<Session>(
        std::move(transport), registry_, realNowUs, nullptr, nullptr,
        nullptr, nullptr, nullptr, nullptr,
        Framing::Slip, &ringSources_, &catalog);
    SessionRunner runner;
    runner.session = session.get();
    runner.thread = std::thread([&] { session->run(); });

    for (int i = 0; i < 200 && !psrc.active(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_TRUE(psrc.active()) << "schema-fixed entry must bind to the ring";

    psrc.produce([](PairRow& r) {
        r.ts_us = 6000;
        r.v1    = 1.5;
        r.v2    = -2.5;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    session->requestStop();
    runner.thread.join();
    runner.session = nullptr;

    auto pkts = tp->drainTxPackets();
    bool sawData = false;
    for (auto& p : pkts) {
        BufReader r(p.data(), p.size());
        if (r.getU8() != static_cast<uint8_t>(MessageType::StreamData))
            continue;
        sawData = true;
        r.getU32();
        const uint32_t rows = r.getU32();
        ASSERT_EQ(rows, 1u);
        EXPECT_EQ(r.getU64(), 6000u);
        EXPECT_EQ(r.getVarint(), 16u);   // constant schema wire size
        uint64_t bits1 = r.getU64();
        uint64_t bits2 = r.getU64();
        double v1, v2;
        std::memcpy(&v1, &bits1, 8);
        std::memcpy(&v2, &bits2, 8);
        EXPECT_DOUBLE_EQ(v1, 1.5);
        EXPECT_DOUBLE_EQ(v2, -2.5);
    }
    EXPECT_TRUE(sawData);
#endif
}

TEST_F(RingStreamTest, VariableRingRowSubsetProjection) {
    // Stream only the string field of a (u32, string) row layout: the
    // session must walk past the fixed field to find the variable tail.
    addVariableEntries(registry_);
    VarRingStreamSource<1024> vsrc({kIdB, kIdStr}, {4, 0});
    ringSources_.push_back(&vsrc);

    auto transport = std::make_unique<MockTransport>();
    MockTransport* tp = transport.get();

    auto cfg = configureStreamMsg({kIdStr}, /*intervalMs*/1, /*chunk*/1);
    auto start = startStreamMsg();
    injectV6Handshake(*tp);
    tp->injectSlipMessage(cfg.data(), cfg.size());
    tp->injectSlipMessage(start.data(), start.size());

    auto session = std::make_unique<Session>(
        std::move(transport), registry_, realNowUs, nullptr, nullptr,
        nullptr, nullptr, nullptr, nullptr,
        Framing::Slip, &ringSources_);
    SessionRunner runner;
    runner.session = session.get();
    runner.thread = std::thread([&] { session->run(); });

    for (int i = 0; i < 200 && !vsrc.active(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_TRUE(vsrc.active());

    vsrc.produce(64, [](RingRowWriter& w) {
        w.timestamp(5555);
        uint32_t v = 0xDEADBEEF;
        w.putFixed(&v, sizeof(v));
        const char* s = "subset";
        w.putVar(s, 6);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    session->requestStop();
    runner.thread.join();
    runner.session = nullptr;

    auto pkts = tp->drainTxPackets();
    bool sawData = false;
    for (auto& p : pkts) {
        BufReader r(p.data(), p.size());
        if (r.getU8() != static_cast<uint8_t>(MessageType::StreamData))
            continue;
        sawData = true;
        r.getU32();
        ASSERT_EQ(r.getU32(), 1u);  // one row
        EXPECT_EQ(r.getU64(), 5555u);
        EXPECT_EQ(r.getVarint(), 6u);
        std::string s;
        for (int i = 0; i < 6; ++i) s.push_back(static_cast<char>(r.getU8()));
        EXPECT_EQ(s, "subset");
    }
    EXPECT_TRUE(sawData);
}
