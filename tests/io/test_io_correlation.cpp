/**
 * @file test_io_correlation.cpp
 * @brief Integration tests for request correlation
 *        (ENCODING_FEATURE_REQUEST_CORRELATION) and the starvation-free
 *        receive arbitration in TetherIOClient.
 *
 * Covers:
 *  - Feature negotiation: default-on, forced-legacy fallback
 *  - Legacy client against correlation-capable server (wire compat)
 *  - Concurrent requests on one client without a pump thread
 *    (cooperative pumping, response routing by id)
 *  - No starvation of request() by a running pump thread — both modes
 *  - Streaming dispatch concurrent with requests
 */
#include <gtest/gtest.h>
#include "tether/io/TetherIOClient.hpp"
#include "tether/io/Session.hpp"
#include "tether/io/SchemaNegotiation.hpp"
#include "PipeTransport.hpp"
#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>
#include <vector>

using namespace tether::io;
using namespace tether::io::testing;

namespace {

void noopLog(const char*, const char*, ...) {}

class CorrelationTest : public ::testing::Test {
protected:
    void SetUp() override {
        double* valPtr = &paramValue_;
        ParamEntry p;
        p.id = 1;
        p.name = "test_param";
        p.description = "A test parameter";
        p.group = "test";
        p.valueType = ValueType::F64;
        p.readFn = [valPtr](void* d) { std::memcpy(d, valPtr, 8); };
        p.writeFn = [valPtr](const void* s) { std::memcpy(valPtr, s, 8); };
        registry_.addParam(std::move(p));

        uint32_t* sigPtr = &signalValue_;
        SignalEntry s;
        s.id = 2;
        s.name = "test_signal";
        s.description = "A test signal";
        s.group = "test";
        s.valueType = ValueType::U32;
        s.readFn = [sigPtr](void* d) { std::memcpy(d, sigPtr, 4); };
        registry_.addSignal(std::move(s));
    }

    void TearDown() override {
        for (auto& session : sessions_) session->requestStop();
        for (auto& thread : sessionThreads_) {
            if (thread.joinable()) thread.join();
        }
    }

    /// Spawn a Session on a fresh pipe pair; return the client end.
    std::unique_ptr<MessagePipeTransport> connectServerEnd() {
        auto [clientEnd, serverEnd] = MessagePipeTransport::create();
        sessions_.push_back(std::make_unique<Session>(
            std::move(serverEnd), registry_, [] {
                return static_cast<uint64_t>(
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now().time_since_epoch()).count());
            },
            noopLog, nullptr, nullptr, nullptr, nullptr, nullptr,
            Framing::None, nullptr, nullptr));
        Session* session = sessions_.back().get();
        sessionThreads_.emplace_back([session] { session->run(); });
        return std::move(clientEnd);
    }

    std::unique_ptr<TetherIOClient> makeClient(uint32_t encodingFeatures = 0) {
        return std::make_unique<TetherIOClient>(connectServerEnd(), 5000,
                                                encodingFeatures);
    }

    Registry registry_;
    double paramValue_ = 3.25;
    uint32_t signalValue_ = 42;
    std::vector<std::unique_ptr<Session>> sessions_;
    std::vector<std::thread> sessionThreads_;
};

} // namespace

TEST_F(CorrelationTest, CorrelationNegotiatedByDefault) {
    auto client = makeClient();
    ASSERT_TRUE(client->isConnected());
    EXPECT_NE(client->negotiatedFeatures() & ENCODING_FEATURE_REQUEST_CORRELATION, 0U);
    auto pong = client->ping(123);
    ASSERT_TRUE(pong.has_value());
    EXPECT_EQ(*pong, 123U);
}

TEST_F(CorrelationTest, LegacyClientAgainstCorrelatedServer) {
    // Force the legacy feature set: the correlation bit must not be
    // negotiated and everything must behave exactly like pre-feature v6.
    auto client = makeClient(ENCODING_FEATURE_TYPED_DESCRIPTORS);
    ASSERT_TRUE(client->isConnected());
    EXPECT_EQ(client->negotiatedFeatures() & ENCODING_FEATURE_REQUEST_CORRELATION, 0U);

    auto pong = client->ping(7);
    ASSERT_TRUE(pong.has_value());
    EXPECT_EQ(*pong, 7U);

    auto params = client->listParams();
    ASSERT_TRUE(params.has_value());
    ASSERT_EQ(params->size(), 1U);
    EXPECT_EQ(params->front().name, "test_param");

    auto value = client->getParam(1);
    ASSERT_TRUE(value.has_value());
    ASSERT_EQ(value->size(), 8U);
    double readback = 0;
    std::memcpy(&readback, value->data(), 8);
    EXPECT_DOUBLE_EQ(readback, 3.25);

    double newValue = 9.5;
    auto set = client->setParam(1, &newValue, 8);
    ASSERT_TRUE(set.has_value());
    EXPECT_DOUBLE_EQ(paramValue_, 9.5);
}

TEST_F(CorrelationTest, ConcurrentRequestsWithoutPump) {
    // No application pump thread at all: concurrent requesters must
    // cooperatively pump the transport and route each response to the
    // correct waiting thread by request id.  Distinct nonces per thread
    // detect any misrouting.
    auto client = makeClient();
    ASSERT_TRUE(client->isConnected());
    ASSERT_NE(client->negotiatedFeatures() & ENCODING_FEATURE_REQUEST_CORRELATION, 0U);

    constexpr int kThreads = 4;
    constexpr int kIterations = 50;
    std::atomic<int> failures{0};
    std::vector<std::thread> threads;
    for (int t = 0; t < kThreads; ++t) {
        threads.emplace_back([&client, &failures, t] {
            for (int i = 0; i < kIterations; ++i) {
                const uint32_t nonce = static_cast<uint32_t>((t + 1) * 100000 + i);
                auto pong = client->ping(nonce);
                if (!pong || *pong != nonce) {
                    ++failures;
                    continue;
                }
                auto value = client->getParam(1);
                if (!value || value->size() != 8) {
                    ++failures;
                    continue;
                }
                double v = static_cast<double>(i);
                if (!client->setParam(1, &v, 8)) {
                    ++failures;
                }
            }
        });
    }
    for (auto& thread : threads) thread.join();
    EXPECT_EQ(failures.load(), 0);
}

TEST_F(CorrelationTest, NoStarvationWithPumpLegacy) {
    // Regression test for the reported starvation: a pump thread spinning
    // in receiveMessage() must not starve concurrent request() calls —
    // even in legacy (positional) mode, where the requester has to become
    // the receiver itself.
    auto client = makeClient(ENCODING_FEATURE_TYPED_DESCRIPTORS);
    ASSERT_TRUE(client->isConnected());

    std::atomic<bool> stopPump{false};
    std::thread pump([&client, &stopPump] {
        while (!stopPump.load(std::memory_order_relaxed)) {
            // Short timeout: worst-case request latency bound.
            client->receiveMessage(10);
        }
    });

    constexpr int kIterations = 100;
    int failures = 0;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < kIterations; ++i) {
        auto pong = client->ping(static_cast<uint32_t>(i));
        if (!pong || *pong != static_cast<uint32_t>(i)) ++failures;
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    stopPump.store(true);
    pump.join();

    EXPECT_EQ(failures, 0);
    // 100 pings with at most ~10 ms arbitration latency each must finish
    // far below this bound; before the fix they starved indefinitely.
    EXPECT_LT(std::chrono::duration_cast<std::chrono::seconds>(elapsed).count(), 20);
}

TEST_F(CorrelationTest, NoStarvationWithPumpCorrelated) {
    auto client = makeClient();
    ASSERT_TRUE(client->isConnected());
    ASSERT_NE(client->negotiatedFeatures() & ENCODING_FEATURE_REQUEST_CORRELATION, 0U);

    std::atomic<bool> stopPump{false};
    std::thread pump([&client, &stopPump] {
        while (!stopPump.load(std::memory_order_relaxed)) {
            client->receiveMessage(10);
        }
    });

    constexpr int kIterations = 100;
    int failures = 0;
    for (int i = 0; i < kIterations; ++i) {
        auto pong = client->ping(static_cast<uint32_t>(i));
        if (!pong || *pong != static_cast<uint32_t>(i)) ++failures;
    }
    stopPump.store(true);
    pump.join();
    EXPECT_EQ(failures, 0);
}

TEST_F(CorrelationTest, StreamingConcurrentWithRequests) {
    // StreamData dispatch and correlated requests share the pump: rows
    // must keep flowing while requests succeed — whichever thread
    // currently holds the receive role dispatches both.
    auto client = makeClient();
    ASSERT_TRUE(client->isConnected());

    std::atomic<uint32_t> rows{0};
    client->setStreamDataCallback([&rows](const ClientStreamRow&) { ++rows; });

    auto configured = client->configureStream({2}, 5, 1);
    ASSERT_TRUE(configured.has_value());
    ASSERT_TRUE(client->startStream().has_value());

    std::atomic<bool> stopPump{false};
    std::thread pump([&client, &stopPump] {
        while (!stopPump.load(std::memory_order_relaxed)) {
            client->receiveMessage(10);
        }
    });

    int failures = 0;
    for (int i = 0; i < 30; ++i) {
        double v = static_cast<double>(i);
        if (!client->setParam(1, &v, 8)) ++failures;
        auto pong = client->ping(static_cast<uint32_t>(i));
        if (!pong || *pong != static_cast<uint32_t>(i)) ++failures;
    }

    // Let the stream run a little longer, then check rows flowed.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ASSERT_TRUE(client->stopStream().has_value());
    stopPump.store(true);
    pump.join();

    EXPECT_EQ(failures, 0);
    EXPECT_GT(rows.load(), 0U);
}

TEST_F(CorrelationTest, LegacyPositionalErrorSurfacing) {
    // Pre-correlation semantics: a fire-and-forget error is positional and
    // surfaces as the result of the next request.  This is exactly why
    // correlation was introduced — but the legacy mode must preserve it.
    auto client = makeClient(ENCODING_FEATURE_TYPED_DESCRIPTORS);
    ASSERT_TRUE(client->isConnected());
    ASSERT_EQ(client->negotiatedFeatures() & ENCODING_FEATURE_REQUEST_CORRELATION, 0U);

    ASSERT_TRUE(client->startStream().has_value());  // not configured — server errors
    auto pong = client->ping(0);
    ASSERT_FALSE(pong.has_value());
    EXPECT_EQ(pong.error().code, ErrorCode::StreamNotConfigured);
}

TEST_F(CorrelationTest, CorrelatedOrphanErrorGoesToAsyncHook) {
    auto client = makeClient();
    ASSERT_TRUE(client->isConnected());
    ASSERT_NE(client->negotiatedFeatures() & ENCODING_FEATURE_REQUEST_CORRELATION, 0U);

    std::atomic<int> asyncErrors{0};
    client->setAsyncMessageCallback([&](uint8_t type, const std::vector<uint8_t>&) {
        if (type == static_cast<uint8_t>(MessageType::Error)) ++asyncErrors;
    });

    ASSERT_TRUE(client->startStream().has_value());
    // The error is not misattributed to the ping.
    auto pong = client->ping(0);
    ASSERT_TRUE(pong.has_value());

    for (int i = 0; i < 50 && asyncErrors.load() == 0; ++i) {
        client->receiveMessage(10);
    }
    EXPECT_GE(asyncErrors.load(), 1);
}

TEST_F(CorrelationTest, StreamIntervalUsNegotiatedByDefault) {
    auto client = makeClient();
    ASSERT_TRUE(client->isConnected());
    EXPECT_NE(client->negotiatedFeatures() & ENCODING_FEATURE_STREAM_INTERVAL_US, 0U);

    // 200 us cadence — sub-millisecond, only expressible via the tag bit.
    auto result = client->configureStreamUs({2}, 200);
    ASSERT_TRUE(result.has_value()) << "us intervals must work when negotiated";
}

TEST_F(CorrelationTest, StreamIntervalUsFailsWhenNotNegotiated) {
    // Simulate a pre-extension server: force a feature set without the
    // microsecond bit.  configureStreamUs must fail explicitly rather than
    // letting the server misread the tagged value as a ~24-day interval.
    auto client = makeClient(ENCODING_FEATURE_TYPED_DESCRIPTORS |
                             ENCODING_FEATURE_REQUEST_CORRELATION);
    ASSERT_TRUE(client->isConnected());
    ASSERT_EQ(client->negotiatedFeatures() & ENCODING_FEATURE_STREAM_INTERVAL_US, 0U);

    auto result = client->configureStreamUs({2}, 200);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().code, ErrorCode::FeatureNotSupported);

    // The millisecond path is unaffected.
    auto msResult = client->configureStream({2}, 1);
    EXPECT_TRUE(msResult.has_value());
}

TEST_F(CorrelationTest, StreamIntervalRejectsHighBitValues) {
    auto client = makeClient();
    ASSERT_TRUE(client->isConnected());

    // Values occupying bit 31 collide with the microsecond tag on the wire
    // and must be rejected client-side in both variants.
    auto ms = client->configureStream({2}, 0x80000000u);
    ASSERT_FALSE(ms.has_value());
    EXPECT_EQ(ms.error().code, ErrorCode::InvalidMessage);

    auto us = client->configureStreamUs({2}, 0x80000000u);
    ASSERT_FALSE(us.has_value());
    EXPECT_EQ(us.error().code, ErrorCode::InvalidMessage);
}

TEST_F(CorrelationTest, ClientIdentifyReachesServerSession) {
    auto client = std::make_unique<TetherIOClient>(connectServerEnd(), 5000, 0,
                                                   "bench-client", "1.2.3");
    ASSERT_TRUE(client->isConnected());
    ASSERT_NE(client->negotiatedFeatures() & ENCODING_FEATURE_IDENTIFICATION, 0U);

    // The identify frame is processed on the session worker thread right
    // after the commit — poll the session state.
    Session* session = sessions_.back().get();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (session->clientName().empty() &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_EQ(session->clientName(), "bench-client");
    EXPECT_EQ(session->clientVersion(), "1.2.3");
}

TEST_F(CorrelationTest, ServerInfoReachesClient) {
    // Configure the server identification before the session thread starts
    // (mirrors what Server does from ServerConfig).
    auto [clientEnd, serverEnd] = MessagePipeTransport::create();
    sessions_.push_back(std::make_unique<Session>(
        std::move(serverEnd), registry_, [] {
            return static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count());
        },
        noopLog, nullptr, nullptr, nullptr, nullptr, nullptr,
        Framing::None, nullptr, nullptr));
    Session* session = sessions_.back().get();
    session->setServerIdentification({"test-rig", "2.0.0", "simulation"});
    sessionThreads_.emplace_back([session] { session->run(); });

    auto client = std::make_unique<TetherIOClient>(std::move(clientEnd), 5000);
    ASSERT_TRUE(client->isConnected());

    // The ServerInfo push is ordered behind the bootstrap; the first
    // request's pump picks it up.
    ASSERT_TRUE(client->ping(1).has_value());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (client->serverName().empty() &&
           std::chrono::steady_clock::now() < deadline) {
        client->receiveMessage(10);
    }
    EXPECT_EQ(client->serverName(), "test-rig");
    EXPECT_EQ(client->serverVersion(), "2.0.0");
    EXPECT_EQ(client->serverConnectionType(), "simulation");
}

TEST_F(CorrelationTest, IdentificationGatedByNegotiation) {
    // Client advertising everything except the identification bit: no
    // ClientIdentify may be sent and no ServerInfo may arrive — a
    // pre-feature peer combination must behave exactly like before.
    auto [clientEnd, serverEnd] = MessagePipeTransport::create();
    sessions_.push_back(std::make_unique<Session>(
        std::move(serverEnd), registry_, [] {
            return static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count());
        },
        noopLog, nullptr, nullptr, nullptr, nullptr, nullptr,
        Framing::None, nullptr, nullptr));
    Session* session = sessions_.back().get();
    session->setServerIdentification({"test-rig", "2.0.0", "simulation"});
    sessionThreads_.emplace_back([session] { session->run(); });

    const uint32_t noIdent = ENCODING_FEATURE_ALL & ~ENCODING_FEATURE_IDENTIFICATION;
    auto client = std::make_unique<TetherIOClient>(std::move(clientEnd), 5000,
                                                   noIdent, "bench-client", "1.0");
    ASSERT_TRUE(client->isConnected());
    ASSERT_EQ(client->negotiatedFeatures() & ENCODING_FEATURE_IDENTIFICATION, 0U);

    // Exercise the connection; neither direction may carry identification.
    ASSERT_TRUE(client->ping(1).has_value());
    for (int i = 0; i < 20; ++i) client->receiveMessage(5);
    EXPECT_TRUE(client->serverName().empty());
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_TRUE(session->clientName().empty());
}

TEST_F(CorrelationTest, AnonymousClientSendsNoIdentify) {
    // No name/version configured: nothing to declare, nothing sent.
    auto client = makeClient();
    ASSERT_TRUE(client->isConnected());
    Session* session = sessions_.back().get();
    ASSERT_TRUE(client->ping(1).has_value());
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_TRUE(session->clientName().empty());
}
