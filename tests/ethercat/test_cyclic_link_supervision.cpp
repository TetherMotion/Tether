/**
 * @file test_cyclic_link_supervision.cpp
 * @brief CyclicFrameLink impairment injection vs. EtherCAT supervision,
 *        recovery, and FSoE CRC resync (issue #51, epic #43).
 *
 * Three layers:
 *  A) CyclicFrameLink itself: seeded loss/jitter determinism, receiver
 *     telemetry classification (stationary delay vs. jitter vs. loss).
 *  B) SlaveSupervisor driven by link-derived feedback starvation: the
 *     monitor maps "N consecutive stale feedback polls" to the AL-status
 *     event the real stack would raise (WKC/sync loss -> error flag +
 *     SynchronizationError), then verifies suspend -> recover -> resume.
 *  C) FSoE: delayed (jittered) frame delivery must not break the CRC
 *     chain; slave->master and master->slave frame loss are exercised
 *     through the public prepareTxFrame/processRxFrame exchange and the
 *     documented resync/fail-safe behavior is asserted.
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include "tether/simulation/networks/CyclicFrameLink.hpp"
#include "tether/ethercat/SlaveSupervisor.hpp"
#include "tether/ethercat/Master.hpp"
#include "tether/ethercat/Slave.hpp"
#include "tether/fsoe/FSoEMasterConnection.hpp"
#include "tether/fsoe/FSoESlave.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <tuple>
#include <vector>

using namespace EtherCAT;
using namespace ::testing;
namespace SimNet = tether::simulation::network;
namespace FSoE = ::FSoE;

// ============================================================================
// A) CyclicFrameLink impairment
// ============================================================================

using Link = SimNet::CyclicFrameLink<int, double>;

static uint64_t link_drop_count_check(const SimNet::CyclicFrameLinkConfig& cfg) {
    Link link(cfg);
    for (uint64_t tick = 0; tick < 16000; tick += 16) {
        link.submitCommand(1, tick);
        link.ingestFeedback(1.0, tick);
    }
    return link.commandDropCount() + link.feedbackDropCount();
}

TEST(CyclicFrameLinkImpairment, DeterministicAcrossInstances) {
    SimNet::CyclicFrameLinkConfig cfg;
    cfg.commandDropProbability = 0.3;
    cfg.feedbackDropProbability = 0.3;
    cfg.commandJitterSec = 0.0002;
    cfg.feedbackJitterSec = 0.0002;
    cfg.seed = 1234;

    auto run = [&]() {
        Link link(cfg);
        std::vector<int> rxCommands;
        std::vector<uint64_t> rxFeedbackSeq;
        for (uint64_t tick = 0; tick < 16000; tick += 16) {
            // master tick: submit command + ingest feedback
            link.submitCommand(static_cast<int>(tick / 16), tick);
            link.ingestFeedback(static_cast<double>(tick), tick);
            // fast ticks: receiver polls
            for (uint64_t ft = tick; ft < tick + 16; ++ft) {
                if (auto c = link.pollReceiverCommand(ft))
                    rxCommands.push_back(*c);
            }
            if (auto f = link.pollMasterFeedback(tick + 16))
                rxFeedbackSeq.push_back(link.latestMasterFeedback(tick + 16).sequence);
        }
        return std::make_pair(rxCommands, rxFeedbackSeq);
    };

    auto a = run(), b = run();
    EXPECT_EQ(a.first, b.first) << "command stream differs across instances";
    EXPECT_EQ(a.second, b.second) << "feedback stream differs";
    EXPECT_FALSE(a.first.empty());
    EXPECT_GT(link_drop_count_check(cfg), 0u);
}

TEST(CyclicFrameLinkImpairment, TotalFeedbackLossStarvesMaster) {
    SimNet::CyclicFrameLinkConfig cfg;
    cfg.feedbackDropProbability = 1.0;
    Link link(cfg);

    for (uint64_t tick = 0; tick < 16000; tick += 16) {
        link.ingestFeedback(1.0, tick);
        EXPECT_FALSE(link.pollMasterFeedback(tick + 16).has_value());
    }
    EXPECT_EQ(link.feedbackDropCount(), 1000u);
    // Cached feedback (never primed -> invalid) stays invalid; age grows
    // only for primed feedback, so prime once and watch it age.
    Link link2(cfg);
    link2.primeFeedback(42.0, 0);
    for (uint64_t tick = 0; tick < 16000; tick += 16) {
        link2.ingestFeedback(1.0, tick);   // all dropped
        link2.pollMasterFeedback(tick + 16);
    }
    const auto fb = link2.latestMasterFeedback(16000);
    EXPECT_TRUE(fb.valid);
    EXPECT_GT(fb.ageSec, 0.5) << "stale feedback age " << fb.ageSec;
}

TEST(CyclicFrameLinkImpairment, TotalCommandLossStarvesReceiver) {
    SimNet::CyclicFrameLinkConfig cfg;
    cfg.commandDropProbability = 1.0;
    Link link(cfg);
    link.primeReceiverOutput(0);

    for (uint64_t tick = 0; tick < 16000; tick += 16) {
        link.submitCommand(7, tick);
        for (uint64_t ft = tick; ft < tick + 16; ++ft)
            EXPECT_FALSE(link.pollReceiverCommand(ft).has_value());
    }
    EXPECT_EQ(link.commandDropCount(), 1000u);
    const auto tel = link.receiverOutputTelemetry(16000);
    EXPECT_TRUE(tel.valid);            // primed output still "applied"
    EXPECT_FALSE(tel.intervalValid);   // but no cyclic application ever ran
    EXPECT_GT(tel.updateAgeSec, 0.5);
}

TEST(CyclicFrameLinkImpairment, JitterCausesIntervalWander) {
    auto intervals = [](double jitterSec) {
        SimNet::CyclicFrameLinkConfig cfg;
        cfg.commandJitterSec = jitterSec;
        cfg.seed = 77;
        Link link(cfg);
        link.primeReceiverOutput(0);
        std::vector<double> iv;
        double prevTick = -1;
        for (uint64_t ft = 0; ft < 16000; ++ft) {
            if (ft % 16 == 0) link.submitCommand(1, ft);
            if (link.pollReceiverCommand(ft)) {
                if (prevTick >= 0)
                    iv.push_back(static_cast<double>(ft - prevTick) /
                                 cfg.torqueTickHz);
                prevTick = static_cast<double>(ft);
            }
        }
        return iv;
    };

    const auto clean = intervals(0.0);
    const auto jit = intervals(0.0004);  // ±400 µs at 16 kHz -> ±6 ticks
    ASSERT_GT(clean.size(), 100u);
    ASSERT_GT(jit.size(), 100u);

    auto spread = [](const std::vector<double>& v) {
        return *std::max_element(v.begin(), v.end()) -
               *std::min_element(v.begin(), v.end());
    };
    EXPECT_LT(spread(clean), 1e-9) << "clean link interval must be stationary";
    EXPECT_GT(spread(jit), 0.0001)
        << "jittered link must show interval wander";
}

TEST(CyclicFrameLinkImpairment, FixedDelayKeepsIntervalStationary) {
    // Contract: fixed transport delay shifts phase, not the application
    // interval — telemetry must NOT classify it as jitter.
    SimNet::CyclicFrameLinkConfig cfg;
    cfg.fixedCommandDelaySec = 0.003;  // 3 ms fixed, no jitter
    Link link(cfg);
    link.primeReceiverOutput(0);

    std::vector<double> iv;
    double prevTick = -1;
    for (uint64_t ft = 0; ft < 16000; ++ft) {
        if (ft % 16 == 0) link.submitCommand(1, ft);
        if (link.pollReceiverCommand(ft)) {
            if (prevTick >= 0)
                iv.push_back(static_cast<double>(ft - prevTick) /
                             cfg.torqueTickHz);
            prevTick = static_cast<double>(ft);
        }
    }
    ASSERT_GT(iv.size(), 50u);
    for (double v : iv)
        EXPECT_NEAR(v, 0.001, 1e-9) << "fixed delay leaked into interval";
}

TEST(CyclicFrameLinkImpairment, PartialLossAgesFeedbackAndSkipsSequence) {
    SimNet::CyclicFrameLinkConfig cfg;
    cfg.feedbackDropProbability = 0.5;
    cfg.seed = 99;
    Link link(cfg);
    link.primeFeedback(0.0, 0);

    // Sample the cached-feedback view EVERY cycle — on dropped cycles the
    // cache keeps the last good frame and its age/sequence must show it.
    std::vector<uint64_t> seqTrail;
    double maxAge = 0.0;
    uint64_t lastSeq = 0;
    int stalls = 0;
    for (uint64_t tick = 0; tick < 16000; tick += 16) {
        link.ingestFeedback(1.0, tick);
        link.pollMasterFeedback(tick + 16);
        const auto fb = link.latestMasterFeedback(tick + 16);
        ASSERT_TRUE(fb.valid);
        maxAge = std::max(maxAge, fb.ageSec);
        seqTrail.push_back(fb.sequence);
        if (fb.sequence == lastSeq) ++stalls;
        lastSeq = fb.sequence;
    }
    const uint64_t drops = link.feedbackDropCount();
    EXPECT_GT(drops, 0u);
    EXPECT_LT(drops, 1000u);
    // The cached sequence must stall on drops and jump over the gap when
    // the next frame lands — never silently contiguous.
    EXPECT_GT(stalls, 0);
    bool sawJump = false;
    for (size_t i = 1; i < seqTrail.size(); ++i)
        if (seqTrail[i] > seqTrail[i - 1] + 1) sawJump = true;
    EXPECT_TRUE(sawJump) << "no sequence gap observed under 50% loss";
    // p=0.5 over 1000 frames: a run of >=6 consecutive drops is
    // near-certain -> cached feedback ages well beyond one master period.
    EXPECT_GT(maxAge, 0.005) << "maxAge " << maxAge;
}

// ============================================================================
// B) SlaveSupervisor driven by link-derived feedback starvation
// ============================================================================

class MockRecoveryHandler : public ISlaveRecoveryHandler {
public:
    MOCK_METHOD(bool, reinitializeSlave, (uint16_t slave_index), (override));
};

class RecordingEventListener : public IRecoveryEventListener {
public:
    void onRecoveryEvent(const RecoveryEvent& event) override {
        std::lock_guard<std::mutex> lock(mutex_);
        events_.push_back({event.type, event.slave_index,
                           event.al_status_code, event.attempt});
    }
    std::vector<std::tuple<RecoveryEventType, uint16_t, uint16_t, int>> events() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return events_;
    }
    mutable std::mutex mutex_;
    std::vector<std::tuple<RecoveryEventType, uint16_t, uint16_t, int>> events_;
};

class SupervisorLinkFixture : public ::testing::Test {
protected:
    void SetUp() override {
        master_.setPreopRetryConfig(1, 3, 1, 1);
        master_.setSiiTimeoutMs(1);
        al_state_.store(0x01, std::memory_order_relaxed);
        master_.setApwrTestCallback([this](uint16_t, uint16_t ado,
                                           const void* data, uint16_t len,
                                           unsigned int) {
            if (ado == 0x0120 && data && len >= 2) {
                uint16_t val = *static_cast<const uint16_t*>(data);
                al_state_.store(val & 0x0F, std::memory_order_relaxed);
            }
            return true;
        });
        master_.setAprdTestCallback([this](uint16_t, uint16_t ado, void* out,
                                           uint16_t len, unsigned int) {
            if (out && len >= 2 && (ado == 0x0130 || ado == 0x0134)) {
                uint8_t* p = static_cast<uint8_t*>(out);
                p[0] = static_cast<uint8_t>(al_state_.load(std::memory_order_relaxed));
                p[1] = 0;
            }
            return true;
        });
        master_.initSlaves(2);
        master_.statusPoller().init(2);
        auto& sup = master_.slaveSupervisor();
        sup.init(2);

        RecoveryConfig cfg;
        cfg.enabled = true;
        cfg.max_attempts = 3;
        cfg.retry_delay_ms = 0;
        cfg.post_init_delay_ms = 0;
        cfg.poll_interval_ms = 50;
        cfg.stop_loop_during_recovery = false;
        sup.configure(cfg);
    }

    /**Attach handler + listener and start supervision. */
    void startSupervision(MockRecoveryHandler* handler) {
        auto& sup = master_.slaveSupervisor();
        sup.setRecoveryHandler(
            std::unique_ptr<ISlaveRecoveryHandler>(handler));
        sup.addEventListener(&listener_);
        ASSERT_TRUE(sup.start());
    }

    /**One master cycle through the lossy link; returns true while feedback
     * arrives fresh.  After `starveAfter` consecutive stale polls the
     * caller maps that to the AL event the stack would raise. */
    struct LinkMonitor {
        SimNet::CyclicFrameLinkConfig linkCfg;
        std::unique_ptr<Link> link;
        int staleCount = 0;
        int threshold = 3;

        explicit LinkMonitor(SimNet::CyclicFrameLinkConfig c)
            : linkCfg(c), link(std::make_unique<Link>(c)) {}

        /**Returns true if this cycle's feedback was fresh. */
        bool cycle(uint64_t masterTick) {
            link->ingestFeedback(1.0, masterTick);
            const bool fresh =
                link->pollMasterFeedback(masterTick + 16).has_value();
            staleCount = fresh ? 0 : staleCount + 1;
            return fresh;
        }
    };

    Master master_;
    std::atomic<uint16_t> al_state_{0x01};
    RecordingEventListener listener_;
};

TEST_F(SupervisorLinkFixture, FeedbackStarvationTriggersRecovery) {
    auto& sup = master_.slaveSupervisor();
    auto handler = std::make_unique<MockRecoveryHandler>();
    LinkMonitor mon({});
    mon.linkCfg.feedbackDropProbability = 1.0;
    mon.link = std::make_unique<Link>(mon.linkCfg);

    bool suspendedDuringRecovery = false;
    EXPECT_CALL(*handler, reinitializeSlave(0))
        .WillOnce(Invoke([&](uint16_t) {
            suspendedDuringRecovery = sup.isSlaveSuspended(0);
            return true;
        }));
    startSupervision(handler.release());

    // Run master cycles; the link starves feedback completely.
    SlaveStatusEvent ev{};
    ev.slave_index = 0;
    ev.old_state = SlaveState::OP;
    ev.new_state = SlaveState::OP;
    ev.old_al_status = 0x08;  // OP, no error
    ev.new_al_status = 0x18;  // OP + error flag
    ev.old_error_flag = false;
    ev.new_error_flag = true;
    ev.al_status_code = static_cast<uint16_t>(ALStatusCode::SynchronizationError);

    for (uint64_t tick = 0; tick < 16000; tick += 16) {
        mon.cycle(tick);
        if (mon.staleCount == mon.threshold) {
            sup.handleStatusEvent(ev);   // synchronous recovery
            break;
        }
    }
    EXPECT_TRUE(suspendedDuringRecovery)
        << "handler ran without the slave being suspended";
    EXPECT_EQ(sup.slaveState(0), SlaveRecoveryState::Normal);
    EXPECT_FALSE(sup.isSlaveSuspended(0));
    // attempt_count resets to 0 on success — verify the attempt via the
    // RecoverySucceeded event payload instead.
    const auto evs = listener_.events();
    auto succ = std::find_if(evs.begin(), evs.end(),
        [&](const auto& e) { return std::get<0>(e) == RecoveryEventType::RecoverySucceeded; });
    ASSERT_NE(succ, evs.end());
    EXPECT_EQ(std::get<3>(*succ), 1);
    auto hasOrdered = [&](RecoveryEventType a, RecoveryEventType b) {
        auto ta = std::find_if(evs.begin(), evs.end(),
            [&](const auto& e) { return std::get<0>(e) == a; });
        auto tb = std::find_if(evs.begin(), evs.end(),
            [&](const auto& e) { return std::get<0>(e) == b; });
        return ta != evs.end() && tb != evs.end() && ta < tb;
    };
    // Suspension/resume events bracket the recovery attempt; the success
    // event is dispatched after SlaveResumed in the current implementation.
    EXPECT_TRUE(hasOrdered(RecoveryEventType::CriticalDetected,
                           RecoveryEventType::RecoveryStarted));
    EXPECT_TRUE(hasOrdered(RecoveryEventType::RecoveryStarted,
                           RecoveryEventType::SlaveResumed));
    EXPECT_TRUE(hasOrdered(RecoveryEventType::SlaveResumed,
                           RecoveryEventType::RecoverySucceeded));
}

TEST_F(SupervisorLinkFixture, HealthyLinkDoesNotTriggerRecovery) {
    auto& sup = master_.slaveSupervisor();
    auto handler = std::make_unique<MockRecoveryHandler>();
    EXPECT_CALL(*handler, reinitializeSlave(_)).Times(0);
    startSupervision(handler.release());

    LinkMonitor mon({});   // no loss
    for (uint64_t tick = 0; tick < 1600; tick += 16) {
        EXPECT_TRUE(mon.cycle(tick));
        EXPECT_EQ(mon.staleCount, 0);
    }
    EXPECT_EQ(sup.slaveState(0), SlaveRecoveryState::Normal);
    EXPECT_EQ(sup.slaveState(1), SlaveRecoveryState::Normal);
    EXPECT_TRUE(listener_.events().empty());
}

// ============================================================================
// C) FSoE under frame loss / jitter
// ============================================================================

namespace {

FSoE::MasterConnectionConfig makeMasterCfg(uint8_t inSize = 4,
                                           uint8_t outSize = 4) {
    FSoE::MasterConnectionConfig cfg{};
    cfg.slave_addr = 0x0100;
    cfg.slave_safety_addr = 0x0100;
    cfg.connection_id = 0x1234;
    cfg.master_addr = 0x0100;
    cfg.watchdog_timeout_ms = 200;
    cfg.conn_timeout_ms = 5000;
    cfg.input_size = inSize;
    cfg.output_size = outSize;
    cfg.fail_safe_values = {0xDE, 0xAD, 0xBE, 0xEF};
    cfg.auto_recovery_enabled = false;
    return cfg;
}

FSoE::FSoESlaveConfig makeSlaveCfg(uint8_t inSize = 4, uint8_t outSize = 4,
                                   bool crcResync = false) {
    FSoE::FSoESlaveConfig cfg{};
    cfg.slaveAddress = 0x0100;
    cfg.connectionId = 0x1234;
    cfg.safetyAddress = 0x0100;
    cfg.safetyLevel = FSoE::SIL::SIL2;
    cfg.watchdogTimeoutMs = 200;
    cfg.connectionTimeoutMs = 5000;
    cfg.sessionTimeoutMs = 10000;
    cfg.safeInputSize = inSize;
    cfg.safeOutputSize = outSize;
    cfg.autoRecoveryEnabled = false;
    cfg.crcResyncEnabled = crcResync;
    cfg.failSafeInputs = {0xAA, 0xBB, 0xCC, 0xDD};
    cfg.failSafeOutputs = {0xDE, 0xAD, 0xBE, 0xEF};
    return cfg;
}

void advanceToData(FSoE::FSoEMasterConnection& conn, FSoE::FSoESlave& slave,
                   uint64_t& now, int maxCycles = 30) {
    now = 0;
    for (int i = 0; i < maxCycles; ++i) {
        now += 15;
        conn.exchangeWith(slave, now);
        if (conn.isOperational() && slave.isOperational()) break;
    }
    ASSERT_TRUE(conn.isOperational());
    ASSERT_TRUE(slave.isOperational());
}

/**Manual exchange with independent drop control per direction.
 * dropTx: master->slave frame never reaches the slave (no response).
 * dropRx: slave->master frame is prepared (slave chain advances) but
 *         never delivered to the master. */
struct LossyExchangeResult {
    bool txDelivered = false;
    bool rxDelivered = false;
    bool slaveAccepted = false;
    bool masterAccepted = false;
};

LossyExchangeResult lossyExchange(FSoE::FSoEMasterConnection& conn,
                                  FSoE::FSoESlave& slave, uint64_t now,
                                  bool dropTx, bool dropRx) {
    LossyExchangeResult r;
    conn.update(now);
    slave.update(now);
    std::array<uint8_t, 64> tx{}, rx{};
    const size_t tx_len = conn.prepareTxFrame(tx.data(), tx.size());
    if (tx_len == 0) return r;
    if (dropTx) return r;                    // frame lost on the wire
    r.txDelivered = true;
    r.slaveAccepted = slave.processRxFrame(tx.data(), tx_len);
    if (!r.slaveAccepted) return r;
    const size_t rx_len = slave.prepareTxFrame(rx.data(), rx.size());
    if (rx_len == 0) return r;
    if (dropRx) return r;                    // response lost on the wire
    r.rxDelivered = true;
    r.masterAccepted = conn.processRxFrame(rx.data(), rx_len);
    return r;
}

} // namespace

TEST(FSoEFrameImpairment, TimestampJitterDoesNotBreakChain) {
    // Jitter model that matches the synchronous exchange API: frame
    // *delivery order* is fixed (the CRC chain is lock-step bidirectional),
    // but the timestamps seen by update() jitter within the cycle.  Timing
    // noise must not cause rejections or resyncs.
    FSoE::FSoEMasterConnection conn(makeMasterCfg());
    conn.initialize();
    conn.startConnection();
    FSoE::FSoESlave slave(makeSlaveCfg());
    slave.initialize();

    uint64_t now = 0;
    advanceToData(conn, slave, now);

    // Deterministic ±6 ms timestamp jitter (well under the 200 ms
    // watchdog), alternating sign every cycle.
    int rejected = 0;
    for (int cycle = 0; cycle < 60; ++cycle) {
        const int64_t jitter = (cycle % 2 == 0) ? 6 : -6;
        now = static_cast<uint64_t>(
            static_cast<int64_t>(now) + 15 + jitter);
        if (!conn.exchangeWith(slave, now)) ++rejected;
    }
    EXPECT_EQ(rejected, 0) << "timestamp jitter caused exchange failures";
    EXPECT_TRUE(conn.isOperational());
    EXPECT_TRUE(slave.isOperational());
}

TEST(FSoEFrameImpairment, MasterToSlaveLossWithoutResyncStaysBroken) {
    // Baseline: with crcResync disabled, a master->slave loss burst leaves
    // the slave's RX CRC chain diverged — every subsequent frame is
    // rejected and the connection fails safe.  This documents WHY the
    // resync mode exists.
    FSoE::FSoEMasterConnection conn(makeMasterCfg());
    conn.initialize();
    conn.startConnection();
    FSoE::FSoESlave slave(makeSlaveCfg(4, 4, /*crcResync=*/false));
    slave.initialize();

    uint64_t now = 0;
    advanceToData(conn, slave, now);

    for (int i = 0; i < 3; ++i) {
        now += 15;
        lossyExchange(conn, slave, now, /*dropTx=*/true, false);
    }
    int accepted = 0;
    for (int i = 0; i < 40; ++i) {
        now += 15;
        if (lossyExchange(conn, slave, now, false, false).slaveAccepted)
            ++accepted;
    }
    EXPECT_EQ(accepted, 0)
        << "slave recovered without resync — test premise broken";
}

TEST(FSoEFrameImpairment, MasterToSlaveLossResyncsWhenEnabled) {
    // The point of crcResyncEnabled: after a master->slave loss burst the
    // slave solves the CRC seed from the next valid frame and resumes the
    // chain instead of rejecting forever.
    FSoE::FSoEMasterConnection conn(makeMasterCfg());
    conn.initialize();
    conn.startConnection();
    FSoE::FSoESlave slave(makeSlaveCfg(4, 4, /*crcResync=*/true));
    slave.initialize();

    uint64_t now = 0;
    advanceToData(conn, slave, now);

    for (int i = 0; i < 3; ++i) {
        now += 15;
        lossyExchange(conn, slave, now, /*dropTx=*/true, false);
    }

    int accepted = 0, firstAcceptedAt = -1;
    for (int i = 0; i < 80; ++i) {
        now += 15;
        if (lossyExchange(conn, slave, now, false, false).slaveAccepted) {
            if (firstAcceptedAt < 0) firstAcceptedAt = i;
            ++accepted;
        }
    }
    std::cout << "resync test: accepted=" << accepted
              << "/80 firstAt=" << firstAcceptedAt
              << " connOp=" << conn.isOperational()
              << " slaveOp=" << slave.isOperational() << "\n";
    EXPECT_GT(accepted, 40)
        << "crcResyncEnabled slave did not recover after TX loss burst";
}

TEST(FSoEFrameImpairment, MasterToSlaveLossIsDetected) {
    // Dropping master->slave frames leaves the slave's RX sequence/CRC
    // chain stale; the next delivered frame must not be silently accepted
    // as if nothing happened.
    FSoE::FSoEMasterConnection conn(makeMasterCfg());
    conn.initialize();
    conn.startConnection();
    FSoE::FSoESlave slave(makeSlaveCfg());
    slave.initialize();

    uint64_t now = 0;
    advanceToData(conn, slave, now);
    ASSERT_TRUE(conn.isOperational() && slave.isOperational());

    // Lose 3 consecutive master->slave frames.
    for (int i = 0; i < 3; ++i) {
        now += 15;
        auto r = lossyExchange(conn, slave, now, /*dropTx=*/true,
                               /*dropRx=*/false);
        EXPECT_FALSE(r.txDelivered);
    }
    // Resume delivery: the slave sees a sequence gap.
    now += 15;
    auto r = lossyExchange(conn, slave, now, false, false);
    std::cout << "after TX loss burst: slaveAccepted=" << r.slaveAccepted
              << " masterAccepted=" << r.masterAccepted
              << " connOp=" << conn.isOperational()
              << " slaveOp=" << slave.isOperational() << "\n";

    // Run a recovery window: either the stack resyncs or the watchdog
    // declares the connection dead — both are acceptable *documented*
    // outcomes; silent acceptance of the gap is not.
    int acceptedAfter = 0, rejectedAfter = 0;
    for (int i = 0; i < 40; ++i) {
        now += 15;
        auto rr = lossyExchange(conn, slave, now, false, false);
        if (rr.slaveAccepted) ++acceptedAfter;
        else ++rejectedAfter;
    }
    std::cout << "post-loss: slaveAccepted=" << acceptedAfter
              << " slaveRejected=" << rejectedAfter
              << " connOp=" << conn.isOperational()
              << " slaveOp=" << slave.isOperational() << "\n";
    // The gap must surface somewhere: rejections, watchdog fail-safe, or
    // explicit resync — never a clean pass-through.
    EXPECT_TRUE(rejectedAfter > 0 || !conn.isOperational() ||
                !slave.isOperational() || acceptedAfter == 0)
        << "TX frame loss passed through silently";
}

TEST(FSoEFrameImpairment, SlaveToMasterLossSurfacesOnMaster) {
    // Dropping slave->master frames: the slave keeps advancing its TX
    // chain; the master misses sequence numbers. Verify the master-side
    // behavior (rejection / watchdog / resync) is observable, and that a
    // CRC-resync-enabled slave still serves valid frames afterwards.
    FSoE::FSoEMasterConnection conn(makeMasterCfg());
    conn.initialize();
    conn.startConnection();
    FSoE::FSoESlave slave(makeSlaveCfg(4, 4, /*crcResync=*/true));
    slave.initialize();

    uint64_t now = 0;
    advanceToData(conn, slave, now);
    ASSERT_TRUE(conn.isOperational() && slave.isOperational());

    for (int i = 0; i < 3; ++i) {
        now += 15;
        auto r = lossyExchange(conn, slave, now, false, /*dropRx=*/true);
        EXPECT_TRUE(r.slaveAccepted);
        EXPECT_FALSE(r.rxDelivered);
    }
    now += 15;
    auto r = lossyExchange(conn, slave, now, false, false);
    std::cout << "after RX loss burst: slaveAccepted=" << r.slaveAccepted
              << " masterAccepted=" << r.masterAccepted
              << " connOp=" << conn.isOperational()
              << " slaveOp=" << slave.isOperational() << "\n";

    int acceptedAfter = 0, rejectedAfter = 0;
    for (int i = 0; i < 60; ++i) {
        now += 15;
        auto rr = lossyExchange(conn, slave, now, false, false);
        if (rr.masterAccepted) ++acceptedAfter;
        else ++rejectedAfter;
    }
    std::cout << "post-RX-loss: masterAccepted=" << acceptedAfter
              << " masterRejected=" << rejectedAfter
              << " connOp=" << conn.isOperational()
              << " slaveOp=" << slave.isOperational() << "\n";
    // Same contract: the loss must surface (rejections / fail-safe /
    // resync), not pass silently.
    EXPECT_TRUE(rejectedAfter > 0 || !conn.isOperational() ||
                !slave.isOperational() || acceptedAfter == 0)
        << "RX frame loss passed through silently";
}
