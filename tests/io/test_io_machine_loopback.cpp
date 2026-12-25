/**
 * @file test_io_machine_loopback.cpp — Issue #53 (epic #43).
 *
 * End-to-end IO loopback: TetherIOClient → Session (MessagePipeTransport)
 * → SimulatedMachineStack (machine.cia402.v1) → SimulatedCiA402Fleet with
 * the dispatcher's motion-integration backend enabled, so MOVE/JOG
 * commands produce real axis motion instead of the legacy teleport.
 *
 * Covers the issue's acceptance list:
 *   - move command → verified motion (position integrates, settles,
 *     following error returns to ~0)
 *   - streaming telemetry freshness vs. plant state
 *   - interleaved function calls returning correlated results
 *   - fault injection: stalled axis → following-error fault → reset
 */

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "tether/io/CiA402Profile.hpp"
#include "tether/io/Session.hpp"
#include "tether/io/SimulatedMachineService.hpp"
#include "tether/io/TetherIOClient.hpp"
#include "tether/io/detail/TaggedWire.hpp"

#include "PipeTransport.hpp"

using namespace tether::io;
using namespace tether::io::testing;
namespace machine = tether::io::machine;
namespace cia402 = tether::io::cia402;
namespace td = tether::io::detail;

namespace {

constexpr uint64_t kXDriveSignal =
    cia402::SimulatedCiA402Fleet::kDriveSignalIdBase + 1;  // sim-axis-x
constexpr const char* kXAxis = "sim-axis-x";

void noopLogFn(const char*, const char*, ...) {}

TetherIOClient::FunctionArg farg(uint32_t key, ValueType type,
                                 std::vector<uint8_t> value) {
    TetherIOClient::FunctionArg a;
    a.key = key;
    a.type = type;
    a.value = std::move(value);
    return a;
}

std::vector<uint8_t> stringArray(const std::vector<std::string>& values) {
    std::vector<std::vector<uint8_t>> elements;
    for (const auto& v : values) elements.push_back(td::fieldString(v));
    return td::encodeArray(elements);
}

std::vector<uint8_t> u64Array(const std::vector<uint64_t>& values) {
    std::vector<std::vector<uint8_t>> elements;
    for (const auto& v : values) elements.push_back(td::fieldScalar(v));
    return td::encodeArray(elements);
}

std::vector<uint8_t> commandRequest(std::string_view uuid, uint64_t token,
                                    uint8_t action,
                                    const std::vector<std::string>& targets,
                                    const std::vector<uint64_t>& generations,
                                    const std::vector<uint8_t>& parameters = {}) {
    return td::encodeTagged({
        {1, td::fieldString(uuid)},
        {2, td::fieldString("machine")},
        {3, td::fieldScalar(token)},
        {4, td::fieldScalar(action)},
        {5, stringArray(targets)},
        {6, u64Array(generations)},
        {7, td::fieldScalar<uint64_t>(60'000'000)},
        {9, td::fieldBytes(parameters)},
    });
}

struct Receipt {
    std::string uuid;
    uint8_t state = 0xFF;
    std::string message;
    std::string operationId;
};

Receipt decodeReceipt(const std::vector<uint8_t>& bytes) {
    std::map<uint32_t, std::vector<uint8_t>> fields;
    Receipt r;
    if (!td::parseTagged(bytes, fields)) return r;
    td::getString(fields[1], r.uuid);
    td::getScalar(fields[2], r.state);
    td::getString(fields[3], r.message);
    td::getString(fields[4], r.operationId);
    return r;
}

} // namespace

class MachineLoopbackTest : public ::testing::Test {
protected:
    void SetUp() override {
        graph_ = cia402::machineProfileSchemaGraph();
        ASSERT_TRUE(cia402::SimulatedCiA402Fleet::installSchemas(graph_, catalog_));
        ASSERT_TRUE(stack_.fleet.registerSignals(registry_, catalog_));
        ASSERT_TRUE(stack_.install(registry_, catalog_));
        stack_.dispatcher.enableAxisMotion(/*maxVel=*/5000.0,
                                         /*maxAccel=*/50000.0,
                                         /*faultCounts=*/400);

        auto [clientEnd, serverEnd] = MessagePipeTransport::create();
        session_ = std::make_unique<Session>(
            std::move(serverEnd), registry_,
            [] { return cia402::simulated_fleet_detail::monotonicTimestampUs(); },
            noopLogFn, nullptr, nullptr, nullptr, nullptr, nullptr,
            Framing::None, nullptr, &catalog_);
        // Transport-authenticated operator identity (what a real
        // authenticated session would carry).
        machine::SessionIdentity id;
        id.sessionId = session_->sessionId();
        id.actor = "loopback-operator";
        id.source = "test";
        id.role = machine::Role::Operator;
        id.authenticated = true;
        session_->setIdentity(id);

        sessionThread_ = std::thread([this] { session_->run(); });
        client_ = std::make_unique<TetherIOClient>(std::move(clientEnd), 5000);
    }

    void TearDown() override {
        if (client_) client_->close();
        if (session_) session_->requestStop();
        if (sessionThread_.joinable()) sessionThread_.join();
    }

    uint64_t acquireToken() {
        auto r = client_->callFunction(
            machine::MachineService::kAuthorityAcquireFnId,
            {farg(1, ValueType::String, td::fieldString("machine")),
             farg(2, ValueType::U32, td::fieldScalar<uint32_t>(30'000))});
        EXPECT_TRUE(r.has_value()) << r.error().message;
        if (!r.has_value() || !r->success) return 0;
        std::map<uint32_t, std::vector<uint8_t>> fields;
        EXPECT_TRUE(td::parseTagged(r->returnValue, fields));
        bool granted = false;
        uint64_t token = 0;
        td::getBool(fields[1], granted);
        td::getScalar(fields[3], token);
        EXPECT_TRUE(granted);
        return token;
    }

    Receipt sendCommand(uint8_t action, uint64_t token,
                        const std::vector<std::string>& targets,
                        const std::vector<uint8_t>& parameters = {},
                        std::string_view uuid = "req-1") {
        std::vector<uint64_t> gens;
        for (const auto& t : targets) {
            auto d = readDriveRaw(t);
            gens.push_back(d ? d->stateGeneration : 0);
        }
        auto r = client_->callFunction(
            machine::MachineService::kCommandFnId,
            {farg(1, ValueType::Struct,
                  commandRequest(uuid, token, action, targets, gens, parameters))});
        EXPECT_TRUE(r.has_value()) << r.error().message;
        if (!r.has_value() || !r->success) return {};
        return decodeReceipt(r->returnValue);
    }

    std::optional<cia402::DriveSnapshotV1> readDriveRaw(
        std::string_view stableId) {
        // Map stableId -> signal index via fleet descriptor order.
        const auto& axes = stack_.fleet.descriptor().axes;
        for (size_t i = 0; i < axes.size(); ++i) {
            if (axes[i].stableId == stableId) {
                auto bytes = client_->getSignal(
                    cia402::SimulatedCiA402Fleet::kDriveSignalIdBase + i + 1);
                if (!bytes.has_value() || bytes->empty()) return std::nullopt;
                cia402::DriveSnapshotV1 snap{};
                BufReader reader(bytes->data(), bytes->size());
                if (!cia402::DriveSnapshotV1::decode(reader, snap))
                    return std::nullopt;
                return snap;
            }
        }
        return std::nullopt;
    }

    /// Advance the simulated axes and let the session thread observe the
    /// updated snapshots. Returns ticks executed.
    int tickMotionFor(double seconds, double dt = 0.005) {
        const int ticks = static_cast<int>(seconds / dt);
        for (int i = 0; i < ticks; ++i) {
            stack_.dispatcher.tickMotion(dt);
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        return ticks;
    }

    SchemaGraph graph_;
    SchemaCatalog catalog_;
    Registry registry_;
    machine::SimulatedMachineStack stack_;
    std::unique_ptr<Session> session_;
    std::unique_ptr<TetherIOClient> client_;
    std::thread sessionThread_;
};

TEST_F(MachineLoopbackTest, MoveToPositionProducesRealMotion) {
    const uint64_t token = acquireToken();
    ASSERT_NE(token, 0u);

    // Move X to +5000 counts.
    std::vector<uint8_t> params;
    params.push_back(2);  // tag 2 = i32 absolute position
    const int32_t target = 5000;
    for (int i = 0; i < 4; ++i)
        params.push_back(static_cast<uint8_t>(target >> (i * 8)));

    auto receipt = sendCommand(
        static_cast<uint8_t>(machine::Action::MoveToPosition), token,
        {kXAxis}, params, "move-x-1");
    EXPECT_EQ(receipt.state, 1u) << receipt.message;  // Accepted
    ASSERT_FALSE(receipt.operationId.empty());

    // Immediately after the command the axis must NOT be teleported:
    // the motion backend integrates actualPosition over time.
    auto early = readDriveRaw(kXAxis);
    ASSERT_TRUE(early.has_value());
    EXPECT_NEAR(early->actualPosition, 0, 200)
        << "axis teleported to target — motion backend not engaged";
    EXPECT_GT(std::abs(early->followingError), 1000);

    // Drive the sim until arrival (5000 cts @ 5000 cts/s ≈ 1.2 s incl. ramp).
    int ticks = 0;
    cia402::DriveSnapshotV1 snap{};
    for (int i = 0; i < 2000; ++i) {
        stack_.dispatcher.tickMotion(0.005);
        ++ticks;
        auto d = readDriveRaw(kXAxis);
        ASSERT_TRUE(d.has_value());
        snap = *d;
        if (snap.actualPosition == target && snap.actualVelocity == 0 &&
            snap.followingError == 0)
            break;
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    EXPECT_EQ(snap.actualPosition, target) << "after " << ticks << " ticks";
    EXPECT_EQ(snap.actualVelocity, 0);
    EXPECT_EQ(snap.followingError, 0);
    EXPECT_GT(ticks, 20) << "move completed suspiciously fast";
}

TEST_F(MachineLoopbackTest, JogMovesThenStops) {
    const uint64_t token = acquireToken();
    ASSERT_NE(token, 0u);

    // JogStart: tag 4 = i32 velocity (cts/s), tag 5 = u32 durationMs.
    std::vector<uint8_t> params;
    params.push_back(4);
    const int32_t vel = 1000;
    for (int i = 0; i < 4; ++i)
        params.push_back(static_cast<uint8_t>(vel >> (i * 8)));
    params.push_back(5);
    const uint32_t durMs = 60000;
    for (int i = 0; i < 4; ++i)
        params.push_back(static_cast<uint8_t>(durMs >> (i * 8)));

    auto start = sendCommand(
        static_cast<uint8_t>(machine::Action::JogStart), token, {kXAxis},
        params, "jog-x-1");
    EXPECT_EQ(start.state, 1u) << start.message;

    // 0.5 s of jogging at ~1000 cts/s.
    tickMotionFor(0.5);
    auto mid = readDriveRaw(kXAxis);
    ASSERT_TRUE(mid.has_value());
    EXPECT_GT(mid->actualPosition, 200)
        << "jog did not move the axis: pos=" << mid->actualPosition;
    EXPECT_NEAR(mid->actualVelocity, vel, 200);

    auto stop = sendCommand(
        static_cast<uint8_t>(machine::Action::JogStop), token, {kXAxis}, {},
        "jog-x-stop");
    EXPECT_EQ(stop.state, 1u) << stop.message;
    tickMotionFor(0.5);
    auto end = readDriveRaw(kXAxis);
    ASSERT_TRUE(end.has_value());
    EXPECT_LT(std::abs(end->actualVelocity), 100);
    const int32_t heldPos = end->actualPosition;
    tickMotionFor(0.3);
    auto later = readDriveRaw(kXAxis);
    ASSERT_TRUE(later.has_value());
    EXPECT_EQ(later->actualPosition, heldPos) << "axis drifted after jog stop";
}

TEST_F(MachineLoopbackTest, StreamTelemetryTracksPlantState) {
    const uint64_t token = acquireToken();
    ASSERT_NE(token, 0u);

    // Start a stream on the X drive snapshot signal.
    auto cfg = client_->configureStream({kXDriveSignal}, 20, 1);
    ASSERT_TRUE(cfg.has_value()) << cfg.error().message;
    ASSERT_TRUE(client_->startStream().has_value());

    std::atomic<int> rows{0};
    std::atomic<int32_t> lastPos{INT32_MIN};
    std::atomic<uint64_t> lastTs{0};
    client_->setStreamDataCallback([&](const ClientStreamRow& row) {
        if (row.values.empty() || row.values[0].size() < 64) return;
        const auto* p = row.values[0].data();
        uint64_t ts = 0;
        int32_t pos = 0;
        std::memcpy(&ts, p, 8);
        std::memcpy(&pos, p + 42, 4);  // actualPosition offset in snapshot
        lastTs.store(ts);
        lastPos.store(pos);
        ++rows;
    });

    // Move the axis while streaming.
    std::vector<uint8_t> params;
    params.push_back(2);
    const int32_t target = 3000;
    for (int i = 0; i < 4; ++i)
        params.push_back(static_cast<uint8_t>(target >> (i * 8)));
    auto receipt = sendCommand(
        static_cast<uint8_t>(machine::Action::MoveToPosition), token,
        {kXAxis}, params, "move-x-stream");
    EXPECT_EQ(receipt.state, 1u) << receipt.message;

    // Pump receives + advance sim; collect rows.
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
        stack_.dispatcher.tickMotion(0.005);
        client_->ping(0);  // drives the receive loop
        if (rows.load() >= 3 && lastPos.load() == target) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    client_->stopStream();

    EXPECT_GE(rows.load(), 3) << "stream produced too few rows";
    EXPECT_EQ(lastPos.load(), target)
        << "streamed telemetry did not converge to plant position";
    EXPECT_GT(lastTs.load(), 0u);
}

TEST_F(MachineLoopbackTest, InterleavedCallsReturnCorrelatedResults) {
    const uint64_t token = acquireToken();
    ASSERT_NE(token, 0u);

    // Move, then interleave operation/status/events calls — every result
    // must answer the request that was sent (feature-bit correlation).
    std::vector<uint8_t> params;
    params.push_back(2);
    const int32_t target = 1500;
    for (int i = 0; i < 4; ++i)
        params.push_back(static_cast<uint8_t>(target >> (i * 8)));
    auto mv = sendCommand(
        static_cast<uint8_t>(machine::Action::MoveToPosition), token,
        {kXAxis}, params, "move-x-corr");
    ASSERT_EQ(mv.state, 1u) << mv.message;

    bool sawOurOperation = false;
    for (int i = 0; i < 40 && !sawOurOperation; ++i) {
        stack_.dispatcher.tickMotion(0.005);
        // machine.operation.read for our op id.
        auto op = client_->callFunction(
            machine::MachineService::kOperationReadFnId,
            {farg(1, ValueType::String, td::fieldString(mv.operationId))});
        if (op.has_value() && op->success && !op->returnValue.empty()) {
            std::map<uint32_t, std::vector<uint8_t>> fields;
            if (td::parseTagged(op->returnValue, fields)) {
                std::string opId;
                td::getString(fields[1], opId);
                EXPECT_EQ(opId, mv.operationId)
                    << "operation.read returned a different operation";
                sawOurOperation = true;
            }
        }
        // Interleave an unrelated call — its result must stay its own.
        auto cfgStatus = client_->callFunction(
            machine::MachineService::kConfigStatusFnId, {});
        EXPECT_TRUE(cfgStatus.has_value());
        if (cfgStatus.has_value() && cfgStatus->success) {
            EXPECT_FALSE(cfgStatus->returnValue.empty());
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(sawOurOperation) << "operation.read never returned our op";
}

TEST_F(MachineLoopbackTest, StalledAxisFaultsThenRecovers) {
    const uint64_t token = acquireToken();
    ASSERT_NE(token, 0u);

    std::vector<uint8_t> params;
    params.push_back(2);
    const int32_t target = 8000;
    for (int i = 0; i < 4; ++i)
        params.push_back(static_cast<uint8_t>(target >> (i * 8)));
    auto mv = sendCommand(
        static_cast<uint8_t>(machine::Action::MoveToPosition), token,
        {kXAxis}, params, "move-x-stall");
    ASSERT_EQ(mv.state, 1u) << mv.message;

    // Let it get going, then stall the axis mechanically.
    tickMotionFor(0.2);
    stack_.dispatcher.stallAxis(kXAxis);

    // Following error must grow past the 400-count fault threshold.
    cia402::DriveSnapshotV1 faulted;
    bool sawFault = false;
    for (int i = 0; i < 200 && !sawFault; ++i) {
        stack_.dispatcher.tickMotion(0.005);
        auto d = readDriveRaw(kXAxis);
        ASSERT_TRUE(d.has_value());
        if (d->faultCode != 0 && d->ds402State == 7) {
            faulted = *d;
            sawFault = true;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    ASSERT_TRUE(sawFault) << "stalled axis never faulted";
    EXPECT_EQ(faulted.faultCode, 0x8611);
    EXPECT_GT(std::abs(faulted.followingError), 400);

    // Mechanical fix + CiA402 fault reset through the client.
    stack_.dispatcher.clearAxisStall(kXAxis);
    auto rst = sendCommand(
        static_cast<uint8_t>(machine::Action::FaultReset), token, {kXAxis},
        {}, "fault-reset-x");
    EXPECT_EQ(rst.state, 1u) << rst.message;
    auto healed = readDriveRaw(kXAxis);
    ASSERT_TRUE(healed.has_value());
    EXPECT_EQ(healed->faultCode, 0);
    EXPECT_NE(healed->ds402State, 7);
}
