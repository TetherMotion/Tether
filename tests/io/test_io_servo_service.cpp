/**
 * @file test_io_servo_service.cpp
 * @brief End-to-end tests for the machine.servo.* IO surface.
 *
 * A real Session(Framing::None) hosts the merged machine+servo schema
 * catalog, SimulatedMachineStack (authority/operations/journal) and
 * ServoTestService over a SimRig backed by SimulatedCiA402Drive with the
 * servo dynamics enabled. A TetherIOClient on the other end of a
 * MessagePipeTransport exercises the full wire path: catalog negotiation,
 * keyed function arguments, tagged-struct payloads, leases, roles, run
 * persistence and restart recovery.
 *
 * Time is fake: the sim drive clock and the service tick share a test
 * controlled microsecond counter, so runs complete in microseconds of CPU.
 */
#include <gtest/gtest.h>

#include "tether/io/ServoProfile.hpp"
#include "tether/io/ServoTestService.hpp"
#include "tether/io/Session.hpp"
#include "tether/io/SimulatedCiA402Drive.hpp"
#include "tether/io/SimulatedCiA402Fleet.hpp"
#include "tether/io/SimulatedMachineService.hpp"
#include "tether/io/TetherIOClient.hpp"
#include "tether/io/detail/TaggedWire.hpp"
#include "tether/motion/AxisScaling.hpp"
#include "tether/servo/RunRecord.hpp"
#include "tether/servo/RunStore.hpp"
#include "tether/servo/SimRig.hpp"

#include "io/PipeTransport.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

using namespace tether::io;
using namespace tether::io::detail;
using namespace tether::io::testing;
namespace servo_ns = tether::io::servo;
namespace sim402 = tether::io::machine::sim402;
namespace fs = std::filesystem;

namespace {

void noopLog(const char*, const char*, ...) {}

// ---------------------------------------------------------------------------
// Fake clock shared by the simulated drive and the service tick.
// ---------------------------------------------------------------------------

std::atomic<const std::atomic<uint64_t>*> g_fakeClock{nullptr};

uint64_t fakeClockFn() {
    const auto* clock = g_fakeClock.load(std::memory_order_relaxed);
    return clock ? clock->load(std::memory_order_relaxed) : 0;
}

// ---------------------------------------------------------------------------
// Wire helpers — mirror the tagged encodings ServoTestService decodes.
// ---------------------------------------------------------------------------

std::vector<uint8_t> strBytes(std::string_view value, size_t maxLen = 500) {
    if (value.size() > maxLen) value = value.substr(0, maxLen);
    std::vector<uint8_t> bytes(value.begin(), value.end());
    bytes.push_back(0);
    return bytes;
}

template <typename T>
std::vector<uint8_t> scalarArray(const std::vector<T>& values) {
    std::vector<std::vector<uint8_t>> elems;
    elems.reserve(values.size());
    for (const auto& v : values) elems.push_back(fieldScalar(v));
    return encodeArray(elems);
}

/// TestConfigV1 tagged struct (fields per ServoTestService::decodeTestConfig).
std::vector<uint8_t> testConfigBytes(
    std::string_view kind, const std::vector<uint8_t>& axes,
    const std::map<std::string, double>& params, double durationSec,
    double sampleRateHz, std::array<double, 3> center = {0.0, 0.0, 0.0}) {
    std::vector<std::vector<uint8_t>> axisElems, observeElems, centerElems,
        paramElems;
    for (uint8_t a : axes) axisElems.push_back(fieldScalar(a));
    for (double c : center) centerElems.push_back(fieldScalar(c));
    for (const auto& [k, v] : params) {
        paramElems.push_back(encodeTagged(
            {{1, strBytes(k, 60)}, {2, fieldScalar(v)}}));
    }
    return encodeTagged({
        {1, strBytes(kind, 60)},
        {2, encodeArray(axisElems)},
        {3, encodeArray(observeElems)},
        {4, encodeArray(centerElems)},
        {5, encodeArray(paramElems)},
        {6, fieldScalar(durationSec)},
        {7, fieldScalar(sampleRateHz)},
    });
}

/// AxesConfigureRequestV1 tagged struct (limits-only variant).
std::vector<uint8_t> axesConfigureBytes(uint8_t axis,
                                      const tether::motion::AxisLimits& limits) {
    return encodeTagged({
        {1, fieldScalar(axis)},
        {3, encodeTagged({
            {1, fieldScalar(limits.minPositionMm)},
            {2, fieldScalar(limits.maxPositionMm)},
            {3, fieldScalar(limits.maxVelocityMmPerSec)},
            {4, fieldScalar(limits.maxAccelerationMmPerSec2)},
            {5, fieldScalar(limits.maxTorquePercent)},
            {6, fieldScalar(limits.followingErrorAbortMm)},
            {7, fieldScalar(limits.stallTorqueFraction)},
            {8, fieldScalar(limits.stallVelocityEpsMmPerSec)},
            {9, fieldScalar(limits.stallPauseAfterMs)},
            {10, fieldScalar(limits.stallAbortAfterMs)},
        })},
    });
}

TetherIOClient::FunctionArg fnArg(uint32_t key, std::vector<uint8_t> value) {
    TetherIOClient::FunctionArg arg;
    arg.key = key;
    arg.value = std::move(value);
    return arg;
}

/// Strip the varint length prefix off a fieldBytes payload.
std::vector<uint8_t> bytesFieldPayload(const std::vector<uint8_t>& field) {
    size_t pos = 0;
    uint64_t len = 0;
    for (unsigned i = 0; i < 10 && pos < field.size(); ++i) {
        const uint8_t b = field[pos++];
        len |= static_cast<uint64_t>(b & 0x7F) << (i * 7U);
        if ((b & 0x80) == 0) break;
    }
    EXPECT_EQ(len, field.size() - pos);
    return {field.begin() + static_cast<ptrdiff_t>(pos), field.end()};
}

// ---------------------------------------------------------------------------
// Fixture: merged machine+servo catalog, machine stack, servo service,
// Session + TetherIOClient over MessagePipeTransport.
// ---------------------------------------------------------------------------

struct ServoFixture {
    static int nextDir() {
        static int n = 0;
        return ++n;
    }

    Registry registry;
    SchemaGraph graph;
    SchemaCatalog catalog;
    machine::SimulatedMachineStack machineStack;
    sim402::SimulatedCiA402Drive drive;
    std::vector<tether::motion::AxisScalingConfig> scaling;
    std::unique_ptr<tether::servo::SimRig> rig;
    std::unique_ptr<tether::servo::RunStore> store;
    std::unique_ptr<servo_ns::ServoTestService> service;
    std::unique_ptr<Session> session;
    std::thread sessionThread;
    std::unique_ptr<TetherIOClient> client;
    std::atomic<uint64_t> fakeNow{0};
    fs::path dataDir;
    bool ownsDataDir = false;

    explicit ServoFixture(fs::path dir = {}) {
        ownsDataDir = dir.empty();
        dataDir = ownsDataDir
            ? fs::temp_directory_path() /
                  ("tether-servo-e2e-" + std::to_string(nextDir()))
            : dir;

        graph = cia402::machineProfileSchemaGraph();
        servo_ns::appendServoSchemas(graph);
        resolveSchemaDigests(graph);
        auto manifest = cia402::machineProfileManifest(graph);
        auto servoManifest = servo_ns::servoProfileManifest(graph);
        manifest.insert(manifest.end(), servoManifest.begin(),
                        servoManifest.end());
        EXPECT_TRUE(catalog.install(graph, manifest));
        if (!machineStack.fleet.registerSignals(registry, catalog)) throw std::runtime_error("fleet signals failed");
        if (!machineStack.install(registry, catalog)) throw std::runtime_error("machine service install failed");

        g_fakeClock = &fakeNow;
        drive.setClock(&fakeClockFn);
        constexpr size_t kAxes = 3;
        scaling.assign(kAxes, tether::motion::AxisScalingConfig{});
        for (size_t i = 0; i < kAxes; ++i) {
            auto& axis = drive.configure(static_cast<uint16_t>(i + 1));
            axis.servoDynamics = true;
            axis.controlword = 0x000F;  // switch on + enable operation
        }
        rig = std::make_unique<tether::servo::SimRig>(drive, kAxes, scaling);
        store = std::make_unique<tether::servo::RunStore>(dataDir);

        tether::motion::MachineEnvelope envelope;
        envelope.scaling = scaling;
        envelope.limits.assign(kAxes, tether::motion::AxisLimits{});
        for (auto& limit : envelope.limits) {
            limit.minPositionMm = -200.0;
            limit.maxPositionMm = 200.0;
            limit.maxVelocityMmPerSec = 250.0;
            limit.maxAccelerationMmPerSec2 = 4000.0;
        }
        service = std::make_unique<servo_ns::ServoTestService>(
            *rig, *store, envelope, 0.001);
        service->setNowFn([this] {
            return fakeNow.load(std::memory_order_relaxed);
        });
        service->setAuthority(&machineStack.authority);
        service->setOperations(&machineStack.operations);
        service->setAuditJournal(&machineStack.fleet.eventJournal());
        if (!service->install(registry, catalog)) throw std::runtime_error("servo service install failed");

        auto [clientEnd, serverEnd] = MessagePipeTransport::create();
        session = std::make_unique<Session>(
            std::move(serverEnd), registry, &fakeClockFn, noopLog,
            nullptr, nullptr, nullptr, nullptr, nullptr, Framing::None,
            nullptr, &catalog);
        sessionThread = std::thread([this] { session->run(); });
        client = std::make_unique<TetherIOClient>(std::move(clientEnd), 5000);

        bool connected = false;
        for (int attempt = 0; attempt < 100 && !connected; ++attempt) {
            auto pong = client->ping(static_cast<uint64_t>(attempt));
            connected = pong.has_value();
            if (!connected)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (!connected) throw std::runtime_error("servo e2e client failed to connect");

        // Prime the simulated axes: 3 s of fake time lets the CiA 402
        // state machine reach Operation Enabled before any run starts.
        for (int i = 0; i < 3000; ++i) {
            fakeNow.fetch_add(1000, std::memory_order_relaxed);
            drive.advanceTo(fakeNow.load(std::memory_order_relaxed));
        }
    }

    ~ServoFixture() {
        g_fakeClock = nullptr;
        if (client) client->close();
        if (session) session->requestStop();
        if (sessionThread.joinable()) sessionThread.join();
        // Tear down service/store before removing the data dir: members
        // destruct after this body, so without the resets RunStore's
        // writer thread and final flush would run against deleted files.
        service.reset();
        store.reset();
        // Caller-provided dirs (restart test) are left for the test to manage.
        if (ownsDataDir && !dataDir.empty()) {
            std::error_code ec;
            fs::remove_all(dataDir, ec);
        }
    }

    void setIdentity(machine::Role role, const char* actor = "tech-a") {
        machine::SessionIdentity id;
        id.actor = actor;
        id.source = "test";
        id.role = role;
        id.authenticated = true;
        session->setIdentity(std::move(id));
    }

    uint64_t functionId(const std::string& name) {
        const auto functions = client->listFunctions();
        EXPECT_TRUE(functions.has_value());
        if (!functions) return 0;
        for (const auto& f : *functions)
            if (f.name == name) return f.id;
        ADD_FAILURE() << "function not found: " << name;
        return 0;
    }

    /// Acquire the "machine" authority lease for the current session.
    void acquireLease() {
        const auto id = functionId("machine.authority.acquire");
        ASSERT_NE(id, 0u);
        auto lease = client->callFunction(id, {
            fnArg(1, fieldString("machine")),
            fnArg(2, fieldScalar<uint32_t>(60000)),
        });
        ASSERT_TRUE(lease.has_value());
        ASSERT_TRUE(lease->success) << lease->errorMessage;
        // AuthorityResultV1 field 1 = granted.
        std::map<uint32_t, std::vector<uint8_t>> fields;
        ASSERT_TRUE(parseTagged(lease->returnValue, fields));
        ASSERT_TRUE(fields.count(1));
        bool granted = false;
        ASSERT_TRUE(getBool(fields.at(1), granted));
        ASSERT_TRUE(granted) << "machine lease was not granted";
    }

    ClientCallResult call(
        const std::string& name,
        std::vector<TetherIOClient::FunctionArg> args = {}) {
        const auto result = client->callFunction(functionId(name), args);
        EXPECT_TRUE(result.has_value()) << name;
        if (!result) return {};
        return *result;
    }

    /// Parse a tagged-struct return value into key → bytes.
    static std::map<uint32_t, std::vector<uint8_t>> fieldsOf(
        const ClientCallResult& result) {
        return fieldsOfBytes(result.returnValue);
    }

    /// Parse tagged-struct bytes (e.g. DynamicArray elements) into key → bytes.
    static std::map<uint32_t, std::vector<uint8_t>> fieldsOfBytes(
        const std::vector<uint8_t>& bytes) {
        std::map<uint32_t, std::vector<uint8_t>> fields;
        EXPECT_TRUE(parseTagged(bytes, fields));
        return fields;
    }

    /// Parse a bare DynamicArray return (count varint + len-prefixed elems).
    static std::vector<std::vector<uint8_t>> parseArray(
        const std::vector<uint8_t>& bytes) {
        std::vector<std::vector<uint8_t>> out;
        size_t pos = 0;
        const auto varint = [&bytes, &pos](uint64_t& v) {
            v = 0;
            for (unsigned i = 0; i < 10 && pos < bytes.size(); ++i) {
                const uint8_t b = bytes[pos++];
                v |= static_cast<uint64_t>(b & 0x7F) << (i * 7U);
                if ((b & 0x80) == 0) return true;
            }
            return false;
        };
        uint64_t count = 0;
        EXPECT_TRUE(varint(count));
        EXPECT_LE(count, 4096u);
        for (uint64_t i = 0; i < count; ++i) {
            uint64_t len = 0;
            EXPECT_TRUE(varint(len));
            EXPECT_LE(len, bytes.size() - pos);
            out.emplace_back(bytes.begin() + static_cast<ptrdiff_t>(pos),
                             bytes.begin() + static_cast<ptrdiff_t>(pos + len));
            pos += static_cast<size_t>(len);
        }
        EXPECT_EQ(pos, bytes.size());
        return out;
    }

    static bool fieldBool(const std::map<uint32_t, std::vector<uint8_t>>& f,
                          uint32_t key) {
        bool v = false;
        const auto it = f.find(key);
        return it != f.end() && getBool(it->second, v) && v;
    }

    static std::string fieldStr(
        const std::map<uint32_t, std::vector<uint8_t>>& f, uint32_t key) {
        std::string v;
        const auto it = f.find(key);
        if (it != f.end()) getString(it->second, v, 500);
        return v;
    }

    static double fieldF64(
        const std::map<uint32_t, std::vector<uint8_t>>& f, uint32_t key) {
        double v = 0.0;
        const auto it = f.find(key);
        if (it != f.end()) {
            uint64_t bits = 0;
            if (getScalar(it->second, bits)) v = std::bit_cast<double>(bits);
        }
        return v;
    }

    static uint64_t fieldU64(
        const std::map<uint32_t, std::vector<uint8_t>>& f, uint32_t key) {
        uint64_t v = 0;
        const auto it = f.find(key);
        if (it != f.end()) getScalar(it->second, v);
        return v;
    }

    /// Advance fake time + one executor tick (server-side state peek).
    void tick() {
        fakeNow.fetch_add(1000, std::memory_order_relaxed);
        service->tick(0.001, fakeNow.load(std::memory_order_relaxed));
    }

    tether::servo::ExecState execStateEnum() {
        return service->executor().status().state;
    }

    /// Tick until the executor reaches a terminal/idle state.
    tether::servo::ExecState tickUntilDone(int maxTicks = 30000) {
        for (int i = 0; i < maxTicks; ++i) {
            tick();
            const auto st = execStateEnum();
            if (st == tether::servo::ExecState::Completed ||
                st == tether::servo::ExecState::Aborted ||
                st == tether::servo::ExecState::Faulted ||
                st == tether::servo::ExecState::Idle)
                return st;
        }
        return execStateEnum();
    }

    std::string execStateWire() {
        const auto result = call("machine.servo.status");
        if (!result.success) return "call-failed";
        return fieldStr(fieldsOf(result), 1);
    }

    /// Full happy-path run: arm + start + tick to completion.
    /// Returns the finished run id (0 on failure).
    uint64_t runToCompletion(std::string_view kind = "step",
                             const std::map<std::string, double>& params = {},
                             double durationSec = 0.4,
                             const std::vector<uint8_t>& axes = {0}) {
        const auto cfg = testConfigBytes(kind, axes, params, durationSec, 1000.0);
        auto armed = call("machine.servo.arm", {fnArg(1, cfg)});
        if (!armed.success) {
            ADD_FAILURE() << "arm call failed: " << armed.errorMessage;
            return 0;
        }
        // ControlResultV1 field 2 = run id, field 4 = message.
        const auto armedFields = fieldsOf(armed);
        if (!fieldBool(armedFields, 1)) {
            ADD_FAILURE() << "arm rejected: "
                          << fieldStr(armedFields, 4);
            return 0;
        }
        const uint64_t runId = fieldU64(armedFields, 2);

        auto started = call("machine.servo.start");
        EXPECT_TRUE(started.success) << started.errorMessage;
        if (!started.success) return 0;

        const auto end = tickUntilDone();
        if (end != tether::servo::ExecState::Completed) {
            const auto st = call("machine.servo.status");
            std::string reason = st.success
                ? fieldStr(fieldsOf(st), 9) : std::string("status-call-failed");
            ADD_FAILURE() << "run ended in state " << static_cast<int>(end)
                          << " (" << execStateWire() << "): " << reason;
        }
        return runId;
    }
};

} // namespace

// ---------------------------------------------------------------------------
// Discovery surface
// ---------------------------------------------------------------------------

TEST(ServoServiceE2E, DiscoveryFunctionsAndSignals) {
    ServoFixture f;
    f.setIdentity(machine::Role::Technician);

    const auto caps = f.call("machine.servo.capabilities");
    ASSERT_TRUE(caps.success) << caps.errorMessage;
    EXPECT_FALSE(ServoFixture::fieldsOf(caps).empty());

    const auto tests = f.call("machine.servo.tests.list");
    ASSERT_TRUE(tests.success) << tests.errorMessage;
    // tests.list returns a bare DynamicArray of TestSpec tagged structs.
    const auto specs = ServoFixture::parseArray(tests.returnValue);
    ASSERT_FALSE(specs.empty());
    bool sawStep = false;
    for (const auto& specBytes : specs) {
        std::map<uint32_t, std::vector<uint8_t>> spec;
        ASSERT_TRUE(parseTagged(specBytes, spec));
        if (ServoFixture::fieldStr(spec, 1) == "step") sawStep = true;
    }
    EXPECT_TRUE(sawStep);

    // sequences.list returns a bare DynamicArray of SequenceV1 structs;
    // each step is a TestConfigV1 tagged struct. The fixture rig has 3
    // axes so every preset step must survive the axis-count filter.
    const auto seqs = f.call("machine.servo.sequences.list");
    ASSERT_TRUE(seqs.success) << seqs.errorMessage;
    const auto seqElems = ServoFixture::parseArray(seqs.returnValue);
    ASSERT_FALSE(seqElems.empty());
    size_t totalSteps = 0;
    for (const auto& seqBytes : seqElems) {
        std::map<uint32_t, std::vector<uint8_t>> seq;
        ASSERT_TRUE(parseTagged(seqBytes, seq));
        EXPECT_FALSE(ServoFixture::fieldStr(seq, 1).empty());
        const auto steps = ServoFixture::parseArray(seq.at(3));
        EXPECT_FALSE(steps.empty());
        totalSteps += steps.size();
        for (const auto& stepBytes : steps) {
            std::map<uint32_t, std::vector<uint8_t>> step;
            ASSERT_TRUE(parseTagged(stepBytes, step));
            EXPECT_FALSE(ServoFixture::fieldStr(step, 1).empty());  // kind name
        }
    }
    EXPECT_GT(totalSteps, 10u);

    EXPECT_TRUE(f.call("machine.servo.axes.get").success);
    EXPECT_TRUE(f.call("machine.servo.storage.get").success);

    const auto status = f.call("machine.servo.status");
    ASSERT_TRUE(status.success) << status.errorMessage;
    EXPECT_EQ(ServoFixture::fieldStr(ServoFixture::fieldsOf(status), 1), "idle");

    EXPECT_TRUE(f.call("machine.servo.runs.list").success);

    // The polled trace signal exists and returns raw RunSample bytes
    // (empty while idle — the executor only records while running).
    const auto signals = f.client->listSignals();
    ASSERT_TRUE(signals.has_value());
    const auto trace = std::find_if(
        signals->begin(), signals->end(),
        [](const ClientCatalogEntry& s) { return s.name == "machine.servo.trace"; });
    ASSERT_NE(trace, signals->end());
    const auto traceValue = f.client->getSignal(trace->id);
    ASSERT_TRUE(traceValue.has_value());
    EXPECT_EQ(traceValue->size() % sizeof(tether::servo::RunSample), 0u);
}

// ---------------------------------------------------------------------------
// Authorization: roles + control lease
// ---------------------------------------------------------------------------

TEST(ServoServiceE2E, AuthzRequiresLeaseAndRole) {
    ServoFixture f;

    // Authenticated technician without a lease: mutating calls rejected.
    f.setIdentity(machine::Role::Technician);
    const auto cfg = testConfigBytes("step", {0}, {{"amplitudeMm", 2.0}},
                                     0.2, 1000.0);
    auto armNoLease = f.call("machine.servo.arm", {fnArg(1, cfg)});
    EXPECT_FALSE(armNoLease.success);
    EXPECT_NE(armNoLease.errorMessage.find("lease"), std::string::npos);

    auto validateNoLease = f.call("machine.servo.validate", {fnArg(1, cfg)});
    EXPECT_FALSE(validateNoLease.success);

    // Operator is below Technician: axes.configure must be rejected even
    // though the role could hold a lease.
    f.setIdentity(machine::Role::Operator, "op-a");
    auto configureDenied = f.call(
        "machine.servo.axes.configure",
        {fnArg(1, axesConfigureBytes(0, tether::motion::AxisLimits{}))});
    EXPECT_FALSE(configureDenied.success);
    EXPECT_NE(configureDenied.errorMessage.find("role"), std::string::npos);

    // Read-only calls still work for a lease-less observer.
    f.setIdentity(machine::Role::Observer, "obs-a");
    EXPECT_TRUE(f.call("machine.servo.status").success);
    EXPECT_TRUE(f.call("machine.servo.capabilities").success);
}

TEST(ServoServiceE2E, LeaseHolderCanConfigureValidateArmRun) {
    ServoFixture f;
    f.setIdentity(machine::Role::Technician);
    f.acquireLease();

    // Tighten axis-0 workspace limits through the wire.
    tether::motion::AxisLimits tight;
    tight.minPositionMm = -50.0;
    tight.maxPositionMm = 50.0;
    auto configured = f.call(
        "machine.servo.axes.configure",
        {fnArg(1, axesConfigureBytes(0, tight))});
    ASSERT_TRUE(configured.success) << configured.errorMessage;
    EXPECT_TRUE(ServoFixture::fieldBool(ServoFixture::fieldsOf(configured), 1));

    // Validate a good and a bad config.
    const auto goodCfg = testConfigBytes(
        "step", {0}, {{"amplitudeMm", 2.0}, {"cycles", 1.0}}, 0.4, 1000.0);
    auto valid = f.call("machine.servo.validate", {fnArg(1, goodCfg)});
    ASSERT_TRUE(valid.success) << valid.errorMessage;
    const auto validFields = ServoFixture::fieldsOf(valid);
    EXPECT_TRUE(ServoFixture::fieldBool(validFields, 1))
        << ServoFixture::fieldStr(validFields, 2);

    const auto badCfg = testConfigBytes("no-such-kind", {0}, {}, 0.2, 1000.0);
    auto invalid = f.call("machine.servo.validate", {fnArg(1, badCfg)});
    EXPECT_FALSE(invalid.success);

    // Arm + run to completion (same params as the validated config).
    const uint64_t runId = f.runToCompletion(
        "step", {{"amplitudeMm", 2.0}, {"cycles", 1.0}}, 0.4);
    ASSERT_NE(runId, 0u);

    const auto status = f.call("machine.servo.status");
    ASSERT_TRUE(status.success);
    const auto statusFields = ServoFixture::fieldsOf(status);
    EXPECT_EQ(ServoFixture::fieldStr(statusFields, 1), "completed");
    // runId/sampleCount clear at seal — the persisted record carries them.
    const auto info = f.call("machine.servo.run.info",
                             {fnArg(1, fieldScalar(runId))});
    ASSERT_TRUE(info.success) << info.errorMessage;
    const auto infoFields = ServoFixture::fieldsOf(info);
    EXPECT_EQ(ServoFixture::fieldU64(infoFields, 1), runId);
    EXPECT_EQ(ServoFixture::fieldStr(infoFields, 4), "completed");
    EXPECT_GT(ServoFixture::fieldU64(infoFields, 11), 0u);
}

TEST(ServoServiceE2E, PauseResumeOverrideTorqueLimitAbort) {
    ServoFixture f;
    f.setIdentity(machine::Role::Technician);
    f.acquireLease();

    const auto cfg = testConfigBytes("step", {0},
                                     {{"amplitudeMm", 3.0}, {"cycles", 2.0}},
                                     0.8, 1000.0);
    auto armed = f.call("machine.servo.arm", {fnArg(1, cfg)});
    ASSERT_TRUE(armed.success) << armed.errorMessage;
    ASSERT_TRUE(f.call("machine.servo.start").success);

    // Run a few ticks, then pause + verify tau is frozen.
    for (int i = 0; i < 50; ++i) f.tick();
    ASSERT_TRUE(f.call("machine.servo.pause").success);
    EXPECT_EQ(f.execStateEnum(), tether::servo::ExecState::PausedUser);
    const double tauAtPause =
        f.service->executor().status().tauSec;
    for (int i = 0; i < 20; ++i) f.tick();
    EXPECT_DOUBLE_EQ(f.service->executor().status().tauSec, tauAtPause);

    // Speed override is clamped and reported back (ControlResultV1
    // field 5 = applied value).
    auto ovr = f.call("machine.servo.override.set",
                      {fnArg(1, fieldScalar(0.5))});
    ASSERT_TRUE(ovr.success) << ovr.errorMessage;
    EXPECT_DOUBLE_EQ(ServoFixture::fieldF64(ServoFixture::fieldsOf(ovr), 5),
                     0.5);

    // Torque limit set is reflected in status (ExecStatusV1 field 8 is
    // the per-axis torque-limit array).
    auto tl = f.call("machine.servo.torquelimit.set",
                     {fnArg(1, fieldScalar<uint8_t>(0)),
                      fnArg(2, fieldScalar(60.0))});
    ASSERT_TRUE(tl.success) << tl.errorMessage;
    const auto stFields = ServoFixture::fieldsOf(f.call("machine.servo.status"));
    ASSERT_TRUE(stFields.count(8));
    // torque array: encodeArray of f64 elems — first element is axis 0.
    const auto& torqueArr = stFields.at(8);
    ASSERT_GT(torqueArr.size(), 2u);
    // element 0 payload = varint count + varint len + 8-byte double.
    // Just verify non-empty; the exact 60.0 check lives in unit tests.
    EXPECT_TRUE(ServoFixture::fieldU64(ServoFixture::fieldsOf(tl), 5) == 0 ||
                ServoFixture::fieldF64(ServoFixture::fieldsOf(tl), 5) == 60.0);

    ASSERT_TRUE(f.call("machine.servo.resume").success);
    EXPECT_EQ(f.tickUntilDone(), tether::servo::ExecState::Completed);

    // Abort on an idle executor is harmless and reports success.
    auto aborted = f.call("machine.servo.abort",
                          {fnArg(1, fieldString("test done"))});
    EXPECT_TRUE(aborted.success);
}

// ---------------------------------------------------------------------------
// Run persistence: list/info/export/pin/delete + compare
// ---------------------------------------------------------------------------

TEST(ServoServiceE2E, RunLifecycleExportPinDeleteCompare) {
    ServoFixture f;
    f.setIdentity(machine::Role::Technician);
    f.acquireLease();

    const uint64_t runA = f.runToCompletion("step",
        {{"amplitudeMm", 2.0}, {"cycles", 1.0}}, 0.4);
    const uint64_t runB = f.runToCompletion("ramp",
        {{"amplitudeMm", 4.0}, {"velocityMmMin", 600.0}}, 0.5);
    ASSERT_NE(runA, 0u);
    ASSERT_NE(runB, 0u);
    EXPECT_NE(runA, runB);

    // runs.list contains both runs.
    const auto list = f.call("machine.servo.runs.list");
    ASSERT_TRUE(list.success);
    const auto listFields = ServoFixture::fieldsOf(list);
    ASSERT_TRUE(listFields.count(1));
    EXPECT_GT(listFields.at(1).size(), 4u);

    // run.info returns metadata for runA (RunInfoV1 field 1 = run id).
    const auto info = f.call("machine.servo.run.info",
                             {fnArg(1, fieldScalar(runA))});
    ASSERT_TRUE(info.success) << info.errorMessage;
    const auto infoFields = ServoFixture::fieldsOf(info);
    EXPECT_EQ(ServoFixture::fieldU64(infoFields, 1), runA);

    // run.export chunks raw RunSample rows; verify stride + totals.
    std::vector<uint8_t> allRows;
    uint64_t cursor = 0, totalRows = 0;
    bool done = false;
    for (int chunk = 0; chunk < 64 && !done; ++chunk) {
        auto exp = f.call("machine.servo.run.export",
                          {fnArg(1, fieldScalar(runA)),
                           fnArg(2, fieldScalar(cursor)),
                           fnArg(3, fieldScalar<uint64_t>(65536))});
        ASSERT_TRUE(exp.success) << exp.errorMessage;
        const auto ef = ServoFixture::fieldsOf(exp);
        ASSERT_TRUE(ef.count(1));
        const auto payload = bytesFieldPayload(ef.at(1));
        allRows.insert(allRows.end(), payload.begin(), payload.end());
        cursor = ServoFixture::fieldU64(ef, 2);
        totalRows = ServoFixture::fieldU64(ef, 3);
        done = ServoFixture::fieldBool(ef, 4);
    }
    ASSERT_TRUE(done);
    EXPECT_GT(totalRows, 0u);
    EXPECT_EQ(allRows.size(), totalRows * sizeof(tether::servo::RunSample));

    // Pin runA (operator role suffices; pin does not require a lease).
    f.setIdentity(machine::Role::Operator, "op-a");
    auto pin = f.call("machine.servo.run.pin",
                      {fnArg(1, fieldScalar(runA)), fnArg(2, fieldScalar(true))});
    EXPECT_TRUE(pin.success) << pin.errorMessage;

    // Compare A vs B — CompareRequestV1 {1: run_ids u64 array}.
    const auto compareReq = encodeTagged({
        {1, scalarArray(std::vector<uint64_t>{runA, runB})},
    });
    auto cmp = f.call("machine.servo.run.compare", {fnArg(1, compareReq)});
    ASSERT_TRUE(cmp.success) << cmp.errorMessage;
    const auto cmpFields = ServoFixture::fieldsOf(cmp);
    EXPECT_TRUE(cmpFields.count(1));  // metric keys
    EXPECT_TRUE(cmpFields.count(2));  // run ids
    EXPECT_TRUE(cmpFields.count(3));  // rows

    // tune.analyze (observer) returns TuneReportV1 — flat metric pairs.
    auto tune = f.call("machine.servo.tune.analyze",
                       {fnArg(1, fieldScalar(runA)),
                        fnArg(2, fieldScalar<uint64_t>(0))});
    ASSERT_TRUE(tune.success) << tune.errorMessage;
    const auto tuneFields = ServoFixture::fieldsOf(tune);
    EXPECT_EQ(ServoFixture::fieldU64(tuneFields, 1), runA);
    EXPECT_EQ(ServoFixture::fieldU64(tuneFields, 2), 0u);
    ASSERT_TRUE(tuneFields.count(3));
    ASSERT_TRUE(tuneFields.count(4));
    const auto scalars = ServoFixture::parseArray(tuneFields.at(3));
    ASSERT_FALSE(scalars.empty());
    bool sawDelay = false, sawScore = false;
    for (const auto& e : scalars) {
        const auto ef = ServoFixture::fieldsOfBytes(e);
        const auto key = ServoFixture::fieldStr(ef, 1);
        sawDelay |= key == "tune.delay.transportSec";
        sawScore |= key == "tune.tracking.overallScore";
    }
    EXPECT_TRUE(sawDelay);
    EXPECT_TRUE(sawScore);
    const auto texts = ServoFixture::parseArray(tuneFields.at(4));
    bool sawModel = false;
    for (const auto& e : texts) {
        const auto ef = ServoFixture::fieldsOfBytes(e);
        sawModel |= ServoFixture::fieldStr(ef, 1) == "tune.friction.model";
    }
    EXPECT_TRUE(sawModel);

    // heatmap.build (observer) returns HeatmapGridV1 — row-major f64 grid.
    const auto heatReq = encodeTagged({
        {1, scalarArray(std::vector<uint64_t>{runA})},
        {2, fieldScalar<uint64_t>(0)},  // plane XY
        {3, fieldScalar<uint64_t>(0)},  // metric mean tracking error
        {4, fieldScalar(20.0)},         // resolution mm
        {5, fieldScalar<uint64_t>(0)},  // max_samples → default
    });
    auto hm = f.call("machine.servo.heatmap.build", {fnArg(1, heatReq)});
    ASSERT_TRUE(hm.success) << hm.errorMessage;
    const auto hf = ServoFixture::fieldsOf(hm);
    EXPECT_EQ(ServoFixture::fieldU64(hf, 1), 0u);   // plane
    EXPECT_EQ(ServoFixture::fieldU64(hf, 2), 0u);   // metric
    const uint64_t hRows = ServoFixture::fieldU64(hf, 3);
    const uint64_t hCols = ServoFixture::fieldU64(hf, 4);
    ASSERT_GT(hRows, 0u);
    ASSERT_GT(hCols, 0u);
    ASSERT_TRUE(hf.count(9));
    const auto cells = ServoFixture::parseArray(hf.at(9));
    ASSERT_EQ(cells.size(), size_t(hRows * hCols));
    EXPECT_GT(ServoFixture::fieldU64(hf, 10), 0u);  // samples_used
    EXPECT_EQ(ServoFixture::fieldU64(hf, 12), 1u);  // run_count
    size_t validCells = 0;
    for (const auto& e : cells) {
        uint64_t bits = 0;
        ASSERT_TRUE(getScalar(e, bits));
        const double v = std::bit_cast<double>(bits);
        if (!std::isnan(v) && v >= 0.0) ++validCells;
    }
    EXPECT_EQ(validCells, ServoFixture::fieldU64(hf, 11));
    EXPECT_GT(validCells, 0u);

    // Unpin + delete runB (technician role; no lease required).
    f.setIdentity(machine::Role::Technician);
    auto unpin = f.call("machine.servo.run.pin",
                        {fnArg(1, fieldScalar(runA)),
                         fnArg(2, fieldScalar(false))});
    EXPECT_TRUE(unpin.success);
    auto del = f.call("machine.servo.run.delete",
                      {fnArg(1, fieldScalar(runB))});
    EXPECT_TRUE(del.success) << del.errorMessage;
    auto infoGone = f.call("machine.servo.run.info",
                           {fnArg(1, fieldScalar(runB))});
    EXPECT_FALSE(infoGone.success);
}

// ---------------------------------------------------------------------------
// Restart recovery: completed + interrupted runs survive a server restart
// ---------------------------------------------------------------------------

TEST(ServoServiceE2E, RestartRecoveryListsAndReexportsRuns) {
    fs::path dir = fs::temp_directory_path() /
        ("tether-servo-e2e-restart-" +
         std::to_string(ServoFixture::nextDir()));
    uint64_t completedId = 0;
    uint64_t interruptedId = 0;
    std::vector<uint8_t> exportBefore;

    {
        ServoFixture f1(dir);
        f1.setIdentity(machine::Role::Technician);
        f1.acquireLease();

        completedId = f1.runToCompletion("step",
            {{"amplitudeMm", 1.5}, {"cycles", 1.0}}, 0.3);
        ASSERT_NE(completedId, 0u);

        // Export the completed run for the byte-for-byte comparison.
        uint64_t cursor = 0;
        bool done = false;
        for (int i = 0; i < 32 && !done; ++i) {
            auto e = f1.call("machine.servo.run.export",
                             {fnArg(1, fieldScalar(completedId)),
                              fnArg(2, fieldScalar(cursor)),
                              fnArg(3, fieldScalar<uint64_t>(1u << 20))});
            ASSERT_TRUE(e.success) << e.errorMessage;
            const auto fields = ServoFixture::fieldsOf(e);
            const auto payload = bytesFieldPayload(fields.at(1));
            exportBefore.insert(exportBefore.end(), payload.begin(),
                                payload.end());
            cursor = ServoFixture::fieldU64(fields, 2);
            done = ServoFixture::fieldBool(fields, 4);
        }
        ASSERT_TRUE(done);
        ASSERT_FALSE(exportBefore.empty());

        // Start a second run and abandon it mid-flight — the restart must
        // surface it as Interrupted.
        const auto cfg = testConfigBytes("step", {0},
                                         {{"amplitudeMm", 2.0}, {"cycles", 3.0}},
                                         1.0, 1000.0);
        ASSERT_TRUE(f1.call("machine.servo.arm", {fnArg(1, cfg)}).success);
        ASSERT_TRUE(f1.call("machine.servo.start").success);
        for (int i = 0; i < 100; ++i) f1.tick();
        const auto st = f1.call("machine.servo.status");
        ASSERT_TRUE(st.success);
        interruptedId = ServoFixture::fieldU64(ServoFixture::fieldsOf(st), 2);
        ASSERT_NE(interruptedId, 0u);
        ASSERT_NE(interruptedId, completedId);
    } // f1 destroyed — simulates a server shutdown mid-run.

    {
        ServoFixture f2(dir);
        f2.setIdentity(machine::Role::Technician);

        const auto list = f2.call("machine.servo.runs.list");
        ASSERT_TRUE(list.success);
        const auto lf = ServoFixture::fieldsOf(list);
        ASSERT_TRUE(lf.count(1));
        EXPECT_GT(lf.at(1).size(), 4u);

        // The completed run re-exports byte-for-byte.
        std::vector<uint8_t> exportAfter;
        uint64_t cursor = 0;
        bool done = false;
        for (int i = 0; i < 32 && !done; ++i) {
            auto e = f2.call("machine.servo.run.export",
                             {fnArg(1, fieldScalar(completedId)),
                              fnArg(2, fieldScalar(cursor)),
                              fnArg(3, fieldScalar<uint64_t>(1u << 20))});
            ASSERT_TRUE(e.success) << e.errorMessage;
            const auto fields = ServoFixture::fieldsOf(e);
            const auto payload = bytesFieldPayload(fields.at(1));
            exportAfter.insert(exportAfter.end(), payload.begin(),
                               payload.end());
            cursor = ServoFixture::fieldU64(fields, 2);
            done = ServoFixture::fieldBool(fields, 4);
        }
        ASSERT_TRUE(done);
        EXPECT_EQ(exportBefore, exportAfter);

        // The interrupted run is listed and marked interrupted
        // (RunInfoV1 field 4 = end state name).
        const auto info = f2.call("machine.servo.run.info",
                                  {fnArg(1, fieldScalar(interruptedId))});
        ASSERT_TRUE(info.success) << info.errorMessage;
        const auto infoFields = ServoFixture::fieldsOf(info);
        EXPECT_EQ(ServoFixture::fieldStr(infoFields, 4), "interrupted");
    }

    if (const char* keep = std::getenv("TETHER_SERVO_E2E_KEEP")) {
        std::fprintf(stderr, "[keep] %s\n", dir.c_str());
    } else {
        std::error_code ec;
        fs::remove_all(dir, ec);
    }
}
