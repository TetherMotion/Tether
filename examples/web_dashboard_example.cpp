/**
 * @file web_dashboard_example.cpp
 * @brief Standalone web dashboard example serving static files + WebSocket.
 *
 * @details
 * This example starts a single Drogon HTTP + WebSocket server that:
 *
 *   1. Serves the pre-built TetherWebUI dashboard (HTML/CSS/JS) — built in
 *      the separate TetherWebUI repository — as static files (see
 *      WEB_DASHBOARD_DIST_DIR / --web-root).
 *   2. Exposes a binary WebSocket endpoint at /tether-io that speaks
 *      the Tether IO protocol.
 *
 * The dashboard lets you browse parameters, signals, and functions in
 * real time.  This example registers:
 *
 *   Parameters (writable from the UI):
 *     - amplitude     -  sine/cosine amplitude [V]
 *     - frequency     -  wave frequency [Hz]
 *     - sampleRate    -  display sample rate [Hz] (metadata only)
 *     - phaseOffset   -  phase offset [rad]
 *     - offset        -  DC offset added to both signals
 *
 *   Signals (read-only, streamed):
 *     - sine_wave      -  amplitude * sin(2π f t + phase) + offset
 *     - cosine_wave    -  amplitude * cos(2π f t + phase) + offset
 *
 *   Functions:
 *     - reset_params   -  restore all parameters to defaults
 *
 * The same registry also contains a schema-backed simulated four-axis CiA 402
 * profile and a bounded read-only event journal. It is not an EtherCAT
 * connection and does not expose machine-motion functions. This unauthenticated
 * development example binds to 127.0.0.1 only.
 *
 * Usage:
 *   web_dashboard_example [--port PORT] [--web-root PATH]
 *                         [--axes N] [--servo-data-dir PATH]
 *
 * Then open http://127.0.0.1:8080/ in a browser.
 *
 * Servo Magician: with --servo-test (default) the example also runs a
 * simulated 1-3 axis CiA 402 testbench with recorded-run persistence and
 * exposes the machine.servo.* function surface to the dashboard.
 */

#include "TetherIOWebSocketController.hpp"
#include <tether/io/EventJournal.hpp>
#include <tether/io/MachineAuth.hpp>
#include <tether/io/ServoProfile.hpp>
#include <tether/io/ServoTestService.hpp>
#include <tether/io/SimulatedCiA402Drive.hpp>
#include <tether/io/SimulatedCiA402Fleet.hpp>
#include <tether/io/SimulatedMachineService.hpp>
#include <tether/motion/AxisScaling.hpp>
#include <tether/servo/RunStore.hpp>
#include <tether/servo/SimRig.hpp>

#include <drogon/drogon.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stop_token>
#include <string>
#include <thread>

using namespace tether::io;
using tether::io::example::TetherIOWebSocketController;

namespace {

bool g_verbose = false;

std::stop_source g_stopSource;
std::condition_variable_any g_stopCv;
std::mutex g_stopMutex;

/**Called by Drogon's SIGINT/SIGTERM dispatch (from a safe context). */
void onStopSignal() {
    g_stopSource.request_stop();
    g_stopCv.notify_all();
}

void installSignalHandlers() {
    drogon::app().setIntSignalHandler(onStopSignal);
    drogon::app().setTermSignalHandler(onStopSignal);
}

uint64_t nowUs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
}

/**LogFn callback  -  prints to stderr when --verbose is enabled. */
void verboseLog(const char* tag, const char* fmt, ...) {
    if (!g_verbose) return;
    const auto now = std::chrono::steady_clock::now();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count() % 1000;
    const auto t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    std::fprintf(stderr, "[%02d:%02d:%02d.%03lld] [%s] ",
                 tm.tm_hour, tm.tm_min, tm.tm_sec, (long long)ms, tag);
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(stderr, fmt, ap);
    va_end(ap);
    std::fputc('\n', stderr);
}

} // namespace

int main(int argc, char** argv) {
    uint16_t port = 8080;
    std::string webRoot = WEB_DASHBOARD_DIST_DIR;
    std::string authFile;
    std::string auditLogPath;
    int servoAxes = 3;
    bool servoTest = true;
    std::string servoDataDir = "./servo-data";

    // Parse simple command-line flags
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "--port" || arg == "-p") && i + 1 < argc) {
            port = static_cast<uint16_t>(std::stoi(argv[++i]));
        } else if ((arg == "--web-root" || arg == "-w") && i + 1 < argc) {
            webRoot = argv[++i];
        } else if (arg == "--auth-file" && i + 1 < argc) {
            authFile = argv[++i];
        } else if (arg == "--audit-log" && i + 1 < argc) {
            auditLogPath = argv[++i];
        } else if (arg == "--axes" && i + 1 < argc) {
            servoAxes = std::stoi(argv[++i]);
        } else if (arg == "--servo-test") {
            servoTest = true;
        } else if (arg == "--no-servo-test") {
            servoTest = false;
        } else if (arg == "--servo-data-dir" && i + 1 < argc) {
            servoDataDir = argv[++i];
        } else if (arg == "--verbose") {
            g_verbose = true;
        } else if (arg == "--help" || arg == "-h") {
            std::cout <<
                "web_dashboard_example  -  Tether IO web dashboard\n\n"
                "Usage: web_dashboard_example [OPTIONS]\n\n"
                "Options:\n"
                "  --port <N>, -p <N>       HTTP/WebSocket port (default 8080)\n"
                "  --web-root <PATH>, -w <PATH>  Dashboard static file directory\n"
                "                             (default: built-in dist)\n"
                "  --auth-file <PATH>       Bearer token file (token<TAB>actor<TAB>role\n"
                "                             per line); enables Authorization: Bearer\n"
                "                             authentication on the WebSocket upgrade\n"
                "  --audit-log <PATH>       Append the machine event/audit journal to\n"
                "                             this TSV file (durable, one line per record)\n"
                "  --axes <N>               Servo Magician axis count 0-3 (default 3)\n"
                "  --servo-test             Enable the servo testbench (default)\n"
                "  --no-servo-test          Disable the servo testbench\n"
                "  --servo-data-dir <PATH>  Run persistence directory\n"
                "                             (default ./servo-data; runs in <dir>/servo-runs/)\n"
                "  --verbose                Enable verbose protocol logging\n"
                "  --help, -h               Show this help\n\n"
                "Open http://127.0.0.1:<port>/ in a browser to view the dashboard.\n";
            return 0;
        }
    }

    installSignalHandlers();
    if (g_verbose) {
        std::cerr << "Verbose logging enabled (stderr)" << std::endl;
    }

    // -----------------------------------------------------------------------
    // Registry: parameters and signals
    // -----------------------------------------------------------------------
    Registry registry;

    // Mutable state (atomic so the UI writer thread and signal reader are safe)
    std::atomic<double> amplitude{1.0};
    std::atomic<double> frequency{0.5};
    std::atomic<double> sampleRate{1000.0};
    std::atomic<double> phaseOffset{0.0};
    std::atomic<double> dcOffset{0.0};

    const auto started = std::chrono::steady_clock::now();
    const auto elapsed = [&started]() {
        return std::chrono::duration<double>(
            std::chrono::steady_clock::now() - started).count();
    };

    // Helper to register a writable F64 parameter backed by an atomic.
    const auto addAtomicParam = [&](uint64_t id, const char* name,
                                     const char* desc, const char* group,
                                     std::atomic<double>& storage,
                                     const char* unit = nullptr) {
        ParamEntry p;
        p.id = id;
        p.name = name;
        p.description = desc;
        p.group = group;
        p.valueType = ValueType::F64;
        p.readFn = [&storage](void* dst) {
            const double v = storage.load(std::memory_order_relaxed);
            std::memcpy(dst, &v, sizeof(v));
        };
        p.writeFn = [&storage](const void* src) {
            double v{};
            std::memcpy(&v, src, sizeof(v));
            storage.store(v, std::memory_order_relaxed);
        };
        if (unit) p.metadata["unit"] = unit;
        registry.addParam(std::move(p));
    };

    addAtomicParam(1, "amplitude",   "Sine/cosine wave amplitude",
                   "wave", amplitude, "V");
    addAtomicParam(2, "frequency",   "Wave frequency in Hz",
                   "wave", frequency, "Hz");
    addAtomicParam(3, "sample_rate", "Display sample rate",
                   "wave", sampleRate, "Hz");
    addAtomicParam(4, "phase_offset","Phase offset in radians",
                   "wave", phaseOffset, "rad");
    addAtomicParam(5, "dc_offset",   "DC offset added to both signals",
                   "wave", dcOffset, "V");

    // Helper to register a signal that reads the current wave state.
    const auto addWaveSignal = [&](uint64_t id, const char* name,
                                    const char* desc, bool isSine) {
        SignalEntry s;
        s.id = id;
        s.name = name;
        s.description = desc;
        s.group = "wave";
        s.valueType = ValueType::F64;
        s.readFn = [&, isSine](void* dst) {
            const double t = elapsed();
            const double a = amplitude.load(std::memory_order_relaxed);
            const double f = frequency.load(std::memory_order_relaxed);
            const double ph = phaseOffset.load(std::memory_order_relaxed);
            const double off = dcOffset.load(std::memory_order_relaxed);
            const double phase = 2.0 * M_PI * f * t + ph;
            const double value = off + a * (isSine
                ? std::sin(phase)
                : std::cos(phase));
            std::memcpy(dst, &value, sizeof(value));
        };
        s.metadata["unit"] = "V";
        registry.addSignal(std::move(s));
    };

    addWaveSignal(10, "sine_wave",   "Live sine wave signal", true);
    addWaveSignal(11, "cosine_wave", "Live cosine wave signal", false);

    // A simple monotonic ramp signal for timing/debugging
    registry.addSignal({12, "elapsed_time", "Elapsed time since start [s]",
        "wave", ValueType::F64,
        [&elapsed](void* dst) {
            const double v = elapsed();
            std::memcpy(dst, &v, sizeof(v));
        }});

    // Function: reset all wave parameters to defaults
    FunctionEntry resetFn;
    resetFn.id = 20;
    resetFn.name = "reset_params";
    resetFn.description = "Reset all wave parameters to their default values";
    resetFn.group = "wave";
    resetFn.callback = [&amplitude, &frequency, &sampleRate,
                         &phaseOffset, &dcOffset](
            const std::vector<FunctionArgument>&) {
        amplitude.store(1.0);
        frequency.store(0.5);
        sampleRate.store(1000.0);
        phaseOffset.store(0.0);
        dcOffset.store(0.0);
        return FunctionCallResult{true, ErrorCode::None, {}, {}};
    };
    registry.addFunction(std::move(resetFn));

    // Publish a deterministic simulated machine profile for the console.
    // The stack adds the typed authority/command/operation/alarm surface on
    // top of the read-only fleet. Commands are validated by the fail-closed
    // MachineCommandGate; the dispatcher only mutates simulator state.
    // This is a simulator fixture only; it is not connected to EtherCAT.
#ifdef TETHER_EXAMPLE_HAS_SERVO
    servoAxes = std::clamp(servoAxes, 0,
                           static_cast<int>(tether::servo::kMaxServoAxes));
#endif
    const bool servoEnabled =
#ifdef TETHER_EXAMPLE_HAS_SERVO
        servoTest && servoAxes > 0;
#else
        false;
#endif

    auto machineSchemaGraph = cia402::machineProfileSchemaGraph();
    SchemaCatalog machineSchemaCatalog;
    if (servoEnabled) {
        // One catalog install covers machine + servo schemas: append the
        // servo nodes, re-resolve digests, then install the merged manifest
        // (SchemaCatalog::install replaces the slot table — it is not
        // additive, so both manifests must go in a single call).
        servo::appendServoSchemas(machineSchemaGraph);
        resolveSchemaDigests(machineSchemaGraph);
        auto manifest = cia402::machineProfileManifest(machineSchemaGraph);
        auto servoManifest = servo::servoProfileManifest(machineSchemaGraph);
        manifest.insert(manifest.end(), servoManifest.begin(), servoManifest.end());
        if (!machineSchemaCatalog.install(machineSchemaGraph, manifest)) {
            std::cerr << "Failed to install machine+servo profile schemas" << std::endl;
            return 1;
        }
    } else if (!cia402::SimulatedCiA402Fleet::installSchemas(
                   machineSchemaGraph, machineSchemaCatalog)) {
        std::cerr << "Failed to install simulated machine profile schemas" << std::endl;
        return 1;
    }
    machine::SimulatedMachineStack machineStack;
    if (!machineStack.fleet.registerSignals(registry, machineSchemaCatalog)) {
        std::cerr << "Failed to register simulated machine profile signals" << std::endl;
        return 1;
    }
    if (!machineStack.install(registry, machineSchemaCatalog)) {
        std::cerr << "Failed to register simulated machine service" << std::endl;
        return 1;
    }

    // -----------------------------------------------------------------------
    // Servo Magician testbench (ServoMagigianPlan §2.10)
    //
    // A dedicated SimulatedCiA402Drive fleet with the opt-in servo dynamics
    // (PD CSP loop + torque saturation + friction) backs the SimRig. Axes
    // are enabled up-front so machine.servo.* arm/start can drive them; the
    // executor owns CSP setpoints while armed. RunStore persists every run
    // under --servo-data-dir and recovers interrupted runs at startup.
    // The WebSocket transport has no ring-source binding, so clients use the
    // polled machine.servo.trace signal; traceRingSource() stays available
    // for io::Server hosts.
    // -----------------------------------------------------------------------
#ifdef TETHER_EXAMPLE_HAS_SERVO
    std::optional<machine::sim402::SimulatedCiA402Drive> servoDrive;
    std::optional<tether::servo::SimRig> servoRig;
    std::optional<tether::servo::RunStore> servoStore;
    std::optional<servo::ServoTestService> servoService;
    if (servoEnabled) {
        servoDrive.emplace([]() -> uint64_t {
            return static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count());
        });
        std::vector<tether::motion::AxisScalingConfig> scaling(servoAxes);
        for (int axis = 0; axis < servoAxes; ++axis) {
            auto& simAxis = servoDrive->configure(
                static_cast<uint16_t>(axis + 1));
            simAxis.servoDynamics = true;
            // Coulomb friction ≈ 2% of rated torque: negligible for normal
            // tracking (adds ~1.5 mm steady-state lag at 5 mm/s) but lets a
            // low torque limit genuinely stall the axis — required for the
            // stall-freeze UX path.
            simAxis.servoFriction = 20.0;
            simAxis.controlword = 0x000F;  // Switch on + enable operation
        }
        servoRig.emplace(*servoDrive, static_cast<size_t>(servoAxes), scaling);
        servoStore.emplace(servoDataDir);

        tether::motion::MachineEnvelope envelope;
        envelope.scaling = std::move(scaling);
        envelope.limits.assign(static_cast<size_t>(servoAxes),
                               tether::motion::AxisLimits{});
        for (auto& limit : envelope.limits) {
            limit.minPositionMm = -200.0;
            limit.maxPositionMm = 200.0;
            limit.maxVelocityMmPerSec = 250.0;
            limit.maxAccelerationMmPerSec2 = 4000.0;
        }
        servoService.emplace(*servoRig, *servoStore, envelope, 0.001);
        servoService->setAuthority(&machineStack.authority);
        servoService->setOperations(&machineStack.operations);
        servoService->setAuditJournal(&machineStack.fleet.eventJournal());
        servoService->setTickerHz(1000.0);
        if (!servoService->install(registry, machineSchemaCatalog)) {
            std::cerr << "Failed to register servo test service" << std::endl;
            return 1;
        }
        std::cerr << "Servo Magician testbench enabled (" << servoAxes
                  << " axes, runs -> " << servoDataDir << ")" << std::endl;
    }
#else
    (void)servoAxes; (void)servoTest; (void)servoDataDir;
#endif

    // External alarm notification hook (plan item 90): a deployment would
    // implement IAlarmNotifier against a pager/webhook; this example logs to
    // stderr. Every emitted notification is also journaled as
    // `alarm.notify.*` — durable audit for escalation/ack delivery attempts.
    static struct StderrAlarmNotifier final : machine::IAlarmNotifier {
        void notify(const machine::AlarmRecordV1& alarm,
                    machine::AlarmNotification kind) override {
            static const char* kinds[] = {"raised", "escalated",
                                          "acknowledged", "cleared"};
            std::cerr << "[alarm " << kinds[static_cast<uint8_t>(kind)] << "] "
                      << alarm.sourceId << " code=" << alarm.code << " "
                      << alarm.description << std::endl;
        }
    } alarmNotifier;
    machineStack.alarms.setNotifier(&alarmNotifier, {},
                                    &machineStack.fleet.eventJournal());
    // Seed the demo recipe store (created by install) with named parameter
    // sets over the wave params above. Applying stages a config transaction;
    // validate + commit stay on the Commissioning page.
    if (machineStack.recipes) {
        const auto f64 = [](double v) {
            std::vector<uint8_t> bytes(8);
            std::memcpy(bytes.data(), &v, 8);
            return bytes;
        };
        machineStack.recipes->add("default-wave", "1 Hz sine, unit amplitude",
                                  {{1, f64(1.0)}, {2, f64(1.0)}, {3, f64(10.0)},
                                   {4, f64(0.0)}, {5, f64(0.0)}});
        machineStack.recipes->add("slow-low", "0.1 Hz sine, half amplitude",
                                  {{1, f64(0.5)}, {2, f64(0.1)}, {4, f64(0.0)},
                                   {5, f64(0.0)}});
    }

    // -----------------------------------------------------------------------
    // Drogon setup: static files + WebSocket
    // -----------------------------------------------------------------------

    // Register the binary WebSocket controller for the Tether IO protocol
    drogon::app().registerWebSocketController(
        "/tether-io", "tether::io::example::TetherIOWebSocketController", {});
    // Development build: the `role` query parameter on the WebSocket upgrade
    // selects a session role (observer default, e.g. ?role=operator). Real
    // deployments bind identity from the authenticated transport instead.
    // Optional production auth + durable audit.
    std::optional<machine::StaticTokenAuthProvider> authProvider;
    if (!authFile.empty()) {
        authProvider = machine::StaticTokenAuthProvider::fromFile(authFile);
        std::cerr << "Bearer token authentication enabled (" << authFile << ")" << std::endl;
    }
    std::shared_ptr<FileEventJournalSink> auditSink;
    if (!auditLogPath.empty()) {
        auditSink = std::make_shared<FileEventJournalSink>(auditLogPath);
        auto sink = auditSink;
        machineStack.fleet.eventJournal().setListener(
            [sink](const EventRecordV1& record) { sink->write(record); });
        std::cerr << "Audit journal appending to " << auditLogPath << std::endl;
    }
    drogon::DrClassMap::setSingleInstance(
        std::make_shared<TetherIOWebSocketController>(registry,
            g_verbose ? verboseLog : nullptr, &machineSchemaCatalog,
            &machineStack.service, "role", authProvider ? &*authProvider : nullptr));

    // Serve the pre-built dashboard from the web root directory
    drogon::app().setDocumentRoot(webRoot);
    drogon::app().setHomePage("index.html");
    // Drogon only serves whitelisted extensions; the vendored VolcanoPlot
    // WebGPU bundle adds .mjs/.wasm/.data assets.
    drogon::app().setFileTypes({"html", "css", "js", "mjs", "wasm", "data",
                                "json", "map", "svg", "png", "ico", "txt"});
    drogon::app().registerCustomExtensionMime("mjs", "text/javascript");
    drogon::app().registerCustomExtensionMime("wasm", "application/wasm");
    drogon::app().registerCustomExtensionMime("data", "application/octet-stream");

    // Cache-safe upgrades: vite emits hashed asset filenames that can be
    // cached immutably, while index.html and version.json must always be
    // revalidated so a new deploy takes effect immediately.
    drogon::app().registerPostHandlingAdvice(
        [](const drogon::HttpRequestPtr& req, const drogon::HttpResponsePtr& resp) {
            const auto path = req->path();
            if (path.starts_with("/assets/"))
                resp->addHeader("Cache-Control",
                                "public, max-age=31536000, immutable");
            else if (path.empty() || path == "/" || path == "/index.html" ||
                     path == "/version.json")
                resp->addHeader("Cache-Control", "no-cache");
        });

    // SPA fallback: serve index.html for any unmatched GET route so that
    // the dashboard works even if the user navigates to /signals etc.
    drogon::app().registerHandler("/",
        [&webRoot](const drogon::HttpRequestPtr&,
                   std::function<void(const drogon::HttpResponsePtr&)>&& cb) {
            auto resp = drogon::HttpResponse::newFileResponse(
                webRoot + "/index.html");
            cb(resp);
        }, {drogon::Get});

    std::cout <<
        "\n"
        "╔══════════════════════════════════════════════════════════╗\n"
        "║         Tether IO Web Dashboard Example                  ║\n"
        "╠══════════════════════════════════════════════════════════╣\n"
        "║  Dashboard:  http://127.0.0.1:" << port << "/                       ║\n"
        "║  WebSocket:  ws://127.0.0.1:" << port << "/tether-io               ║\n"
        "║  Static:     " << webRoot << "\n"
        "╠══════════════════════════════════════════════════════════╣\n"
        "║  Profile:    simulated 4-axis CiA 402 fleet             ║\n"
#ifdef TETHER_EXAMPLE_HAS_SERVO
        "║  Servo:      " << servoAxes << "-axis testbench, runs -> "
        << servoDataDir << "\n"
#else
        "║  Servo:      disabled (build without tether_servo)      ║\n"
#endif
        "║  Authority:  ws://...?role=operator (dev only)           ║\n"
        "║  Signals:    machine + drives + sine/cosine waves        ║\n"
        "║  Params:     amplitude, frequency, sample_rate,          ║\n"
        "║              phase_offset, dc_offset                     ║\n"
        "║  Function:   reset_params                                ║\n"
        "╠══════════════════════════════════════════════════════════╣\n"
        "║  Press Ctrl+C to stop.                                   ║\n"
        "╚══════════════════════════════════════════════════════════╝\n"
        << std::endl;

    // The sample has no authentication boundary; keep it local by default.
    drogon::app().addListener("127.0.0.1", port);

    // Run Drogon in a jthread so the destructor will join automatically.
    std::jthread drogonThread([](std::stop_token) {
        drogon::app().run();
    });

    // Wait for SIGINT/SIGTERM using std::stop_token  -  no polling.
    std::unique_lock lock(g_stopMutex);
    g_stopCv.wait(
        lock,
        g_stopSource.get_token(),
        [] { return g_stopSource.stop_requested(); });

    std::cout << "\nShutting down..." << std::endl;
    drogon::app().quit();
    // jthread destructor will request stop and join once run() returns.

    return 0;
}
