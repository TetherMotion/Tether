/**
 * @file beckhoff_safety_monitor.cpp
 * @brief Beckhoff TwinSAFE terminal monitor (EL19xx/EL29xx via FSoE)
 *
 * Finds the first known TwinSAFE terminal in the EtherCAT chain, brings
 * it to OP, pumps the FSoE master connection once per poll cycle, and
 * displays the safe input states / connection status.
 *
 * The FSoE slave address and connection parameters come from the
 * TwinSAFE project downloaded to the terminal  -  pass them via
 * --safety-addr (and --conn-id when it differs).
 *
 * Two display modes:
 *   - interactive TUI (default): device tree left, safe I/O right.
 *     o toggles safe output bit 0 on EL29xx outputs, r resets the
 *     connection, q quits.
 *   - --stream: one line per poll with connection state + safe inputs.
 *
 * Usage (Linux, requires root or CAP_NET_RAW):
 *   ./beckhoff_safety_monitor --safety-addr 0x0001
 *   ./beckhoff_safety_monitor -i enp3s0 --safety-addr 1 --stream
 */

#include <atomic>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <optional>
#include <string>

#include <unistd.h>

#include "tether/Beckhoff/SafetyTerminal.hpp"
// Complete type needed for the optional<unique_ptr<...>> move.
#include "tether/fsoe/FSoEMasterConnection.hpp"
#include "tether/fsoe/FSoEHelpers.hpp"
#include "tether/ethercat/Master.hpp"
#include "tether/ethercat/Slave.hpp"
#include "tether/platform/Platform.hpp"
#include "tether/utils/SignalHandler.hpp"
#include "logging/Logger.hpp"

#ifdef TETHER_HAS_TERMINAL_UI
#include "tether/terminal_ui/Session.hpp"
#include "tether/terminal_ui/TreeScreen.hpp"
#include "tether/ethercat/HostSetup.hpp"
#include "common/DeviceTree.hpp"
#endif

#include "common/ExampleHelpers.hpp"

// ncurses last: it #defines OK/ERR/timeout/... which collide with
// identifiers in the Tether headers (e.g. HALTypes' enum class Error::OK).
// Widget headers that render via curses calls go after <ncurses.h>.
#ifdef TETHER_HAS_TERMINAL_UI
#include <clocale>
#include <ncurses.h>
#include "tether/terminal_ui/StyledText.hpp"
#include "tether/terminal_ui/Lamp.hpp"
#include "tether/terminal_ui/RowWriter.hpp"
#endif

static const char* TAG = "beckhoff_safety_monitor";

namespace Beckhoff = EtherCAT::Beckhoff;

static std::atomic<bool> g_cancel{false};
static std::atomic<bool> g_out0{false};
static std::atomic<bool> g_reset{false};

static std::string statusLine(const Beckhoff::SafetyTerminal& s,
                              bool fsoe_out) {
    std::string inputs;
    for (uint8_t b = 0; b < s.channelCount() && b < 16; ++b) {
        inputs += s.safeInputBit(b) ? '1' : '0';
        if (b % 4 == 3) inputs += ' ';
    }
    return std::format("fsoe={} state={} err=0x{:04X} out0={} in=[{}]",
                       fsoe_out ? "ok" : "--", s.fsoeState(),
                       s.fsoeErrorCode(), g_out0.load(), inputs);
}

#ifdef TETHER_HAS_TERMINAL_UI
namespace TUI = Tether::TUI;

static void runTui(Beckhoff::SafetyTerminal& s,
                   std::span<const EtherCAT::DiscoveredSlave> slaves,
                   double duration_sec, const std::string& iface) {
    using namespace Tether::Examples;
    const auto t0 = std::chrono::steady_clock::now();

    TUI::TreeScreenHooks hooks;
    hooks.keyHints = "o out-bit0 · r conn-reset";
    hooks.onKey = [&](int key) {
        if (key == 'o' || key == 'O') g_out0.store(!g_out0.load());
        else if (key == 'r' || key == 'R') g_reset.store(true);
        else return false;
        return true;
    };
    hooks.onTick = [&] {
        if (g_reset.exchange(false)) s.resetConnection();
        s.setSafeOutputBit(0, g_out0.load());
        const auto ms = std::chrono::duration_cast<
            std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - t0).count();
        s.exchange(static_cast<uint64_t>(ms));
    };
    hooks.renderDetail = [&](TUI::TermWindow* w, const TUI::TreeNode& node) {
        WINDOW* win = static_cast<WINDOW*>(w);
        TUI::RowWriter rw(win, 1, 1);

        if (static_cast<uint16_t>(node.tag) == s.slaveIndex()) {
            rw.text("%s  —  slave %u (TwinSAFE)",
                    s.deviceName(), s.slaveIndex());
            rw.blank();
            const bool op = s.isOperational();
            const bool fs = s.isFailSafe();
            rw.styled(
                TUI::pairAttrs(op ? TUI::PalValue : TUI::PalError) | A_BOLD,
                "FSoE: %s%s  (state %u, err 0x%04X)",
                op ? "DATA" : "handshake",
                fs ? "  FAIL-SAFE" : "",
                s.fsoeState(), s.fsoeErrorCode());
            rw.blank();
            rw.text("safe inputs:");
            for (uint8_t b = 0; b < s.channelCount() && b < 16; ++b) {
                rw.putLamp(3 + b + b / 4,
                           s.safeInputBit(b) ? TUI::LampState::On
                                             : TUI::LampState::Off,
                           TUI::kLampDigits);
            }
            rw.advance(2);
            rw.text("safe output bit 0: %s", g_out0.load() ? "ON" : "off");
            return;
        }

        const auto* sd = slaveByIndex(slaves, node.tag);
        if (sd) {
            rw.text("%s", sd->device_name ? sd->device_name->c_str() : "?");
            rw.text("slave   : %u", sd->index);
            rw.text("vendor  : 0x%08X", sd->vendor_id ? *sd->vendor_id : 0);
            rw.text("product : 0x%08X",
                    sd->product_code ? *sd->product_code : 0);
        }
        if (!node.children.empty()) {
            rw.blank();
            rw.text("%zu terminal(s) below", node.children.size());
        } else if (rw.fits()) {
            rw.blank();
            rw.styled(A_DIM,
                      "(not a safety terminal  —  not managed by this demo)");
        }
    };

    auto managed = [&](uint16_t idx) { return idx == s.slaveIndex(); };
    TUI::TreeScreen screen(
        std::string("Beckhoff TwinSAFE monitor  —  ") + iface,
        buildDeviceTree(slaves, managed), std::move(hooks));
    screen.run(g_cancel, duration_sec);
}
#endif // TETHER_HAS_TERMINAL_UI

static void runStream(Beckhoff::SafetyTerminal& s, double duration_sec) {
    Tether::Platform::runCancellableLoop(
        g_cancel, duration_sec, 15, [&](double t) {
            const auto ms = static_cast<uint64_t>(t * 1000.0);
            const bool ok = s.exchange(ms);
            Tether::Utils::printTimestamped(t, statusLine(s, ok));
        });
}

static void installFsoeDiagnostics(EtherCAT::Master& master,
                                   Beckhoff::SafetyTerminal& safe) {
    auto& fsoe = safe.fsoe();
    const uint16_t idx = safe.slaveIndex();
    auto& dbg = master.debugFlags();

    fsoe.setErrorCallback([idx](uint16_t code,
                                const FSoE::FSoEErrorDetail& detail) {
        if (detail.message[0] != '\0') {
            TETHER_LOGW(TAG, "slave {} FSoE error 0x{:04X} ({}): {}",
                        idx, code, FSoE::fsoeErrorName(code), detail.message);
        } else {
            TETHER_LOGW(TAG, "slave {} FSoE error 0x{:04X} ({})",
                        idx, code, FSoE::fsoeErrorName(code));
        }
    });

    if (dbg.isEnabled("fsoe", idx) || dbg.isEnabled("fsoe-raw", idx)) {
        fsoe.setTraceCallback([](const char* message) {
            TETHER_LOGI(TAG, "[fsoe] {}", message);
        });
    }

    if (dbg.isEnabled("fsoe-sequence", idx)) {
        fsoe.setSequenceTraceCallback([](const FSoE::SequenceTraceInfo& i) {
            TETHER_LOGI(TAG,
                        "[fsoe-seq] cycle {}: {} -> {} cmd=0x{:02X} {}{} "
                        "reason={}",
                        i.cycle, FSoE::fsoeStateName(i.state_before),
                        FSoE::fsoeStateName(i.state_after), i.rx_cmd,
                        i.frame_accepted ? "accepted" : "rejected",
                        i.tx_rebuilt ? " (tx rebuilt)" : "", i.reason);
        });
    }

    if (dbg.isEnabled("fsoe-crc", idx)) {
        const auto dataStr = [](const FSoE::CrcTraceInfo& i) {
            std::string s;
            const size_t n = i.data_len < sizeof(i.data)
                                 ? i.data_len : sizeof(i.data);
            for (size_t k = 0; k < n; ++k) {
                if (k) s += ' ';
                s += std::format("{:02X}", i.data[k]);
            }
            return s;
        };
        fsoe.setCrcTraceCallback([dataStr](const FSoE::CrcTraceInfo& i) {
            if (i.direction == FSoE::CrcTraceInfo::Direction::TX) {
                TETHER_LOGI(TAG,
                            "[fsoe-crc] TX {} cmd=0x{:02X}: start_crc=0x{:04X} "
                            "seq={} conn=0x{:04X} data_len={} data=[{}] crc0=0x{:04X}",
                            FSoE::fsoeStateName(i.state), i.command,
                            i.start_crc, i.seq_used, i.conn_id, i.data_len,
                            dataStr(i), i.crc0);
            } else if (i.crc_ok) {
                TETHER_LOGI(TAG,
                            "[fsoe-crc] RX {} cmd=0x{:02X}: start_crc=0x{:04X} "
                            "seq={} conn=0x{:04X} data_len={} data=[{}] "
                            "crc0=0x{:04X} OK",
                            FSoE::fsoeStateName(i.state), i.command,
                            i.start_crc, i.seq_used, i.conn_id, i.data_len,
                            dataStr(i), i.crc0);
            } else {
                TETHER_LOGE(TAG,
                            "[fsoe-crc] RX {} cmd=0x{:02X}: start_crc=0x{:04X} "
                            "seq={} conn=0x{:04X} data_len={} data=[{}] "
                            "crc0=0x{:04X} CRC FAIL fallback={} delta={}",
                            FSoE::fsoeStateName(i.state), i.command,
                            i.start_crc, i.seq_expected, i.conn_id, i.data_len,
                            dataStr(i), i.crc0,
                            i.fallback_used, i.fallback_delta);
            }
        });
    }
}

static void dumpSafetyCoE(EtherCAT::Slave& sl, uint16_t idx) {
    auto rd16 = [&](uint16_t index, uint8_t sub, uint16_t& v) {
        return sl.sdoReadU16(index, sub, v) == EtherCAT::SlaveError::Ok;
    };
    uint16_t v = 0;
    TETHER_LOGI(TAG, "slave {} CoE 0xF980 (FSoE safety) subindices:", idx);
    for (uint8_t sub = 0; sub <= 8; ++sub) {
        if (rd16(0xF980, sub, v)) {
            TETHER_LOGI(TAG, "  0xF980:{} = 0x{:04X}", sub, v);
        }
    }
    for (uint16_t assign : {0x1C12, 0x1C13}) {
        uint8_t count = 0;
        if (sl.sdoReadU8(assign, 0, count) != EtherCAT::SlaveError::Ok) continue;
        TETHER_LOGI(TAG, "slave {} PDO assign 0x{:04X}: {} entries",
                    idx, assign, count);
        for (uint8_t i = 1; i <= count; ++i) {
            if (rd16(assign, i, v)) {
                TETHER_LOGI(TAG, "  0x{:04X}:{} = 0x{:04X}", assign, i, v);
            }
        }
    }
    for (uint16_t pdo : {0x1600, 0x1601, 0x1602, 0x1603,
                         0x1A00, 0x1A01, 0x1A02, 0x1A03}) {
        uint8_t count = 0;
        if (sl.sdoReadU8(pdo, 0, count) != EtherCAT::SlaveError::Ok) continue;
        TETHER_LOGI(TAG, "slave {} PDO map 0x{:04X}: {} entries",
                    idx, pdo, count);
        for (uint8_t i = 1; i <= count; ++i) {
            uint32_t e = 0;
            if (sl.sdoReadU32(pdo, i, e) == EtherCAT::SlaveError::Ok) {
                TETHER_LOGI(TAG, "  0x{:04X}:{} = 0x{:08X} "
                            "(obj=0x{:04X} sub={} bits={})",
                            pdo, i, e, (e >> 16) & 0xFFFF,
                            (e >> 8) & 0xFF, e & 0xFF);
            }
        }
    }
}

int main(int argc, char** argv) {
    argparse::ArgumentParser program("beckhoff_safety_monitor", "1.0",
                                     argparse::default_arguments::help);
    Tether::Examples::addInterfaceArg(program);
    Tether::Examples::addListInterfacesArg(program);
    Tether::Examples::addDebugArg(program);
    Tether::Examples::addDurationArg(program, 0.0);
    Tether::Examples::addStreamArgs(
        program, "Print status as plain lines instead of the TUI");
    program.add_argument("--safety-addr")
        .help("FSoE slave (safety) address from the TwinSAFE project")
        .required()
        .scan<'i', int>();
    program.add_argument("--conn-id")
        .help("FSoE connection ID (default: derived from safety addr)")
        .default_value(0)
        .scan<'i', int>();
    program.add_argument("--safe-in-bytes")
        .help("Override safe input bytes per FSoE frame (0 = auto)")
        .default_value(0)
        .scan<'i', int>();
    program.add_argument("--safe-out-bytes")
        .help("Override safe output bytes per FSoE frame (0 = auto)")
        .default_value(0)
        .scan<'i', int>();
    program.add_argument("--safety-level")
        .help("FSoE SIL level (2 or 3)")
        .default_value(2)
        .scan<'i', int>();
    program.add_argument("--watchdog-ms")
        .help("FSoE watchdog timeout in ms")
        .default_value(200)
        .scan<'i', int>();
    program.add_argument("--device")
        .help("TwinSAFE part name to monitor (e.g. EL2904); "
              "default: first known terminal")
        .default_value("");

    if (!Tether::Examples::parseArgs(program, argc, argv)) return 1;

    if (program.get<bool>("--list-interfaces")) {
        EtherCAT::HAL::listPhysicalInterfaces(TAG);
        return 0;
    }
    std::string iface =
        EtherCAT::HAL::resolveInterface(
            program.get<std::string>("--interface"), TAG);
    if (iface.empty()) return 1;

    std::string debug_str = program.get<std::string>("--debug");
    if (EtherCAT::debug::printFlagsHelp(debug_str)) return 0;
    auto debug_flags = EtherCAT::debug::parseFlags(debug_str);

    EtherCAT::EncapsulationConfig encapsulation;
    if (!EtherCAT::parseEncapsulationSpec(program.get<std::string>("--encapsulation"), encapsulation, TAG)) {
        return 1;
    }

    const double duration_sec = program.get<double>("--time");

    Beckhoff::SafetyTerminal::Config scfg;
    scfg.safety_addr =
        static_cast<uint16_t>(program.get<int>("--safety-addr"));
    scfg.connection_id =
        static_cast<uint16_t>(program.get<int>("--conn-id"));
    scfg.safe_input_bytes =
        static_cast<uint8_t>(program.get<int>("--safe-in-bytes"));
    scfg.safe_output_bytes =
        static_cast<uint8_t>(program.get<int>("--safe-out-bytes"));
    scfg.safety_level =
        static_cast<uint8_t>(program.get<int>("--safety-level"));
    scfg.watchdog_timeout_ms =
        static_cast<uint16_t>(program.get<int>("--watchdog-ms"));
    const std::string device_filter = program.get<std::string>("--device");

    const bool interactive =
        Tether::Examples::wantsInteractive(program, TAG);

    Tether::Platform::ensureRealtimeKernelOrExit();
    Tether::Utils::SignalHandler sig_handler(g_cancel);

    EtherCAT::HostEtherNetSession session;
    if (!EtherCAT::initHostEthernet(session, iface, TAG)) {
        return 2;
    }

    EtherCAT::Master master;
    sig_handler.setCancelCallback([&master]() { master.requestCancel(); });
    EtherCAT::debug::applyFlags(debug_flags, master, TAG);

    if (!EtherCAT::setupEncapsulation(session, master, encapsulation, TAG)) {
        EtherCAT::shutdownHostEthernet(session);
        return 5;
    }
    EtherCAT::startHostPollThread(session, TAG);
    if (!EtherCAT::startHostMaster(session, master, TAG)) {
        EtherCAT::shutdownHostEthernet(session);
        return 5;
    }

    auto slaves = master.discovery().discover(EtherCAT::DiscoveryOption::All);
    if (slaves.empty()) {
        TETHER_LOGE(TAG, "No slaves discovered");
        master.stop();
        EtherCAT::shutdownHostEthernet(session);
        return 4;
    }

    std::optional<Beckhoff::SafetyTerminal> s_opt;
    if (!device_filter.empty()) {
        const Beckhoff::DeviceIdentity* selected = nullptr;
        for (const auto& id : Beckhoff::Devices::kSafetyTerminals) {
            if (id.name && device_filter == id.name) {
                selected = &id;
                break;
            }
        }
        if (!selected) {
            TETHER_LOGE(TAG, "Unknown TwinSAFE device '{}'", device_filter.c_str());
            master.stop();
            EtherCAT::shutdownHostEthernet(session);
            return 8;
        }
        auto r = Beckhoff::SafetyTerminal::findFirst(master, *selected, slaves);
        if (r) {
            s_opt.emplace(std::move(*r));
        } else {
            TETHER_LOGE(TAG, "No {} TwinSAFE terminal found in the chain",
                        device_filter.c_str());
            master.stop();
            EtherCAT::shutdownHostEthernet(session);
            return 6;
        }
    } else {
        // Try every known TwinSAFE identity.
        for (const auto& id : Beckhoff::Devices::kSafetyTerminals) {
            auto r = Beckhoff::SafetyTerminal::findFirst(master, id, slaves);
            if (r) { s_opt.emplace(std::move(*r)); break; }
        }
        if (!s_opt) {
            TETHER_LOGE(TAG, "No TwinSAFE terminal (EL19xx/EL29xx) "
                        "found in the chain");
            master.stop();
            EtherCAT::shutdownHostEthernet(session);
            return 6;
        }
    }
    auto& safe = *s_opt;

    if (auto r = safe.start(scfg); !r) {
        TETHER_LOGE(TAG, "Safety terminal bring-up failed: {}",
                    Beckhoff::errorToString(r.error()));
        master.stop();
        EtherCAT::shutdownHostEthernet(session);
        return 7;
    }
    installFsoeDiagnostics(master, safe);

    // ETG.5001.4 exposes the FSoE slave address at 0xF980:1 on many
    // safety devices.  Read it when present so a wrong --safety-addr is
    // obvious (the FSoE handshake itself only reports InvalidAddress).
    uint16_t sdo_addr = 0;
    if (safe.slave().sdoReadU16(0xF980, 0x01, sdo_addr) ==
        EtherCAT::SlaveError::Ok) {
        TETHER_LOGI(TAG, "slave {} FSoE address from CoE 0xF980:1 = "
                    "0x{:04X} (configured --safety-addr 0x{:04X})",
                    safe.slaveIndex(), sdo_addr, scfg.safety_addr);
    }

    if (master.debugFlags().isEnabled("coe-reads", safe.slaveIndex())) {
        dumpSafetyCoE(safe.slave(), safe.slaveIndex());
    }

    TETHER_LOGI(TAG, "{} on slave {}: {} safe channel(s), "
                "FSoE addr 0x{:04X}",
                safe.deviceName(), safe.slaveIndex(),
                safe.channelCount(), scfg.safety_addr);

#ifdef TETHER_HAS_TERMINAL_UI
    if (interactive) {
        runTui(safe, slaves, duration_sec, iface);
    } else
#endif
    {
        runStream(safe, duration_sec);
    }

    safe.stop();
    master.stop();
    EtherCAT::shutdownHostEthernet(session);

    TETHER_LOGI(TAG, "Done.");
    return 0;
}
