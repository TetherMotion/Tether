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
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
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

static int g_out_byte = -1;
static std::vector<uint8_t> g_std_bytes;

static void runStream(Beckhoff::SafetyTerminal& s, double duration_sec,
                      bool failsafe_at_data) {
    bool failsafe_triggered = false;
    Tether::Platform::runCancellableLoop(
        g_cancel, duration_sec, 15, [&](double t) {
            if (failsafe_at_data && !failsafe_triggered &&
                s.fsoeState() == FSoE::ConnectionState::Data) {
                s.fsoe().triggerFailSafe();
                failsafe_triggered = true;
                TETHER_LOGI(TAG, "fail-safe triggered on Data state entry");
            }
            s.setSafeOutputBit(0, g_out0.load());
            if (g_out_byte >= 0) {
                s.setSafeOutputByte(0, static_cast<uint8_t>(g_out_byte));
            }
            const auto ms = static_cast<uint64_t>(t * 1000.0);
            const bool ok = s.exchange(ms);
            if (!g_std_bytes.empty()) {
                auto out = s.rawOutput();
                if (g_std_bytes.size() <= out.size()) {
                    std::copy(g_std_bytes.begin(), g_std_bytes.end(),
                              out.end() - g_std_bytes.size());
                }
            }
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
    for (uint8_t sub = 0; sub <= 12; ++sub) {
        uint8_t buf[64]{};
        size_t size = sizeof(buf);
        if (sl.sdoRead(0xF980, sub, buf, size) == EtherCAT::SlaveError::Ok) {
            std::string hex;
            char b[4];
            for (size_t i = 0; i < size; ++i) {
                snprintf(b, sizeof(b), "%02X", buf[i]);
                hex += b;
            }
            TETHER_LOGI(TAG, "  0xF980:{} = {} byte(s): 0x{}", sub, size, hex);
        }
    }
    for (uint16_t index : {0xE800, 0xE801, 0xF900, 0xF981, 0xF982}) {
        uint8_t buf[64]{};
        size_t size = sizeof(buf);
        if (sl.sdoRead(index, 0, buf, size) != EtherCAT::SlaveError::Ok)
            continue;
        TETHER_LOGI(TAG, "slave {} CoE 0x{:04X} exists (count {}), subindices:",
                    idx, index, buf[0]);
        for (uint8_t sub = 1; sub <= buf[0] && sub <= 12; ++sub) {
            uint8_t sbuf[64]{};
            size_t ssize = sizeof(sbuf);
            if (sl.sdoRead(index, sub, sbuf, ssize) == EtherCAT::SlaveError::Ok) {
                std::string hex;
                char b[4];
                for (size_t i = 0; i < ssize; ++i) {
                    snprintf(b, sizeof(b), "%02X", sbuf[i]);
                    hex += b;
                }
                TETHER_LOGI(TAG, "  0x{:04X}:{} = {} byte(s): 0x{}",
                            index, sub, ssize, hex);
            }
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
    // 0x10E0 = TwinSAFE "store code"/"project CRC" per Beckhoff docs.
    {
        uint8_t buf[8]{};
        size_t size = sizeof(buf);
        if (sl.sdoRead(0x10E0, 0, buf, size) == EtherCAT::SlaveError::Ok) {
            TETHER_LOGI(TAG, "slave {} CoE 0x10E0 exists (count {})", idx,
                        buf[0]);
            for (uint8_t sub = 1; sub <= buf[0] && sub <= 8; ++sub) {
                uint8_t sbuf[64]{};
                size_t ssize = sizeof(sbuf);
                if (sl.sdoRead(0x10E0, sub, sbuf, ssize) ==
                    EtherCAT::SlaveError::Ok) {
                    std::string hex;
                    char b[4];
                    for (size_t i = 0; i < ssize; ++i) {
                        snprintf(b, sizeof(b), "%02X", sbuf[i]);
                        hex += b;
                    }
                    TETHER_LOGI(TAG, "  0x10E0:{} = {} byte(s): 0x{}",
                                sub, ssize, hex);
                }
            }
        }
        // Probe whether TwinSAFE parameter objects are SDO-writable.
        auto wr = sl.sdoWriteU8(0x8000, 3, 1);
        TETHER_LOGI(TAG, "slave {} SDO write 0x8000:3=1 -> {} abort=0x{:08X}",
                    idx, static_cast<int>(wr), sl.lastSdoAbortCode());
    }
    // Diagnosis history (ETG.1000.6): each subentry is a diagnosis message.
    uint8_t diag_count = 0;
    if (sl.sdoReadU8(0x10F3, 0, diag_count) == EtherCAT::SlaveError::Ok) {
        TETHER_LOGI(TAG, "slave {} CoE 0x10F3 diagnosis history: {} entries",
                    idx, diag_count);
        for (uint8_t sub = 1; sub <= diag_count && sub <= 20; ++sub) {
            uint8_t sbuf[64]{};
            size_t ssize = sizeof(sbuf);
            if (sl.sdoRead(0x10F3, sub, sbuf, ssize) == EtherCAT::SlaveError::Ok) {
                std::string hex;
                char b[4];
                for (size_t i = 0; i < ssize; ++i) {
                    snprintf(b, sizeof(b), "%02X", sbuf[i]);
                    hex += b;
                }
                TETHER_LOGI(TAG, "  0x10F3:{} = {} byte(s): 0x{}",
                            sub, ssize, hex);
            }
        }
    }
    // Probe vendor/TwinSAFE object ranges — log existing objects only.
    for (const auto& [lo, hi] : {std::pair{0x6000, 0x70FF},
                                 std::pair{0x8000, 0x88FF},
                                 std::pair{0xA000, 0xA0FF},
                                 std::pair{0xF000, 0xF9FF},
                                 std::pair{0xFB00, 0xFBFF}}) {
        for (uint32_t index = lo; index <= static_cast<uint32_t>(hi); ++index) {
            uint8_t buf[8]{};
            size_t size = sizeof(buf);
            if (sl.sdoRead(static_cast<uint16_t>(index), 0, buf, size) ==
                EtherCAT::SlaveError::Ok) {
                TETHER_LOGI(TAG, "slave {} CoE 0x{:04X} exists ({} byte(s))",
                            idx, index, size);
                for (uint8_t sub = 1; sub <= buf[0] && sub <= 32; ++sub) {
                    uint8_t sbuf[64]{};
                    size_t ssize = sizeof(sbuf);
                    if (sl.sdoRead(static_cast<uint16_t>(index), sub,
                                   sbuf, ssize) == EtherCAT::SlaveError::Ok) {
                        std::string hex;
                        char b[4];
                        for (size_t i = 0; i < ssize; ++i) {
                            snprintf(b, sizeof(b), "%02X", sbuf[i]);
                            hex += b;
                        }
                        TETHER_LOGI(TAG, "  0x{:04X}:{} = {} byte(s): 0x{}",
                                    index, sub, ssize, hex);
                    }
                }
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
    program.add_argument("--app-params")
        .help("SR-AppParams as hex bytes, e.g. \"0102 0304\"")
        .default_value(std::string{});
    program.add_argument("--failsafe")
        .help("Send FailSafeData instead of ProcessData in Data state")
        .flag();
    program.add_argument("--out0")
        .help("Drive safe output bit 0 high once Data state is reached")
        .flag();
    program.add_argument("--out-byte")
        .help("Safe output byte 0 value in Data state (hex/dec)")
        .default_value(-1)
        .scan<'i', int>();
    program.add_argument("--std-bytes")
        .help("Standard (non-safe) output bytes at the tail of SM2, hex, "
              "e.g. \"03 00\" — poked after each exchange")
        .default_value(std::string{});
    program.add_argument("--sdo-read")
        .help("SDO read, repeatable: \"index:subindex[:len]\" "
              "e.g. --sdo-read 800E:3")
        .default_value(std::vector<std::string>{})
        .append();
    program.add_argument("--sdo-write")
        .help("SDO write, repeatable: \"index:subindex:hexbytes\" "
              "e.g. --sdo-write 1011:1:6C6F6164")
        .default_value(std::vector<std::string>{})
        .append();
    program.add_argument("--preop-write")
        .help("Like --sdo-write but applied while the slave is still "
              "in PREOP, before the FSoE connection starts")
        .default_value(std::vector<std::string>{})
        .append();
    program.add_argument("--apwr")
        .help("Raw register write on the selected slave, repeatable: "
              "\"ado:hexbytes\" e.g. --apwr 0041:52")
        .default_value(std::vector<std::string>{})
        .append();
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
    auto parse_hex_bytes = [](const std::string& hex) {
        std::vector<uint8_t> out;
        const char* p = hex.c_str();
        while (*p) {
            while (*p && !std::isxdigit(static_cast<unsigned char>(*p))) ++p;
            if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) p += 2;
            if (!std::isxdigit(static_cast<unsigned char>(p[0]))) break;
            char tmp[3] = {p[0], '\0', '\0'};
            if (std::isxdigit(static_cast<unsigned char>(p[1]))) tmp[1] = p[1];
            out.push_back(
                static_cast<uint8_t>(std::strtoul(tmp, nullptr, 16)));
            p += std::strlen(tmp);
        }
        return out;
    };
    scfg.app_parameters =
        parse_hex_bytes(program.get<std::string>("--app-params"));
    g_std_bytes = parse_hex_bytes(program.get<std::string>("--std-bytes"));
    if (program.get<bool>("--out0")) g_out0.store(true);
    g_out_byte = program.get<int>("--out-byte");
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

    auto applySdoWrites = [&](const std::vector<std::string>& specs) {
        for (const auto& spec : specs) {
            unsigned index = 0, sub = 0;
            char hex[256]{};
            if (std::sscanf(spec.c_str(), "%x:%x:%255s", &index, &sub,
                            hex) != 3) {
                TETHER_LOGE(TAG, "bad sdo-write spec '{}'", spec);
                continue;
            }
            std::vector<uint8_t> data;
            for (const char* p = hex; p[0] && p[1]; p += 2) {
                data.push_back(static_cast<uint8_t>(
                    std::strtoul(std::string(p, 2).c_str(), nullptr, 16)));
            }
            auto& sl = safe.slave();
            auto err = sl.sdoWrite(static_cast<uint16_t>(index),
                                   static_cast<uint8_t>(sub),
                                   data.data(), data.size());
            TETHER_LOGI(TAG, "SDO write 0x{:04X}:{} ({} byte(s)) -> {} "
                        "abort=0x{:08X}", index, sub, data.size(),
                        static_cast<int>(err), sl.lastSdoAbortCode());
        }
    };

    const auto preop_writes =
        program.get<std::vector<std::string>>("--preop-write");
    if (!preop_writes.empty()) {
        // configure() leaves the slave in SafeOp: mailbox up, but the
        // FSoE exchange isn't pumping yet — the closest we get to a
        // "no connection" state for guarded parameter objects.
        if (auto r = safe.configure(scfg); !r) {
            TETHER_LOGE(TAG, "configure() for preop writes failed: {}",
                        Beckhoff::errorToString(r.error()));
        } else {
            applySdoWrites(preop_writes);
        }
    }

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

    applySdoWrites(program.get<std::vector<std::string>>("--sdo-write"));

    for (const auto& spec :
         program.get<std::vector<std::string>>("--sdo-read")) {
        unsigned index = 0, sub = 0, len = 16;
        const int n = std::sscanf(spec.c_str(), "%x:%x:%u", &index, &sub,
                                  &len);
        if (n < 2) {
            TETHER_LOGE(TAG, "bad sdo-read spec '{}'", spec);
            continue;
        }
        std::vector<uint8_t> buf(len, 0);
        size_t size = buf.size();
        auto& sl = safe.slave();
        auto err = sl.sdoRead(static_cast<uint16_t>(index),
                              static_cast<uint8_t>(sub),
                              buf.data(), size);
        if (err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGI(TAG, "SDO read 0x{:04X}:{} -> {} abort=0x{:08X}",
                        index, sub, static_cast<int>(err),
                        sl.lastSdoAbortCode());
        } else {
            std::string hex;
            char b[4];
            for (size_t i = 0; i < size; ++i) {
                snprintf(b, sizeof(b), "%02X", buf[i]);
                hex += b;
            }
            TETHER_LOGI(TAG, "SDO read 0x{:04X}:{} = {} byte(s): 0x{}",
                        index, sub, size, hex);
        }
    }

    for (const auto& spec :
         program.get<std::vector<std::string>>("--apwr")) {
        unsigned ado = 0;
        char hex[256]{};
        if (std::sscanf(spec.c_str(), "%x:%255s", &ado, hex) != 2) {
            TETHER_LOGE(TAG, "bad --apwr spec '{}'", spec);
            continue;
        }
        std::vector<uint8_t> data;
        for (const char* p = hex; p[0] && p[1]; p += 2) {
            data.push_back(static_cast<uint8_t>(
                std::strtoul(std::string(p, 2).c_str(), nullptr, 16)));
        }
        const bool ok = safe.slave().apwr(static_cast<uint16_t>(ado),
                                          data.data(),
                                          static_cast<uint16_t>(data.size()),
                                          500);
        TETHER_LOGI(TAG, "APWR 0x{:04X} <- {} byte(s) -> {}", ado,
                    data.size(), ok ? "OK" : "FAIL");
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
        runStream(safe, duration_sec, program.get<bool>("--failsafe"));
    }

    safe.stop();
    master.stop();
    EtherCAT::shutdownHostEthernet(session);

    TETHER_LOGI(TAG, "Done.");
    return 0;
}
