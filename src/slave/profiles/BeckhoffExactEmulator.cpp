// SPDX-License-Identifier: MIT
#include "tether/slave/BeckhoffExactEmulator.hpp"

#include "tether/ethercat/BeckhoffEsiRuntime.hpp"
#ifdef TETHER_SLAVE_HAS_FSOE
#include "tether/fsoe/FSoESlave.hpp"
#endif

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

#include <cstring>
#include <optional>
#include <unordered_map>

namespace EtherCAT::slave {
namespace {

uint64_t readBits(const uint8_t* ram, uint32_t bit, uint8_t bits) {
    uint64_t v = 0;
    if (!ram || !bits) return 0;
    for (uint8_t i = 0; i < bits; ++i) {
        const uint32_t at = bit + i;
        if (ram[at / 8] & (1u << (at % 8))) v |= 1ull << i;
    }
    return v;
}

void writeBits(uint8_t* ram, uint32_t bit, uint64_t value, uint8_t bits) {
    if (!ram || !bits) return;
    for (uint8_t i = 0; i < bits; ++i) {
        const uint32_t at = bit + i;
        if (value & (1ull << i)) ram[at / 8] |= static_cast<uint8_t>(1u << (at % 8));
        else                     ram[at / 8] &= static_cast<uint8_t>(~(1u << (at % 8)));
    }
}

int64_t signExtend(uint64_t v, uint8_t bits) {
    if (!bits || bits >= 64) return static_cast<int64_t>(v);
    const uint64_t sign = 1ull << (bits - 1);
    return (v & sign) ? static_cast<int64_t>(v | (~0ull << bits))
                      : static_cast<int64_t>(v);
}

uint64_t unsignedCapped(int64_t v, uint8_t bits) {
    if (!bits) return 0;
    if (bits >= 64) return static_cast<uint64_t>(v);
    return static_cast<uint64_t>(v) & ((1ull << bits) - 1ull);
}

std::string lower(const char* s) {
    std::string r = s ? s : "";
    std::transform(r.begin(), r.end(), r.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return r;
}

bool contains(const char* s, const char* needle) {
    return lower(s).find(needle) != std::string::npos;
}

uint32_t floatBits(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}

} // namespace

struct BeckhoffExactEmulator::Impl {
    struct Field {
        uint32_t bit = 0;
        uint8_t bits = 0;
        uint16_t index = 0;
        uint8_t sub = 0;
        uint16_t pdo = 0;
        bool tx = false;
        uint8_t sm = 0;
        const char* name = "";
        uint16_t order = 0;
        explicit operator bool() const { return bits != 0; }
    };

    struct Encoder {
        bool present = false;
        bool drivenByTerminal = false;
        int bank = 0;
        Field value, latchValue, setValue, ctrlByte, statusByte;
        Field setCounter, inhibitCounter, latchPos, latchNeg;
        double position = 0.0;
        double velocity = 0.0;     // increments/s when not drive-driven
        double latch = 0.0;
        bool latchExt = false;
        bool latchValid = false;
        bool latchArmed = false;
        bool setDone = false;
        bool inhibited = false;
        bool prevLatchExt = false;
        bool prevLatchEnable = false;
        bool prevSet = false;
    };

    struct PosDrive {
        bool present = false;
        int bank = 0;
        int encoder = -1;
        Field enable, reset, reduceTorque, velocity, targetPosition;
        bool enabled = false;
        bool reduced = false;
        bool fault = false;
        bool din1 = false;
        bool din2 = false;
        bool prevReset = false;
        int32_t commandedVelocity = 0;
        int32_t target = 0;
    };

    struct PulseChannel {
        bool present = false;
        int channel = 0;
        int encoder = -1;
        Field frequencySelect, disableRamp, goCounter, automaticDirection;
        Field forward, reverse, frequency, targetCounter;
        bool sel = false;
        bool go = false;
        bool fwd = true;
        bool rev = false;
        uint32_t freq = 0;
        int32_t target = 0;
        bool moving = false;
    };

    struct SampleGroup {
        bool present = false;
        uint16_t object = 0;
        std::vector<Field> samples;
        double value = 0.0;
        double amplitude = 0.0;
        double frequency = 50.0;
        double phase = 0.0;
    };

    struct MeasurementValue {
        Field field;
        double value = 0.0;
        bool isFloat = false;
        std::string key;
    };

    struct Ds402 {
        bool present = false;
        Field controlword, statusword, targetPosition, actualPosition;
        Field targetVelocity, actualVelocity, targetTorque, actualTorque;
        Field mode, modeDisplay, followingError, errorCode, txInvalid;
        int state = 1; // Switch-on-disabled
        uint16_t control = 0;
        int32_t targetPos = 0;
        int32_t targetVel = 0;
        int16_t targetTrq = 0;
        int8_t operatingMode = 8;  // CSP is the normal compact-drive default
        double position = 0.0;
        double velocity = 0.0;
        bool faultInjected = false;
        bool prevFaultReset = false;
    };

    struct CommChannel {
        Field rxCtrl, txStatus;
        std::vector<Field> rxData;
        std::vector<Field> txData;
        std::vector<uint8_t> lastTx;
        std::vector<int32_t> injected;
        bool injectValid = false;
        bool loopback = true;
    };

    struct PowerValue {
        Field field;
        float value = 0.0f;
        std::string key;
    };

#ifdef TETHER_SLAVE_HAS_FSOE
    struct FsoeBridge {
        bool present = false;
        uint32_t rxByteBit = 0;
        uint32_t txByteBit = 0;
        size_t rxBytes = 0;
        size_t txBytes = 0;
        size_t safeInputBytes = 0;
        size_t safeOutputBytes = 0;
        std::unique_ptr<FSoE::FSoESlave> slave;
        uint64_t timeMs = 0;
    } fsoe;
#endif

    explicit Impl(const Beckhoff::Esi::DeviceDef& d) : dev(d) {
        scanEntries();
        configureEncoders();
        configurePulseTrain();
        configurePosDrives();
        configureDs402();
        configureComm();
        configurePower();
        configureMeasurementInputs();
        configureFsoe();
        buildVariables();
    }

    const Beckhoff::Esi::DeviceDef& dev;
    std::vector<Field> entries;
    std::vector<Encoder> encoders;
    std::vector<PosDrive> posDrives;
    std::vector<PulseChannel> pulseChannels;
    std::vector<SampleGroup> sampleGroups;
    std::vector<MeasurementValue> measurementValues;
    Ds402 ds402;
    std::vector<CommChannel> comms;
    std::vector<PowerValue> powerValues;
    bool statusToggle = false;

    enum class VarKind : uint8_t {
        EncPosition, EncVelocity, EncLatchExt, EncLatch,
        PosFault, PosDin1, PosDin2,
        SampleValue, SampleAmplitude, SampleFrequency,
        Measurement,
        Ds402Position, Ds402Fault,
        Power,
        CommLoopback, CommRxValid, CommRxByte, CommTxByte,
        FsoeInputBit, FsoeOutputBit, FsoeState,
    };
    struct Binding {
        Variable var;
        VarKind kind;
        size_t a = 0;
        size_t b = 0;
    };
    std::vector<Variable> vars;
    std::unordered_map<std::string, Binding> bindings;

    void scanEntries() {
        const auto sms = Beckhoff::Esi::runtimeSms(dev);
        for (bool tx : {false, true}) {
            const uint8_t wantType = tx ? 4 : 3;
            for (const auto& sm : sms) {
                if (sm.type != wantType || !sm.length) continue;
                uint32_t bitInSm = 0;
                for (uint16_t ei = 0; ei < dev.entry_count; ++ei) {
                    const auto& e = Beckhoff::Esi::kEntries[dev.first_entry + ei];
                    if ((e.tx != 0) != tx || e.sm != sm.channel) continue;
                    Field f;
                    f.bit = static_cast<uint32_t>(sm.phys - 0x1000) * 8 + bitInSm;
                    f.bits = e.bit_length;
                    f.index = e.index;
                    f.sub = e.subindex;
                    f.pdo = e.pdo;
                    f.tx = tx;
                    f.sm = e.sm;
                    f.name = e.name;
                    f.order = ei;
                    entries.push_back(f);
                    bitInSm += e.bit_length;
                }
            }
        }
    }

    std::optional<Field> find(bool tx, uint16_t index, int sub, unsigned occurrence = 0) const {
        unsigned seen = 0;
        for (const auto& f : entries) {
            if (f.tx == tx && f.index == index && (sub < 0 || f.sub == sub)) {
                if (seen++ == occurrence) return f;
            }
        }
        return std::nullopt;
    }

    std::optional<Field> findName(bool tx, const char* needle, uint8_t minBits = 1,
                                  unsigned occurrence = 0) const {
        unsigned seen = 0;
        for (const auto& f : entries) {
            if (f.tx == tx && f.bits >= minBits && contains(f.name, needle)) {
                if (seen++ == occurrence) return f;
            }
        }
        return std::nullopt;
    }

    static uint64_t get(const uint8_t* ram, const Field& f) {
        return f ? readBits(ram, f.bit, f.bits) : 0;
    }
    static int64_t getSigned(const uint8_t* ram, const Field& f) {
        return signExtend(get(ram, f), f.bits);
    }
    static void put(uint8_t* ram, const Field& f, uint64_t v) {
        if (f) writeBits(ram, f.bit, v, f.bits);
    }
    static void putSigned(uint8_t* ram, const Field& f, int64_t v) {
        if (f) writeBits(ram, f.bit, unsignedCapped(v, f.bits), f.bits);
    }

    void configureEncoders() {
        encoders.resize(16);
        for (int bank = 0; bank < 16; ++bank) {
            const uint16_t inObj = static_cast<uint16_t>(0x6000 + bank * 0x10);
            const uint16_t outObj = static_cast<uint16_t>(0x7000 + bank * 0x10);
            Field value;
            // POS/counter terminals use :17; compact encoder interfaces often
            // use :02 with a plain "Value" name.
            for (const auto& f : entries) {
                if (!f.tx || f.index != inObj || f.bits < 16) continue;
                const bool semantic = contains(f.name, "counter value") ||
                                      contains(f.name, "position") ||
                                      lower(f.name) == "value";
                const bool statusOnly = contains(f.name, "status") || contains(f.name, "latch");
                if (semantic && !statusOnly) { value = f; break; }
            }
            if (!value) continue;
            // Ordinary analog input terminals also map a channel word named
            // "Value" at 0x60xx:17.  They are not counters/encoders: only
            // adopt that generic spelling when the terminal has a matching
            // output object/control interface.  Encoder and counter terminals
            // either name the field counter/position explicitly or expose
            // 0x70xx control entries.
            const bool explicitCounter = contains(value.name, "counter") ||
                                         contains(value.name, "position");
            const bool hasOutputObject = find(false, static_cast<uint16_t>(0x7000 + bank * 0x10), -1).has_value();
            if (!explicitCounter && !hasOutputObject) continue;
            Encoder e;
            e.present = true;
            e.bank = bank;
            e.value = value;
            e.latchValue = find(true, inObj, 0x12).value_or(Field{});
            if (!e.latchValue) {
                for (const auto& f : entries) {
                    if (f.tx && f.index == inObj && f.bits >= 16 && contains(f.name, "latch")) {
                        e.latchValue = f;
                        break;
                    }
                }
            }
            e.setValue = find(false, outObj, 0x11).value_or(Field{});
            if (!e.setValue) e.setValue = find(false, outObj, 0x02).value_or(Field{});
            e.ctrlByte = find(false, outObj, 0x01).value_or(Field{});
            if (e.ctrlByte && !(e.ctrlByte.bits >= 8 && contains(e.ctrlByte.name, "ctrl")))
                e.ctrlByte = Field{};
            e.statusByte = find(true, inObj, 0x01).value_or(Field{});
            if (e.statusByte && !(e.statusByte.bits >= 8 && contains(e.statusByte.name, "status")))
                e.statusByte = Field{};
            e.setCounter = find(false, outObj, 0x03).value_or(Field{});
            e.inhibitCounter = find(false, outObj, 0x04).value_or(Field{});
            if (e.inhibitCounter && !contains(e.inhibitCounter.name, "inhibit"))
                e.inhibitCounter = Field{};
            e.latchPos = find(false, outObj, 0x02).value_or(Field{});
            e.latchNeg = find(false, outObj, 0x04).value_or(Field{});
            encoders[bank] = e;
        }
    }

    void configurePulseTrain() {
        // EL2522-class PTO terminals own one pulse control object per
        // channel (0x7000/0x7010, ...).  Their counter readback lives in
        // ENC object banks 2+ch on the multi-channel parts.  Frequency
        // integrates into the counter, go-counter stops at the target, and
        // the PTO status bits report selection/end-of-count and motion.
        for (int ch = 0; ch < 8; ++ch) {
            const uint16_t obj = static_cast<uint16_t>(0x7000 + ch * 0x10);
            auto freq = find(false, obj, 0x11);
            if (!freq || freq->bits < 16) continue;
            PulseChannel p;
            p.present = true;
            p.channel = ch;
            p.frequency = *freq;
            p.frequencySelect = find(false, obj, 0x01).value_or(Field{});
            p.disableRamp = find(false, obj, 0x02).value_or(Field{});
            p.goCounter = find(false, obj, 0x03).value_or(Field{});
            p.automaticDirection = find(false, obj, 0x04).value_or(Field{});
            p.forward = find(false, obj, 0x05).value_or(Field{});
            p.reverse = find(false, obj, 0x06).value_or(Field{});
            p.targetCounter = find(false, obj, 0x12).value_or(Field{});
            const int encBank = ch + 2;
            if (encBank < static_cast<int>(encoders.size()) && encoders[encBank].present) {
                p.encoder = encBank;
                encoders[encBank].drivenByTerminal = true;
            }
            pulseChannels.push_back(p);
        }
    }

    void configurePosDrives() {
        for (int bank = 1; bank < 16; ++bank) {
            const uint16_t outObj = static_cast<uint16_t>(0x7000 + bank * 0x10);
            const uint16_t inObj = static_cast<uint16_t>(0x6000 + bank * 0x10);
            auto en = find(false, outObj, 0x01);
            if (!en || !contains(en->name, "enable")) continue;
            PosDrive d;
            d.present = true;
            d.bank = bank;
            d.enable = *en;
            d.reset = find(false, outObj, 0x02).value_or(Field{});
            d.reduceTorque = find(false, outObj, 0x03).value_or(Field{});
            d.velocity = find(false, outObj, 0x21).value_or(Field{});
            d.targetPosition = find(false, outObj, 0x17).value_or(Field{});
            // Banked DC/stepper terminals pair drive bank 2n+1 or 2n+2 with
            // encoder bank n in the Beckhoff POS layout.
            const int encBank = bank / 2;
            if (encBank < static_cast<int>(encoders.size()) && encoders[encBank].present) {
                d.encoder = encBank;
                encoders[encBank].drivenByTerminal = true;
            }
            (void)inObj;
            posDrives.push_back(d);
        }
    }

    void configureDs402() {
        auto cw = findName(false, "controlword", 16);
        if (!cw) cw = find(false, 0x6040, 0);
        auto sw = findName(true, "statusword", 16);
        if (!sw) sw = find(true, 0x6041, 0);
        if (!cw || !sw) return;
        ds402.present = true;
        ds402.controlword = *cw;
        ds402.statusword = *sw;
        ds402.targetPosition = find(false, 0x607a, 0).value_or(Field{});
        if (!ds402.targetPosition) ds402.targetPosition = findName(false, "target position", 16).value_or(Field{});
        ds402.actualPosition = find(true, 0x6064, 0).value_or(Field{});
        if (!ds402.actualPosition) ds402.actualPosition = findName(true, "position actual", 16).value_or(Field{});
        if (!ds402.actualPosition) ds402.actualPosition = findName(true, "position", 16).value_or(Field{});
        ds402.targetVelocity = find(false, 0x60ff, 0).value_or(Field{});
        ds402.actualVelocity = find(true, 0x606c, 0).value_or(Field{});
        ds402.targetTorque = find(false, 0x6071, 0).value_or(Field{});
        ds402.actualTorque = find(true, 0x6077, 0).value_or(Field{});
        ds402.mode = find(false, 0x6060, 0).value_or(Field{});
        ds402.modeDisplay = find(true, 0x6061, 0).value_or(Field{});
        ds402.followingError = findName(true, "following error", 16).value_or(Field{});
        ds402.errorCode = find(true, 0x603f, 0).value_or(Field{});
        for (const auto& f : entries) {
            if (f.tx && f.bits == 1 && contains(f.name, "txpdo data invalid") &&
                contains(f.name, "position actual value")) {
                ds402.txInvalid = f;
                break;
            }
        }
        // Vendor-specific compact drives often place DS402 feedback in the
        // generic 0x60xx object numbering scheme.  Do not also treat those
        // feedback words as independent encoder channels; the DS402 model
        // owns them and publishes the final values later in updateTx().
        for (auto& e : encoders) {
            if (!e.present) continue;
            if ((ds402.actualPosition && e.value.bit == ds402.actualPosition.bit) ||
                (ds402.actualVelocity && e.value.bit == ds402.actualVelocity.bit))
                e.present = false;
        }
    }

    void configureComm() {
        std::vector<Field> rxCtrls, txStats;
        for (const auto& f : entries) {
            if (!f.tx && (lower(f.name) == "ctrl" || lower(f.name) == "control") && f.bits >= 8)
                rxCtrls.push_back(f);
            if (f.tx && lower(f.name) == "status" && f.bits >= 8)
                txStats.push_back(f);
        }
        const size_t n = std::min(rxCtrls.size(), txStats.size());
        for (size_t i = 0; i < n; ++i) {
            CommChannel ch;
            ch.rxCtrl = rxCtrls[i];
            ch.txStatus = txStats[i];
            const uint16_t rpdo = rxCtrls[i].pdo;
            const uint16_t tpdo = txStats[i].pdo;
            for (const auto& f : entries) {
                if (!f.tx && f.pdo == rpdo && contains(f.name, "data out") && f.bits == 8)
                    ch.rxData.push_back(f);
                if (f.tx && f.pdo == tpdo && contains(f.name, "data in") && f.bits == 8)
                    ch.txData.push_back(f);
            }
            // Encoder/pulse terminals also use generic Ctrl/Status register
            // names.  Only byte-FIFO devices with data entries are comm
            // channels; control/status-only devices are handled by their
            // own family models.
            if (ch.rxData.empty() || ch.txData.empty()) continue;
            ch.lastTx.assign(ch.rxData.size(), 0);
            ch.injected.assign(std::min<size_t>(ch.txData.size(), 8), 0);
            comms.push_back(ch);
        }
    }

    void configurePower() {
        static const char* needles[] = {
            "voltage", "current", "active power", "apparent power",
            "reactive power", "power factor", "frequency", "energy"
        };
        bool powerContext = false;
        for (const auto& f : entries) {
            if (!f.tx || f.bits != 32) continue;
            if (contains(f.name, "voltage") || contains(f.name, "power") ||
                contains(f.name, "frequency") || contains(f.name, "energy"))
                powerContext = true;
        }
        for (const auto& f : entries) {
            if (!f.tx || f.bits != 32) continue;
            bool power = false;
            for (const auto* n : needles) if (contains(f.name, n)) power = true;
            // Drives can export a current/torque actual value.  A lone
            // current channel is not a power-measurement terminal; require
            // the wider voltage/power/energy measurement context for
            // current-only names so power defaults never overwrite DS402
            // feedback.
            if (!powerContext && contains(f.name, "current") &&
                !contains(f.name, "voltage") && !contains(f.name, "power"))
                power = false;
            if (!power) continue;
            PowerValue pv;
            pv.field = f;
            if (contains(f.name, "voltage")) pv.value = 230.0f;
            else if (contains(f.name, "frequency")) pv.value = 50.0f;
            else if (contains(f.name, "power factor")) pv.value = 1.0f;
            else pv.value = 0.0f;
            char key[96];
            std::snprintf(key, sizeof(key), "power.x%04x.%02x", f.index, f.sub);
            pv.key = key;
            powerValues.push_back(pv);
        }
    }

    void configureMeasurementInputs() {
        // Oversampling measurement terminals (ELM3xxx/EL37xx) expose arrays
        // of synchronized samples.  Group them by object and provide a small
        // physical signal generator: either a constant externally controlled
        // value or a sine wave with externally controlled amplitude and
        // frequency.  Scalar 32-bit high-precision measurement inputs (for
        // example strain-gauge terminals) get a writable variable as well;
        // ordinary 16-bit analog-input "Value" channels remain owned by the
        // fleet's aiN compatibility surface.
        for (const auto& f : entries) {
            if (!f.tx || f.bits != 16 || !contains(f.name, "samples__array")) continue;
            auto it = std::find_if(sampleGroups.begin(), sampleGroups.end(),
                                   [&](const SampleGroup& g) { return g.object == f.index; });
            if (it == sampleGroups.end()) {
                SampleGroup g;
                g.present = true;
                g.object = f.index;
                g.samples.push_back(f);
                sampleGroups.push_back(g);
            } else {
                it->samples.push_back(f);
            }
        }
        for (const auto& f : entries) {
            if (!f.tx || f.bits != 32 || !contains(f.name, "value")) continue;
            bool owned = false;
            for (const auto& e : encoders)
                if (e.present && (e.value.bit == f.bit || e.latchValue.bit == f.bit)) owned = true;
            for (const auto& pv : powerValues)
                if (pv.field.bit == f.bit) owned = true;
            if (ds402.present &&
                (ds402.actualPosition.bit == f.bit || ds402.actualVelocity.bit == f.bit ||
                 ds402.followingError.bit == f.bit)) owned = true;
            if (owned) continue;
            MeasurementValue mv;
            mv.field = f;
            mv.isFloat = f.name && std::string(f.name).find("REAL") != std::string::npos;
            char key[96];
            std::snprintf(key, sizeof(key), "meas.x%04x.%02x", f.index, f.sub);
            mv.key = key;
            measurementValues.push_back(mv);
        }
    }

    void configureFsoe() {
#ifdef TETHER_SLAVE_HAS_FSOE
        auto rxCmd = find(false, 0x7000, 0x01);
        auto rxCrc = find(false, 0x7000, 0x02);
        auto rxConn = find(false, 0x7000, 0x03);
        auto txCmd = find(true, 0x6000, 0x01);
        auto txCrc = find(true, 0x6000, 0x03);
        auto txConn = find(true, 0x6000, 0x04);
        if (!rxCmd || !rxCrc || !rxConn || !txCmd || !txCrc || !txConn) return;
        if ((rxCmd->bit % 8) || (txCmd->bit % 8)) return;
        fsoe.present = true;
        fsoe.rxByteBit = rxCmd->bit;
        fsoe.txByteBit = txCmd->bit;
        fsoe.rxBytes = (rxConn->bit + rxConn->bits - rxCmd->bit + 7) / 8;
        fsoe.txBytes = (txConn->bit + txConn->bits - txCmd->bit + 7) / 8;
        unsigned inBits = 0, outBits = 0;
        for (const auto& f : entries) {
            if (f.tx && f.index > 0x6000 && f.index < 0x6010 && f.bits)
                inBits += f.bits;
            if (!f.tx && f.index > 0x7000 && f.index < 0x7010 && f.bits)
                outBits += f.bits;
        }
        fsoe.safeInputBytes = std::max<size_t>(1, (inBits + 7) / 8);
        fsoe.safeOutputBytes = std::max<size_t>(1, (outBits + 7) / 8);
        FSoE::FSoESlaveConfig cfg;
        cfg.slaveAddress = 1;
        cfg.safetyAddress = 1;
        cfg.connectionId = 0;
        cfg.safeInputSize = static_cast<uint8_t>(std::min<size_t>(fsoe.safeInputBytes, 16));
        cfg.safeOutputSize = static_cast<uint8_t>(std::min<size_t>(fsoe.safeOutputBytes, 16));
        cfg.acceptAnyConnectionId = true;
        cfg.crcResyncEnabled = true;
        cfg.initialSeqNo = 1;
        cfg.watchdogTimeoutMs = 1000;
        fsoe.slave = std::make_unique<FSoE::FSoESlave>(cfg);
        fsoe.present = fsoe.slave->initialize();
#endif
    }

    void addVar(const std::string& key, const std::string& desc, VariableType type,
                bool writable, VarKind kind, size_t a = 0, size_t b = 0) {
        Binding x{{key, desc, type, writable}, kind, a, b};
        vars.push_back(x.var);
        bindings.emplace(key, x);
    }

    void buildVariables() {
        for (size_t i = 0; i < encoders.size(); ++i) {
            if (!encoders[i].present) continue;
            const std::string p = "enc" + std::to_string(i) + ".";
            addVar(p + "position", "Encoder/counter position", VariableType::I32, true,
                   VarKind::EncPosition, i);
            addVar(p + "velocity", "External encoder velocity (increments/s)",
                   VariableType::I32, true, VarKind::EncVelocity, i);
            addVar(p + "latch_ext", "External latch input", VariableType::Bool, true,
                   VarKind::EncLatchExt, i);
            addVar(p + "latch", "Captured latch value", VariableType::I32, false,
                   VarKind::EncLatch, i);
        }
        for (size_t i = 0; i < posDrives.size(); ++i) {
            const std::string p = "drive" + std::to_string(i) + ".";
            addVar(p + "fault", "Inject power-stage fault", VariableType::Bool, true,
                   VarKind::PosFault, i);
            addVar(p + "din1", "Digital input 1", VariableType::Bool, true,
                   VarKind::PosDin1, i);
            addVar(p + "din2", "Digital input 2", VariableType::Bool, true,
                   VarKind::PosDin2, i);
        }
        if (ds402.present) {
            addVar("axis.position", "DS402 actual position override", VariableType::I32, true,
                   VarKind::Ds402Position);
            addVar("axis.fault", "Inject DS402 drive fault", VariableType::Bool, true,
                   VarKind::Ds402Fault);
        }
        for (size_t i = 0; i < sampleGroups.size(); ++i) {
            char obj[16];
            std::snprintf(obj, sizeof(obj), "x%04x", sampleGroups[i].object);
            const std::string p = std::string("meas.") + obj + ".";
            addVar(p + "value", "Constant oversampling measurement value",
                   VariableType::I32, true, VarKind::SampleValue, i);
            addVar(p + "amplitude", "Oversampling sine amplitude",
                   VariableType::I32, true, VarKind::SampleAmplitude, i);
            addVar(p + "frequency", "Oversampling sine frequency (Hz)",
                   VariableType::F32, true, VarKind::SampleFrequency, i);
        }
        for (size_t i = 0; i < measurementValues.size(); ++i) {
            addVar(measurementValues[i].key, "High-precision measurement input",
                   VariableType::I32, true, VarKind::Measurement, i);
        }
        for (size_t i = 0; i < powerValues.size(); ++i) {
            addVar(powerValues[i].key, "Power measurement " + lower(powerValues[i].field.name),
                   VariableType::F32, true, VarKind::Power, i);
        }
        for (size_t i = 0; i < comms.size(); ++i) {
            const std::string p = "comm" + std::to_string(i) + ".";
            addVar(p + "loopback", "Loop transmitted serial bytes back to master",
                   VariableType::Bool, true, VarKind::CommLoopback, i);
            addVar(p + "rx_valid", "Use injected comm*.rx bytes instead of loopback",
                   VariableType::Bool, true, VarKind::CommRxValid, i);
            for (size_t j = 0; j < comms[i].injected.size(); ++j)
                addVar(p + "rx" + std::to_string(j), "Injected serial receive byte",
                       VariableType::I32, true, VarKind::CommRxByte, i, j);
            for (size_t j = 0; j < std::min<size_t>(comms[i].lastTx.size(), 8); ++j)
                addVar(p + "tx" + std::to_string(j), "Last transmitted serial byte",
                       VariableType::I32, false, VarKind::CommTxByte, i, j);
        }
#ifdef TETHER_SLAVE_HAS_FSOE
        if (fsoe.present) {
            for (size_t i = 0; i < fsoe.safeInputBytes * 8; ++i)
                addVar("safety.in" + std::to_string(i), "TwinSAFE safe input bit",
                       VariableType::Bool, true, VarKind::FsoeInputBit, i);
            for (size_t i = 0; i < fsoe.safeOutputBytes * 8; ++i)
                addVar("safety.out" + std::to_string(i), "TwinSAFE safe output bit",
                       VariableType::Bool, false, VarKind::FsoeOutputBit, i);
            addVar("safety.state", "FSoE connection state", VariableType::I32, false,
                   VarKind::FsoeState);
        }
#endif
    }

    void processRx(const uint8_t* ram) {
        if (!ram) return;
        processEncodersRx(ram);
        processPulseRx(ram);
        processPosRx(ram);
        processDs402Rx(ram);
        processCommRx(ram);
        processFsoeRx(ram);
    }

    void processEncodersRx(const uint8_t* ram) {
        for (auto& e : encoders) {
            if (!e.present) continue;
            bool set = false;
            bool latchPos = false, latchNeg = false;
            bool latchC = false;
            if (e.ctrlByte && e.ctrlByte.bits >= 8) {
                const uint8_t ctrl = static_cast<uint8_t>(get(ram, e.ctrlByte));
                latchC = ctrl & 0x01;
                latchPos = ctrl & 0x02;
                set = ctrl & 0x04;
                latchNeg = ctrl & 0x08;
            } else {
                latchPos = e.latchPos && get(ram, e.latchPos);
                latchNeg = e.latchNeg && get(ram, e.latchNeg);
                set = e.setCounter && get(ram, e.setCounter);
                if (e.inhibitCounter) e.inhibited = get(ram, e.inhibitCounter) != 0;
            }
            if (set && !e.prevSet) {
                e.position = static_cast<double>(getSigned(ram, e.setValue));
                e.setDone = true;
            } else if (!set) {
                e.setDone = false;
            }
            e.prevSet = set;

            // Beckhoff latch enables are re-armed by clearing the enable.
            // The first external-latch edge while armed captures the counter;
            // later edges are ignored until the master clears and re-sets the
            // enable.  This is the behavior PLC motion blocks rely on when
            // probing/touching off an encoder input.
            const bool latchEnable = latchC || latchPos || latchNeg;
            if (!latchEnable) {
                e.latchArmed = false;
                e.latchValid = false;
            } else if (!e.prevLatchEnable) {
                e.latchArmed = true;
            }
            if (latchEnable && e.latchArmed && e.latchExt && !e.prevLatchExt) {
                e.latch = e.position;
                e.latchValid = true;
                e.latchArmed = false;
            }
            e.prevLatchEnable = latchEnable;
            e.prevLatchExt = e.latchExt;
        }
    }

    void processPulseRx(const uint8_t* ram) {
        for (auto& p : pulseChannels) {
            p.sel = get(ram, p.frequencySelect) != 0;
            p.go = get(ram, p.goCounter) != 0;
            p.fwd = !p.forward || get(ram, p.forward) != 0;
            p.rev = p.reverse && get(ram, p.reverse) != 0;
            p.freq = static_cast<uint32_t>(get(ram, p.frequency));
            if (p.targetCounter) p.target = static_cast<int32_t>(getSigned(ram, p.targetCounter));
        }
    }

    void processPosRx(const uint8_t* ram) {
        for (auto& d : posDrives) {
            d.enabled = get(ram, d.enable) != 0;
            const bool reset = get(ram, d.reset) != 0;
            if (reset && !d.prevReset) d.fault = false;
            d.prevReset = reset;
            d.reduced = get(ram, d.reduceTorque) != 0;
            d.commandedVelocity = static_cast<int32_t>(getSigned(ram, d.velocity));
            if (d.targetPosition) d.target = static_cast<int32_t>(getSigned(ram, d.targetPosition));
        }
    }

    void processDs402Rx(const uint8_t* ram) {
        if (!ds402.present) return;
        ds402.control = static_cast<uint16_t>(get(ram, ds402.controlword));
        ds402.targetPos = static_cast<int32_t>(getSigned(ram, ds402.targetPosition));
        if (ds402.targetVelocity) ds402.targetVel = static_cast<int32_t>(getSigned(ram, ds402.targetVelocity));
        if (ds402.targetTorque) ds402.targetTrq = static_cast<int16_t>(getSigned(ram, ds402.targetTorque));
        if (ds402.mode) {
            const int8_t m = static_cast<int8_t>(getSigned(ram, ds402.mode));
            if (m != 0) ds402.operatingMode = m;
        }

        const bool switchOn = ds402.control & 0x0001;
        const bool enableVoltage = ds402.control & 0x0002;
        const bool quickStop = ds402.control & 0x0004;
        const bool enableOperation = ds402.control & 0x0008;
        const bool faultReset = ds402.control & 0x0080;
        if (faultReset && !ds402.prevFaultReset && ds402.state == 7) {
            ds402.faultInjected = false;
            ds402.state = 1;
        }
        ds402.prevFaultReset = faultReset;
        if (ds402.faultInjected) {
            ds402.state = 7;
            return;
        }
        switch (ds402.state) {
        case 1: if (!switchOn && enableVoltage && quickStop) ds402.state = 2; break;
        case 2:
            if (switchOn && enableVoltage && quickStop && !enableOperation) ds402.state = 3;
            else if (!enableVoltage || !quickStop) ds402.state = 1;
            break;
        case 3:
            if (switchOn && enableVoltage && quickStop && enableOperation) ds402.state = 4;
            else if (!switchOn && enableVoltage && quickStop) ds402.state = 2;
            else if (!enableVoltage) ds402.state = 1;
            break;
        case 4:
            if (switchOn && enableVoltage && quickStop && !enableOperation) ds402.state = 3;
            else if (!switchOn && enableVoltage && quickStop) ds402.state = 2;
            else if (!enableVoltage) ds402.state = 1;
            else if (!quickStop) ds402.state = 5;
            break;
        case 5:
            if (!enableVoltage) ds402.state = 1;
            else if (switchOn && enableVoltage && quickStop && enableOperation &&
                     std::abs(ds402.velocity) < 10.0) ds402.state = 4;
            break;
        default: break;
        }
    }

    void processCommRx(const uint8_t* ram) {
        for (auto& c : comms) {
            for (size_t i = 0; i < c.rxData.size(); ++i)
                c.lastTx[i] = static_cast<uint8_t>(get(ram, c.rxData[i]));
        }
    }

    void processFsoeRx(const uint8_t* ram) {
#ifdef TETHER_SLAVE_HAS_FSOE
        if (!fsoe.present) return;
        std::vector<uint8_t> frame(fsoe.rxBytes, 0);
        for (size_t i = 0; i < frame.size(); ++i)
            frame[i] = static_cast<uint8_t>(readBits(ram, fsoe.rxByteBit + i * 8, 8));
        fsoe.slave->processRxFrame(frame.data(), frame.size());
#endif
    }

    void simulate(uint64_t deltaNs) {
        const double dt = static_cast<double>(deltaNs) * 1e-9;
        for (auto& e : encoders) {
            if (!e.present || e.inhibited) continue;
            if (!e.drivenByTerminal) e.position += e.velocity * dt;
        }
        for (auto& p : pulseChannels) {
            if (p.encoder < 0 || p.encoder >= static_cast<int>(encoders.size())) continue;
            auto& e = encoders[p.encoder];
            double vel = 0.0;
            p.moving = false;
            if (p.sel && p.freq != 0) {
                double direction = p.rev ? -1.0 : 1.0;
                if (p.go && p.targetCounter) {
                    const double err = static_cast<double>(p.target) - e.position;
                    if (std::abs(err) >= 1.0) {
                        direction = err < 0.0 ? -1.0 : 1.0;
                        vel = direction * static_cast<double>(p.freq);
                    }
                } else {
                    vel = direction * static_cast<double>(p.freq);
                }
            }
            if (vel != 0.0) {
                e.position += vel * dt;
                p.moving = true;
            }
            e.velocity = vel;
        }
        for (auto& d : posDrives) {
            if (d.encoder < 0 || d.encoder >= static_cast<int>(encoders.size())) continue;
            auto& e = encoders[d.encoder];
            if (!d.enabled || d.fault) {
                e.velocity = 0.0;
                continue;
            }
            double vel = static_cast<double>(d.commandedVelocity);
            if (d.targetPosition) {
                const double err = static_cast<double>(d.target) - e.position;
                vel = std::clamp(err * 20.0, -1000000.0, 1000000.0);
                if (std::abs(err) < 1.0) vel = 0.0;
            }
            if (d.reduced) vel *= 0.5;
            e.position += vel * dt;
            e.velocity = vel;
        }
        for (auto& g : sampleGroups)
            g.phase += dt * g.frequency * 2.0 * 3.14159265358979323846;
        simulateDs402(dt);
#ifdef TETHER_SLAVE_HAS_FSOE
        if (fsoe.present) {
            fsoe.timeMs += deltaNs / 1000000;
            fsoe.slave->update(fsoe.timeMs);
        }
#endif
    }

    void simulateDs402(double dt) {
        if (!ds402.present) return;
        if (ds402.state != 4) {
            ds402.velocity *= std::max(0.0, 1.0 - dt * 20.0);
            return;
        }
        if (ds402.targetPosition) {
            const double err = static_cast<double>(ds402.targetPos) - ds402.position;
            double v = err * 50.0;
            v = std::clamp(v, -1000000.0, 1000000.0);
            if (std::abs(err) < 1.0) v = 0.0;
            ds402.velocity = v;
        } else if (ds402.targetVelocity) {
            ds402.velocity += (static_cast<double>(ds402.targetVel) - ds402.velocity) *
                              std::min(1.0, dt * 30.0);
        } else {
            ds402.velocity = 0.0;
        }
        ds402.position += ds402.velocity * dt;
    }

    uint16_t ds402StatusWord() const {
        uint16_t sw = 0;
        switch (ds402.state) {
        case 1: sw = 0x0040; break;
        case 2: sw = 0x0021; break;
        case 3: sw = 0x0023; break;
        case 4: sw = 0x0027; break;
        case 5: sw = 0x0007; break;
        case 7: sw = 0x0008; break;
        default: break;
        }
        if (ds402.targetPosition && std::abs(static_cast<double>(ds402.targetPos) - ds402.position) < 10.0)
            sw |= 0x0400; // target reached
        return sw;
    }

    void updateTx(uint8_t* ram) {
        if (!ram) return;
        updateEncodersTx(ram);
        updatePulseTx(ram);
        updatePosTx(ram);
        updateDs402Tx(ram);
        updateCommTx(ram);
        updatePowerTx(ram);
        updateMeasurementTx(ram);
        updateFsoeTx(ram);
        updateGenericStatusTx(ram);
    }

    void updateGenericStatusTx(uint8_t* ram) {
        // Beckhoff input terminals handshake their process data with the
        // TxPDO state/toggle bits.  These bits are common across analog,
        // measurement, encoder and communication terminals, so model them
        // once for every exact-ESI device instead of leaving them stuck at
        // zero.  State means "valid process data"; toggle changes whenever
        // a fresh input image is produced.
        statusToggle = !statusToggle;
        for (const auto& f : entries) {
            if (!f.tx || f.bits != 1) continue;
            if (contains(f.name, "txpdo state")) put(ram, f, 1);
            else if (contains(f.name, "txpdo toggle")) put(ram, f, statusToggle);
            else if (contains(f.name, "sync error")) put(ram, f, 0);
        }
    }

    void updateEncodersTx(uint8_t* ram) {
        for (const auto& e : encoders) {
            if (!e.present) continue;
            putSigned(ram, e.value, static_cast<int64_t>(std::llround(e.position)));
            putSigned(ram, e.latchValue, static_cast<int64_t>(std::llround(e.latch)));
            const uint16_t obj = static_cast<uint16_t>(0x6000 + e.bank * 0x10);
            if (e.statusByte) {
                // Compact EL5101-class status byte: SB.0 latch-C valid,
                // SB.1 external-latch valid, SB.2 counter-set accepted,
                // SB.5 status input.  Overflow/underflow remain deasserted
                // in normal continuous motion.
                writeBits(ram, e.statusByte.bit + 0, e.latchValid ? 1 : 0, 1);
                writeBits(ram, e.statusByte.bit + 1, e.latchValid ? 1 : 0, 1);
                writeBits(ram, e.statusByte.bit + 2, e.setDone ? 1 : 0, 1);
                writeBits(ram, e.statusByte.bit + 5, e.latchExt ? 1 : 0, 1);
            }
            if (auto f = find(true, obj, 0x02); f && f->bits == 1) put(ram, *f, e.latchValid);
            if (auto f = find(true, obj, 0x03); f && f->bits == 1) put(ram, *f, e.setDone);
            if (auto f = find(true, obj, 0x04)) {
                if (contains(f->name, "inhibited")) put(ram, *f, e.inhibited);
                else put(ram, *f, false); // underflow is not asserted in normal motion
            }
            if (auto f = find(true, obj, 0x05); f && f->bits == 1) put(ram, *f, false); // overflow
            if (auto f = find(true, obj, 0x0d); f && f->bits == 1) put(ram, *f, e.latchExt);
            if (auto f = find(true, obj, 0x0e); f && f->bits == 1) put(ram, *f, false); // sync error
        }
    }

    void updatePulseTx(uint8_t* ram) {
        for (const auto& p : pulseChannels) {
            const uint16_t obj = static_cast<uint16_t>(0x6000 + p.channel * 0x10);
            bool end = false;
            if (p.go && p.targetCounter && p.encoder >= 0 &&
                p.encoder < static_cast<int>(encoders.size())) {
                end = std::abs(static_cast<double>(p.target) -
                               encoders[p.encoder].position) < 1.0;
            }
            if (auto f = find(true, obj, 0x01); f && f->bits == 1)
                put(ram, *f, (p.sel && !p.go) || end);
            if (auto f = find(true, obj, 0x02); f && f->bits == 1)
                put(ram, *f, p.moving);
            if (auto f = find(true, obj, 0x07); f && f->bits == 1)
                put(ram, *f, false);
        }
    }

    void updatePosTx(uint8_t* ram) {
        for (const auto& d : posDrives) {
            const uint16_t obj = static_cast<uint16_t>(0x6000 + d.bank * 0x10);
            double vel = 0.0;
            if (d.encoder >= 0 && d.encoder < static_cast<int>(encoders.size()))
                vel = encoders[d.encoder].velocity;
            if (auto f = find(true, obj, 0x01)) put(ram, *f, !d.fault); // ready to enable
            if (auto f = find(true, obj, 0x02); f && f->bits == 1) put(ram, *f, d.enabled && !d.fault); // ready
            if (auto f = find(true, obj, 0x03); f && f->bits == 1) put(ram, *f, false); // warning
            if (auto f = find(true, obj, 0x04); f && f->bits == 1) put(ram, *f, d.fault); // error
            if (auto f = find(true, obj, 0x05); f && f->bits == 1) put(ram, *f, d.enabled && vel > 0.5);
            if (auto f = find(true, obj, 0x06)) put(ram, *f, d.enabled && vel < -0.5);
            if (auto f = find(true, obj, 0x07)) put(ram, *f, d.reduced);
            if (auto f = find(true, obj, 0x0c)) put(ram, *f, d.din1);
            if (auto f = find(true, obj, 0x0d); f && f->bits == 1) put(ram, *f, d.din2);
            if (auto f = find(true, obj, 0x0e); f && f->bits == 1) put(ram, *f, false);
        }
    }

    void updateDs402Tx(uint8_t* ram) {
        if (!ds402.present) return;
        put(ram, ds402.statusword, ds402StatusWord());
        putSigned(ram, ds402.actualPosition, static_cast<int32_t>(std::llround(ds402.position)));
        putSigned(ram, ds402.actualVelocity, static_cast<int32_t>(std::llround(ds402.velocity)));
        putSigned(ram, ds402.actualTorque, ds402.state == 4 ? ds402.targetTrq : 0);
        if (ds402.modeDisplay) put(ram, ds402.modeDisplay, static_cast<uint8_t>(ds402.operatingMode));
        if (ds402.followingError)
            putSigned(ram, ds402.followingError,
                      static_cast<int32_t>(std::llround(static_cast<double>(ds402.targetPos) - ds402.position)));
        if (ds402.errorCode) put(ram, ds402.errorCode, ds402.state == 7 ? 0x1000 : 0);
        if (ds402.txInvalid) put(ram, ds402.txInvalid, 0);
    }

    void updateCommTx(uint8_t* ram) {
        for (auto& c : comms) {
            // Beckhoff serial terminals place the byte count in the low bits
            // of the control word.  The emulation mirrors the handshake and
            // exposes either a loopback or externally injected peer bytes.
            const uint32_t ctrl = c.rxCtrl ? readBits(ram, c.rxCtrl.bit, c.rxCtrl.bits) : 0;
            put(ram, c.txStatus, ctrl);
            size_t count = std::min<size_t>(ctrl & 0x1f, c.txData.size());
            if (c.injectValid) count = std::min(count, c.injected.size());
            if (!c.loopback && !c.injectValid) count = 0;
            for (size_t i = 0; i < c.txData.size(); ++i) {
                uint8_t v = 0;
                if (i < count) {
                    if (c.injectValid) v = static_cast<uint8_t>(c.injected[i]);
                    else if (i < c.lastTx.size()) v = c.lastTx[i];
                }
                put(ram, c.txData[i], v);
            }
        }
    }

    void updatePowerTx(uint8_t* ram) {
        for (const auto& pv : powerValues)
            writeBits(ram, pv.field.bit, floatBits(pv.value), 32);
        // Power terminals with a selectable variant measurement echo the
        // master-selected index in the input image.  The variant value
        // itself remains externally controllable (meas.x*.1d), which keeps
        // the model useful without hard-coding vendor-specific index tables.
        for (const auto& out : entries) {
            if (out.tx || !contains(out.name, "index") || out.bits == 0) continue;
            if (out.index < 0x7000 || out.index >= 0x7080) continue;
            const uint16_t inObj = static_cast<uint16_t>(out.index - 0x1000);
            for (const auto& in : entries) {
                if (in.tx && in.index == inObj && contains(in.name, "index") &&
                    in.bits == out.bits) {
                    put(ram, in, get(ram, out));
                    break;
                }
            }
        }
    }

    void updateMeasurementTx(uint8_t* ram) {
        for (auto& g : sampleGroups) {
            const size_t n = g.samples.size();
            for (size_t i = 0; i < n; ++i) {
                double v = g.value;
                if (g.amplitude != 0.0) {
                    const double phase = g.phase -
                        2.0 * 3.14159265358979323846 * static_cast<double>(i) /
                            static_cast<double>(std::max<size_t>(n, 1));
                    v = g.amplitude * std::sin(phase);
                }
                putSigned(ram, g.samples[i], static_cast<int64_t>(std::llround(v)));
            }
        }
        for (const auto& mv : measurementValues) {
            if (mv.isFloat) put(ram, mv.field, floatBits(static_cast<float>(mv.value)));
            else putSigned(ram, mv.field, static_cast<int64_t>(std::llround(mv.value)));
        }
    }

    void updateFsoeTx(uint8_t* ram) {
#ifdef TETHER_SLAVE_HAS_FSOE
        if (!fsoe.present) return;
        std::vector<uint8_t> frame(fsoe.txBytes, 0);
        const size_t n = fsoe.slave->prepareTxFrame(frame.data(), frame.size());
        if (n < frame.size()) std::fill(frame.begin() + n, frame.end(), 0);
        for (size_t i = 0; i < frame.size(); ++i)
            writeBits(ram, fsoe.txByteBit + i * 8, frame[i], 8);
#endif
    }

    double variable(const Binding& x) const {
        switch (x.kind) {
        case VarKind::EncPosition: return encoders[x.a].position;
        case VarKind::EncVelocity: return encoders[x.a].velocity;
        case VarKind::EncLatchExt: return encoders[x.a].latchExt ? 1.0 : 0.0;
        case VarKind::EncLatch: return encoders[x.a].latch;
        case VarKind::PosFault: return posDrives[x.a].fault ? 1.0 : 0.0;
        case VarKind::PosDin1: return posDrives[x.a].din1 ? 1.0 : 0.0;
        case VarKind::PosDin2: return posDrives[x.a].din2 ? 1.0 : 0.0;
        case VarKind::Ds402Position: return ds402.position;
        case VarKind::Ds402Fault: return ds402.faultInjected ? 1.0 : 0.0;
        case VarKind::SampleValue: return sampleGroups[x.a].value;
        case VarKind::SampleAmplitude: return sampleGroups[x.a].amplitude;
        case VarKind::SampleFrequency: return sampleGroups[x.a].frequency;
        case VarKind::Measurement: return measurementValues[x.a].value;
        case VarKind::Power: return powerValues[x.a].value;
        case VarKind::CommLoopback: return comms[x.a].loopback ? 1.0 : 0.0;
        case VarKind::CommRxValid: return comms[x.a].injectValid ? 1.0 : 0.0;
        case VarKind::CommRxByte: return x.b < comms[x.a].injected.size() ? comms[x.a].injected[x.b] : 0.0;
        case VarKind::CommTxByte: return x.b < comms[x.a].lastTx.size() ? comms[x.a].lastTx[x.b] : 0.0;
        case VarKind::FsoeInputBit:
#ifdef TETHER_SLAVE_HAS_FSOE
            if (!fsoe.slave) return 0.0;
            {
                const auto in = fsoe.slave->inputProcessData();
                const size_t byte = x.a / 8;
                return byte < in.size() && (in[byte] & (1u << (x.a % 8))) ? 1.0 : 0.0;
            }
#else
            return 0.0;
#endif
        case VarKind::FsoeOutputBit:
#ifdef TETHER_SLAVE_HAS_FSOE
            return fsoe.slave && fsoe.slave->getSafeOutputBit(static_cast<uint8_t>(x.a)) ? 1.0 : 0.0;
#else
            return 0.0;
#endif
        case VarKind::FsoeState:
#ifdef TETHER_SLAVE_HAS_FSOE
            return fsoe.slave ? fsoe.slave->getState() : 0.0;
#else
            return 0.0;
#endif
        }
        return 0.0;
    }

    bool setVariable(Binding& x, double value) {
        if (!x.var.writable) return false;
        switch (x.kind) {
        case VarKind::EncPosition: encoders[x.a].position = value; return true;
        case VarKind::EncVelocity: encoders[x.a].velocity = value; return true;
        case VarKind::EncLatchExt: encoders[x.a].latchExt = value != 0.0; return true;
        case VarKind::PosFault: posDrives[x.a].fault = value != 0.0; return true;
        case VarKind::PosDin1: posDrives[x.a].din1 = value != 0.0; return true;
        case VarKind::PosDin2: posDrives[x.a].din2 = value != 0.0; return true;
        case VarKind::Ds402Position: ds402.position = value; ds402.targetPos = static_cast<int32_t>(value); return true;
        case VarKind::Ds402Fault: ds402.faultInjected = value != 0.0; return true;
        case VarKind::SampleValue: sampleGroups[x.a].value = value; return true;
        case VarKind::SampleAmplitude: sampleGroups[x.a].amplitude = value; return true;
        case VarKind::SampleFrequency: sampleGroups[x.a].frequency = value; return true;
        case VarKind::Measurement: measurementValues[x.a].value = value; return true;
        case VarKind::Power: powerValues[x.a].value = static_cast<float>(value); return true;
        case VarKind::CommLoopback: comms[x.a].loopback = value != 0.0; return true;
        case VarKind::CommRxValid: comms[x.a].injectValid = value != 0.0; return true;
        case VarKind::CommRxByte:
            if (x.b < comms[x.a].injected.size()) {
                comms[x.a].injected[x.b] = static_cast<int32_t>(value) & 0xff;
                return true;
            }
            return false;
        case VarKind::FsoeInputBit:
#ifdef TETHER_SLAVE_HAS_FSOE
            return fsoe.slave && fsoe.slave->setSafeInputBit(static_cast<uint8_t>(x.a), value != 0.0);
#else
            return false;
#endif
        default: return false;
        }
    }
};

BeckhoffExactEmulator::BeckhoffExactEmulator(const Beckhoff::Esi::DeviceDef& device)
    : impl_(std::make_unique<Impl>(device)) {}
BeckhoffExactEmulator::~BeckhoffExactEmulator() = default;
BeckhoffExactEmulator::BeckhoffExactEmulator(BeckhoffExactEmulator&&) noexcept = default;
BeckhoffExactEmulator& BeckhoffExactEmulator::operator=(BeckhoffExactEmulator&&) noexcept = default;

void BeckhoffExactEmulator::processRx(const uint8_t* processRam) { impl_->processRx(processRam); }
void BeckhoffExactEmulator::simulate(uint64_t deltaNs) { impl_->simulate(deltaNs); }
void BeckhoffExactEmulator::updateTx(uint8_t* processRam) { impl_->updateTx(processRam); }
const std::vector<BeckhoffExactEmulator::Variable>& BeckhoffExactEmulator::variables() const {
    return impl_->vars;
}
bool BeckhoffExactEmulator::hasVariable(const std::string& key) const {
    return impl_->bindings.find(key) != impl_->bindings.end();
}
double BeckhoffExactEmulator::variable(const std::string& key) const {
    auto it = impl_->bindings.find(key);
    return it == impl_->bindings.end() ? 0.0 : impl_->variable(it->second);
}
bool BeckhoffExactEmulator::setVariable(const std::string& key, double value) {
    auto it = impl_->bindings.find(key);
    return it != impl_->bindings.end() && impl_->setVariable(it->second, value);
}

} // namespace EtherCAT::slave
