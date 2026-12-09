#pragma once

// Shared ESC211 SM2/SM3 process-data assignment per ESI v0.9 (RSAPTest):
//
//   SM2 (host -> ESC211):
//     0x1601    OutputCounter + SAFE_DO (8 B)               ESI mandatory
//     0x1610+k  per-channel FSoE-k PDO — structured objects
//               0x6100+16k (FSoE command/conn-id/crc0-7, 19 B) +
//               0x6101+16k (safe data words, 16 B) = 35 B per channel
//                                                             k < fsoe_channels
//
//   SM3 (ESC211 -> host):
//     0x1A00    flat FSoE SafetyPDU map, 496 B              [flat_fsoe_maps]
//     0x1A01    status: InputCounter/SAFE_DI/PowerStatus/DO_Monitor/
//               DO_Value/DI_Value/DO_Command (7 x UDINT)    ESI mandatory
//     0x1A02    RSAP-Info: 32 x UDINT (0x4100-0x4108)        mappable subset
//     0x1A10+k  per-channel FSoE-k PDO                      k < fsoe_channels
//
// Every PDO is WRITTEN explicitly from software — the device's EEPROM copy
// of these mapping objects can be stale after a firmware/ESI update
// (observed: 0x1601 = 1 entry instead of 2, 0x1A01 = 1 entry instead of 7,
// 0x1A02 with a 0-bit padding entry, 0x1A03 empty) and trusting it breaks
// applyCustomPDOs().
//
// NOTE — the ESI v0.9 file declares more than the current firmware accepts
// (see ESC211-PDO-Restrictions.md at the repo root):
//   * 0x1A03 (RSAP-Debug, 104 x UDINT) does NOT exist as a usable PDO on
//     the current firmware; it is deliberately not configured here.
//   * 0x1A02 nominally maps the 0x4000-0x4023 status objects, but those are
//     not PDO-mappable; the firmware accepts only the 32-entry mappable
//     subset of the 0x4100-0x4108 calculated-values/monitoring objects.
//   * the TxPDO (SM3) process-image total is capped at 1194 bytes.
//
// Call in PRE-OP, then applyCustomPDOs() + configurePDOSyncManagers().

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <span>
#include <thread>
#include <vector>

#include "tether/ethercat/Slave.hpp"
#include "tether/ethercat/PDOManager.hpp"
#include "tether/ethercat/Master.hpp"
#include "tether/ethercat/CoEManager.hpp"
#include "tether/ethercat/ALResetController.hpp"
#include "tether/ethercat/Mailbox.hpp"
#include "tether/drives/NexcobotESC211/Registers/SafetyStatus.hpp"
#include "tether/drives/NexcobotESC211/Registers/RSAPMonitoring.hpp"
#include "tether/drives/NexcobotESC211/Registers/FSOERx.hpp"
#include "tether/drives/NexcobotESC211/Registers/FSOETx.hpp"
#include "logging/Logger.hpp"

namespace EtherCAT {
namespace Drives {
namespace ESC211 {

namespace Reg = EtherCAT::Drives::Registers::NexcobotESC211;

// ---------------------------------------------------------------------------
// ESI v0.9 PDO mapping entry tables
//
// The master WRITES these mapping objects (0x1601/0x1A01/0x1A02,
// per-channel 0x1610+k/0x1A10+k) explicitly instead of trusting the
// device's EEPROM copy: after a firmware/ESI update the EEPROM mappings
// can be stale (wrong entry counts, 0-bit padding entries, or empty
// mappings) which breaks applyCustomPDOs().
// ---------------------------------------------------------------------------

/**
 * (index, first_sub, count) descriptor for the mappable RSAP-Info
 * entries in TxPDO 0x1A02 (every entry is a 32-bit UDINT).
 */
struct RsapInfoSpec {
    uint16_t index;
    uint8_t first_sub;
    uint8_t count;
};

/**
 * Record layout of TxPDO 0x1A02 (RSAP-Info) accepted by the current ESC211
 * firmware: 32 x UDINT mapping the 0x4100-0x4108 calculated-values /
 * monitoring-limit objects.  The ESI's nominal 0x4000-0x4023 status-object
 * mapping is NOT PDO-mappable on this firmware and must not be written.
 * See ESC211-PDO-Restrictions.md.
 */
inline constexpr RsapInfoSpec kRsapInfoSpecs[] = {
    {0x4100, 1, 6},   // TCP 0 Position Calculated
    {0x4101, 0, 1},   // TCP Monitoring Speed Limit
    {0x4102, 1, 9},   // TCP 0 Speed Calculated
    {0x4103, 0, 1},   // TCP Monitoring Force Limit
    {0x4104, 1, 9},   // TCP Force Calculated
    {0x4105, 1, 3},   // TCP 0 Force Vector Calculated
    {0x4106, 0, 1},   // TCP Monitoring Power Limit
    {0x4107, 0, 1},   // TCP 0 Power Calculated
    {0x4108, 0, 1},   // Endpoints Monitoring Speed Limit
};

/**
 * constexpr-generated ObjectDictionaryEntry table for the 32 mappable
 * RSAP-Info mapping entries (index:subindex, all 32-bit).
 */
inline constexpr auto kRsapInfoEntries = [] {
    std::array<::EtherCAT::ObjectDictionary::ObjectDictionaryEntry, 32> a{};
    size_t k = 0;
    for (const auto& spec : kRsapInfoSpecs) {
        for (uint8_t sub = 0; sub < spec.count; ++sub) {
            a[k++] = ::EtherCAT::ObjectDictionary::ObjectDictionaryEntry{
                .index = spec.index,
                .subindex = static_cast<uint8_t>(spec.first_sub + sub),
                .name = "RSAP info value",
                .data_type = ::EtherCAT::ObjectDictionary::ObjectDictionaryDataType::Unsigned32,
                .default_value = 0,
                .unit = ::EtherCAT::ObjectDictionary::Unit_None,
                .options_enum = nullptr,
                .min_value = 0,
                .max_value = 0xFFFFFFFF,
                .modification_mode = ::EtherCAT::ObjectDictionary::ModificationMode::ReadOnly,
                .effective_time = ::EtherCAT::ObjectDictionary::EffectiveTime::Immediately,
                .comment = nullptr,
            };
        }
    }
    return a;
}();

/**
 * Per-channel FSoE frame-object mapping entries for the 0x1610+k RxPDOs.
 *
 * Instead of the contiguous 0x6000 SafetyPDU buffer (whose fixed 31-byte
 * sections overlap for 35-byte responses), each channel's response is
 * delivered through its own structured objects:
 *   0x6100+16k  FSOE Master Frame k  (sub1 cmd, sub3 conn_id, sub4-11 crc_0-7)
 *   0x6101+16k  FSOE Master Frame k_Data (sub1-8 safe-data words)
 *
 * The entries are mapped in WIRE order —
 *   [cmd][data_i][crc_i] x nsegs ... [conn_id]
 * so the resulting PDO slot is a verbatim FSoE wire frame of
 * 4*nsegs + 3 bytes (31 B for 7 segments, 35 B for 8).
 *
 * Table layout: kFsoeChannelEntries[k][j], j =
 *   0      cmd        (0x61n0:1)
 *   1..8   data_1..8   (0x61n1:1..8)
 *   9..16  crc_0..7    (0x61n0:4..11)
 *   17     conn_id     (0x61n0:3)
 */
inline constexpr size_t kFsoeChannelEntryCmd = 0;
inline constexpr size_t kFsoeChannelEntryDataBase = 1;   // +seg
inline constexpr size_t kFsoeChannelEntryCrcBase = 9;    // +seg
inline constexpr size_t kFsoeChannelEntryConnId = 17;
inline constexpr size_t kFsoeChannelEntryCount = 18;

inline constexpr auto kFsoeChannelEntries = [] {
    namespace OD = ::EtherCAT::ObjectDictionary;
    std::array<std::array<OD::ObjectDictionaryEntry, kFsoeChannelEntryCount>, 8> a{};
    for (size_t k = 0; k < 8; ++k) {
        const uint16_t frame_idx = static_cast<uint16_t>(0x6100 + 0x10 * k);
        const uint16_t data_idx  = static_cast<uint16_t>(0x6101 + 0x10 * k);
        auto mk = [&](uint16_t idx, uint8_t sub, const char* name,
                      OD::ObjectDictionaryDataType type) {
            return OD::ObjectDictionaryEntry{
                .index = idx, .subindex = sub, .name = name,
                .data_type = type,
                .default_value = 0, .unit = OD::Unit_None,
                .options_enum = nullptr,
                .min_value = 0, .max_value = 0xFFFF,
                .modification_mode = OD::ModificationMode::ReadOnly,
                .effective_time = OD::EffectiveTime::Immediately,
                .comment = nullptr,
            };
        };
        a[k][kFsoeChannelEntryCmd] =
            mk(frame_idx, 1, "FSoE command", OD::ObjectDictionaryDataType::Unsigned8);
        for (uint8_t i = 0; i < 8; ++i) {
            a[k][kFsoeChannelEntryDataBase + i] =
                mk(data_idx, static_cast<uint8_t>(1 + i), "FSoE safe data",
                   OD::ObjectDictionaryDataType::Unsigned16);
            a[k][kFsoeChannelEntryCrcBase + i] =
                mk(frame_idx, static_cast<uint8_t>(4 + i), "FSoE CRC",
                   OD::ObjectDictionaryDataType::Unsigned16);
        }
        a[k][kFsoeChannelEntryConnId] =
            mk(frame_idx, 3, "FSoE connection ID", OD::ObjectDictionaryDataType::Unsigned16);
    }
    return a;
}();

/**
 * Assign the ESC211 SM2/SM3 PDOs per the ESI.  @p flat_fsoe_maps adds
 * the raw 496-byte FSoE SafetyPDU TxPDO block (0x1A00) — needed by
 * applications that read the raw master->slave FSoE command frames.
 * @p fsoe_channels is the number of per-channel PDOs (0x1610+k /
 * 0x1A10+k) to assign.  Each 0x1610+k maps channel k's structured
 * frame objects (0x6100+16k / 0x6101+16k) in wire order, sized to
 * resp_pdu_lens[k] (default 35 B when empty or out of range).
 *
 * Returns false when a mandatory part fails; optional PDOs (RSAP,
 * per-channel) that the device does not declare are skipped with a
 * warning.
 */
inline bool configureEsc211PdoAssignment(EtherCAT::Slave& s,
                                         const char* tag,
                                         bool flat_fsoe_maps,
                                         size_t fsoe_channels,
                                         std::span<const uint16_t> resp_pdu_lens = {}) {
    // ---- SM2 (RxPDO, host -> ESC211) --------------------------------------
    // The flat 0x1600 map (16 x 31-byte 0x6000 sections) is intentionally
    // NOT assigned: each channel's response is delivered through its own
    // per-channel PDO 0x1610+k mapping the structured frame objects
    // (0x6100+16k / 0x6101+16k) — see below.

    // 0x1601: mandatory general output PDO (OutputCounter 0x7010 +
    // SAFE_DO 0x7020, 2 x UDINT = 8 bytes).  Written explicitly — the
    // device's EEPROM copy can be stale after a firmware/ESI update.
    {
        auto err = s.configureCustomPDO(EtherCAT::PDO::CustomMapping::rx(0x1601, {
            Reg::FSOETx::OutputCounter,
            Reg::FSOETx::SAFE_DO,
        }));
        if (err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGE(tag, "Custom RxPDO 0x1601 config failed: {}",
                        EtherCAT::slaveErrorToString(err));
            return false;
        }
    }

    // 0x1610+k: per-channel FSoE response PDO — the channel's structured
    // frame objects (0x6100+16k frame + 0x6101+16k safe data) mapped in
    // WIRE order [cmd][data_i][crc_i] x nsegs [conn_id], so the PDO slot
    // carries a verbatim FSoE wire frame of 4*nsegs + 3 bytes.
    // nsegs = (resp_pdu_lens[k] - 3) / 4 -> 7 for a 31-B (LW1) frame,
    // 8 for a 35-B (LW2) frame; defaults to 8.  Optional.
    for (size_t k = 0; k < fsoe_channels && k < kFsoeChannelEntries.size(); ++k) {
        const auto idx = static_cast<uint16_t>(0x1610 + k);
        const auto& ce = kFsoeChannelEntries[k];
        size_t nsegs = 8;
        if (k < resp_pdu_lens.size() && resp_pdu_lens[k] >= 3) {
            nsegs = std::min<size_t>((resp_pdu_lens[k] - 3) / 4, 8);
        }
        auto mapping = EtherCAT::PDO::CustomMapping::rx(idx);
        mapping.add(ce[kFsoeChannelEntryCmd]);
        for (size_t i = 0; i < nsegs; ++i) {
            mapping.add(ce[kFsoeChannelEntryDataBase + i]);
            mapping.add(ce[kFsoeChannelEntryCrcBase + i]);
        }
        mapping.add(ce[kFsoeChannelEntryConnId]);
        auto err = s.configureCustomPDO(mapping);
        if (err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGW(tag, "RxPDO 0x{:04X} (FSoE{}) config failed: {} — skipped",
                        idx, k, EtherCAT::slaveErrorToString(err));
        }
    }

    // ---- SM3 (TxPDO, ESC211 -> host) --------------------------------------

    if (flat_fsoe_maps) {
        // 0x1A00: 16 x 31-byte FSoE SafetyPDU sections (0x7000:01..10).
        namespace Pdo = EtherCAT::PDO;
        auto err = s.configureCustomPDO(Pdo::CustomMapping::tx(0x1A00, {
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_1,  31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_2,  31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_3,  31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_4,  31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_5,  31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_6,  31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_7,  31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_8,  31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_9,  31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_10, 31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_11, 31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_12, 31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_13, 31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_14, 31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_15, 31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_16, 31),
        }));
        if (err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGE(tag, "Custom TxPDO 0x1A00 config failed: {}",
                        EtherCAT::slaveErrorToString(err));
            return false;
        }
    }

    // 0x1A01: mandatory status PDO — InputCounter 0x6010, SAFE_DI 0x6020,
    // Power_Status 0x6030, DO_Monitor 0x6040, DO_Valu 0x6050, DI_Valu
    // 0x6051, DO_Command 0x6052 (7 x UDINT = 28 bytes).  Written
    // explicitly — the EEPROM copy may be a stale single-entry mapping.
    {
        auto err = s.configureCustomPDO(EtherCAT::PDO::CustomMapping::tx(0x1A01, {
            Reg::FSOERx::InputCounter,
            Reg::FSOERx::SAFE_DI,
            Reg::FSOERx::PowerStatus,
            Reg::FSOERx::DOMonitor,
            Reg::FSOERx::DOValueActual,
            Reg::FSOERx::DIValue,
            Reg::FSOERx::DOCommand,
        }));
        if (err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGE(tag, "Custom TxPDO 0x1A01 config failed: {}",
                        EtherCAT::slaveErrorToString(err));
            return false;
        }
    }

    // 0x1A02 RSAP-Info — the 32 mappable 0x4100-0x4108 UDINTs accepted by
    // the current firmware (the ESI's nominal 0x4000-0x4023 status-object
    // mapping is NOT PDO-mappable; see ESC211-PDO-Restrictions.md).  The
    // ESI-declared 0x1A03 RSAP-Debug PDO does not exist on this firmware
    // and is deliberately not configured.  Optional: a device that does not
    // declare the PDO rejects the write.
    {
        auto mapping = EtherCAT::PDO::CustomMapping::tx(0x1A02);
        for (const auto& entry : kRsapInfoEntries) {
            mapping.add(entry);
        }
        auto err = s.configureCustomPDO(mapping);
        if (err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGW(tag, "TxPDO 0x1A02 (RSAP-Info) config failed: {} — skipped",
                        EtherCAT::slaveErrorToString(err));
        }
    }

    // 0x1A10+k: per-channel FSoE PDO — raw PDU image 0x7000:1 (248b =
    // 31 B) + 0x7000:2 (96b = 12 B) = 43 B per ESI v0.9.  Optional.
    for (size_t k = 0; k < fsoe_channels; ++k) {
        const auto idx = static_cast<uint16_t>(0x1A10 + k);
        namespace Pdo = EtherCAT::PDO;
        auto err = s.configureCustomPDO(Pdo::CustomMapping::tx(idx, {
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_1, 31),
            Pdo::MappingEntry::withByteLength(Reg::FSOETx::FSOETxPDU_2, 12),
        }));
        if (err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGW(tag, "TxPDO 0x{:04X} (FSoE{}) config failed: {} — skipped",
                        idx, k, EtherCAT::slaveErrorToString(err));
        }
    }

    return true;
}

/**
 * Bump the ESC211 OutputCounter — the first UDINT of the mandatory RxPDO
 * 0x1601 (host→ESC211 heartbeat per the ESI).  Call once per PDO cycle
 * before exchangeAll().  No-op when 0x1601 is not assigned.
 */
inline void bumpOutputCounter(EtherCAT::PDOManager& pdo,
                              uint16_t slave_index) {
    auto& mapping = pdo.mapping();
    for (size_t i = 0; i < mapping.entry_count(); ++i) {
        auto* e = mapping.get_entry_mut(i);
        if (e && e->slave_index == slave_index &&
            e->direction == EtherCAT::PDO::PDODirection::RxPDO &&
            e->pdo_index == 0x1601 && e->data_size >= 4) {
            auto* p = e->storage;
            const uint32_t n = (static_cast<uint32_t>(p[0]) |
                                (static_cast<uint32_t>(p[1]) << 8) |
                                (static_cast<uint32_t>(p[2]) << 16) |
                                (static_cast<uint32_t>(p[3]) << 24)) + 1;
            p[0] = static_cast<uint8_t>(n);
            p[1] = static_cast<uint8_t>(n >> 8);
            p[2] = static_cast<uint8_t>(n >> 16);
            p[3] = static_cast<uint8_t>(n >> 24);
            return;
        }
    }
}

// ---------------------------------------------------------------------------
// Shared INIT -> SAFE-OP -> OP ladder
//
// Both the session tools (examples/esc211_slave_session.cpp) and the
// blackchannel orchestrator (Esc211InitSequence) run the same sequence:
// force INIT -> explicit mailbox config -> PRE-OP -> drain mailbox ->
// optional config hook -> ESI PDO assignment -> applyCustomPDOs ->
// sync-manager config -> SAFE-OP -> PDO priming -> OP.  The helpers
// below parameterise the differences (PDO map variant, SDO mutex,
// priming policy) instead of duplicating the ladder.
// ---------------------------------------------------------------------------

/**Configuration for initEsc211ToSafeOp(). */
struct Esc211InitConfig {
    EtherCAT::MailboxSyncManagerConfig mailbox_out;
    EtherCAT::MailboxSyncManagerConfig mailbox_in;
    uint16_t mailbox_protocols = 0x0004;

    /**PDO assignment variant (see configureEsc211PdoAssignment). */
    bool flat_fsoe_maps = false;
    size_t fsoe_channels = 0;

    /**
     * Per-channel response (slave->master) wire-frame lengths for the
     * 0x1610+k PDOs — 31 for LW1 channels, 35 for LW2.  Entries left at
     * 0 default to 35 B (8 data/CRC segments).
     */
    std::array<uint16_t, 8> fsoe_resp_pdu_len{};

    /**Drain stale SM1 mailbox data after the PRE-OP transition. */
    bool drain_mailbox = false;

    /**
     * Stop after the PRE-OP transition (before PDO assignment) —
     * for tools that only need CoE/SDO access.
     */
    bool stop_after_preop = false;

    /**
     * Stop after PDO assignment + sync-manager config, before the
     * SAFE-OP request — the slave stays in PRE-OP fully configured.
     * Used by barriered multi-slave bring-up: every slave prepares in
     * parallel, then all request SAFE-OP together via
     * esc211RequestSafeOp().  Implies no PDO priming either.
     */
    bool stop_before_safeop = false;

    /**PDO priming after SAFE-OP: prime_cycles x prime_delay exchanges. */
    int prime_cycles = 5;
    std::chrono::milliseconds prime_delay{0};
    /**Increment the 0x1601 OutputCounter during priming. */
    bool bump_counters = false;

    /**Optional mutex serialising every bus step (blackchannel sdo_mutex). */
    std::mutex* sdo_mutex = nullptr;

    /**
     * Optional hook run in PRE-OP after the mailbox drain (e.g. the
     * blackchannel --program config write).  Return false to abort.
     */
    std::function<bool(EtherCAT::Slave&)> preop_hook;
};

/**
 * SAFE-OP request + confirmation only — the second half of
 * initEsc211ToSafeOp() after a stop_before_safeop prepare.  Barriered
 * multi-slave bring-up calls this once every slave has finished its
 * parallel PRE-OP configuration.
 */
inline bool esc211RequestSafeOp(EtherCAT::Slave& s,
                                std::mutex* sdo_mutex,
                                const char* tag) {
    {
        auto g = sdo_mutex ? std::unique_lock<std::mutex>(*sdo_mutex)
                           : std::unique_lock<std::mutex>();
        auto safe_err = s.transitionToSafeOp();
        if (safe_err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGE(tag, "SAFE-OP transition failed: {}",
                        EtherCAT::slaveErrorToString(safe_err));
            return false;
        }
    }
    TETHER_LOGI(tag, "{} in SAFE-OP", s.logPrefix().c_str());
    return true;
}

/**
 * Force INIT -> mailbox -> PRE-OP -> [drain] -> [preop_hook] ->
 * ESI PDO assignment -> applyCustomPDOs -> sync-manager config ->
 * SAFE-OP -> PDO priming.  Returns true in SAFE-OP (or PRE-OP when
 * cfg.stop_after_preop / cfg.stop_before_safeop).
 */
inline bool initEsc211ToSafeOp(EtherCAT::Master& master,
                               EtherCAT::PDOManager& pdo,
                               uint16_t slave_index,
                               const Esc211InitConfig& cfg,
                               const char* tag) {
    auto lock = [&cfg]() {
        return cfg.sdo_mutex ? std::unique_lock<std::mutex>(*cfg.sdo_mutex)
                             : std::unique_lock<std::mutex>();
    };
    auto& s = master.slave(slave_index);

    // Clear any stale PDO mapping entries from a previous (failed) attempt.
    pdo.mapping().remove_entries_for_slave(slave_index);

    // 0. Force slave to INIT before any configuration.  Ensures a clean
    //    starting state regardless of what the slave firmware was doing
    //    before (stale mailbox data, error state after a failed init).
    TETHER_LOGI(tag, "Forcing {} to INIT before configuration...", master.slaveLogPrefix(slave_index).c_str());
    {
        auto g = lock();
        EtherCAT::ALResetController reset_ctrl(master);
        auto reset_result = reset_ctrl.resetSlave(slave_index, 0x01, 50, 50);
        if (!reset_result.success) {
            TETHER_LOGW(tag, "AL reset to INIT failed (AL_STATUS=0x{:04X}, code=0x{:04X}) — continuing",
                        reset_result.final_al_status, reset_result.final_al_status_code);
        }
    }

    // 1. Mailbox configuration
    TETHER_LOGI(tag, "Configuring mailbox for {}...", master.slaveLogPrefix(slave_index).c_str());
    {
        auto g = lock();
        auto mb_err = s.configureMailbox(cfg.mailbox_out, cfg.mailbox_in,
                                         cfg.mailbox_protocols);
        if (mb_err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGE(tag, "Mailbox config failed: {}",
                        EtherCAT::slaveErrorToString(mb_err));
            return false;
        }
    }

    // 2. PRE-OP transition
    {
        auto g = lock();
        auto pre_err = s.transitionToPreOp();
        if (pre_err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGE(tag, "PRE-OP transition failed: {}",
                        EtherCAT::slaveErrorToString(pre_err));
            return false;
        }
    }
    TETHER_LOGI(tag, "{} in PRE-OP", master.slaveLogPrefix(slave_index).c_str());

    // 3. Drain stale mailbox data (blackchannel does this; session tools
    //    configure a fresh mailbox so it is optional).
    if (cfg.drain_mailbox) {
        auto g = lock();
        if (!s.drainMailbox()) {
            TETHER_LOGW(tag, "Mailbox drain did not complete — stale responses may occur");
        }
    }

    // 4. Enable post-SDO AL status read-back for diagnostics, and raise the
    //    per-transaction timeout floor: the ESC211's CoE task is serviced
    //    lazily and can take well over a second per mailbox response while
    //    the safety application is busy.  With the 1 s default the response
    //    arrives just after the timeout and is drained as stale by the next
    //    transaction — an endless catch-up cycle.
    {
        auto g = lock();
        master.sdoManager(slave_index)
            .setBehaviourOptions({.request_al_status_after_coe_requests = true,
                                  .min_transaction_timeout_ms = 5000});
    }

    if (cfg.stop_after_preop) {
        return true;
    }

    // 4b. Optional application hook in PRE-OP (e.g. --program config
    //     write — the ESC211 only accepts config data writes in PRE-OP).
    if (cfg.preop_hook) {
        auto g = lock();
        if (!cfg.preop_hook(s)) {
            return false;
        }
    }

    // 5./6. PDO assignment per ESI v0.9.
    TETHER_LOGI(tag, "{}: Configuring ESI PDO assignment "
                "(flat_fsoe_maps={}, {} channel PDOs)...",
                master.slaveLogPrefix(slave_index).c_str(), cfg.flat_fsoe_maps, cfg.fsoe_channels);
    {
        auto g = lock();
        if (!configureEsc211PdoAssignment(s, tag, cfg.flat_fsoe_maps,
                                        cfg.fsoe_channels,
                                        std::span<const uint16_t>(
                                            cfg.fsoe_resp_pdu_len.data(),
                                            cfg.fsoe_resp_pdu_len.size()))) {
            TETHER_LOGE(tag, "ESI PDO assignment failed");
            return false;
        }
    }

    // 7. Register PDO buffers and configure sync managers.
    {
        auto g = lock();
        auto apply_err = s.applyCustomPDOs();
        if (apply_err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGE(tag, "Apply custom PDOs failed: {}",
                        EtherCAT::slaveErrorToString(apply_err));
            return false;
        }

        auto pdo_err = s.configurePDOSyncManagers();
        if (pdo_err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGE(tag, "PDO sync-manager config failed: {}",
                        EtherCAT::slaveErrorToString(pdo_err));
            return false;
        }
    }

    // 7b. Split point for barriered bring-up: the slave is fully
    //     configured in PRE-OP — the caller requests SAFE-OP itself
    //     (esc211RequestSafeOp) once every slave reaches this point.
    if (cfg.stop_before_safeop) {
        return true;
    }

    // 8. SAFE-OP transition
    if (!esc211RequestSafeOp(s, cfg.sdo_mutex, tag)) {
        return false;
    }

    // 9. Prime PDO exchange (raises the PDO request/reply counters the
    //    OP transition check requires).
    for (int i = 0; i < cfg.prime_cycles; ++i) {
        if (cfg.bump_counters) bumpOutputCounter(pdo, slave_index);
        pdo.exchangeAll();
        if (cfg.prime_delay.count() > 0) {
            std::this_thread::sleep_for(cfg.prime_delay);
        }
    }
    return true;
}

/**Configuration for esc211TransitionToOp(). */
struct Esc211OpTransitionConfig {
    /**
     * PDO priming before OP.  When exchange_thread_priming is false,
     * skips the manual priming and waits prime_delay * prime_cycles
     * for the cyclic exchange thread to raise the counters.
     */
    int prime_cycles = 5;
    std::chrono::milliseconds prime_delay{0};
    bool bump_counters = false;
    bool exchange_thread_priming = true;
    std::mutex* sdo_mutex = nullptr;
};

/**
 * Prime PDO exchange (or wait for the exchange thread to prime) —
 * the pre-request half of esc211TransitionToOp().  Barriered bring-up
 * runs this per slave in parallel, then releases all OP requests
 * together via esc211RequestOp().
 */
inline bool esc211PrepareForOp(EtherCAT::Slave& s,
                               EtherCAT::PDOManager& pdo,
                               uint16_t slave_index,
                               const Esc211OpTransitionConfig& cfg,
                               const char* tag) {
    if (cfg.exchange_thread_priming) {
        TETHER_LOGI(tag, "{}: priming PDO exchange before OP transition...", s.logPrefix().c_str());
        for (int i = 0; i < cfg.prime_cycles; ++i) {
            if (cfg.bump_counters) bumpOutputCounter(pdo, slave_index);
            pdo.exchangeAll();
            if (cfg.prime_delay.count() > 0) {
                std::this_thread::sleep_for(cfg.prime_delay);
            }
        }
    } else {
        TETHER_LOGI(tag, "{}: waiting for exchange thread to prime PDO counters...", s.logPrefix().c_str());
        std::this_thread::sleep_for(cfg.prime_delay * cfg.prime_cycles);
    }
    return true;
}

/**
 * OP request + confirmation only — the second half of
 * esc211TransitionToOp() after esc211PrepareForOp().
 */
inline bool esc211RequestOp(EtherCAT::Slave& s,
                            const Esc211OpTransitionConfig& cfg,
                            const char* tag) {
    {
        auto g = cfg.sdo_mutex ? std::unique_lock<std::mutex>(*cfg.sdo_mutex)
                               : std::unique_lock<std::mutex>();
        auto op_err = s.transitionToOp();
        if (op_err != EtherCAT::SlaveError::Ok) {
            TETHER_LOGE(tag, "OP transition failed: {}",
                        EtherCAT::slaveErrorToString(op_err));
            return false;
        }
    }
    TETHER_LOGI(tag, "{} in OP", s.logPrefix().c_str());
    return true;
}

/**
 * Prime PDO exchange (or wait for the exchange thread to prime), then
 * request the OP transition.  Call after initEsc211ToSafeOp().
 */
inline bool esc211TransitionToOp(EtherCAT::Slave& s,
                                 EtherCAT::PDOManager& pdo,
                                 uint16_t slave_index,
                                 const Esc211OpTransitionConfig& cfg,
                                 const char* tag) {
    return esc211PrepareForOp(s, pdo, slave_index, cfg, tag) &&
           esc211RequestOp(s, cfg, tag);
}

} // namespace ESC211
} // namespace Drives
} // namespace EtherCAT
