/**
 * @file Slave.hpp
 * @brief Per-slave state machine for EtherCAT slave lifecycle management
 *
 * @details
 * Slave enforces correct EtherCAT state transitions on a per-slave
 * basis.  The master owns a vector of slaves (one per discovered device) and
 * exposes them through `master.slave(index)`.
 *
 * ## State-machine guards
 *
 * | Transition          | Guard                                          |
 * |---------------------|-------------------------------------------------|
 * | INIT  → PRE_OP      | Mailbox (SM0/SM1) must be configured first      |
 * | PRE_OP → SAFE_OP    | PDO sync-managers (SM2/SM3) must be configured  |
 * | SAFE_OP → OP        | (no additional guard — standard EtherCAT rule)  |
 *
 * `assumeMailboxAlreadyConfigured()` bypasses the mailbox guard when the
 * firmware is known to be pre-configured.  `markNoMailbox()` declares
 * that the slave has no mailbox at all — the guard is satisfied
 * vacuously and every mailbox interaction is skipped.
 *
 * ## Detailed error reporting
 *
 * Every method returns `SlaveError` — a scoped enum — instead of a bare
 * `bool`.  Failures are also logged with human-readable messages.
 *
 * ## NonExistingSlave
 *
 * When the caller requests a slave index that does not exist,
 * `Master::slave()` returns a reference to a global
 * `NonExistingSlave` instance whose methods all log a CRITICAL error and
 * return `SlaveError::SlaveNotFound`.
 */
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "tether/ethercat/Types.hpp"
#include "tether/ethercat/DebugFlags.hpp"
#include "tether/ethercat/EtherCATConfig.hpp"
#if TETHER_ENABLE_SII
#include "tether/sii/SIIManager.hpp"
#endif
#include "tether/ethercat/Mailbox.hpp"
#include "tether/ethercat/SyncManager.hpp"
#include "tether/ethercat/ESIFile.hpp"
#include "tether/fmmu/FMMUConfiguration.hpp"
#include "tether/platform/Platform.hpp"
#include "tether/ethercat/CustomPDOMapping.hpp"
#include "tether/ethercat/PDOMappingConfig.hpp"
#include "tether/ethercat/SlavePdoTypes.hpp"

namespace EtherCAT {

// Forward declarations
class Master;

class PDOManager;
class DCManager;

// ============================================================================
// SlaveError — detailed error enum
// ============================================================================

/**
 * @brief Detailed error codes returned by Slave methods.
 */
enum class SlaveError : uint8_t {
    Ok = 0, /**< Operation completed successfully */

    // -- Configuration guards --
    MailboxNotConfigured, /**< Mailbox (SM0/SM1) must be configured before PRE_OP */
    PDONotConfigured, /**< PDO sync-managers must be configured before SAFE_OP */
    InvalidStateTransition, /**< Requested transition violates the ESM state machine */
    SlaveNotFound, /**< Slave index out of range — returned by NonExistingSlave */

    // -- Communication errors --
    TransportError, /**< Low-level send/receive failure */
    Timeout, /**< Slave did not respond in time */
    ALStatusError, /**< Slave reported an AL Status error code */
    WorkingCounterMismatch, /**< Unexpected WKC value */

    // -- Mailbox / SDO errors --
    MailboxConfigFailed, /**< Failed to write SM0/SM1 configuration registers */
    SDOError, /**< SDO read/write failed (transport/timeout) */
    SDOAborted, /**< Slave explicitly aborted the SDO (definitive */
                                    /**< 
                                     * rejection — read lastSdoAbortCode() for the
                                     * CoE abort code, e.g. 0x06070010 length mismatch)
                                     */
    SIIReadError, /**< SII EEPROM read failure */

    // -- PDO errors --
    PDOConfigFailed, /**< Failed to configure process-data sync managers */
    PDOMappingFailed, /**< Mapping finalization failed */

    // -- Generic --
    NotInitialized, /**< Master not started */
    InternalError, /**< Unexpected internal error */
    Cancelled, /**< Operation cancelled by requestCancel() / signal */
};

/**
 * @brief Convert a SlaveError to a human-readable string.
 * @param e Error code to describe.
 * @return Static message, including the corrective action where applicable.
 */
inline const char* slaveErrorToString(SlaveError e) {
    switch (e) {
        case SlaveError::Ok:                     return "Ok";
        case SlaveError::MailboxNotConfigured:    return "Mailbox (SM0/SM1) not configured — call configureMailbox(), assumeMailboxAlreadyConfigured(), or markNoMailbox() for mailbox-less slaves";
        case SlaveError::PDONotConfigured:        return "PDO sync-managers not configured — call configurePDOSyncManagers() first";
        case SlaveError::InvalidStateTransition:  return "Invalid EtherCAT state transition";
        case SlaveError::SlaveNotFound:           return "Slave index does not exist — check getDiscoveredSlaveCount()";
        case SlaveError::TransportError:          return "Transport send/receive failure";
        case SlaveError::Timeout:                 return "Slave did not respond in time";
        case SlaveError::ALStatusError:           return "Slave reported AL Status error";
        case SlaveError::WorkingCounterMismatch:  return "Working counter mismatch";
        case SlaveError::MailboxConfigFailed:     return "Failed to write mailbox SM registers";
        case SlaveError::SDOError:                return "SDO operation failed (transport/timeout)";
        case SlaveError::SDOAborted:              return "Slave aborted the SDO — read Slave::lastSdoAbortCode() for the CoE abort code";
        case SlaveError::SIIReadError:            return "SII EEPROM read failed";
        case SlaveError::PDOConfigFailed:         return "PDO sync-manager configuration failed";
        case SlaveError::PDOMappingFailed:        return "PDO mapping finalization failed";
        case SlaveError::NotInitialized:          return "Master not initialized";
        case SlaveError::InternalError:           return "Internal error";
        case SlaveError::Cancelled:               return "Operation cancelled";
        default:                                  return "Unknown error";
    }
}

// ============================================================================
// Slave — per-slave state machine
// ============================================================================

/**
 * @brief Per-slave state machine that enforces safe EtherCAT ESM transitions.
 *
 * Instances are owned by Master.  The slave holds a back-reference
 * to the master so it can use transport, SDO, PDO, and SII facilities.
 *
 * The class is **not** thread-safe by itself; the master serialises calls.
 *
 * ## Typical usage
 * @code
 *   auto& s = master.slave(0);
 *   s.configureMailbox();                // or s.assumeMailboxAlreadyConfigured()
 *   s.transitionToPreOp();
 *   s.configurePDOSyncManagers();
 *   s.transitionToSafeOp();
 *   s.transitionToOp();
 * @endcode
 */
class Slave : public fmmu::IFMMUTransport {
public:
    // PDO config value types moved to SlavePdoTypes.hpp.
    using SIIPDOConfig       = ::EtherCAT::SIIPDOConfig;
    using MultiPDOAssignment = ::EtherCAT::MultiPDOAssignment;
    using CustomPDOInfo      = ::EtherCAT::CustomPDOInfo;

    /**
     * @brief Construct a slave bound to a master at a given position.
     * @param master  Owning Master instance
     * @param index   Slave position on the bus (0-based)
     */
    Slave(Master& master, uint16_t index);

    virtual ~Slave();

    // -- Identification -----------------------------------------------------

    /** @brief Slave bus index (0-based).
     *  @return Position of this slave in the discovery order. */
    uint16_t index() const { return index_; }

    /** @brief Auto-increment ADP for this slave.
     *  @return Auto-increment address used for register access. */
    uint16_t adp() const;

    // -- Human-readable name ------------------------------------------------

    /** @brief Assign a human-readable name to this slave (used in log messages).
     *  @param name Name to assign (e.g. "X-axis drive"). */
    void setName(std::string name);

    /** @brief The human-readable name assigned to this slave, or empty if unset.
     *  @return Assigned name. */
    std::string_view name() const;

    /**
     * @brief Log prefix for this slave.
     * Returns "Slave <name> (#<index>)" if a name is set, else "Slave <index>".
     *
     * @return Prefix string for log lines about this slave.
     */
    std::string logPrefix() const;

    // -- Debug flags --------------------------------------------------------

    /** @brief Update the per-slave debug flags distributed by the master.
     *  @param flags Flag set to store for this slave. */
    void updateDebugFlags(const EtherCATSlaveDebugFlags& flags) {
        std::lock_guard<std::mutex> lock(slave_debug_flags_mutex_);
        slave_debug_flags_ = flags;
    }

    /** @brief Snapshot of the current per-slave debug flags (thread-safe).
     *  @return Copy of the stored flag set. */
    EtherCATSlaveDebugFlags debugFlags() const {
        std::lock_guard<std::mutex> lock(slave_debug_flags_mutex_);
        return slave_debug_flags_;
    }

    // -- FMMU manager ---------------------------------------------------------

    /** @brief Access this slave's FMMU manager.
     *  @return Mutable FMMU manager owning this slave's mappings. */
    fmmu::FMMUManager& fmmuManager() { return fmmu_mgr_; }
    const fmmu::FMMUManager& fmmuManager() const { return fmmu_mgr_; }

    // -- IFMMUTransport (ADP is implicit — this slave's own ADP) -----------

    bool apwr(uint16_t ado, const void* data, uint16_t len, unsigned int timeout_ms) override;
    bool aprd(uint16_t ado, void* out, uint16_t len, unsigned int timeout_ms) override;
    /**
     * Packs all writes into a single multi-datagram frame.
     * @param ados Register addresses (ADOs) to write.
     * @param datas Payload pointers, one per address.
     * @param lens Payload lengths in bytes, one per address.
     * @param count Number of writes in the batch.
     * @param timeout_ms Transaction timeout [ms].
     * @return true when all writes were acknowledged.
     */
    bool apwrBatch(const uint16_t* ados, const void* const* datas,
                   const uint16_t* lens, size_t count,
                   unsigned int timeout_ms) override;

    // -- SII access ---------------------------------------------------------

#if TETHER_ENABLE_SII
    /**
     * @brief Access the per-slave SII manager.
     *
     * The SIIManager provides cached and thread-safe SII EEPROM reads for this
     * slave.
     * @return this slave's SII manager.
     * slave. Different slaves may be accessed concurrently.
     *
     * @code
     *   #if TETHER_ENABLE_SII
     *   uint16_t vendor = 0;
     *   if (master.slave(0).sii().readWord(0x0008, vendor)) { ... }
     *   #endif
     * @endcode
     */
    SII::SIIManager& sii() { return sii_; }
    const SII::SIIManager& sii() const { return sii_; }
#endif

    // -- Mailbox configuration -----------------------------------------------

    /**
     * @brief Configure the mailbox (SM0/SM1) from SII EEPROM automatically.
     *
     * This reads the standard mailbox offsets from the slave's EEPROM, writes
     * SM0/SM1 configuration registers, and sets up the SDO subsystem.
     *
     * @param log_level  Verbosity for diagnostic output
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configureMailbox(
        Tether::Platform::LogLevel log_level = Tether::Platform::LogLevel::Info);

    /**
     * @brief Configure the mailbox with explicit parameters.
     *
     * Use this when SII is unavailable or you want to override EEPROM values.
     *
     * @param mbox_out Master-to-slave mailbox sync-manager configuration.
     * @param mbox_in Slave-to-master mailbox sync-manager configuration.
     * @param protocols Supported mailbox protocol bitmask.
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configureMailbox(
        const MailboxSyncManagerConfig& mbox_out,
        const MailboxSyncManagerConfig& mbox_in,
        uint16_t protocols);

    /**
     * @brief Configure the mailbox (SM0/SM1) from an ESI file.
     *
     * Reads mailbox sync-manager settings (MBoxOut/MBoxIn address, size,
     * control byte) and protocol flags from the ESI DeviceInfo, then
     * delegates to the explicit-parameter overload.
     *
     * The slave's SII identity (vendor/product) is used to select the
     * matching device from the ESI file; if no match is found, the first
     * device is used as a fallback.
     *
     * @param esi        ESI file with parsed device info
     * @param log_level  Verbosity for diagnostic output
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configureMailbox(
        const ESIFile& esi,
        Tether::Platform::LogLevel log_level = Tether::Platform::LogLevel::Info);

    /**
     * @brief Inform the slave that mailbox configuration is already done.
     *
     * Call this when the slave firmware pre-configures SM0/SM1, so the
     * PRE_OP guard is satisfied without writing registers.
     *
     * A best-effort mailbox drain is performed automatically to clear any
     * stale data left in SM1 from slave firmware boot or a previous session.
     */
    virtual void assumeMailboxAlreadyConfigured();

    /**
     * @brief Declare that this slave has no mailbox interface at all.
     *
     * For slaves whose sync managers carry only process data — e.g.
     * Beckhoff EL2xxx output terminals, where SM0 is the process-output
     * channel and no SM0/SM1 mailbox pair exists.  Satisfies the PRE_OP
     * guard like assumeMailboxAlreadyConfigured(), but additionally:
     *   - no mailbox drain is attempted (there is nothing to drain),
     *   - drainMailbox() becomes a silent no-op returning true,
     *   - configureMailbox() fails fast instead of overwriting
     *     process-data sync-manager registers.
     */
    virtual void markNoMailbox();

    /** @brief True if mailbox has been configured (or assumed configured).
     *  @return Mailbox-configured flag. */
    bool isMailboxConfigured() const { return mailbox_configured_; }

    /** @brief True after markNoMailbox(): the slave has no mailbox.
     *  @return true for mailbox-less slaves (e.g. EL2xxx terminals). */
    bool mailboxAbsent() const { return no_mailbox_; }

    /**
     * @brief Drain any stale data from the slave-to-master mailbox (SM1).
     *
     * Reads the SM1 status register and, if it indicates unread data, reads
     * the configured SM1 address to clear the ESC buffer.  Repeats until SM1
     * is no longer full or the drain limit is reached.  If read datagrams
     * fail (WKC == 0), falls back to cycling the SM1 activate register.
     *
     * This is called automatically after every mailbox configuration path
     * (configureMailbox, assumeMailboxAlreadyConfigured).  It is also safe to
     * call at any later point as a diagnostic recovery step — for example
     * when stale mailbox responses are observed during SDO transactions.
     * For slaves declared mailbox-less via markNoMailbox() this is a
     * no-op returning true.
     *
     * @param max_drain  Maximum back-to-back reads to perform (default 16)
     * @return true if SM1 is empty (or was successfully drained);
     *         false if the mailbox is not configured, SM1 status could not
     *         be read, or SM1 is still full after max_drain attempts
     */
    virtual bool drainMailbox(unsigned int max_drain = 16);

    // -- PDO sync-manager configuration -------------------------------------

    /**
     * @brief Configure SM2/SM3 (process data SMs) from the slave's SII.
     *
     * Must be called in PRE_OP, after PDO mapping SDO writes, and before
     * the transition to SAFE_OP.
     *
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configurePDOSyncManagers();

    /**
     * @brief Configure SM2/SM3 with explicit parameters.
     * @param sm2_addr SM2 (outputs) physical start address.
     * @param sm2_len SM2 length in bytes.
     * @param sm2_ctrl SM2 control byte (direction, mode).
     * @param sm3_addr SM3 (inputs) physical start address.
     * @param sm3_len SM3 length in bytes.
     * @param sm3_ctrl SM3 control byte (direction, mode).
     * @return SlaveError::Ok on success.
     */
    virtual SlaveError configurePDOSyncManagers(
        uint16_t sm2_addr, uint16_t sm2_len, uint8_t sm2_ctrl,
        uint16_t sm3_addr, uint16_t sm3_len, uint8_t sm3_ctrl);

    /**
     * @brief Configure SM2/SM3 (process data SMs) from an ESI file.
     *
     * Reads the Outputs/Inputs sync-manager settings (address, size,
     * control byte) from the ESI DeviceInfo, then delegates to the
     * explicit-parameter overload.
     *
     * @param esi  ESI file with parsed device info
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configurePDOSyncManagers(const ESIFile& esi);

    /**
     * @brief Mark PDO sync-managers as already configured.
     */
    virtual void assumePDOAlreadyConfigured();

    /** @brief True if PDO sync-managers have been configured.
     *  @return PDO-configured flag. */
    bool isPDOConfigured() const { return pdo_configured_; }

    // -- PDO auto-configuration from SII -------------------------------------

    /**
     * @brief Description of a PDO configuration discovered from SII.
     */

    /**
     * @brief Read PDO descriptions from the slave's SII and register mapping entries.
     *
     * This populates the master-side PDOMapping with dynamically allocated buffers.
     * It does NOT write any SDO assignments to the slave — call assignPDOs()
     * afterwards for that.
     *
     * Must be called in PRE_OP.
     *
     * @param[out] out_config  Populated with the discovered PDO indices/sizes
     * @return SlaveError::Ok on success
     */
    virtual SlaveError registerPDOsFromSII(SIIPDOConfig& out_config);

    /**
     * @brief Register PDO mapping entries from an ESI file.
     *
     * Like registerPDOsFromSII() but uses ESI XML data instead of reading
     * from the slave's SII EEPROM. Finds the best-matching RxPDO/TxPDO
     * (assigned to SM2/SM3 or the default), allocates buffers, and
     * registers them in the master-side PDO mapping.
     *
     * Must be called in PRE_OP.
     *
     * @param esi          ESI file with parsed device info
     * @param[out] out_config  Populated with the discovered PDO indices/sizes
     * @return SlaveError::Ok on success
     */
    virtual SlaveError registerPDOsFromESI(const ESIFile& esi, SIIPDOConfig& out_config);

    /**
     * @brief Write PDO assignment objects (0x1C12 / 0x1C13) to the slave.
     *
     * Uses the indices discovered by registerPDOsFromSII().
     * Must be called in PRE_OP after registerPDOsFromSII().
     *
     * @param config  PDO configuration returned by registerPDOsFromSII()
     * @return SlaveError::Ok on success
     */
    virtual SlaveError assignPDOs(const SIIPDOConfig& config);

    /**
     * @brief Register master-side PDO mapping entries with explicit indices/sizes.
     *
     * Like registerPDOsFromSII() but uses caller-provided indices/sizes instead
     * of reading from the slave's SII EEPROM.
     *
     * @param config  PDO configuration (indices, sizes, has-rx/tx flags)
     * @return SlaveError::Ok on success
     */
    virtual SlaveError registerFixedPDOs(const SIIPDOConfig& config);

    // -- Custom PDO mapping --------------------------------------------------

    /**
     * @brief Write and register one custom PDO mapping.
     *
     * This is the canonical custom-PDO API.  Build a PDO::CustomMapping
     * from object-dictionary descriptors, mutate it locally as needed,
     * then pass it here.  The complete mapping object is written atomically
     * (clear count, write entries, restore count) as required by CiA 301.
     *
     * @param mapping  PDO mapping object index, direction, and ordered entries
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configureCustomPDO(const PDO::CustomMapping& mapping);

    /**
     * @brief Compatibility wrapper around configureCustomPDO().
     *
     * New code should build a PDO::CustomMapping explicitly and call
     * configureCustomPDO().  This wrapper writes the PDO mapping object (SDO)
     * on the slave and stores the field layout for later buffer registration
     * and data extraction.
     *
     * @param pdo_index   PDO mapping object index (e.g. 0x1601)
     * @param entries     Initializer list of CustomPDOMappingEntry (register pointers)
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configureCustomRxPDO(
        uint16_t pdo_index,
        std::initializer_list<CustomPDOMappingEntry> entries);

    /**
     * @brief Define a custom TxPDO mapping from register entries.
     *
     * @param pdo_index   PDO mapping object index (e.g. 0x1A01)
     * @param entries     Initializer list of CustomPDOMappingEntry (register pointers)
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configureCustomTxPDO(
        uint16_t pdo_index,
        std::initializer_list<CustomPDOMappingEntry> entries);

    /**
     * @brief Compatibility wrapper for dynamically-built entry spans.
     *
     * Despite the historical TxPDO name, @p direction selects the actual
     * direction.  New code should use PDO::CustomMapping and
     * configureCustomPDO(), which make the direction part of the mapping
     * object instead of an overload suffix.
     *
     * @param pdo_index   PDO mapping object index (e.g. 0x1A01)
     * @param entries     Span of CustomPDOMappingEntry (register pointers)
     * @param direction   PDO::PDODirection::TxPDO or RxPDO
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configureCustomTxPDO(
        uint16_t pdo_index,
        std::span<const CustomPDOMappingEntry> entries,
        PDO::PDODirection direction);

    /**
     * @brief Register PDO buffers and assign PDOs to sync managers.
     *
     * Must be called after configureCustomRxPDO / configureCustomTxPDO,
     * and before configurePDOSyncManagers().
     *
     * @return SlaveError::Ok on success
     */
    virtual SlaveError applyCustomPDOs();

    /**
     * @brief Drop all locally-registered custom PDOs (configureCustomRxPDO /
     * configureCustomTxPDO / registerExisting*PDO results).
     *
     * The device's mapping objects are NOT touched — this only forgets the
     * master-side registration so a subsequent configureCustom*PDO() +
     * applyCustomPDOs() cycle starts from a clean slate (used by the PDO
     * mapping probe to test many configurations in one session).
     */
    virtual void clearCustomPDOs();

    /**
     * @brief Register a PDO whose mapping is fixed by the slave firmware.
     *
     * Unlike configureCustomRxPDO() / configureCustomTxPDO(), this does
     * NOT rewrite the PDO mapping object — the slave's own mapping is
     * read via SDO (subindex 0 count + 0xIIIISSBB entry words) to learn
     * the field layout and total size.  The PDO is registered so that
     * applyCustomPDOs() assigns it to the sync manager (0x1C12/0x1C13)
     * and allocates a process-data buffer readable via customPDOData() /
     * customPDOField().
     *
     * Use for vendor-fixed PDOs — ESI-declared PDOs whose content the
     * firmware owns (e.g. ESC211 0x1601, 0x1A01..0x1A03, and the
     * per-channel 0x1610+n / 0x1A10+n FSoE PDOs).
     *
     * Must be called in PRE_OP, before applyCustomPDOs().
     *
     * @param pdo_index  PDO mapping object index (e.g. 0x1A02)
     * @return SlaveError::Ok on success
     */
    virtual SlaveError registerExistingRxPDO(uint16_t pdo_index);
    virtual SlaveError registerExistingTxPDO(uint16_t pdo_index);

    // -- Multi-PDO sync manager configuration ---------------------------------

    /**
     * @brief Configuration for multi-PDO sync manager assignment.
     *
     * Each entry describes one sync manager with its physical address,
     * control byte, and list of PDO mappings to assign to it.
     */

    /**
     * @brief Configure multiple PDO mappings per sync manager with FMMU integration.
     *
     * This is the high-level entry point for slaves that need multiple PDO
     * mapping objects assigned to a single sync manager.  It performs the
     * full configuration sequence:
     *
     * 1. Sets up SlaveConfig SM entries with total length = sum of PDO sizes
     * 2. Writes SM registers (disabled)
     * 3. Writes PDO assignments to OD (0x1C10+n) via SyncManagerAccessor
     * 4. Configures FMMUs via FMMUManager::configureFromMultiPDO
     * 5. Enables SMs
     *
     * Must be called in PRE_OP, after mailbox configuration.
     *
     * @param config  Multi-PDO assignment configuration
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configureMultiPDOs(const MultiPDOAssignment& config);

    /**
     * @brief Get a pointer to the raw PDO buffer for a custom PDO.
     *
     * @param pdo_index  PDO mapping object index
     * @return Pointer to the buffer, or nullptr if not found
     */
    const uint8_t* customPDOData(uint16_t pdo_index) const;

    /**
     * @brief Total mapped size in bytes of a configured/registered PDO.
     *
     * @param pdo_index  PDO mapping object index
     * @return Size in bytes, or 0 if the PDO is not registered
     */
    uint16_t customPDOSize(uint16_t pdo_index) const;

    /**
     * @brief Get a typed pointer to a field within a custom PDO.
     *
     * @param pdo_index    PDO mapping object index
     * @param field_index  Zero-based field index within the PDO
     * @return Typed pointer, or nullptr if not found / out of range
     */
    template <typename T>
    const T* customPDOField(uint16_t pdo_index, size_t field_index) const {
        const uint8_t* ptr = customPDOFieldRaw(pdo_index, field_index);
        return ptr ? reinterpret_cast<const T*>(ptr) : nullptr;
    }

    /**
     * @brief Get a pointer to a field within a custom PDO by register entry.
     *
     * @param pdo_index  PDO mapping object index
     * @param entry      Pointer to the ObjectDictionaryEntry used in mapping
     * @return Pointer to the field data, or nullptr if not found
     */
    const uint8_t* customPDOField(
        uint16_t pdo_index,
        const ObjectDictionary::ObjectDictionaryEntry* entry) const;

    // -- State transitions ---------------------------------------------------

    /**
     * @brief Request a specific ESM state, enforcing configuration guards.
     *
     * @param target  Target SlaveState
     * @return SlaveError::Ok on success
     */
    virtual SlaveError transitionTo(SlaveState target);

    /** @brief Convenience: transition to INIT.
     *  @return SlaveError::Ok when the slave reports INIT. */
    virtual SlaveError transitionToInit();

    /** @brief Convenience: transition to PRE_OP (requires mailbox).
     *  @return SlaveError::Ok when the slave reports PRE_OP. */
    virtual SlaveError transitionToPreOp();

    /** @brief Convenience: transition to SAFE_OP (requires PDO).
     *  @return SlaveError::Ok when the slave reports SAFE_OP. */
    virtual SlaveError transitionToSafeOp();

    /** @brief Convenience: transition to OP.
     *  @return SlaveError::Ok when the slave reports OP. */
    virtual SlaveError transitionToOp();

    /** @brief Convenience: transition to BOOT.
     *  @return SlaveError::Ok when the slave reports BOOT. */
    virtual SlaveError transitionToBoot();

    // -- State query ---------------------------------------------------------

    /**
     * @brief Read the current AL Status register from the slave.
     *
     * @param[out] state  Populated with the slave's current state
     * @return SlaveError::Ok on success
     */
    virtual SlaveError readState(SlaveState& state);

    /**
     * @brief Read the current AL Status Code.
     *
     * @param[out] code  AL Status Code (see `alcode` namespace)
     * @return SlaveError::Ok on success
     */
    virtual SlaveError readALStatusCode(uint16_t& code);

    /**
     * Firmware hint: some firmware-driven ESCs (e.g. SOMANET >= 5.6.x)
     * stop servicing the mailbox while the slave is in SAFE_OP.  The
     * device driver sets this after reading the firmware version
     * (0x100A) in PRE_OP; mailbox-dependent diagnostics check
     * mailboxAvailable() before issuing SDO traffic.
     * @param v true when the firmware services the mailbox in SAFE_OP.
     */
    void setMailboxServicedInSafeOp(bool v) { mailbox_serviced_in_safeop_ = v; }
    /**@return Firmware hint recorded by setMailboxServicedInSafeOp(). */
    bool mailboxServicedInSafeOp() const { return mailbox_serviced_in_safeop_; }

    /**
     * Whether an SDO transaction can be serviced right now — combines
     * the firmware hint above with the slave's current AL state.
     * @return true when an SDO exchange is expected to succeed.
     */
    bool mailboxAvailable();

    /**
     * @brief Convenience accessor that reads and returns the current AL state.
     *
     * Performs a network read and returns `std::nullopt` on error.
     *
     * @return Current AL state, or nullopt on transport failure.
     */
    std::optional<SlaveState> ALState();

    /**
     * @brief Convenience accessor that reads and returns the current AL status code.
     *
     * Performs a network read and returns `std::nullopt` on error.
     *
     * @return Current AL status code, or nullopt on transport failure.
     */
    std::optional<uint16_t> ALCode();

    // -- Watchdog ------------------------------------------------------------

    /**
     * @brief Configure PDI and process data watchdog timers.
     *
     * @param pdi_timeout_100us   PDI watchdog in 100µs units (0 = disable)
     * @param pdata_timeout_100us Process data watchdog in 100µs units
     * @return SlaveError::Ok on success
     */
    virtual SlaveError configureWatchdogs(uint16_t pdi_timeout_100us,
                                          uint16_t pdata_timeout_100us);

    /** @brief Disable all watchdogs for this slave.
     *  @return SlaveError::Ok on success. */
    virtual SlaveError disableWatchdogs();

    /**
     * @brief Read the watchdog status registers.
     *
     * @param[out] wd_status   Watchdog status byte
     * @param[out] pdi_cnt     PDI watchdog counter
     * @param[out] pdata_cnt   Process-data watchdog counter
     * @return SlaveError::Ok on success
     */
    virtual SlaveError readWatchdogStatus(uint8_t& wd_status,
                                          uint8_t& pdi_cnt,
                                          uint8_t& pdata_cnt);

    // -- SDO convenience -----------------------------------------------------

    /**
     * @brief Synchronous SDO read.
     *
     * @param index     Object dictionary index
     * @param subindex  Subindex
     * @param[out] data Output buffer
     * @param[in,out] size  On input: buffer capacity.  On output: bytes read.
     * @return SlaveError::Ok on success
     */
    virtual SlaveError sdoRead(uint16_t index, uint8_t subindex,
                               void* data, size_t& size);

    /**
     * @brief Synchronous SDO write.
     *
     * @param index     Object dictionary index
     * @param subindex  Subindex
     * @param data      Data to write
     * @param size      Data length
     * @return SlaveError::Ok on success
     */
    virtual SlaveError sdoWrite(uint16_t index, uint8_t subindex,
                                const void* data, size_t size);

    /** @brief Read a uint8_t via SDO.
     *  @param index Object dictionary index.
     *  @param sub Subindex.
     *  @param out Receives the value.
     *  @return SlaveError::Ok, SDOAborted (see lastSdoAbortCode()) or a
     *          transport error. */
    virtual SlaveError sdoReadU8(uint16_t index, uint8_t sub, uint8_t& out);
    /** @brief Read a uint16_t via SDO.
     *  @param index Object dictionary index.
     *  @param sub Subindex.
     *  @param out Receives the value.
     *  @return SlaveError::Ok or the failure cause. */
    virtual SlaveError sdoReadU16(uint16_t index, uint8_t sub, uint16_t& out);
    /** @brief Read a uint32_t via SDO.
     *  @param index Object dictionary index.
     *  @param sub Subindex.
     *  @param out Receives the value.
     *  @return SlaveError::Ok or the failure cause. */
    virtual SlaveError sdoReadU32(uint16_t index, uint8_t sub, uint32_t& out);

    /** @brief Write a uint8_t via SDO.
     *  @param index Object dictionary index.
     *  @param sub Subindex.
     *  @param val Value to write.
     *  @return SlaveError::Ok or the failure cause. */
    virtual SlaveError sdoWriteU8(uint16_t index, uint8_t sub, uint8_t val);
    /** @brief Write a uint16_t via SDO.
     *  @param index Object dictionary index.
     *  @param sub Subindex.
     *  @param val Value to write.
     *  @return SlaveError::Ok or the failure cause. */
    virtual SlaveError sdoWriteU16(uint16_t index, uint8_t sub, uint16_t val);
    /** @brief Write a uint32_t via SDO.
     *  @param index Object dictionary index.
     *  @param sub Subindex.
     *  @param val Value to write.
     *  @return SlaveError::Ok or the failure cause. */
    virtual SlaveError sdoWriteU32(uint16_t index, uint8_t sub, uint32_t val);

    /**
     * @brief Read using the width declared by an ObjectDictionaryEntry's
     *        data_type (e.g. a device RegisterEntry from a Registers table).
     *
     * Index, subindex and transfer width all come from the entry — no
     * sizes or indices are hard-coded at the call site. The value is
     * returned as raw bits (signed Integer types sign-extended).
     * Variable-length types (VisibleString, OctetString, Domain, ...)
     * are unsupported and return SlaveError::SDOError.
     *
     * @param entry Register definition (index, subindex, data type).
     * @param out Receives the raw bits of the value.
     * @return SlaveError::Ok or the failure cause.
     */
    SlaveError sdoReadEntry(
        const ObjectDictionary::ObjectDictionaryEntry& entry, uint64_t& out);

    /**
     * @brief Write using the width declared by an ObjectDictionaryEntry's
     *        data_type. `value` carries the raw bits (as returned by
     *        sdoReadEntry); it is truncated to the declared width.
     *
     * @param entry Register definition (index, subindex, data type).
     * @param value Raw bits to write.
     * @return SlaveError::Ok or the failure cause.
     */
    SlaveError sdoWriteEntry(
        const ObjectDictionary::ObjectDictionaryEntry& entry, uint64_t value);

    /**
     * @brief Record-member variants — `subindex` overrides entry.subindex,
     *        so a record object whose members share one type needs only a
     *        single register definition for all of its subindices.
     *
     * @param entry Register definition (index, data type).
     * @param subindex Subindex to read (overrides entry.subindex).
     * @param out Receives the raw bits of the value.
     * @return SlaveError::Ok or the failure cause.
     */
    SlaveError sdoReadEntry(
        const ObjectDictionary::ObjectDictionaryEntry& entry,
        uint8_t subindex, uint64_t& out);
    SlaveError sdoWriteEntry(
        const ObjectDictionary::ObjectDictionaryEntry& entry,
        uint8_t subindex, uint64_t value);

    /**
     * @brief Return the CoE SDO abort code reported by the slave on the most
     * recent sdoRead/sdoWrite call. 0 means no abort (success or a non-abort
     * failure such as a transport/timeout error). Read this immediately after
     * a call returns SlaveError::SDOAborted to get the exact abort code
     * (e.g. 0x06070010 = "Data type mismatch, length mismatch").
     *
     * @return CoE abort code of the most recent SDO call (0 = none).
     */
    uint32_t lastSdoAbortCode() const;

    /**
     * @brief Direction of the most recent SDO call that recorded an abort
     *        code via lastSdoAbortCode(). Returns false for "upload" (read)
     *        and true for "download" (write). Undefined when
     *        lastSdoAbortCode()==0.
     *
     * @return true when the aborted call was a write (download).
     */
    bool lastSdoWasDownload() const;

    /**
     * @brief Return the payload length that was attempted on the most recent
     *        sdoRead/sdoWrite call that recorded an abort code via
     *        lastSdoAbortCode().
     *
     * For a download (write) this is the number of bytes that were sent to
     * the slave; for an upload (read) it is the capacity of the receive
     * buffer that was offered. Returns 0 when lastSdoAbortCode()==0.
     *
     * Most useful for the length-mismatch abort family (0x06070010 /
     * 0x06070012 / 0x06070013) where the slave rejects the request because
     * the payload size does not match what the object dictionary expects.
     *
     * @return Payload length in bytes of the aborted call (0 = no abort).
     */
    size_t lastSdoAttemptedLength() const;

    // -- SII convenience -----------------------------------------------------

#if TETHER_ENABLE_SII
    /**
     * @brief Read the full SII data (cached).
     *
     * @param[out] data  Output SII data structure
     * @return SlaveError::Ok on success
     */
    virtual SlaveError readSII(SII::SIIData& data);

    /**
     * @brief Log a one-line SII summary for this slave.
     * @param tag  Log tag prefix for emitted lines.
     */
    virtual void logSIISummary(const char* tag = "EtherCAT");
#endif

    // -- Sync Manager access ------------------------------------------------------

    /**
     * @brief Access a Sync Manager on this slave by index.
     *
     * Returns a lightweight `SyncManagerAccessor` that wraps this slave and the
     * given SM index. Use it to read hardware registers, query the object
     * dictionary, validate configuration, and dump diagnostics.
     *
     * @param smIndex  Zero-based SM index (0 = SM0, 1 = SM1, …)
     * @return SyncManagerAccessor for SM @p smIndex
     *
     * @code
     *   // Dump SM2 hardware register state
     *   master.slave(0).sm(2).dump("TAG");
     *
     *   // Validate SM2 matches expected configuration
     *   auto result = master.slave(0).sm(2).validate(expectedCfg);
     * @endcode
     */
    virtual SyncManagerAccessor sm(uint8_t smIndex);

    // -- Link to master ------------------------------------------------------

    /** @brief Access the owning master (must not be used after destruction begins).
     *  @return Master that owns this slave. */
    Master& master() { return *master_; }
    const Master& master() const { return *master_; }

protected:
    Master* master_ = nullptr;
    uint16_t index_;

    bool mailbox_configured_ = false;
    bool no_mailbox_ = false;
    bool pdo_configured_ = false;
    bool mailbox_serviced_in_safeop_ = true;

    mutable std::mutex slave_debug_flags_mutex_;
    EtherCATSlaveDebugFlags slave_debug_flags_;

#if TETHER_ENABLE_SII
    SII::SIIManager sii_{*master_, index_};
#endif
    fmmu::FMMUManager fmmu_mgr_{*this};

    // -- Custom PDO mapping state ----------------------------------------------
    std::vector<CustomPDOInfo> custom_pdo_infos_;

    const uint8_t* customPDOFieldRaw(uint16_t pdo_index, size_t field_index) const;

    void storeCustomPDOInfo(
        uint16_t pdo_index,
        PDO::PDODirection direction,
        uint16_t total_size,
        std::vector<PDO::FieldLayout>&& fields);

    SlaveError registerExistingPDO(uint16_t pdo_index,
                                   PDO::PDODirection direction);

    /**
     * One-frame register snapshot for OP-transition diagnostics: FMMU
     * map, SM2 data buffer, watchdog status+counters, SM2/SM3 register
     * blocks, plus a mailbox liveness probe.  Called on each OP re-issue
     * and once on final transition failure.
     */
    void dumpOpDiagnostics();
};

// ============================================================================
// NonExistingSlave — error sentinel returned for invalid indices
// ============================================================================

/**
 * @brief Sentinel slave returned when `master.slave(n)` is out of range.
 *
 * Every method logs a CRITICAL error and returns `SlaveError::SlaveNotFound`.
 * The log message includes guidance on how to fix the problem.
 */

} // namespace EtherCAT
#include "tether/ethercat/NonExistingSlave.hpp"
