/**
 * @file FSoESlave.cpp
 * @brief FSoE Slave Implementation
 */

#include "fsoe/FSoESlave.hpp"
#include "fsoe/FSoECRC.hpp"
#include <algorithm>
#include <cstring>
#include <cstdio>

namespace FSoE {

// ============================================================================
// FSoESlave Implementation
// ============================================================================

FSoESlave::FSoESlave(const FSoESlaveConfig& config)
    : config_(config)
{
}

FSoESlave::~FSoESlave() = default;

bool FSoESlave::initialize() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    if (initialized_) {
        return true;
    }
    
    // Validate configuration
    if (config_.safeInputSize > 16 || config_.safeOutputSize > 16) {
        return false;
    }

    // ETG.5100 §8.2.2.4: Connection ID 0x0000 is not permitted by the
    // standard, but some safety controllers (e.g. Nexcobot ESC211 with a
    // default/unconfigured FNI) send connection ID 0x0000.  Allow it so
    // the slave emulation can interoperate with these devices.
    // The connection ID is still validated in the Connection state and
    // beyond — this only relaxes the initialization check.

    // Validate watchdog timeout range (ETG.5100 / Object 0x6791: 50-60000 ms)
    if (config_.watchdogTimeoutMs < Limits::WatchdogTimeoutMin ||
        config_.watchdogTimeoutMs > Limits::WatchdogTimeoutMax) {
        return false;
    }

    // Validate safety address range (1-65535, 0 is invalid)
    if (config_.safetyAddress < Limits::SafetyAddressMin) {
        return false;
    }
    
    // Initialize buffers with fail-safe values
    std::copy(config_.failSafeInputs.begin(),
              config_.failSafeInputs.begin() + config_.safeInputSize,
              safeInputs_.begin());
    std::copy(config_.failSafeOutputs.begin(),
              config_.failSafeOutputs.begin() + config_.safeOutputSize,
              safeOutputs_.begin());
    
    // Reset state machine
    state_ = ConnectionState::Reset;
    lastError_ = ErrorCode::NoError;
    failSafeActive_ = false;
    dataValid_ = false;
    sessionId_ = 0;
    sessionOctetIdx_ = 0;
    sessionOctetAdvancePending_ = false;
    connectionRxIdx_ = 0;
    connectionTxIdx_ = 0;
    connectionTxAdvancePending_ = false;
    memset(connectionBuf_, 0, sizeof(connectionBuf_));
    // Reset Parameter state multi-cycle transfer.
    paramRxIdx_ = 0;
    paramTxIdx_ = 0;
    paramTxAdvancePending_ = false;
    paramBuf_.clear();
    currentConnectionId_ = 0;
    expectedSequence_ = 0;
    txSequence_ = 0;
    last_tx_crc0_ = 0;
    last_rx_crc0_ = 0;
    tx_seq_no_ = config_.initialSeqNo;
    rx_seq_no_ = config_.initialSeqNo;
    last_tx_seq_no_ = 0;
    last_rx_seq_no_ = 0;
    statistics_.resetAll();

    // Configure diagnostics
    statistics_.setDiagnosticsEnabled(config_.enableDiagnostics);
    statistics_.setMaxEntries(config_.maxErrorLogEntries);

    initialized_ = true;

    logDiagnostic(ErrorCode::NoError, "FSoE slave initialized");
    
    return true;
}

bool FSoESlave::reconfigure(const FSoESlaveConfig& config) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    if (state_ != ConnectionState::Reset) {
        return false;
    }
    
    config_ = config;
    initialized_ = false;
    
    return initialize();
}

const char* FSoESlave::getStateName() const {
    switch (state_.load()) {
        case ConnectionState::Reset:      return "RESET";
        case ConnectionState::Session:    return "SESSION";
        case ConnectionState::Connection: return "CONNECTION";
        case ConnectionState::Parameter:  return "PARAMETER";
        case ConnectionState::Data:       return "DATA";
        case ConnectionState::Error:      return "ERROR";
        case ConnectionState::FailSafe:   return "FAILSAFE";
        default:                          return "UNKNOWN";
    }
}

bool FSoESlave::isFailSafe() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return failSafeActive_;
}

bool FSoESlave::hasError() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return state_.load() == ConnectionState::Error || lastError_ != ErrorCode::NoError;
}

uint16_t FSoESlave::getLastError() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return lastError_;
}

bool FSoESlave::areSafeOutputsValid() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return dataValid_ && state_.load() == ConnectionState::Data;
}

FSoESlaveStats FSoESlave::getStats() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return statistics_.getStats();
}

void FSoESlave::resetStats() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    statistics_.resetStats();
}

std::vector<FSoEDiagnosticEntry> FSoESlave::getDiagnostics() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return statistics_.getDiagnostics();
}

void FSoESlave::clearDiagnostics() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    statistics_.clearDiagnostics();
}

void FSoESlave::setErrorInjection(const FSoEErrorInjection& injection) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    errorInjection_ = injection;
}

bool FSoESlave::isErrorInjectionEnabled() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return errorInjection_.enabled;
}

void FSoESlave::reset() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    transitionTo(ConnectionState::Reset);
    lastError_ = ErrorCode::NoError;
    failSafeActive_ = false;
    dataValid_ = false;
    sessionId_ = 0;
    sessionOctetIdx_ = 0;
    sessionOctetAdvancePending_ = false;
    sessionFirstRxDone_ = false;
    connectionRxIdx_ = 0;
    connectionTxIdx_ = 0;
    connectionTxAdvancePending_ = false;
    memset(connectionBuf_, 0, sizeof(connectionBuf_));
    // Reset Parameter state multi-cycle transfer.
    paramRxIdx_ = 0;
    paramTxIdx_ = 0;
    paramTxAdvancePending_ = false;
    paramBuf_.clear();
    currentConnectionId_ = 0;
    expectedSequence_ = 0;
    txSequence_ = 0;
    last_tx_crc0_ = 0;
    last_rx_crc0_ = 0;
    tx_seq_no_ = config_.initialSeqNo;
    rx_seq_no_ = config_.initialSeqNo;
    last_tx_seq_no_ = 0;
    last_rx_seq_no_ = 0;
    last_rx_frame_bytes_.clear();  // Clear duplicate detection state
    cached_tx_response_.clear();   // Clear TX response cache
    cached_tx_state_ = 0xFF;
    tx_cache_valid_ = false;

    // Apply fail-safe values
    applyFailSafeOutputs();
    
    statistics_.onSessionReset();
    logDiagnostic(ErrorCode::NoError, "FSoE slave reset");
}

void FSoESlave::triggerFailSafe(uint16_t errorCode) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);

    if (failSafeActive_) {
        return;  // Already in fail-safe
    }

    lastError_ = errorCode;
    failSafeActive_ = true;
    dataValid_ = false;
    failSafeEnteredMs_ = lastUpdateTimeMs_;

    // ETG.5100 defines fail-safe as a sub-mode of Data (signalled via cmd 0x08).
    // Transition to Data so that handleTimeout's recovery logic is reached
    // regardless of which state triggerFailSafe was called from.
    if (state_ != ConnectionState::Data) {
        transitionTo(ConnectionState::Data);
    }

    // Clear TX cache — fail-safe changes the response (cmd=FailSafeData)
    cached_tx_response_.clear();
    cached_tx_state_ = 0xFF;
    tx_cache_valid_ = false;

    applyFailSafeOutputs();

    statistics_.onFailSafeActivation();

    char msg[64];
    snprintf(msg, sizeof(msg), "Fail-safe triggered: 0x%04X", errorCode);
    logDiagnostic(errorCode, msg);

    if (failSafeCallback_) {
        failSafeCallback_();
    }
}

bool FSoESlave::attemptRecovery() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    if (!failSafeActive_) {
        return false;
    }
    
    if (!config_.autoRecoveryEnabled) {
        return false;
    }
    
    if (errorInjection_.enabled && errorInjection_.preventRecovery) {
        return false;
    }
    
    // Check recovery callback
    if (recoveryCallback_ && !recoveryCallback_()) {
        return false;
    }
    
    statistics_.onRecoveryAttempt();
    
    // Attempt to restart session
    transitionTo(ConnectionState::Reset);
    lastError_ = ErrorCode::NoError;
    failSafeActive_ = false;
    failSafeEnteredMs_ = 0;
    
    logDiagnostic(ErrorCode::NoError, "Recovery attempt initiated");
    
    return true;
}

void FSoESlave::transitionTo(uint8_t newState) {
    // Invariant: caller must hold mutex_ (recursive). All state-correlated
    // fields (stateEntryTimeMs_, lastError_, failSafeActive_, dataValid_)
    // are written here under that lock so that readers observing state_ via
    // the atomic also see a consistent snapshot of the related fields.
    uint8_t oldState = state_.load();

    if (oldState == newState) {
        return;
    }

    state_ = newState;
    stateEntryTimeMs_ = lastUpdateTimeMs_;

    // Clear TX response cache on state transition — the new state requires
    // a different response (different command, different CRC chain entry).
    cached_tx_response_.clear();
    cached_tx_state_ = 0xFF;
    tx_cache_valid_ = false;

    if (stateCallback_) {
        stateCallback_(oldState, newState);
    }

    char msg[64];
    snprintf(msg, sizeof(msg), "State: %d -> %d", oldState, newState);
    logDiagnostic(ErrorCode::NoError, msg);
}

bool FSoESlave::processRxFrame(const uint8_t* data, size_t len) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);

    if (!initialized_ || !data || len < CRC::MIN_FSOE_FRAME_SIZE) {
        return false;
    }

    statistics_.onFrameReceived();

    // Check for frame drop injection
    if (errorInjection_.enabled && shouldDropFrame()) {
        statistics_.onInvalidFrame();
        return false;
    }

    // Check for forced fail-safe
    if (errorInjection_.enabled && errorInjection_.forceFailSafe) {
        triggerFailSafe(ErrorCode::ApplicationError);
        return false;
    }

    // Duplicate frame detection for the PDO path.
    //
    // In the PDO path, the master sends the SAME frame bytes every cycle
    // (same CRC, same seq) while in the same state.  This is correct FSoE
    // behavior: the master only rebuilds the frame on state transitions.
    // The slave must detect these duplicates and skip CRC advancement,
    // otherwise the slave's RX CRC would advance on every duplicate,
    // causing CRC divergence with the master.
    //
    // On a duplicate frame:
    // - Update the watchdog timestamp (the master is still alive)
    // - Do NOT advance the RX CRC or sequence number
    // - Do NOT re-process the command (state machine unchanged)
    // - Return true (valid frame, just a duplicate)
    if (!last_rx_frame_bytes_.empty() &&
        last_rx_frame_bytes_.size() == len &&
        std::memcmp(last_rx_frame_bytes_.data(), data, len) == 0) {
        lastValidFrameMs_ = lastUpdateTimeMs_;
        // Mark TX cache as valid — the master resent the same frame, so
        // the slave should resend its cached response (no CRC advancement).
        // This is only used in the PDO path where the master caches and
        // resends frames.
        tx_cache_valid_ = true;
        return true;
    }

    // Validate frame
    if (!validateFrame(data, len)) {
        statistics_.onInvalidFrame();
        return false;
    }

    // Store frame bytes for duplicate detection (only on successful validation)
    last_rx_frame_bytes_.assign(data, data + len);

    // Clear TX response cache — we received a NEW frame (not a duplicate),
    // so the slave should build a fresh response with the advanced CRC chain.
    // (transitionTo also clears the cache, but the state might not change
    // e.g. Session→Session with a new master frame.)
    cached_tx_response_.clear();
    cached_tx_state_ = 0xFF;
    tx_cache_valid_ = false;  // Next prepareTxFrame must build a new response

    statistics_.onValidFrame();
    lastValidFrameMs_ = lastUpdateTimeMs_;
    
    // Get command from header
    uint8_t command = data[0];
    
    // Process based on current state and command
    switch (state_.load()) {
        case ConnectionState::Reset:
        case ConnectionState::Session:
            if (command == Command::Session || command == Command::Reset) {
                processSessionReset(data, len);
            } else if (command == Command::Connection) {
                processConnection(data, len);
            } else if (command == Command::FailSafeData) {
                processData(data, len);
            } else {
                return false;
            }
            break;

        case ConnectionState::Connection:
            if (command == Command::Connection) {
                processConnection(data, len);
            } else if (command == Command::Parameter) {
                processParameter(data, len);
            } else if (command == Command::ProcessData) {
                // Master may skip the Parameter phase when input_size=0
                // and output_size=0. Transition directly to Data.
                transitionTo(ConnectionState::Data);
                processData(data, len);
            } else if (command == Command::FailSafeData) {
                processData(data, len);
            } else if (command == Command::Reset) {
                // Master requested reset — go back to Session
                processSessionReset(data, len);
            } else {
                return false;
            }
            break;

        case ConnectionState::Parameter:
            if (command == Command::Parameter) {
                processParameter(data, len);
            } else if (command == Command::ProcessData) {
                // Skip parameter phase
                transitionTo(ConnectionState::Data);
                processData(data, len);
            } else if (command == Command::FailSafeData) {
                processData(data, len);
            } else if (command == Command::Reset) {
                // Master requested reset — go back to Session
                processSessionReset(data, len);
            } else {
                return false;
            }
            break;

        case ConnectionState::Data:
            if (command == Command::ProcessData || command == Command::FailSafeData) {
                processData(data, len);
            } else if (command == Command::Reset) {
                processSessionReset(data, len);
            } else {
                return false;
            }
            break;

        case ConnectionState::Error:
            if (command == Command::Reset) {
                // Reset from error state
                reset();
            } else {
                return false;
            }
            break;

        default:
            return false;
    }

    return true;
}

size_t FSoESlave::prepareTxFrame(uint8_t* data, size_t maxLen) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);

    if (!initialized_ || maxLen < CRC::MIN_FSOE_FRAME_SIZE) {
        return 0;
    }

    // Check for delayed response injection
    if (errorInjection_.enabled && errorInjection_.delayResponse) {
        // Simulate delay by not responding
        return 0;
    }

    const uint8_t current_state = state_.load();
    const bool current_fail_safe = failSafeActive_;

    // TX response caching: in the PDO path, the slave should send the SAME
    // response bytes every cycle while in the same state.  This prevents
    // CRC chain divergence when the master resends the same frame (duplicate
    // detection).  The response is rebuilt only when the state transitions
    // or the fail-safe flag changes.
    //
    // In Data state with non-fail-safe, the safe inputs may change between
    // cycles.  However, the slave should still cache its response and only
    // rebuild when it processes a NEW master frame (which is handled by
    // the duplicate detection in processRxFrame clearing the cache).  This
    // ensures the slave's TX CRC only advances when the master's TX CRC
    // advances (i.e. when both sides process a new frame).
    const bool can_cache = true;
    if (can_cache && tx_cache_valid_ && !cached_tx_response_.empty() &&
        cached_tx_state_ == current_state &&
        cached_tx_fail_safe_ == current_fail_safe) {
        // State and fail-safe flag haven't changed — resend cached response.
        // This does NOT advance last_tx_crc0_ or tx_seq_no_.
        const size_t cached_size = cached_tx_response_.size();
        if (maxLen >= cached_size) {
            std::memcpy(data, cached_tx_response_.data(), cached_size);
            statistics_.onFrameSent();
            return cached_size;
        }
        // Buffer too small — fall through to rebuild
        cached_tx_response_.clear();
        cached_tx_state_ = 0xFF;
    }

    size_t frameSize = 0;

    switch (current_state) {
        case ConnectionState::Reset:
            frameSize = buildResetResponse(data, maxLen);
            break;

        case ConnectionState::Session:
            frameSize = buildSessionResponse(data, maxLen);
            break;

        case ConnectionState::Connection:
            frameSize = buildConnectionResponse(data, maxLen);
            break;

        case ConnectionState::Parameter:
            frameSize = buildParameterResponse(data, maxLen);
            break;

        case ConnectionState::Data:
            if (failSafeActive_) {
                frameSize = buildFailSafeResponse(data, maxLen);
            } else {
                frameSize = buildDataResponse(data, maxLen);
            }
            break;

        default:
            break;
    }

    // Apply CRC error injection
    if (frameSize > 2 && errorInjection_.enabled && shouldInjectCRCError()) {
        // Corrupt the CRC
        data[frameSize - 1] ^= 0xFF;
        statistics_.onCrcError();  // Track injected errors
    }

    // Apply data corruption
    if (frameSize > 0 && errorInjection_.enabled && errorInjection_.corruptData) {
        applyDataCorruption(data, frameSize);
    }

    if (frameSize > 0) {
        statistics_.onFrameSent();
        // No seq increment — the slave echoes the master's last TX seq
        // (last_rx_seq_no_) for non-Reset responses.  The seq only
        // advances when the master sends a new frame with a new seq.
        // last_tx_seq_no_ and last_tx_crc0_ are already set by the
        // build* function above.

        // Cache the response for future cycles.
        // tx_cache_valid_ is set here so that subsequent calls to
        // prepareTxFrame (without a new RX frame) resend the same
        // response bytes instead of rebuilding with stale state.
        // This is critical for the Parameter phase: buildParameterResponse
        // advances paramTxIdx_ on the first call (consuming
        // paramTxAdvancePending_), so a second call without a new RX
        // frame would produce an all-zero payload (rx_avail=0).
        // The cache is cleared in processRxFrame when a new non-duplicate
        // frame arrives, ensuring the next response is freshly built.
        // For duplicate frames, processRxFrame sets tx_cache_valid_
        // directly to resend the same response without rebuilding.
        if (can_cache) {
            cached_tx_response_.assign(data, data + frameSize);
            cached_tx_state_ = current_state;
            cached_tx_fail_safe_ = current_fail_safe;
            tx_cache_valid_ = true;
        }
    }

    return frameSize;
}

void FSoESlave::update(uint64_t currentTimeMs) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    if (!initialized_) {
        return;
    }
    
    // Calculate cycle time
    if (lastUpdateTimeMs_ > 0) {
        uint32_t cycleUs = (currentTimeMs - lastUpdateTimeMs_) * 1000;
        statistics_.updateCycleTime(cycleUs);
    }
    
    lastUpdateTimeMs_ = currentTimeMs;
    
    // Handle watchdog
    handleWatchdog(currentTimeMs);
    
    // Handle state timeouts
    handleTimeout(currentTimeMs);
    
    // Check for simulated watchdog timeout
    if (errorInjection_.enabled && errorInjection_.simulateWatchdogTimeout) {
        if (currentTimeMs - lastValidFrameMs_ > errorInjection_.watchdogDelayMs) {
            FSoEErrorDetail detail;
            snprintf(detail.message, sizeof(detail.message),
                     "Slave simulated watchdog timeout after %llu ms (injected)",
                     static_cast<unsigned long long>(
                         currentTimeMs - lastValidFrameMs_));
            handleError(ErrorCode::WatchdogError, config_.treatTimeoutAsCritical, detail);
        }
    }
}

bool FSoESlave::setSafeInputs(const uint8_t* data, size_t len) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    if (len > config_.safeInputSize) {
        return false;
    }
    
    std::copy(data, data + len, safeInputs_.begin());
    return true;
}

bool FSoESlave::writeInputProcessData(std::span<const uint8_t> data)
{
    return setSafeInputs(data.data(), data.size());
}

size_t FSoESlave::getSafeOutputs(uint8_t* data, size_t len) const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    if (!dataValid_ || len < config_.safeOutputSize) {
        return 0;
    }
    
    std::copy(safeOutputs_.begin(), 
              safeOutputs_.begin() + config_.safeOutputSize,
              data);
    
    return config_.safeOutputSize;
}

size_t FSoESlave::readOutputProcessData(std::span<uint8_t> data) const
{
    return getSafeOutputs(data.data(), data.size());
}

std::vector<uint8_t> FSoESlave::inputProcessData() const
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return std::vector<uint8_t>(safeInputs_.begin(),
                                safeInputs_.begin() + config_.safeInputSize);
}

std::vector<uint8_t> FSoESlave::outputProcessData() const
{
    std::vector<uint8_t> data(config_.safeOutputSize, 0);
    const size_t copied = getSafeOutputs(data.data(), data.size());
    data.resize(copied);
    return data;
}

bool FSoESlave::getSafeOutputBit(uint8_t bitIndex) const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    uint8_t byteIndex = bitIndex / 8;
    uint8_t bitOffset = bitIndex % 8;
    
    if (byteIndex >= config_.safeOutputSize) {
        return false;
    }
    
    return (safeOutputs_[byteIndex] >> bitOffset) & 0x01;
}

bool FSoESlave::setSafeInputBit(uint8_t bitIndex, bool value) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    
    uint8_t byteIndex = bitIndex / 8;
    uint8_t bitOffset = bitIndex % 8;
    
    if (byteIndex >= config_.safeInputSize) {
        return false;
    }
    
    if (value) {
        safeInputs_[byteIndex] |= (1 << bitOffset);
    } else {
        safeInputs_[byteIndex] &= ~(1 << bitOffset);
    }
    
    return true;
}

void FSoESlave::applyFailSafeOutputs() {
    std::copy(config_.failSafeOutputs.begin(),
              config_.failSafeOutputs.begin() + config_.safeOutputSize,
              safeOutputs_.begin());
}

// ============================================================================
// Internal Frame Validation
// ============================================================================

bool FSoESlave::validateFrame(const uint8_t* data, size_t len) {
    if (!data || len < CRC::MIN_FSOE_FRAME_SIZE) {
        FSoEErrorDetail detail;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave received frame too short: %zu bytes (minimum %zu)",
                 len, static_cast<size_t>(CRC::MIN_FSOE_FRAME_SIZE));
        handleError(ErrorCode::DataLengthError, false, detail);
        statistics_.onDataLengthError();
        return false;
    }

    // Parse frame with interleaved CRC verification using collision-aware
    // parsing (ETG.5100 §8.1.3.4).  Reset frames (cmd=0x2A) reset the CRC
    // chain AND the sequence number:
    //   - start_crc = 0 (CRC chain reset)
    //   - seq = config_.initialSeqNo (0 for Synapticon, 1 per ETG.5100)
    // Non-Reset frames use cross-direction CRC inheritance: the master's
    // TX chains from the slave's last TX CRC0, so the slave verifies using
    // its own last_tx_crc0_ (not last_rx_crc0_).  The sequence number is
    // shared (rx_seq_no_).
    uint8_t cmd = 0;
    size_t data_len = 0;
    uint16_t conn_id = 0;
    CRC::CrcErrorDetail crc_error_detail{};

    const bool is_reset_frame = (data[0] == Command::Reset);
    const bool is_session_frame = (data[0] == Command::Session);
    // Reset frames always reset the CRC chain on RX: start_crc=0, seq=initial.
    // Session frames: only the FIRST Session RX uses state-transition reset
    // (start_crc=0, seq=initial).  Subsequent Session RXs (1-octet safety
    // data, high byte) use cross-direction inheritance (start_crc=last_tx_crc0_,
    // seq=rx_seq_no_), chaining from the slave's last TX CRC0.
    // Connection, Parameter, and Data frames always use cross-direction.
    const bool session_state_transition =
        is_session_frame && !sessionFirstRxDone_;
    const bool is_rx_state_transition = is_reset_frame || session_state_transition;
    const uint16_t parse_start_crc = is_rx_state_transition ? 0 : last_tx_crc0_;
    const uint16_t parse_seq_no = is_rx_state_transition
        ? config_.initialSeqNo : rx_seq_no_;
    uint16_t seq_used = 0;

    // For Reset frames, we still need to capture the master's CRC0 so that
    // buildResetResponse can use it for collision avoidance.  The ESC211
    // sends Reset frames with safe data (11 bytes, not 3), so they have
    // CRCs that must be captured.
    bool parsed = CRC::parseFSoEFrameWithCollisionAvoidance(
            data, len, cmd, {}, data_len, conn_id,
            parse_start_crc, parse_seq_no,
            &last_rx_crc0_,  // always capture CRC0 for collision avoidance
            &seq_used, &crc_error_detail,
            &last_rx_crc0_);  // same-direction ref: master's prev TX CRC0

    // CRC-chain resync: the ESC211 master resets its CRC chain at each
    // state transition (start_crc=0, seq=initialSeqNo).  If the slave
    // missed the transition frame its inherited chain is desynced and
    // every subsequent frame fails — retry once with a fresh chain so
    // the slave can re-synchronize instead of being stuck in RESET.
    if (!parsed && config_.resetCrcOnStateTransition) {
        CRC::CrcErrorDetail retry_detail{};
        parsed = CRC::parseFSoEFrameWithCollisionAvoidance(
            data, len, cmd, {}, data_len, conn_id,
            0, config_.initialSeqNo,
            &last_rx_crc0_, &seq_used, &retry_detail,
            &last_rx_crc0_);
        if (parsed) {
            crc_error_detail = retry_detail;
        }
    }

    // Native CRC resync (opt-in): recover the master's exact
    // (startCrc, seqNo) seed from the frame's own stored CRCs — a GF(2)
    // linear solve — then re-verify the frame with it.  On success the
    // slave's sequence tracking adopts the recovered seq so the chain is
    // synchronized again.  See FSoESlaveConfig::crcResyncEnabled.
    if (!parsed && config_.crcResyncEnabled) {
        CRC::CrcErrorDetail resync_detail{};
        parsed = CRC::parseFSoEFrameResync(
            data, len, cmd, {}, data_len, conn_id,
            &last_rx_crc0_, nullptr, &seq_used, &resync_detail);
        if (parsed) {
            crc_error_detail = resync_detail;
        }
    }

    if (!parsed) {
        FSoEErrorDetail detail;
        if (crc_error_detail.valid) {
            detail.crc_valid = true;
            detail.crc_segment_index = crc_error_detail.segment_index;
            detail.crc_expected = crc_error_detail.expected_crc;
            detail.crc_received = crc_error_detail.received_crc;
            detail.crc_frame_offset = crc_error_detail.frame_offset;
            snprintf(detail.message, sizeof(detail.message),
                     "Slave received wrong CRC from master: segment %d "
                     "expected 0x%04X got 0x%04X (frame offset %zu)",
                     detail.crc_segment_index,
                     detail.crc_expected, detail.crc_received,
                     detail.crc_frame_offset);
        } else {
            snprintf(detail.message, sizeof(detail.message),
                     "Slave received malformed FSoE frame from master "
                     "(unparseable)");
        }
        // In Reset/Session state, CRC errors are NOT critical — the CRC
        // chains may be out of sync because the master advanced through
        // states without receiving valid responses (e.g. the slave wasn't
        // running yet).  Going to fail-safe would prevent resync.  Instead,
        // just log the error and return false; the slave stays in its
        // current state and keeps sending its current response (e.g. Reset
        // response), which will eventually cause the master to restart the
        // connection from Reset state.
        const uint8_t cur_state = state_.load();
        const bool is_critical =
            (cur_state != ConnectionState::Reset &&
             cur_state != ConnectionState::Session) &&
            config_.treatCrcErrorAsCritical;
        handleError(ErrorCode::CRCError, is_critical, detail);
        statistics_.onCrcError();
        return false;
    }



    // Validate connection ID (after connection is established).
    // ETG.5100 §8.2.2.2: Reset frames ALWAYS have Conn_Id=0 — the
    // connection has not been established (or is being reset), so there
    // is no Connection ID to check.  Skip validation for Reset frames
    // in any state, so the slave can accept a master-initiated reset
    // from Connection/Parameter/Data states without rejecting it as
    // an InvalidConnID error.
    // See: https://techoverflow.net/2026/08/12/fsoe-session-pdu-master-and-slave-structure/
    if (cmd != Command::Reset &&
        (state_ == ConnectionState::Connection ||
         state_ == ConnectionState::Parameter ||
         state_ == ConnectionState::Data)) {
        if (!validateConnectionId(conn_id)) {
            return false;
        }
    }

    // Save the seq that matched (after collision avoidance).
    // Advance rx_seq_no_ for the next expected master TX (self-inheriting
    // TX on the master side: the master increments its seq with each TX).
    last_rx_seq_no_ = seq_used;
    rx_seq_no_ = CRC::incrementSeqNo(seq_used);

    return true;
}

bool FSoESlave::validateCRC(const uint8_t* data, size_t len) {
    // CRC validation is now done inside parseFSoEFrame in validateFrame.
    // This method is kept for compatibility but delegates to parseFSoEFrame.
    if (errorInjection_.enabled && errorInjection_.injectCRCError) {
        FSoEErrorDetail detail;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave CRC error injected (test mode)");
        handleError(ErrorCode::CRCError, config_.treatCrcErrorAsCritical, detail);
        statistics_.onCrcError();
        return false;
    }

    uint8_t cmd = 0;
    size_t data_len = 0;
    uint16_t conn_id = 0;
    // Cross-direction RX: verify using the slave's own last TX CRC0
    // (the master's TX chains from the slave's last TX CRC0).
    const bool is_reset_frame = (!data || len == 0) ? false : (data[0] == Command::Reset);
    return CRC::parseFSoEFrameWithCollisionAvoidance(
        data, len, cmd, {}, data_len, conn_id,
        is_reset_frame ? 0 : last_tx_crc0_,
        is_reset_frame ? config_.initialSeqNo : rx_seq_no_,
        nullptr, nullptr, nullptr, &last_rx_crc0_);
}

bool FSoESlave::validateSequence(uint8_t seqNum) {
    // The FSoE sequence number is NOT transmitted in the frame — it is
    // folded into the CRC computation and shared between master and slave.
    // See: https://techoverflow.net/2026/08/09/fsoe-how-does-crc-inheritance-work/
    // Frame integrity is ensured via CRC + watchdog.
    // This method is kept for API compatibility but is a no-op.
    (void)seqNum;
    return true;
}

bool FSoESlave::validateConnectionId(uint16_t connId) {
    // Check for connection ID error injection
    if (errorInjection_.enabled && errorInjection_.injectConnIdError) {
        connId = errorInjection_.fakeConnId;
    }

    // Accept any connection ID — adopt the master's value.
    if (config_.acceptAnyConnectionId) {
        currentConnectionId_ = connId;
        return true;
    }

    if (connId != currentConnectionId_) {
        FSoEErrorDetail detail;
        detail.conn_id_valid = true;
        detail.expected_conn_id = currentConnectionId_;
        detail.received_conn_id = connId;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave received wrong ConnectionID from master: "
                 "expected 0x%04X got 0x%04X",
                 detail.expected_conn_id, detail.received_conn_id);
        handleError(ErrorCode::ConnectionIDError, config_.treatConnIdErrorAsCritical, detail);
        statistics_.onConnectionIdError();
        return false;
    }
    
    return true;
}

uint16_t FSoESlave::calculateCRC(const uint8_t* data, size_t len) {
    return CRC::calculate(data, len);
}

// ============================================================================
// Frame Processing
// ============================================================================

void FSoESlave::processSessionReset(const uint8_t* data, size_t len) {
    // ETG.5100 S (D) V1.2.0, §8.2.2.3:
    // The slave does NOT echo the master's Session ID.  Instead, it
    // generates its own independent random Slave Session ID and sends
    // that back in its Session response.  The master's Session ID is
    // received but not checked (it has no safety relevance).
    // See: https://techoverflow.net/2026/08/12/fsoe-session-pdu-master-and-slave-structure/
    uint8_t cmd = 0;
    uint8_t frame_data[CRC::MAX_PARSE_DATA_SIZE] = {0};
    size_t data_len = 0;
    uint16_t conn_id = 0;

    // Extract the frame to determine the command (CRC already verified).
    // The master's Session ID bytes are intentionally NOT stored — the
    // slave uses its own independently generated Session ID.
    (void)CRC::extractFSoEFrame(data, len, cmd, frame_data, data_len, conn_id);

    // Only reset CRC inheritance state on a Reset command (0x2A).
    // A Session command (0x4E) continues the CRC chain — resetting would
    // desynchronize the slave from the master.
    //
    // For a Reset command:
    //   - Reset the CRC chain (last_tx_crc0_ = 0, last_rx_crc0_ = 0)
    //   - Reset tx_seq_no_ to config_.initialSeqNo (fresh start)
    //   - Do NOT reset rx_seq_no_ — it was already advanced by validateFrame
    //     (which used initialSeqNo for the Reset frame and set rx_seq_no_
    //     to initialSeqNo+1)
    //
    // This handles both cases:
    //   1. Slave in Reset state receiving Reset (normal handshake start):
    //      tx_seq_no_ was already initialSeqNo, no change.
    //   2. Slave in Data/Connection/Parameter state receiving Reset (recovery):
    //      tx_seq_no_ was at some advanced value, needs to be reset to
    //      initialSeqNo for diagnostics.
    if (cmd == Command::Reset) {
        expectedSequence_ = 0;
        txSequence_ = 0;
        last_tx_crc0_ = 0;
        // NOTE: last_rx_crc0_ is intentionally NOT cleared.  It holds the
        // master's Reset frame CRC0 (captured by validateFrame), which is
        // the same-direction reference for collision avoidance on the
        // NEXT master frame.  Clearing it would desynchronize the
        // receiver-side skip set from the master's generator-side set:
        // the master's next build skips CRC0 == its last TX (the Reset
        // frame), so the slave must skip CRC0 == its last RX identically.
        // It does not affect start_crc: every subsequent parse/build uses
        // either an explicit 0 (Reset/state-transition) or the value
        // freshly captured by that frame's own validation.
        last_tx_seq_no_ = 0;
        // rx_seq_no_ is NOT reset here.  validateFrame() already advanced
        // it to incrementSeqNo(seq_used) after validating the Reset frame,
        // which matches the Tether master's next frame (Session with
        // seq = incrementSeqNo(reset_seq)).  Resetting rx_seq_no_ to
        // initialSeqNo would break the Tether master, which increments
        // tx_seq_no_ after every frame.  The ESC211 master (which uses
        // seq=initialSeqNo for the first frame of each state) is handled
        // by the ESC211 Session fallback in validateFrame().
        // NOTE: last_rx_frame_bytes_ is NOT cleared here.  It was already
        // updated by processRxFrame (line ~369) with the current Reset
        // frame bytes.  Keeping it allows duplicate detection to work in
        // the PDO path: the master resends the same Reset frame every
        // cycle (TX cache), and the slave must detect these duplicates
        // and skip re-processing.  Without this, the slave would reset
        // its CRC state and generate a new Session ID on every duplicate
        // Reset, desynchronizing the CRC chains.
        cached_tx_response_.clear();   // Clear TX response cache
        cached_tx_state_ = 0xFF;
        tx_cache_valid_ = false;
        // Generate a fresh Slave Session ID on Reset.
        // ETG.5100 §8.2.2.3: the slave generates a random Session ID once
        // per connection attempt.  Must be non-zero (0 is not a valid ID).
        sessionId_ = static_cast<uint16_t>(rng_() & 0xFFFF);
        if (sessionId_ == 0) sessionId_ = 1;
        sessionOctetIdx_ = 0;
        sessionOctetAdvancePending_ = false;
        sessionFirstRxDone_ = false;
        // Reset Connection state multi-cycle transfer.
        connectionRxIdx_ = 0;
        connectionTxIdx_ = 0;
        connectionTxAdvancePending_ = false;
        memset(connectionBuf_, 0, sizeof(connectionBuf_));
        // Reset Parameter state multi-cycle transfer.
        paramRxIdx_ = 0;
        paramTxIdx_ = 0;
        paramTxAdvancePending_ = false;
        paramBuf_.clear();
    }

    // Clear error state
    lastError_ = ErrorCode::NoError;
    failSafeActive_ = false;

    // For 1-octet safety data, defer advancing the Session ID octet
    // index until AFTER the response is built.  The first Session command
    // (from Reset state) uses index 0 (low byte); the second Session
    // command (from Session state) sets a pending-advance flag so the
    // NEXT buildSessionResponse call sends the high byte (index 1).
    // ETG.5100 §8.2.2.3.
    // See: https://techoverflow.net/2026/08/12/fsoe-session-pdu-master-and-slave-structure/
    //
    // The sessionFirstRxDone_ guard ensures the advance flag is NOT set on
    // the first Session command (which would skip the low byte).  When the
    // slave transitions to Session via the Reset-response path, the first
    // Session command arrives while the slave is already in Session state;
    // without this guard, sessionOctetAdvancePending_ would be set
    // immediately, causing buildSessionResponse to advance to the high byte
    // before the low byte was ever sent.
    if (cmd == Command::Session && config_.safeInputSize < 2 &&
        state_.load() == ConnectionState::Session && sessionFirstRxDone_) {
        sessionOctetAdvancePending_ = true;
    }

    // State transition:
    // - On Reset command: stay in Reset state so prepareTxFrame builds a
    //   Reset response (cmd=0x2A).  The slave keeps answering Reset for as
    //   long as the master keeps sending Reset (identical repeated Resets
    //   are handled by duplicate-frame detection resending the cached
    //   response) and only advances when the master sends a Session
    //   command.  Answering Reset with a Session frame makes the ESC211
    //   master reject it as an unexpected command in Reset state.
    // - On Session command: transition to Session state.  The slave sends
    //   a Session response (buildSessionResponse) with its own Session ID.
    if (cmd == Command::Reset) {
        transitionTo(ConnectionState::Reset);
    } else if (cmd == Command::Session) {
        transitionTo(ConnectionState::Session);
        sessionFirstRxDone_ = true;
    }

    statistics_.onSessionReset();
    logDiagnostic(ErrorCode::NoError, "Session reset received");
}

void FSoESlave::processConnection(const uint8_t* data, size_t len) {
    // ETG.5100 S (D) V1.2.0, §8.2.2.4, Tables 15-17:
    // The Connection state transfers 4 bytes (Connection ID + Slave Address)
    // in SafeData.  When safety data < 4 octets, multiple cycles are needed.
    // The slave accumulates received bytes and echoes them back.
    // See: https://techoverflow.net/2026/08/12/fsoe-connection-pdu-master-and-slave-structure/
    uint8_t cmd = 0;
    uint8_t frame_data[CRC::MAX_PARSE_DATA_SIZE] = {0};
    size_t data_len = 0;
    uint16_t conn_id = 0;

    if (!CRC::extractFSoEFrame(data, len, cmd, frame_data, data_len, conn_id)) {
        FSoEErrorDetail detail;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave failed to extract Connection frame from master");
        handleError(ErrorCode::CRCError, true, detail);
        return;
    }

    // Validate Conn_Id field (always strict — the Connection ID is now active).
    // ETG.5100 §8.2.2.4: Connection ID 0x0000 is not permitted.
    if (!config_.acceptAnyConnectionId && conn_id != config_.connectionId) {
        FSoEErrorDetail detail;
        detail.conn_id_valid = true;
        detail.expected_conn_id = config_.connectionId;
        detail.received_conn_id = conn_id;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave received wrong ConnectionID in Connection phase: "
                 "expected 0x%04X got 0x%04X",
                 detail.expected_conn_id, detail.received_conn_id);
        handleError(ErrorCode::ConnectionIDError, true, detail);
        return;
    }

    currentConnectionId_ = conn_id;

    // 0-octet safety data: no SafeData to accumulate.  Just transition
    // to Connection state (the Conn_Id field carries the Connection ID).
    if (config_.safeOutputSize == 0) {
        transitionTo(ConnectionState::Connection);
        char msg[64];
        snprintf(msg, sizeof(msg), "Connection established: ID=0x%04X", currentConnectionId_);
        logDiagnostic(ErrorCode::NoError, msg);
        return;
    }

    // Accumulate received bytes into connectionBuf_ at connectionRxIdx_.
    // When safeOutputSize >= 4, the master sends all 4 bytes in one cycle.
    // When safeOutputSize < 4, the master sends chunks and we accumulate.
    const uint8_t rx_chunk = std::min(static_cast<uint8_t>(4), config_.safeOutputSize);
    // Reject frames with insufficient data length.
    if (data_len < rx_chunk) {
        FSoEErrorDetail detail;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave Connection frame too short: got %zu bytes, expected %u",
                 data_len, rx_chunk);
        handleError(ErrorCode::DataLengthError, true, detail);
        return;
    }
    if (config_.safeOutputSize >= 4) {
        // Master sends all 4 bytes in one cycle — copy from offset 0.
        // Only copy if we haven't received all 4 bytes yet (the master
        // may send zero-padded frames after all bytes are transferred).
        if (connectionRxIdx_ < 4) {
            for (uint8_t i = 0; i < 4 && i < data_len; ++i) {
                connectionBuf_[i] = frame_data[i];
            }
            connectionRxIdx_ = 4;
        }
    } else {
        // Master sends safeOutputSize bytes per cycle — accumulate.
        if (connectionRxIdx_ < 4) {
            const uint8_t rx_off = std::min(connectionRxIdx_,
                                             static_cast<uint8_t>(4));
            const uint8_t valid = std::min(static_cast<uint8_t>(4 - rx_off),
                                            rx_chunk);
            for (uint8_t i = 0; i < valid && i < data_len; ++i) {
                connectionBuf_[rx_off + i] = frame_data[i];
            }
            connectionRxIdx_ = std::min(
                static_cast<uint8_t>(connectionRxIdx_ + rx_chunk),
                static_cast<uint8_t>(4));
        }
    }

    // Set pending TX advance flag (applied in buildConnectionResponse
    // after the echo is built, to handle PDO caching correctly).
    connectionTxAdvancePending_ = true;

    // Validate accumulated data once all 4 bytes are received.
    if (connectionRxIdx_ >= 4) {
        uint16_t frame_conn_id = static_cast<uint16_t>(connectionBuf_[0]) |
                                 (static_cast<uint16_t>(connectionBuf_[1]) << 8);
        uint16_t safetyAddr = static_cast<uint16_t>(connectionBuf_[2]) |
                              (static_cast<uint16_t>(connectionBuf_[3]) << 8);

        if (config_.acceptAnyConnectionId) {
            // Adopt the master's Connection ID and Safety Address.
            currentConnectionId_ = frame_conn_id;
        } else {
            // ETG.5100 §8.2.2.4: Connection ID 0x0000 is not permitted.
            if (frame_conn_id != config_.connectionId) {
                FSoEErrorDetail detail;
                detail.conn_id_valid = true;
                detail.expected_conn_id = config_.connectionId;
                detail.received_conn_id = frame_conn_id;
                snprintf(detail.message, sizeof(detail.message),
                         "Slave Connection ID mismatch in SafeData: "
                         "expected 0x%04X got 0x%04X",
                         detail.expected_conn_id, detail.received_conn_id);
                handleError(ErrorCode::ConnectionIDError, true, detail);
                return;
            }
            if (safetyAddr != config_.safetyAddress) {
                FSoEErrorDetail detail;
                snprintf(detail.message, sizeof(detail.message),
                         "Slave safety address mismatch in Connection phase: "
                         "expected 0x%04X got 0x%04X",
                         config_.safetyAddress, safetyAddr);
                handleError(ErrorCode::ConnectionIDError, true, detail);
                return;
            }
        }
    }

    transitionTo(ConnectionState::Connection);

    char msg[64];
    snprintf(msg, sizeof(msg), "Connection transfer: rx_idx=%u/4 ID=0x%04X",
             connectionRxIdx_, currentConnectionId_);
    logDiagnostic(ErrorCode::NoError, msg);
}

void FSoESlave::processParameter(const uint8_t* data, size_t len) {
    // ETG.5100 S (D) V1.2.0, §8.2.2.5, Table 18:
    //   octets 0-1: comm param length (always 2, LE)
    //   octets 2-3: FSoE watchdog (ms, LE)
    //   octets 4-5: app param length (LE)
    //   octets 6+:  app param bytes
    // The slave accumulates received bytes and echoes them back.
    // Multi-cycle: ceil((6 + appParamLen) / safeOutputSize) cycles.
    // See: https://techoverflow.net/2026/08/12/fsoe-parameter-pdu-master-and-slave-structure/
    uint8_t cmd = 0;
    uint8_t frame_data[CRC::MAX_PARSE_DATA_SIZE] = {0};
    size_t data_len = 0;
    uint16_t conn_id = 0;

    if (!CRC::extractFSoEFrame(data, len, cmd, frame_data, data_len, conn_id)) {
        FSoEErrorDetail detail;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave failed to extract Parameter frame from master");
        handleError(ErrorCode::CRCError, true, detail);
        return;
    }

    // 0-octet safety data: no SafeData to accumulate.  Just transition
    // to Parameter state (no parameter data can be transferred).
    if (config_.safeOutputSize == 0) {
        transitionTo(ConnectionState::Parameter);
        logDiagnostic(ErrorCode::NoError, "Parameter state (0-octet data)");
        return;
    }

    // Reject frames shorter than the PDO's safe-data size.
    if (data_len > 0 && data_len < config_.safeOutputSize) {
        FSoEErrorDetail detail;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave Parameter frame too short: got %zu bytes, expected %u",
                 data_len, config_.safeOutputSize);
        handleError(ErrorCode::DataLengthError, true, detail);
        return;
    }

    // Ensure paramBuf_ is large enough.  The total payload size is
    // 6 + appParamLen, but we don't know appParamLen until we receive
    // octets 4-5.  We use a dynamic buffer that grows as needed.
    const uint8_t rx_chunk = std::min(static_cast<uint16_t>(config_.safeOutputSize),
                                       static_cast<uint16_t>(CRC::MAX_PARSE_DATA_SIZE));

    // Determine the effective total payload length if we already know it.
    // Once we have the 6-byte header, we can compute total_len.
    size_t known_total = 0;
    if (paramBuf_.size() >= 6) {
        uint16_t app_param_len = static_cast<uint16_t>(paramBuf_[4]) |
                                 (static_cast<uint16_t>(paramBuf_[5]) << 8);
        known_total = static_cast<size_t>(6) + app_param_len;
    }

    // Accumulate received bytes into paramBuf_ at paramRxIdx_.
    // Stop accumulating once we have all bytes (known_total > 0 and
    // paramRxIdx_ >= known_total) to avoid overwriting with padding zeros.
    bool can_accumulate = (known_total == 0) ||
                          (paramRxIdx_ < known_total);
    if (can_accumulate && paramRxIdx_ < PARAM_BUF_SIZE) {
        const size_t rx_off = std::min(static_cast<size_t>(paramRxIdx_),
                                        static_cast<size_t>(PARAM_BUF_SIZE));
        size_t valid = std::min(static_cast<size_t>(PARAM_BUF_SIZE - rx_off),
                                 static_cast<size_t>(rx_chunk));
        // If we know the total, don't accumulate beyond it.
        if (known_total > 0 && rx_off + valid > known_total) {
            valid = known_total - rx_off;
        }
        // Ensure buffer is large enough.
        if (paramBuf_.size() < rx_off + valid) {
            paramBuf_.resize(rx_off + valid, 0);
        }
        for (size_t i = 0; i < valid && i < data_len; ++i) {
            paramBuf_[rx_off + i] = frame_data[i];
        }
        size_t advance = valid;
        if (known_total == 0) {
            // Don't know total yet — advance by rx_chunk.
            advance = rx_chunk;
        }
        paramRxIdx_ = std::min(static_cast<size_t>(paramRxIdx_) + advance,
                                static_cast<size_t>(PARAM_BUF_SIZE));
    }

    // Set pending TX advance flag (applied in buildParameterResponse
    // after the echo is built).
    paramTxAdvancePending_ = true;

    // Once we have received the 6-byte header (octets 0-5), we can
    // validate the comm param length and extract the app param length
    // to know the total payload size.
    if (paramRxIdx_ >= 6 && paramBuf_.size() >= 6) {
        uint16_t comm_param_len = static_cast<uint16_t>(paramBuf_[0]) |
                                  (static_cast<uint16_t>(paramBuf_[1]) << 8);
        // ETG.5100 §8.2.2.5: comm param length is always 2.
        if (comm_param_len != 2) {
            FSoEErrorDetail detail;
            snprintf(detail.message, sizeof(detail.message),
                     "Slave comm param length mismatch: expected 2 got %u",
                     comm_param_len);
            handleError(ErrorCode::ParameterError, true, detail);
            return;
        }

        // Extract watchdog (octets 2-3) and validate range.
        uint16_t watchdog = static_cast<uint16_t>(paramBuf_[2]) |
                            (static_cast<uint16_t>(paramBuf_[3]) << 8);
        if (watchdog < Limits::WatchdogTimeoutMin ||
            watchdog > Limits::WatchdogTimeoutMax) {
            FSoEErrorDetail detail;
            snprintf(detail.message, sizeof(detail.message),
                     "Slave watchdog %u out of range [%u, %u]",
                     watchdog, Limits::WatchdogTimeoutMin,
                     Limits::WatchdogTimeoutMax);
            handleError(ErrorCode::ParameterError, true, detail);
            return;
        }
        // Update the slave's watchdog from the master's configured value.
        config_.watchdogTimeoutMs = watchdog;

        // Extract app param length (octets 4-5).
        uint16_t app_param_len = static_cast<uint16_t>(paramBuf_[4]) |
                                 (static_cast<uint16_t>(paramBuf_[5]) << 8);

        // Early validation: if expected app parameters are configured,
        // check the app param length matches immediately.
        if (app_param_len != config_.expectedAppParameters.size()) {
            FSoEErrorDetail detail;
            snprintf(detail.message, sizeof(detail.message),
                     "Slave app param length mismatch: expected %zu got %u",
                     config_.expectedAppParameters.size(), app_param_len);
            handleError(ErrorCode::ParameterError, true, detail);
            return;
        }

        // Compute total expected payload size.
        // Limit to PARAM_BUF_SIZE to prevent a malicious master from
        // triggering a huge allocation via a large app_param_len.
        size_t total_len = static_cast<size_t>(6) + app_param_len;
        if (total_len > PARAM_BUF_SIZE) {
            FSoEErrorDetail detail;
            snprintf(detail.message, sizeof(detail.message),
                     "Slave app param length too large: %u (max %u)",
                     app_param_len, static_cast<uint16_t>(PARAM_BUF_SIZE - 6));
            handleError(ErrorCode::ParameterError, true, detail);
            return;
        }

        // Ensure paramBuf_ is sized to the full payload.
        if (paramBuf_.size() < total_len) {
            paramBuf_.resize(total_len, 0);
        }

        // Once all bytes are received, validate the app parameters.
        if (paramRxIdx_ >= total_len) {
            // Validate app parameters against expected values.
            if (app_param_len != config_.expectedAppParameters.size()) {
                FSoEErrorDetail detail;
                snprintf(detail.message, sizeof(detail.message),
                         "Slave app param length mismatch: expected %zu got %u",
                         config_.expectedAppParameters.size(), app_param_len);
                handleError(ErrorCode::ParameterError, true, detail);
                return;
            }
            for (size_t i = 0; i < app_param_len; ++i) {
                if (paramBuf_[6 + i] != config_.expectedAppParameters[i]) {
                    FSoEErrorDetail detail;
                    snprintf(detail.message, sizeof(detail.message),
                             "Slave app param mismatch at byte %zu: "
                             "expected 0x%02X got 0x%02X",
                             i, config_.expectedAppParameters[i],
                             paramBuf_[6 + i]);
                    handleError(ErrorCode::ParameterError, true, detail);
                    return;
                }
            }
            logDiagnostic(ErrorCode::NoError, "Parameters accepted");
        }
    }

    // Transition to Parameter state to send Parameter response.
    // Will transition to Data when the master sends ProcessData.
    transitionTo(ConnectionState::Parameter);
}

void FSoESlave::processData(const uint8_t* data, size_t len) {
    // Parse frame to extract safe output data
    uint8_t cmd = 0;
    uint8_t frame_data[CRC::MAX_PARSE_DATA_SIZE] = {0};
    size_t data_len = 0;
    uint16_t conn_id = 0;

    if (!CRC::extractFSoEFrame(data, len, cmd, frame_data, data_len, conn_id)) {
        FSoEErrorDetail detail;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave failed to extract Data frame from master");
        handleError(ErrorCode::CRCError, true, detail);
        return;
    }

    // Handle fail-safe command within Data state.
    // ETG.5100 S (D) V1.2.0, §8.2.2.6: The choice between ProcessData and
    // FailSafeData is INDEPENDENT in each direction.  When the master sends
    // FailSafeData in the Data state, the slave accepts the master's fail-safe
    // outputs (all zeros per spec) but does NOT automatically enter fail-safe
    // itself.  The slave independently decides whether its own SafeInputs
    // are valid.
    // See: https://techoverflow.net/2026/08/12/fsoe-data-pdu-master-and-slave-structure/
    if (cmd == Command::FailSafeData) {
        // In non-Data states (Session/Connection/Parameter), the master
        // sending FailSafeData may be transitioning from Parameter to Data
        // (the ESC211 master sends FailSafeData for a few cycles between
        // the last Parameter frame and the first ProcessData frame).
        // If we're in Parameter state, transition to Data and accept the
        // fail-safe outputs without triggering an error.
        if (state_ == ConnectionState::Parameter) {
            transitionTo(ConnectionState::Data);
            // Fall through to the Data-state FailSafeData handling below.
        } else if (state_ != ConnectionState::Data) {
            // In Session/Connection states, FailSafeData is an abort.
            // Log the unexpected transition for debugging.
            logDiagnostic(ErrorCode::ApplicationError,
                          "FailSafeData received in non-Data state — aborting to fail-safe");
            triggerFailSafe(lastError_ != ErrorCode::NoError ? lastError_
                                                             : ErrorCode::ApplicationError);
            return;
        }

        // In Data state: master is sending fail-safe data (all SafeData = 0
        // per spec).  Copy the master's fail-safe outputs (zeros) to
        // safeOutputs_.  The slave stays in its current mode — it does NOT
        // auto-enter fail-safe.  The slave will send ProcessData if its
        // SafeInputs are valid, or FailSafeData if they are not.
        if (data_len >= config_.safeOutputSize) {
            std::copy(frame_data, frame_data + config_.safeOutputSize,
                      safeOutputs_.begin());
        }
        // Master's data is not valid (fail-safe), but the slave's data
        // may still be valid — don't clear dataValid_.
        if (dataValidCallback_) {
            dataValidCallback_(safeOutputs_.data(), config_.safeOutputSize);
        }
        return;
    }

    // Normal ProcessData command
    if (cmd != Command::ProcessData) {
        return;
    }

    // Reject ProcessData while in fail-safe — fail-safe is only cleared by
    // Reset command. Accepting master data would overwrite fail-safe outputs.
    // Silently ignore to preserve the existing error code in the fail-safe
    // response — the master will see the slave's FailSafeData response and
    // enter fail-safe with the correct error code.
    if (failSafeActive_) {
        return;
    }

    // Validate data length — reject short ProcessData frames
    if (data_len < config_.safeOutputSize) {
        FSoEErrorDetail detail;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave ProcessData frame too short: got %zu bytes, expected %u",
                 data_len, config_.safeOutputSize);
        handleError(ErrorCode::DataLengthError, false, detail);
        statistics_.onDataLengthError();
        return;
    }

    // Extract safe output data
    std::copy(frame_data, frame_data + config_.safeOutputSize,
              safeOutputs_.begin());

    dataValid_ = true;

    if (dataValidCallback_) {
        dataValidCallback_(safeOutputs_.data(), config_.safeOutputSize);
    }
}

// ============================================================================
// Frame Building
// ============================================================================

size_t FSoESlave::buildResetResponse(uint8_t* data, size_t maxLen) {
    // ETG.5100 S (D) V1.2.0, §8.2.2.2:
    // Reset response: full PDO-size frame with all-zero safety data.
    // SafeData[0] = 0 (no error code — acknowledgement).
    // Conn_Id is unused and set to 0 (the connection has not been
    // established yet — there is no Connection ID to check).
    // See: https://techoverflow.net/2026/08/12/fsoe-session-pdu-master-and-slave-structure/
    //
    // CRC model (matching FSoEMasterConnection's RX validation):
    //   - start_crc = 0 (master's RX chain starts at 0 for Reset)
    //   - seq = initialSeqNo (the slave uses its OWN initial seq, which
    //     is the SAME value as the master's initial_seq_no — master and
    //     slave have independent counters that both start at the
    //     configured initial value)
    //
    // This is the self-inheriting RX model: the master validates the
    // slave's Reset response with start_crc=0 (not the master's TX CRC0).
    uint8_t payload[CRC::MAX_PARSE_DATA_SIZE] = {0};
    // The slave reports its OWN reset reason (None = 0), not the master's.
    // Mirroring the master's reason byte would make the frame byte-identical
    // to the master's TX — the resulting identical CRC looks like a loopback
    // echo rather than a freshly computed response.
    size_t needed = CRC::fsoeFrameSize(config_.safeInputSize);
    if (maxLen < needed) return 0;
    uint16_t seq_used = 0;
    size_t result = CRC::buildFSoEFrameWithCollisionAvoidance(
        data, Command::Reset, payload, config_.safeInputSize,
        0,  // Conn_Id = 0 in Reset state (ETG.5100 §8.2.2.2)
        0,  // start_crc = 0 (master RX chain starts at 0 for Reset)
        config_.initialSeqNo,
        &last_tx_crc0_,  // capture CRC0 for same-direction collision tracking
        &seq_used,
        &last_tx_crc0_);
    tx_seq_no_ = seq_used;
    last_tx_seq_no_ = seq_used;
    return result;
}

size_t FSoESlave::buildSessionResponse(uint8_t* data, size_t maxLen) {
    // ETG.5100 S (D) V1.2.0, §8.2.2.3, Table 14:
    // Session response carries the slave's OWN random Session ID in
    // SafeData[0..1].  All other SafeData octets are 0.  Conn_Id is
    // unused and set to 0 (the connection has not been established yet).
    // See: https://techoverflow.net/2026/08/12/fsoe-session-pdu-master-and-slave-structure/
    uint8_t payload[CRC::MAX_PARSE_DATA_SIZE] = {0};
    if (config_.safeInputSize >= 2) {
        // Safety data length >= 2: both Session ID octets fit in one PDU.
        payload[0] = sessionId_ & 0xFF;
        payload[1] = (sessionId_ >> 8) & 0xFF;
    } else {
        // Safety data length == 1: transfer Session ID in two successive
        // PDUs (low byte first, then high byte).  ETG.5100 §8.2.2.3.
        // Advance the index BEFORE building if the pending flag is set,
        // so the second Session response uses the high byte.
        if (sessionOctetAdvancePending_) {
            sessionOctetIdx_ = (sessionOctetIdx_ + 1) & 1;
            sessionOctetAdvancePending_ = false;
        }
        payload[0] = (sessionOctetIdx_ == 0)
            ? (sessionId_ & 0xFF)
            : ((sessionId_ >> 8) & 0xFF);
    }
    size_t needed = CRC::fsoeFrameSize(config_.safeInputSize);
    if (maxLen < needed) return 0;
    uint16_t seq_used = 0;
    // Cross-direction CRC inheritance: the slave's Session response chains
    // from the master's last TX CRC0 (last_rx_crc0_ — the CRC0 of the
    // master's Session frame).  Verified against ESC211 wire captures:
    // the master validates the slave's Session response with
    // start_crc = master's Session TX CRC0, seq = 1, and then builds its
    // Connection frame chained from the resulting slave CRC0.
    size_t result = CRC::buildFSoEFrameWithCollisionAvoidance(
        data, Command::Session, payload, config_.safeInputSize,
        0,  // Conn_Id = 0 in Session state (ETG.5100 §8.2.2.3)
        last_rx_crc0_, last_rx_seq_no_, &last_tx_crc0_, &seq_used,
        &last_tx_crc0_);
    tx_seq_no_ = seq_used;
    last_tx_seq_no_ = seq_used;

    // NOTE: sessionOctetIdx_ is advanced via a deferred flag set in
    // processSessionReset() (when the slave receives a Session command
    // while already in Session state).  The advance is applied at the
    // BEGINNING of buildSessionResponse so the second Session response
    // uses the high byte.

    return result;
}

size_t FSoESlave::buildConnectionResponse(uint8_t* data, size_t maxLen) {
    // ETG.5100 S (D) V1.2.0, §8.2.2.4, Table 17:
    // The slave echoes back the Connection ID and FSoE Slave Address.
    // When safety data < 4 octets, the echo is sent in safeInputSize-sized
    // chunks over multiple cycles, matching the received data.
    // See: https://techoverflow.net/2026/08/12/fsoe-connection-pdu-master-and-slave-structure/
    uint8_t payload[CRC::MAX_PARSE_DATA_SIZE] = {0};
    const uint8_t chunk = std::min(static_cast<uint8_t>(4), config_.safeInputSize);
    // When safeInputSize >= 4, the slave echoes from offset 0 each cycle
    // (all received bytes).  When < 4, it echoes from connectionTxIdx_.
    const uint8_t tx_off = (config_.safeInputSize >= 4)
        ? 0
        : std::min(connectionTxIdx_, static_cast<uint8_t>(4));
    // Valid bytes: can only echo bytes that have been received.
    const uint8_t rx_avail = (connectionRxIdx_ > tx_off)
        ? static_cast<uint8_t>(connectionRxIdx_ - tx_off) : 0;
    const uint8_t valid = std::min(static_cast<uint8_t>(4 - tx_off),
                                    std::min(chunk, rx_avail));
    for (uint8_t i = 0; i < valid; ++i) {
        payload[i] = connectionBuf_[tx_off + i];
    }
    // Remaining payload bytes are 0 (padding).
    size_t needed = CRC::fsoeFrameSize(config_.safeInputSize);
    if (maxLen < needed) return 0;
    uint16_t seq_used = 0;
    size_t result = CRC::buildFSoEFrameWithCollisionAvoidance(
        data, Command::Connection, payload, config_.safeInputSize,
        currentConnectionId_,
        last_rx_crc0_, last_rx_seq_no_, &last_tx_crc0_, &seq_used,
        &last_tx_crc0_);
    tx_seq_no_ = seq_used;
    last_tx_seq_no_ = seq_used;

    // Apply deferred TX advance (set in processConnection).
    // TX advance is limited by RX progress: can't echo more bytes than
    // have been received.
    if (connectionTxAdvancePending_) {
        uint8_t max_advance = (connectionTxIdx_ < connectionRxIdx_)
            ? static_cast<uint8_t>(connectionRxIdx_ - connectionTxIdx_) : 0;
        uint8_t advance = std::min(chunk, max_advance);
        connectionTxIdx_ = std::min(
            static_cast<uint8_t>(connectionTxIdx_ + advance),
            static_cast<uint8_t>(4));
        connectionTxAdvancePending_ = false;
    }

    return result;
}

size_t FSoESlave::buildParameterResponse(uint8_t* data, size_t maxLen) {
    // ETG.5100 S (D) V1.2.0, §8.2.2.5, Tables 20/22:
    // The slave echoes back the same safety data it received.
    // Multi-cycle: echo is sent in safeInputSize-sized chunks.
    // See: https://techoverflow.net/2026/08/12/fsoe-parameter-pdu-master-and-slave-structure/
    uint8_t payload[CRC::MAX_PARSE_DATA_SIZE] = {0};
    const uint8_t chunk = std::min(static_cast<uint16_t>(config_.safeInputSize),
                                    static_cast<uint16_t>(CRC::MAX_PARSE_DATA_SIZE));
    // TX offset: clamped at paramBuf_.size().  Can only echo bytes
    // that have been received (paramTxIdx_ < paramRxIdx_).
    const size_t tx_off = std::min(static_cast<size_t>(paramTxIdx_),
                                    paramBuf_.size());
    const size_t rx_avail = (paramRxIdx_ > paramTxIdx_)
        ? static_cast<size_t>(paramRxIdx_ - paramTxIdx_) : 0;
    const size_t valid = std::min(static_cast<size_t>(chunk),
                                   std::min(paramBuf_.size() - std::min(tx_off, paramBuf_.size()),
                                            rx_avail));
    for (size_t i = 0; i < valid; ++i) {
        payload[i] = paramBuf_[tx_off + i];
    }
    // Remaining payload bytes are 0 (padding).
    size_t needed = CRC::fsoeFrameSize(config_.safeInputSize);
    if (maxLen < needed) return 0;
    uint16_t seq_used = 0;
    size_t result = CRC::buildFSoEFrameWithCollisionAvoidance(
        data, Command::Parameter, payload, config_.safeInputSize,
        currentConnectionId_,
        last_rx_crc0_, last_rx_seq_no_, &last_tx_crc0_, &seq_used,
        &last_tx_crc0_);
    tx_seq_no_ = seq_used;
    last_tx_seq_no_ = seq_used;

    // Apply deferred TX advance (set in processParameter).
    // TX advance is limited by RX progress: can't echo more bytes than
    // have been received.
    if (paramTxAdvancePending_) {
        size_t max_advance = (paramTxIdx_ < paramRxIdx_)
            ? static_cast<size_t>(paramRxIdx_ - paramTxIdx_) : 0;
        size_t advance = std::min(static_cast<size_t>(chunk), max_advance);
        paramTxIdx_ = std::min(static_cast<size_t>(paramTxIdx_) + advance,
                                static_cast<size_t>(PARAM_BUF_SIZE));
        paramTxAdvancePending_ = false;
    }

    return result;
}

size_t FSoESlave::buildDataResponse(uint8_t* data, size_t maxLen) {
    size_t needed = CRC::fsoeFrameSize(config_.safeInputSize);
    if (maxLen < needed) return 0;
    uint16_t seq_used = 0;
    size_t result = CRC::buildFSoEFrameWithCollisionAvoidance(
        data, Command::ProcessData,
        safeInputs_.data(), config_.safeInputSize,
        currentConnectionId_,
        last_rx_crc0_, last_rx_seq_no_, &last_tx_crc0_, &seq_used,
        &last_tx_crc0_);
    tx_seq_no_ = seq_used;
    last_tx_seq_no_ = seq_used;
    return result;
}

size_t FSoESlave::buildFailSafeResponse(uint8_t* data, size_t maxLen) {
    // ETG.5100 S (D) V1.2.0, §8.2.2.6, Table 26:
    // FailSafeData Slave PDU: all SafeData octets are set to 0.
    // The PDU has the SAME structure and size as the ProcessData PDU
    // (no error code field).  The fail-safe data carries no useful
    // payload; it signals that the sender has switched its outputs to
    // the safe state.  Conn_Id and CRC fields behave exactly as in the
    // ProcessData PDU.
    // See: https://techoverflow.net/2026/08/12/fsoe-data-pdu-master-and-slave-structure/
    static const uint8_t zero_payload[MAX_SAFE_DATA_SIZE] = {0};
    size_t needed = CRC::fsoeFrameSize(config_.safeInputSize);
    if (maxLen < needed) return 0;
    uint16_t seq_used = 0;
    size_t result = CRC::buildFSoEFrameWithCollisionAvoidance(
        data, Command::FailSafeData,
        zero_payload, config_.safeInputSize, currentConnectionId_,
        last_rx_crc0_, last_rx_seq_no_, &last_tx_crc0_, &seq_used,
        &last_tx_crc0_);
    tx_seq_no_ = seq_used;
    last_tx_seq_no_ = seq_used;
    return result;
}

// ============================================================================
// Error and Watchdog Handling
// ============================================================================

void FSoESlave::handleWatchdog(uint64_t currentTimeMs) {
    // Watchdog active in all communication states (not Reset/Error)
    if (state_ == ConnectionState::Reset || state_ == ConnectionState::Error) {
        return;
    }

    // Don't re-fire watchdog once already in fail-safe
    if (failSafeActive_) {
        return;
    }

    uint64_t elapsed = currentTimeMs - lastValidFrameMs_;

    // Track longest gap
    statistics_.updateGap(elapsed);

    // Check watchdog timeout
    if (elapsed > config_.watchdogTimeoutMs) {
        FSoEErrorDetail detail;
        snprintf(detail.message, sizeof(detail.message),
                 "Slave watchdog timeout after %llu ms (limit %u ms)",
                 static_cast<unsigned long long>(elapsed),
                 config_.watchdogTimeoutMs);
        handleError(ErrorCode::WatchdogError, config_.treatTimeoutAsCritical, detail);
        statistics_.onWatchdogTimeout();
    }
}

void FSoESlave::handleTimeout(uint64_t currentTimeMs) {
    uint64_t elapsed = currentTimeMs - stateEntryTimeMs_;
    
    switch (state_.load()) {
        case ConnectionState::Session:
            if (elapsed > config_.sessionTimeoutMs) {
                FSoEErrorDetail detail;
                snprintf(detail.message, sizeof(detail.message),
                         "Slave session timeout after %llu ms (limit %u ms)",
                         static_cast<unsigned long long>(elapsed),
                         config_.sessionTimeoutMs);
                handleError(ErrorCode::SessionError, false, detail);
            }
            break;

        case ConnectionState::Connection:
        case ConnectionState::Parameter:
            if (elapsed > config_.connectionTimeoutMs) {
                FSoEErrorDetail detail;
                snprintf(detail.message, sizeof(detail.message),
                         "Slave phase timeout in state %u after %llu ms (limit %u ms)",
                         state_.load(),
                         static_cast<unsigned long long>(elapsed),
                         config_.connectionTimeoutMs);
                handleError(ErrorCode::TimeoutError, false, detail);
            }
            break;
            
        case ConnectionState::Data:
            // Check recovery delay for fail-safe sub-mode
            if (failSafeActive_ && config_.autoRecoveryEnabled) {
                uint64_t failSafeElapsed = currentTimeMs - failSafeEnteredMs_;
                if (failSafeElapsed > config_.recoveryDelayMs) {
                    attemptRecovery();
                }
            }
            break;
            
        default:
            break;
    }
}

void FSoESlave::handleError(uint16_t errorCode, bool isCritical,
                             const FSoEErrorDetail& detail) {
    lastError_ = errorCode;

    char msg[64];
    snprintf(msg, sizeof(msg), "Error 0x%04X (critical=%d)", errorCode, isCritical);
    logDiagnostic(errorCode, msg);

    if (errorCallback_) {
        errorCallback_(errorCode, isCritical, detail);
    }

    if (isCritical) {
        triggerFailSafe(errorCode);
    }
}

void FSoESlave::logDiagnostic(uint16_t errorCode, const char* message) {
    // Update context for diagnostic entries
    statistics_.setCurrentTimestamp(lastUpdateTimeMs_);
    statistics_.setCurrentState(state_.load());
    statistics_.setCurrentSequence(expectedSequence_);
    statistics_.setCurrentConnectionId(currentConnectionId_);
    statistics_.logDiagnostic(errorCode, message);
}

// ============================================================================
// Error Injection Helpers
// ============================================================================

bool FSoESlave::shouldInjectCRCError() {
    if (!errorInjection_.injectCRCError) {
        return false;
    }
    
    if (errorInjection_.crcErrorRate == 0) {
        return true;  // Every packet
    }
    
    errorInjection_.crcErrorCounter++;
    if (errorInjection_.crcErrorCounter >= errorInjection_.crcErrorRate) {
        errorInjection_.crcErrorCounter = 0;
        return true;
    }
    
    return false;
}

bool FSoESlave::shouldDropFrame() {
    if (!errorInjection_.dropFrames) {
        return false;
    }
    
    if (errorInjection_.dropRate == 0) {
        return true;  // Drop all
    }
    
    errorInjection_.dropCounter++;
    if (errorInjection_.dropCounter >= errorInjection_.dropRate) {
        errorInjection_.dropCounter = 0;
        return true;
    }
    
    return false;
}

void FSoESlave::applyDataCorruption(uint8_t* data, size_t len) {
    if (errorInjection_.corruptByteIndex < len) {
        data[errorInjection_.corruptByteIndex] ^= errorInjection_.corruptBitMask;
    }
}

} // namespace FSoE
