/**
 * @file EtherCATResetNetwork.cpp
 * @brief Network-wide reset functions, broadcast operations, and reset policy
 * 
 * Split from EtherCATReset.cpp for maintainability.
 *
 * Network-wide functions are implemented here on top of SlaveGroup
 * (single-packet AL_CONTROL broadcast) and per-slave SlaveResetController.
 */

#include "Reset.hpp"
#include "tether/platform/EspCompat.hpp"
#include "tether/ethercat/CoEManager.hpp"
#include "tether/ethercat/EtherCATSlaveState.hpp"
#include "tether/ethercat/Master.hpp"
#include "tether/ethercat/SlaveGroup.hpp"

#include <map>

namespace EtherCAT {

static const char* TAG = "ECAT_RESET_NET";

// ============================================================================
// Broadcast/Network-Wide Functions
// ============================================================================

std::vector<ResetResult> resetAllSlaves(Master& master, ResetLevel level,
                                        uint32_t timeout_ms) {
    std::vector<ResetResult> results;
    const uint16_t count = master.getDiscoveredSlaveCount();
    results.reserve(count);
    for (uint16_t i = 0; i < count; ++i) {
        SlaveResetController controller(master.sdoManager(i), i);
        results.push_back(controller.resetToLevel(level, timeout_ms));
    }
    return results;
}

uint16_t broadcastErrorAcknowledge(Master& master) {
    // AL_CONTROL carries the acknowledge bit together with the requested
    // state, so slaves are grouped by their current AL state and each
    // group gets one addressed/broadcast write.
    auto group = SlaveGroup::all(master);
    const auto states = group.readStates();

    std::map<uint8_t, uint16_t> byState;
    for (const auto& s : states) {
        if (s.responded) ++byState[s.al_status & 0x0F];
    }

    uint16_t acknowledged = 0;
    for (const auto& entry : byState) {
        acknowledged += group.requestState(
            static_cast<SlaveState>(entry.first), /*ack_error=*/true);
    }
    TETHER_LOGI(TAG, "broadcastErrorAcknowledge: {} slave(s) acknowledged",
                acknowledged);
    return acknowledged;
}

uint16_t broadcastStateTransition(Master& master, ALState target_state) {
    // Single BWR datagram to AL_CONTROL for the whole bus; errors are
    // acknowledged as part of the transition request.
    const auto target = static_cast<SlaveState>(
        static_cast<uint8_t>(target_state) & 0x0F);
    return SlaveGroup::all(master).requestState(target, /*ack_error=*/true);
}

bool networkEmergencyStop(Master& master) {
    // AL-level emergency stop: drop every slave to INIT.
    auto group = SlaveGroup::all(master);
    if (group.requestState(SlaveState::INIT, /*ack_error=*/true) == 0) {
        return false;
    }
    return group.waitForState(SlaveState::INIT, 2000);
}

bool reinitializeNetwork(Master& master, bool to_op) {
    auto group = SlaveGroup::all(master);

    if (group.requestState(SlaveState::PRE_OP, /*ack_error=*/true) == 0 ||
        !group.waitForState(SlaveState::PRE_OP, 5000)) {
        return false;
    }
    if (!group.waitForMailboxReady(5000)) {
        TETHER_LOGW(TAG, "reinitializeNetwork: mailbox not ready on all slaves");
    }
    if (group.requestState(SlaveState::SAFE_OP) == 0 ||
        !group.waitForState(SlaveState::SAFE_OP, 5000)) {
        return false;
    }
    if (!to_op) return true;

    if (group.requestState(SlaveState::OP, /*ack_error=*/true) == 0 ||
        !group.waitForState(SlaveState::OP, 5000)) {
        return false;
    }
    return true;
}

// ============================================================================
// Reset Policy Application
// ============================================================================

ResetResult applyResetPolicy(SlaveResetController& controller, const ResetPolicy& policy) {
    ResetResult result;
    uint8_t attempt = 0;
    ResetLevel current_level = policy.starting_level;
    
    while (attempt < policy.max_auto_attempts) {
        attempt++;
        TETHER_LOGI(TAG, "Reset attempt {}/{} at level {}",
                 attempt, policy.max_auto_attempts, getResetLevelName(current_level));
        
        result = controller.resetToLevel(current_level);
        
        if (result.success) {
            if (policy.auto_reenable_drive) {
                controller.enableDrive();
            }
            return result;
        }
        
        if (policy.should_continue && !policy.should_continue(result, attempt)) {
            break;
        }
        
        if (policy.escalate_on_failure && 
            static_cast<int>(current_level) < static_cast<int>(policy.max_level)) {
            current_level = static_cast<ResetLevel>(static_cast<int>(current_level) + 1);
            TETHER_LOGI(TAG, "Escalating to level {}", getResetLevelName(current_level));
        }
        
        Tether::Platform::Clock::instance().delayMilliseconds(policy.retry_delay_ms);
    }
    
    result.success = false;
    result.error_message = "Reset policy exhausted all attempts";
    return result;
}

} // namespace EtherCAT
