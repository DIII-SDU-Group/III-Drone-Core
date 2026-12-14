/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

ReasonNote TerminalReasonNote(const TerminalOutcome & outcome) {
    const std::string & name = outcome.action_name;
    if (outcome.success) {
        return {};
    }
    const std::string & terminal = outcome.terminal_reason;
    if (terminal == "CONSUMER_RELEASED") {
        return {ReasonCode::CONSUMER_RELEASED,
            "consumer released (" + (outcome.consumer_kind.empty() ? std::string("unknown") : outcome.consumer_kind) + ")"};
    }
    if (outcome.canceling) {
        return {ReasonCode::CANCELLED, name + " was cancelled by its client"};
    }
    if (terminal == "TRANSIT_FOLLOWING_ERROR") {
        return {ReasonCode::TRANSIT_FOLLOWING_ERROR,
            outcome.following_error.empty() ? name + " stopped following its reference" : outcome.following_error};
    }
    if (terminal == "REFERENCE_LOSS_ABORT") {
        if (!outcome.reference_fault.code.empty()) {
            return {outcome.reference_fault.code,
                "the consumer stopped applying the reference (" +
                (outcome.reference_fault.reason.empty() ? outcome.reference_fault.code : outcome.reference_fault.reason) +
                ") and the maneuver could not be rebased"};
        }
        return {ReasonCode::REFERENCE_LOSS,
            "the consumer lost the reference and the maneuver could not be rebased"};
    }
    if (!outcome.noted_failure.code.empty()) {
        return outcome.noted_failure;
    }
    if (terminal == "MANEUVER_HAS_FAILED" && outcome.operator_native_control) {
        return {ReasonCode::NOT_IN_CONTROL, "the operator selected a PX4-native mode"};
    }
    if (terminal == "CONTROLLED_ACTION_CANCEL_PROOF_FAILED" ||
        terminal == "TERMINAL_COMMITTED_STOP_UNRECOVERABLE") {
        return {ReasonCode::MANEUVER_FAILED, name + " could not complete its controlled stop (" + terminal + ")"};
    }
    return {ReasonCode::MANEUVER_FAILED, name + " failed (" + (terminal.empty() ? std::string("UNKNOWN") : terminal) + ")"};
}

} // namespace maneuver
} // namespace control
} // namespace iii_drone
