#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <iii_drone_interfaces/msg/maneuver_reason_code.hpp>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    /**
     * @brief The stable reason codes of maneuver refusals and failures. The
     * one definition is iii_drone_interfaces/msg/ManeuverReasonCode.msg;
     * clients decide on the code, never on the message's wording.
     */
    using ReasonCode = iii_drone_interfaces::msg::ManeuverReasonCode;

    /** Every code of ManeuverReasonCode version ReasonCode::VERSION (NONE excluded). */
    inline const std::vector<std::string> & KnownReasonCodes() {
        static const std::vector<std::string> codes = {
            ReasonCode::GOAL_REFUSED, ReasonCode::INVALID_PARAMETERS, ReasonCode::VEHICLE_NOT_READY,
            ReasonCode::NOT_IN_CONTROL, ReasonCode::GRIPPER_NOT_READY, ReasonCode::TARGET_INVALID,
            ReasonCode::TARGET_TOO_CLOSE_TO_CONDUCTOR, ReasonCode::NO_POWERLINE_OVERVIEW,
            ReasonCode::STRAIGHT_PATH_CONDUCTOR_GUARD, ReasonCode::BELOW_MINIMUM_ALTITUDE,
            ReasonCode::SERVER_UNAVAILABLE, ReasonCode::MANEUVER_BUSY, ReasonCode::PLANNING_TIME_LIMIT,
            ReasonCode::PLANNER_NO_PATH, ReasonCode::PLANNER_FAILED, ReasonCode::TRANSIT_FOLLOWING_ERROR,
            ReasonCode::TERMINAL_CLEARANCE_EXHAUSTED, ReasonCode::TERMINAL_TRACKING_FAILED,
            ReasonCode::OBJECT_TRACKING_FAILED, ReasonCode::CONTINUITY_REJECT, ReasonCode::REFERENCE_LOSS,
            ReasonCode::CONSUMER_RELEASED, ReasonCode::CANCELLED, ReasonCode::MANEUVER_REMOVED,
            ReasonCode::REFERENCE_OWNERSHIP_LOST, ReasonCode::MANEUVER_FAILED,
        };
        return codes;
    }

    /** A refusal's or failure's stable code and its operator-readable message. */
    struct ReasonNote {
        std::string code;
        std::string reason;

        bool empty() const {
            return code.empty() && reason.empty();
        }
    };

    /**
     * @brief A failure that carries its stable code through an exception
     * (the cable-aware planner -> the trajectory generator's response).
     */
    class CodedFailure : public std::runtime_error {
    public:
        CodedFailure(std::string code, const std::string & what)
        : std::runtime_error(what), code_(std::move(code)) {}

        const std::string & code() const {
            return code_;
        }

    private:
        std::string code_;
    };

    /**
     * @brief The refusal of the maneuver goal being admitted on this thread.
     * Goal admission (ManeuverServer::handleGoal -> scheduler ->
     * CanExecuteManeuver -> parameter validation) runs on one thread, so the
     * checks note why they refuse and handleGoal publishes it.
     */
    inline ReasonNote & goalRejectionReasonSlot() {
        thread_local ReasonNote note;
        return note;
    }

    /**
     * @brief Notes why the goal is refused, with its stable code; the first
     * refusal noted is kept. `format` is a printf format for `args`.
     */
    template <typename... Args>
    inline void NoteGoalRejectionReason(const std::string & code, const char * format, Args... args) {
        ReasonNote & slot = goalRejectionReasonSlot();
        if (!slot.empty()) {
            return;
        }
        slot.code = code;
        if constexpr (sizeof...(Args) == 0) {
            slot.reason = format;
        } else {
            char buffer[512];
            std::snprintf(buffer, sizeof(buffer), format, args...);
            slot.reason = buffer;
        }
    }

    /** Returns the noted refusal (code and message) and clears it. */
    inline ReasonNote TakeGoalRejection() {
        ReasonNote note;
        std::swap(note, goalRejectionReasonSlot());
        return note;
    }

    /** Returns the noted refusal's message and clears it. */
    inline std::string TakeGoalRejectionReason() {
        return TakeGoalRejection().reason;
    }

    /**
     * @brief What a maneuver execution ended with, as ManeuverServer's worker
     * sees it at its end. Pure input for TerminalReasonNote().
     */
    struct TerminalOutcome {
        // The worker's terminal reason (MANEUVER_HAS_SUCCEEDED, MANEUVER_HAS_FAILED,
        // TRANSIT_FOLLOWING_ERROR, REFERENCE_LOSS_ABORT, CONSUMER_RELEASED,
        // ACTION_CANCEL_REQUEST, ...).
        std::string terminal_reason;
        bool success = false;
        bool canceling = false;
        // The first failure the server noted during the execution (empty: none).
        ReasonNote noted_failure;
        // The consumer's fault that ended a reference-loss abort (empty: none).
        ReasonNote reference_fault;
        // The transit following-error guard's description (empty: none).
        std::string following_error;
        // The operator selected a PX4-native mode (not a failsafe).
        bool operator_native_control = false;
        // The released consumer's kind (Mission Exit, New run, ...).
        std::string consumer_kind;
        std::string action_name;
    };

    /** The stable code and message an execution's result carries (empty on success). */
    ReasonNote TerminalReasonNote(const TerminalOutcome & outcome);

} // namespace maneuver
} // namespace control
} // namespace iii_drone
