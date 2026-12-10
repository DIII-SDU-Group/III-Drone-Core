#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <cstdarg>
#include <cstdio>
#include <string>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    /**
     * @brief The operator-readable reason the maneuver goal being admitted on
     * this thread is refused. Goal admission (ManeuverServer::handleGoal ->
     * scheduler -> CanExecuteManeuver -> parameter validation) runs on one
     * thread, so the checks note why they refuse and handleGoal publishes it.
     */
    inline std::string & goalRejectionReasonSlot() {
        thread_local std::string reason;
        return reason;
    }

    /** Notes why the goal is refused; the first reason noted is kept. */
    inline void NoteGoalRejectionReason(const char * format, ...) {
        std::string & slot = goalRejectionReasonSlot();
        if (!slot.empty()) {
            return;
        }
        char buffer[512];
        va_list arguments;
        va_start(arguments, format);
        std::vsnprintf(buffer, sizeof(buffer), format, arguments);
        va_end(arguments);
        slot = buffer;
    }

    /** Returns the noted reason and clears it. */
    inline std::string TakeGoalRejectionReason() {
        std::string reason;
        reason.swap(goalRejectionReasonSlot());
        return reason;
    }

} // namespace maneuver
} // namespace control
} // namespace iii_drone
