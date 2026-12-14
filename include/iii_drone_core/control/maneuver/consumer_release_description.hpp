#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <cstdint>
#include <string>

#include <iii_drone_interfaces/srv/release_consumer_control.hpp>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    /**
     * @brief How a ReleaseConsumerControl request is named in Core's log and
     * trace: the kind of release (the log prefix) and its cause.
     *
     * Only an operator mode change, a stick override or a PX4 failsafe is a
     * Mission Exit. A Custom Operation deactivation, a fresh run and the
     * mission's Land handoff are named as such (proof soak 2026-12-12: a
     * Custom Operation ended by the operator's Hold was logged as "Mission
     * Exit ... operator mode change, PX4 nav_state 0").
     */
    struct ConsumerReleaseDescription {
        const char * kind;
        const char * cause;
    };

    inline ConsumerReleaseDescription DescribeConsumerRelease(uint8_t reason) {
        using Request = iii_drone_interfaces::srv::ReleaseConsumerControl::Request;
        switch (reason) {
            case Request::REASON_OPERATOR_MODE_CHANGE:
                return {"Mission Exit", "operator mode change"};
            case Request::REASON_OPERATOR_STICK_OVERRIDE:
                return {"Mission Exit", "operator stick override"};
            case Request::REASON_FAILSAFE:
                return {"Mission Exit", "PX4 failsafe"};
            case Request::REASON_CABLE_LATCH_LOST:
                return {"Mission Exit", "cable latch lost during the landing on the cable"};
            case Request::REASON_FRESH_RUN:
                return {"New run", "a new run releases what earlier runs left"};
            case Request::REASON_MODE_DEACTIVATED:
                return {"Mode deactivated", "PX4 left the consumer's mode"};
            case Request::REASON_PX4_HANDOFF:
                return {"Handoff to PX4", "the consumer hands flight to a PX4 mode"};
            case Request::REASON_OTHER:
            default:
                return {"Consumer release", "unspecified reason"};
        }
    }

    /**
     * @brief A PX4 navigation state as "4 = Hold", "28 = external mode 6" or
     * "unknown" (ReleaseConsumerControl NAV_STATE_UNKNOWN). Numbers follow
     * px4_msgs/VehicleStatus NAVIGATION_STATE_*. No parentheses: log parsers
     * read "Mission Exit (<reason>, PX4 nav_state <label>)" up to the first ')'.
     */
    inline std::string Px4NavStateLabel(uint8_t nav_state) {
        using Request = iii_drone_interfaces::srv::ReleaseConsumerControl::Request;
        if (nav_state == Request::NAV_STATE_UNKNOWN) {
            return "unknown";
        }
        const char * name = nullptr;
        switch (nav_state) {
            case 0: name = "Manual"; break;
            case 1: name = "Altitude"; break;
            case 2: name = "Position"; break;
            case 3: name = "Mission"; break;
            case 4: name = "Hold"; break;
            case 5: name = "Return"; break;
            case 6: name = "Position slow"; break;
            case 10: name = "Acro"; break;
            case 12: name = "Descend"; break;
            case 13: name = "Termination"; break;
            case 14: name = "Offboard"; break;
            case 15: name = "Stabilized"; break;
            case 17: name = "Takeoff"; break;
            case 18: name = "Land"; break;
            case 19: name = "Follow target"; break;
            case 20: name = "Precision land"; break;
            case 21: name = "Orbit"; break;
            case 22: name = "VTOL takeoff"; break;
            default: break;
        }
        const std::string number = std::to_string(static_cast<unsigned>(nav_state));
        if (name != nullptr) {
            return number + " = " + name;
        }
        if (nav_state >= 23 && nav_state <= 30) {
            return number + " = external mode " + std::to_string(nav_state - 22);
        }
        return number;
    }

} // namespace maneuver
} // namespace control
} // namespace iii_drone
