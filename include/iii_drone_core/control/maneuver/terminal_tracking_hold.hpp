#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>
#include <iii_drone_core/control/terminal_position_tracking_controller.hpp>

namespace iii_drone::control::maneuver {

/** One Core-owned command source shared by terminal approach and its hover. */
class TerminalTrackingHold {
public:
    enum class Phase { Tracking, Stopping, Degraded, Unrecoverable };
    using Clearance = std::function<double(const iii_drone::types::point_t &)>;
    /** A runtime-editable parameter, read through the Configuration view. */
    using ParameterSource = std::function<double()>;

    TerminalTrackingHold(
        Reference nominal,
        CombinedDroneAwarenessHandler::SharedPtr awareness,
        rclcpp::Clock::SharedPtr clock,
        Clearance minimum_cable_distance,
        double required_clearance_m,
        TerminalPositionTrackingController::Limits limits = {}
    );

    /**
     * The required cable clearance and the arrival tolerance are read from
     * their sources at every tracking evaluation, so an operator change
     * applies to a running hold (and to the Hover that adopted it). Neither
     * moves the commanded reference by itself: the clearance bounds the
     * correction ball (a smaller ball, or a measured clearance below the new
     * requirement, fails the hold into its committed stop, as a shrinking
     * clearance always has), and the arrival tolerance gates only the
     * non-convergence and authority-exhaustion timers. An empty arrival
     * source keeps limits.arrival_tolerance_m; a source that throws or
     * returns an invalid value fails the hold into its committed stop.
     */
    TerminalTrackingHold(
        Reference nominal,
        CombinedDroneAwarenessHandler::SharedPtr awareness,
        rclcpp::Clock::SharedPtr clock,
        Clearance minimum_cable_distance,
        ParameterSource required_clearance_m,
        ParameterSource arrival_tolerance_m,
        TerminalPositionTrackingController::Limits limits = {}
    );

    Reference GetReference();
    bool RequestQuiescence();
    bool isQuiescent() const;
    bool ResumeTracking();
    // Called by a maneuver adopting this hold after a handover pause; see
    // TerminalPositionTrackingController::ResumeAfterHandover().
    void ResumeAfterHandover();
    void Fail(const std::string & reason);
    Phase phase() const;
    std::string failureReason() const;
    // The failure's stable code (ManeuverReasonCode TERMINAL_CLEARANCE_EXHAUSTED
    // or TERMINAL_TRACKING_FAILED; empty while tracking).
    std::string failureCode() const;
    Reference lastCommand() const;
    Reference nominalReference() const;

private:
    void beginFailure(const std::string & reason, const rclcpp::Time & now,
        const std::string & code = "");

    mutable std::mutex mutex_;
    Reference nominal_;
    CombinedDroneAwarenessHandler::SharedPtr awareness_;
    rclcpp::Clock::SharedPtr clock_;
    Clearance minimum_cable_distance_;
    ParameterSource required_clearance_m_;
    ParameterSource arrival_tolerance_m_;
    TerminalPositionTrackingController controller_;
    Reference last_command_;
    Phase phase_ = Phase::Tracking;
    std::string failure_reason_;
    std::string failure_code_;
    // One fault-only record; never copied into the published reference stream.
    std::string last_freshness_diagnostic_;
};

}  // namespace iii_drone::control::maneuver
