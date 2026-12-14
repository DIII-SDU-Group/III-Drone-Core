#pragma once

#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <iii_drone_configuration/configuration.hpp>
#include <iii_drone_interfaces/action/follow_waypoint_path.hpp>

#include <iii_drone_core/control/maneuver/maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/stored_powerline_overview_reader.hpp>
#include <iii_drone_core/control/maneuver/terminal_tracking_hold.hpp>
#include <iii_drone_core/control/estimated_position_stop_proof.hpp>
#include <iii_drone_core/control/waypoint_path_planner.hpp>
#include <iii_drone_core/control/windowed_mean_filter.hpp>

namespace iii_drone::control::maneuver {

/**
 * Where a waypoint path's reference comes to rest before its end, for the
 * planning log line: "rests at waypoint(s) 0 of 2 (Stop transitions requested
 * by the goal)", or "no rest before the end (every corner blended)". A
 * non-repeating path's last waypoint is its end, not listed.
 */
std::string DescribeWaypointPathRests(
    const std::vector<WaypointPathWaypoint> & waypoints, bool repeat, bool start_waypoint_skipped = false);

/**
 * The mission's final maneuver (FollowWaypointPath mission_end_arrival):
 * complete once the path was streamed to its end and the vehicle is within
 * `distance_m` of the endpoint, slower than `max_speed_m_s` and within the
 * yaw threshold. PX4 Hold takes over; the precise arrival and settle of a
 * stop near the line is not needed there (field 2026-12-14: 2.4 s).
 */
bool MissionEndArrivalReached(
    double position_error_m, double speed_m_s, double yaw_error_rad,
    double distance_m, double max_speed_m_s, double yaw_threshold_rad);

// Tracks a settled terminal arrival across completion polls in the vehicle's
// time (utils::VehicleNow: simulation time under use_sim_time, else steady):
// speed under the threshold and the windowed-mean yaw rate under the yaw-rate
// threshold, continuously for the settle time.
class WaypointPathTerminalStopProof {
public:
    using Clock = std::chrono::steady_clock;
    static constexpr double kYawRateWindowS = 0.5;

    void reset();
    bool observe(
        bool path_finished_and_at_target,
        const State & measured_state,
        const ControlledCancellationConfig & config,
        Clock::time_point now
    );
    double filteredYawRateRadS() const { return yaw_rate_.mean(); }
    double lastSpeedMS() const { return last_speed_m_s_; }

private:
    std::optional<Clock::time_point> settled_since_;
    WindowedMeanFilter yaw_rate_{kYawRateWindowS};
    double last_speed_m_s_ = 0.0;
};

class FollowWaypointPathManeuverServer : public ManeuverServer {
    using FollowWaypointPath = iii_drone_interfaces::action::FollowWaypointPath;
    using GoalHandle = rclcpp_action::ServerGoalHandle<FollowWaypointPath>;

public:
    FollowWaypointPathManeuverServer(
        rclcpp_lifecycle::LifecycleNode * node,
        CombinedDroneAwarenessHandler::SharedPtr awareness_handler,
        const std::string & action_name,
        unsigned int wait_for_execute_poll_ms,
        unsigned int evaluate_done_poll_ms,
        iii_drone::configuration::Configuration::SharedPtr configuration
    );

    bool CanExecuteManeuver(
        const Maneuver & maneuver,
        const iii_drone::adapters::CombinedDroneAwarenessAdapter & awareness
    ) const override;

    iii_drone::adapters::CombinedDroneAwarenessAdapter ExpectedAwarenessAfterExecution(
        const Maneuver & maneuver
    ) override;
    void RegisterAppliedRestReferenceCallback(
        std::function<bool(const std::string &, const Reference &)> callback);

    /**
     * Plan `route` (a FollowWaypointPath goal's route) from `start` at rest
     * in the background: CableTakeoff offers Leave Cable's return route from
     * its frozen target while it descends. The next path start uses it when
     * it is the same route and starts within
     * waypoint_path_start_tolerance_m of `start` (WaypointPathPrePlan).
     */
    void PrePlan(const Reference & start, const follow_waypoint_path_maneuver_params_t & route);

private:
    maneuver_type_t maneuver_type() const override;
    void startExecution(Maneuver & maneuver) override;
    bool canCancel() override;
    std::optional<ControlledCancellationConfig> controlledCancellationConfig() const override;
    bool controlledCancellationComplete(const ControlledCancellationConfig & config) override;
    bool controlledCancellationFailure() const override;
    bool rebaseExecution(const State & stopped_state, std::string & reason) override;
    Reference computeReference(const State & state) override;
    std::optional<TransitFollowingErrorPhase> transitFollowingErrorPhase() const override;
    bool hasSucceeded(Maneuver & maneuver) override;
    bool hasFailed(Maneuver & maneuver) override;
    std::shared_ptr<void> getFeedback(Maneuver & maneuver) override;
    void publishResultAndFinalize(
        Maneuver & maneuver,
        maneuver_result_type_t result_type
    ) override;
    void registerReferenceCallbackOnSuccess(const Maneuver & maneuver) override;

    bool validateManeuverParameters(
        const follow_waypoint_path_maneuver_params_t & params
    ) const;
    std::vector<WaypointPathWaypoint> transformWaypoints(
        const follow_waypoint_path_maneuver_params_t & params
    ) const;
    // The configured trajectory interpolation limits, read at each use.
    WaypointPathConstraints resolveConstraints() const;
    std::shared_ptr<TerminalTrackingHold> createTerminalHold(
        const Reference & nominal, const std::string & request_identity, bool quiescent);

    iii_drone::configuration::Configuration::SharedPtr configuration_;
    // The process's runtime profile, for its PX4 speed caps.
    std::string runtime_profile_;
    // The straight-path conductor guard on the entry leg (from wherever the
    // vehicle is to the first waypoint); the waypoint legs themselves come
    // from the mission's clearance-aware waypoint provider.
    std::shared_ptr<StoredPowerlineOverviewReader> stored_powerline_overview_;
    WaypointPathPlanner planner_;
    WaypointPathPrePlan pre_plan_;

    mutable std::mutex plan_mutex_;
    WaypointPathPlan plan_;
    WaypointPathSample active_sample_;
    rclcpp::Time execution_start_time_;
    bool has_failed_ = false;
    WaypointPathTerminalStopProof terminal_stop_proof_;
    // Diagnostic: a terminal phase that has not succeeded for 1 s logs what
    // blocks it once per second (field 2026-12-08: 10-15 s spline holds
    // inside the arrival thresholds logged nothing before 30 s).
    std::optional<std::chrono::steady_clock::time_point> terminal_blocked_since_;
    std::chrono::steady_clock::time_point terminal_block_logged_at_{};
    bool terminalBlocked(const char * reason, double position_error, double yaw_error);
    EstimatedPositionStopProof cancellation_motion_proof_;
    std::shared_ptr<TerminalTrackingHold> terminal_hold_;
    std::function<bool(const std::string &, const Reference &)> applied_rest_reference_;
    std::optional<std::chrono::steady_clock::time_point> cancellation_proof_started_;
    bool cancellation_proof_failed_ = false;
    std::vector<WaypointPathWaypoint> active_waypoints_;
    bool active_repeat_ = false;
    uint32_t active_repeat_from_index_ = 0;
};

}  // namespace iii_drone::control::maneuver
