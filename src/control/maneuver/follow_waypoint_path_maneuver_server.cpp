#include <iii_drone_core/control/maneuver/follow_waypoint_path_maneuver_server.hpp>
#include <iii_drone_core/utils/vehicle_clock.hpp>

#include <algorithm>
#include <memory>
#include <future>
#include <thread>
#include <limits>
#include <cmath>
#include <stdexcept>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>

#include <iii_drone_core/adapters/combined_drone_awareness_adapter.hpp>
#include <iii_drone_core/adapters/reference_adapter.hpp>
#include <iii_drone_core/adapters/reference_trajectory_adapter.hpp>
#include <iii_drone_core/adapters/state_adapter.hpp>
#include <iii_drone_core/adapters/target_adapter.hpp>
#include <iii_drone_core/control/flight_speed_limits.hpp>
#include <iii_drone_core/control/maneuver/fly_to_position_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>
#include <iii_drone_core/control/maneuver/hover_maneuver_server.hpp>
#include <iii_drone_core/utils/math.hpp>

using namespace iii_drone::adapters;
using namespace iii_drone::control;
using namespace iii_drone::control::maneuver;
using namespace iii_drone::math;
using namespace iii_drone::types;

namespace {

bool isFlightCapable(const CombinedDroneAwarenessAdapter & awareness) {
    return awareness.in_flight() || (
        awareness.armed() && awareness.on_cable() && awareness.gripper_open()
    );
}

double shortestYawError(double current_yaw, double target_yaw) {
    return std::atan2(std::sin(target_yaw - current_yaw), std::cos(target_yaw - current_yaw));
}

}  // namespace

std::string iii_drone::control::maneuver::DescribeWaypointPathRests(
    const std::vector<WaypointPathWaypoint> & waypoints, bool repeat, bool start_waypoint_skipped
) {
    // The reference comes to rest at every Stop waypoint before the last
    // (a non-repeating path also ends at rest at its last waypoint).
    std::string indices;
    const std::size_t inner = repeat ? waypoints.size() : (waypoints.empty() ? 0 : waypoints.size() - 1);
    for (std::size_t index = start_waypoint_skipped ? 1 : 0; index < inner; ++index) {
        if (waypoints[index].transition != WaypointTransition::Stop) continue;
        indices += (indices.empty() ? "" : ", ") + std::to_string(index);
    }
    const std::string skipped = start_waypoint_skipped
        ? "; no stop at waypoint 0 (the path starts at it)" : "";
    if (indices.empty()) return "no rest before the end (every corner blended)" + skipped;
    return "rests at waypoint(s) " + indices + " of " + std::to_string(waypoints.size()) +
        " (Stop transitions requested by the goal)" + skipped;
}

bool iii_drone::control::maneuver::MissionEndArrivalReached(
    double position_error_m, double speed_m_s, double yaw_error_rad,
    double distance_m, double max_speed_m_s, double yaw_threshold_rad
) {
    return std::isfinite(position_error_m) && std::isfinite(speed_m_s) && std::isfinite(yaw_error_rad) &&
        position_error_m < distance_m && speed_m_s < max_speed_m_s && yaw_error_rad < yaw_threshold_rad;
}

void WaypointPathTerminalStopProof::reset() {
    settled_since_.reset();
    yaw_rate_.reset();
    last_speed_m_s_ = 0.0;
}

bool WaypointPathTerminalStopProof::observe(
    bool path_finished_and_at_target,
    const State & measured_state,
    const ControlledCancellationConfig & config,
    Clock::time_point now
) {
    const auto velocity = measured_state.velocity();
    const auto angular_velocity = measured_state.angular_velocity();
    const double now_s = std::chrono::duration<double>(now.time_since_epoch()).count();
    if (!path_finished_and_at_target ||
        !velocity.allFinite() ||
        !angular_velocity.allFinite() ||
        !yaw_rate_.add(now_s, angular_velocity(2))) {
        reset();
        return false;
    }
    last_speed_m_s_ = velocity.norm();
    // The yaw rate is judged by its windowed mean: the EKF yaw rate of a
    // settled hover exceeds the threshold in single samples (field
    // 2026-12-08: 17-25 % above 0.08 rad/s), which restarted every dwell.
    if (velocity.norm() > config.velocity_threshold_m_s ||
        std::abs(yaw_rate_.mean()) > config.yaw_rate_threshold_rad_s) {
        settled_since_.reset();
        return false;
    }
    if (!settled_since_.has_value()) {
        settled_since_ = now;
    }
    return std::chrono::duration<double>(now - *settled_since_).count() >= config.settle_time_s;
}

FollowWaypointPathManeuverServer::FollowWaypointPathManeuverServer(
    rclcpp_lifecycle::LifecycleNode * node,
    CombinedDroneAwarenessHandler::SharedPtr awareness_handler,
    const std::string & action_name,
    unsigned int wait_for_execute_poll_ms,
    unsigned int evaluate_done_poll_ms,
    iii_drone::configuration::Configuration::SharedPtr configuration
) : ManeuverServer(
        node,
        awareness_handler,
        action_name,
        wait_for_execute_poll_ms,
        evaluate_done_poll_ms
    ),
    configuration_(configuration),
    runtime_profile_(ProcessRuntimeProfile()),
    stored_powerline_overview_(std::make_shared<StoredPowerlineOverviewReader>(node)) {
    EnableTransitFollowingErrorGuard(configuration_);

    createServer<FollowWaypointPath>();
}

void FollowWaypointPathManeuverServer::RegisterAppliedRestReferenceCallback(
    std::function<bool(const std::string &, const Reference &)> callback
) {
    applied_rest_reference_ = std::move(callback);
}

void FollowWaypointPathManeuverServer::PrePlan(
    const Reference & start,
    const follow_waypoint_path_maneuver_params_t & route
) {
    if (route.waypoints.empty() || route.repeat) {
        pre_plan_.Clear();
        return;
    }
    try {
        // The route and the limits as they are now; the path start compares
        // them with its own and plans again on any difference.
        auto waypoints = transformWaypoints(route);
        const auto constraints = resolveConstraints();
        const Reference rest(start.position(), start.yaw());
        auto promise = std::make_shared<std::promise<WaypointPathPlan>>();
        // iii-parameter-snapshot: /control/trajectory_interpolator/interpolation_* the pre-plan keeps the limits it was planned with; Take() compares them with the current ones at the path start and plans again on any difference
        // iii-parameter-snapshot: /control/maneuver_controller/waypoint_path_start_tolerance_m kept with the pre-plan and compared at the path start like the limits
        pre_plan_.Offer(rest, waypoints, constraints, promise->get_future().share(), std::chrono::steady_clock::now());
        // The planner is stateless; the thread owns its copies of everything.
        // iii-parameter-snapshot: /control/trajectory_interpolator/interpolation_* the background plan uses the limits of the pre-plan it fulfils
        // iii-parameter-snapshot: /control/maneuver_controller/waypoint_path_start_tolerance_m the background plan uses the skip distance of the pre-plan it fulfils
        std::thread([promise, planner = planner_, rest, waypoints = std::move(waypoints), constraints]() {
            try {
                promise->set_value(planner.plan(rest, waypoints, false, 0, constraints));
            } catch (...) {
                promise->set_exception(std::current_exception());
            }
        }).detach();
        RCLCPP_INFO(node()->get_logger(),
            "FollowWaypointPath: pre-planning the %zu-waypoint route that follows from [%.3f, %.3f, %.3f]",
            route.waypoints.size(), start.position().x(), start.position().y(), start.position().z());
    } catch (const std::exception & error) {
        pre_plan_.Clear();
        RCLCPP_WARN(node()->get_logger(),
            "FollowWaypointPath: the route that follows could not be pre-planned (%s); it is planned when it starts",
            error.what());
    }
}

std::shared_ptr<TerminalTrackingHold> FollowWaypointPathManeuverServer::createTerminalHold(
    const Reference & nominal, const std::string & request_identity, bool quiescent
) {
    // The hold (and the Hover that adopts it) reads the arrival tolerance at
    // every evaluation.
    const auto configuration = configuration_;
    auto hold = std::make_shared<TerminalTrackingHold>(
        nominal, awareness_handler(), node()->get_clock(),
        TerminalTrackingHold::Clearance{}, TerminalTrackingHold::ParameterSource{},
        [configuration] {
            return configuration->GetParameter(
                "/control/maneuver_controller/reached_position_euclidean_distance_threshold"
            ).as_double();
        });
    if (quiescent && !hold->RequestQuiescence()) {
        throw std::runtime_error("waypoint terminal hold could not be frozen at its rest endpoint");
    }
    auto hover = std::static_pointer_cast<HoverManeuverServer>(
        registered_maneuvers().at(MANEUVER_TYPE_HOVER));
    hover->AdoptTerminalHold(hold, request_identity);
    return hold;
}

bool FollowWaypointPathManeuverServer::CanExecuteManeuver(
    const Maneuver & maneuver,
    const CombinedDroneAwarenessAdapter & awareness
) const {
    if (maneuver.maneuver_type() != MANEUVER_TYPE_FOLLOW_WAYPOINT_PATH) {
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "maneuver type is not MANEUVER_TYPE_FOLLOW_WAYPOINT_PATH");
        return false;
    }
    if (!isFlightCapable(awareness) || !awareness.offboard()) {
        RCLCPP_WARN(node()->get_logger(), "FollowWaypointPath: drone is not ready for position flight");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the aircraft is not armed, flying with a valid position and under offboard control");
        return false;
    }
    {
        // A path plans from rest (or from a retained terminal hold): it cannot
        // continue a blended FlyToPosition in motion without a velocity step.
        const auto maneuvers = registered_maneuvers();
        const auto fly_to_position = maneuvers.find(MANEUVER_TYPE_FLY_TO_POSITION);
        if (fly_to_position != maneuvers.end() && fly_to_position->second &&
            std::static_pointer_cast<FlyToPositionManeuverServer>(
                fly_to_position->second)->HasPendingBlendHandover()) {
            RCLCPP_WARN(node()->get_logger(),
                "FollowWaypointPath: refusing to take over a blended FlyToPosition in motion");
            iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS,
                "a blended FlyToPosition (blend_to_next) can only hand over to another FlyToPosition");
            return false;
        }
    }
    const auto params = follow_waypoint_path_maneuver_params_t(maneuver.maneuver_params());
    if (!validateManeuverParameters(params)) {
        return false;
    }
    // The entry leg runs from the expected start (wherever the vehicle is, or
    // its predecessor's end) to the first waypoint: refuse it when it crosses
    // a stored conductor, as FlyToPosition does. Read at use.
    const double guard_m = configuration_->GetParameter(
        "/control/maneuver_controller/straight_path_min_cable_distance_m").as_double();
    if (!(guard_m > 0.0)) {
        return true;
    }
    std::vector<WaypointPathWaypoint> waypoints;
    try {
        waypoints = transformWaypoints(params);
    } catch (const std::exception & error) {
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID,
            "the waypoints cannot be transformed into the world frame for the conductor guard: %s",
            error.what());
        return false;
    }
    if (waypoints.empty()) {
        return true;
    }
    std::string skipped_reason;
    // The entry leg ends at waypoint 1 when the path skips a stop at a
    // waypoint 0 it starts at (WaypointPathConstraints::start_stop_skip_distance_m).
    const double skip_m = configuration_->GetParameter(
        "/control/maneuver_controller/waypoint_path_start_tolerance_m").as_double();
    const auto & entry_target = SkipsStartStop(awareness.state().position(), waypoints, params.repeat, skip_m)
        ? waypoints[1].position : waypoints.front().position;
    const auto rejection = stored_powerline_overview_->CheckStraightLeg(
        awareness.state().position(), entry_target, guard_m, skipped_reason);
    if (!rejection) {
        if (!skipped_reason.empty()) {
            RCLCPP_DEBUG(node()->get_logger(),
                "FollowWaypointPath: entry-leg conductor guard skipped: %s", skipped_reason.c_str());
        }
        return true;
    }
    iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::STRAIGHT_PATH_CONDUCTOR_GUARD,
        "entry leg to the first waypoint %s", rejection->c_str());
    return false;
}

CombinedDroneAwarenessAdapter FollowWaypointPathManeuverServer::ExpectedAwarenessAfterExecution(
    const Maneuver & maneuver
) {
    const auto params = follow_waypoint_path_maneuver_params_t(maneuver.maneuver_params());
    const auto waypoints = transformWaypoints(params);
    CombinedDroneAwarenessAdapter awareness_after;
    awareness_after.armed() = true;
    awareness_after.offboard() = true;
    awareness_after.target_adapter() = TargetAdapter();
    awareness_after.target_position_known() = false;
    awareness_after.drone_location() = DRONE_LOCATION_IN_FLIGHT;
    awareness_after.state() = State(
        waypoints.back().position,
        vector_t::Zero(),
        eulToQuat(euler_angles_t(0.0, 0.0, waypoints.back().yaw)),
        vector_t::Zero()
    );
    return awareness_after;
}

maneuver_type_t FollowWaypointPathManeuverServer::maneuver_type() const {
    return MANEUVER_TYPE_FOLLOW_WAYPOINT_PATH;
}

void FollowWaypointPathManeuverServer::startExecution(Maneuver & maneuver) {
    {
        std::lock_guard<std::mutex> lock(plan_mutex_);
        terminal_stop_proof_.reset();
        cancellation_motion_proof_.reset();
        terminal_hold_.reset();
        cancellation_proof_started_.reset();
        cancellation_proof_failed_ = false;
    }
    const auto params = follow_waypoint_path_maneuver_params_t(maneuver.maneuver_params());
    const State state = awareness_handler()->GetState();
    const auto terminal_seed = consumeTerminalStartReference(maneuver.requestIdentity());
    try {
        const auto waypoints = transformWaypoints(params);
        const auto constraints = resolveConstraints();
        const Reference start = terminal_seed.value_or(Reference(state));
        // A route pre-planned during the take-off from (near) this start is
        // used as it is; else, and for any other path, plan now.
        std::string pre_plan_note;
        auto pre_planned = pre_plan_.Take(
            start, waypoints, params.repeat, constraints,
            configuration_->GetParameter("/control/maneuver_controller/waypoint_path_start_tolerance_m").as_double(),
            std::chrono::steady_clock::now(), pre_plan_note);
        WaypointPathPlan new_plan = pre_planned ? std::move(*pre_planned) : planner_.plan(
            start,
            waypoints,
            params.repeat,
            params.repeat_from_index,
            constraints
        );
        std::lock_guard<std::mutex> lock(plan_mutex_);
        plan_ = std::move(new_plan);
        active_waypoints_ = waypoints;
        active_repeat_ = params.repeat;
        active_repeat_from_index_ = params.repeat_from_index;
        active_sample_ = plan_.sample(0.0);
        execution_start_time_ = node()->now();
        has_failed_ = false;
        // The planned rests name every mid-route stop of the reference in
        // the flight record (a dip to zero speed there is planned).
        RCLCPP_INFO(
            node()->get_logger(),
            "FollowWaypointPath: planned prefix %.2fs, loop %.2fs, repeat=%s; %s%s%s%s",
            plan_.prefixDurationS(),
            plan_.loopDurationS(),
            params.repeat ? "true" : "false",
            DescribeWaypointPathRests(active_waypoints_, active_repeat_, plan_.start_waypoint_skipped).c_str(),
            pre_plan_note.empty() ? "" : "; ",
            pre_plan_note.c_str(),
            params.mission_end_arrival ? "; mission-end arrival" : ""
        );
    } catch (const std::exception & error) {
        has_failed_ = true;
        noteFailure(iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED, std::string("waypoint path planning failed: ") + error.what());
        RCLCPP_ERROR(node()->get_logger(), "FollowWaypointPath planning failed [reason_code=%s]: %s",
            iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED.c_str(), error.what());
    }
    awareness_handler()->ClearTarget();
}

bool FollowWaypointPathManeuverServer::canCancel() {
    return true;
}

std::optional<ControlledCancellationConfig>
FollowWaypointPathManeuverServer::controlledCancellationConfig() const {
    return controlledCancellationConfigFrom(configuration_);
}

bool FollowWaypointPathManeuverServer::controlledCancellationFailure() const {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    return cancellation_proof_failed_;
}

bool FollowWaypointPathManeuverServer::controlledCancellationComplete(
    const ControlledCancellationConfig & config
) {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (!controlledCancellationProfileComplete()) {
        cancellation_motion_proof_.reset();
        return false;
    }
    if (!cancellation_proof_started_) {
        // The vehicle's stop is judged in vehicle time (sim time in SIM).
        cancellation_proof_started_ = iii_drone::utils::VehicleNow(node()->get_clock());
    }
    const auto rest = controlledCancellationFinalReference();
    const auto owner = current_maneuver().Load().requestIdentity();
    const bool exact_applied_rest = rest && applied_rest_reference_ &&
        applied_rest_reference_(owner, *rest);
    const auto measured = awareness_handler()->GetMeasuredOdometry();
    const bool proved = exact_applied_rest && measured &&
        cancellation_motion_proof_.observe(true, *measured, config, node()->now());
    if (proved) {
        try {
            terminal_hold_ = createTerminalHold(*rest, owner, true);
            RCLCPP_INFO(node()->get_logger(),
                "FollowWaypointPath cancellation retained finite rest after estimated-motion proof");
            return true;
        } catch (const std::exception & error) {
            RCLCPP_ERROR(node()->get_logger(),
                "FollowWaypointPath cancellation could not retain its rest command: %s", error.what());
            cancellation_proof_failed_ = true;
            return false;
        }
    }
    if (!exact_applied_rest || !measured) cancellation_motion_proof_.reset();
    if (iii_drone::utils::VehicleNow(node()->get_clock()) - *cancellation_proof_started_ >
        std::chrono::seconds(10)) {
        cancellation_proof_failed_ = true;
        RCLCPP_ERROR(node()->get_logger(),
            "FollowWaypointPath cancellation could not prove a current applied rest command and estimated stop");
    }
    return false;
}

bool FollowWaypointPathManeuverServer::rebaseExecution(
    const State & stopped_state,
    std::string & reason
) {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    terminal_stop_proof_.reset();
    cancellation_motion_proof_.reset();
    terminal_hold_.reset();
    cancellation_proof_started_.reset();
    cancellation_proof_failed_ = false;
    if (active_waypoints_.empty()) {
        reason = "waypoint path has no remaining objective";
        return false;
    }

    const std::size_t next = std::min<std::size_t>(
        active_sample_.waypoint_index,
        active_waypoints_.size() - 1
    );
    std::vector<WaypointPathWaypoint> remaining;
    bool repeat = false;
    uint32_t repeat_from = 0;
    if (active_repeat_) {
        const std::size_t loop_begin = std::min<std::size_t>(
            active_repeat_from_index_, active_waypoints_.size() - 1
        );
        for (std::size_t i = next; i < active_waypoints_.size(); ++i) {
            remaining.push_back(active_waypoints_[i]);
        }
        for (std::size_t i = loop_begin; i < next; ++i) {
            remaining.push_back(active_waypoints_[i]);
        }
        repeat = remaining.size() >= 2;
    } else {
        remaining.assign(active_waypoints_.begin() + next, active_waypoints_.end());
    }
    if (remaining.empty()) {
        reason = "waypoint path completed while stopping";
        return false;
    }

    try {
        plan_ = planner_.plan(
            Reference(stopped_state), remaining, repeat, repeat_from,
            // The limits as configured now (read at use, not kept per goal).
            resolveConstraints()
        );
        active_waypoints_ = std::move(remaining);
        active_repeat_ = repeat;
        active_repeat_from_index_ = repeat_from;
        active_sample_ = plan_.sample(0.0);
        execution_start_time_ = node()->now();
        has_failed_ = false;
        reason = "replanned remaining waypoint path from stopped state (planned prefix " +
            std::to_string(plan_.prefixDurationS()) + " s; " +
            DescribeWaypointPathRests(active_waypoints_, active_repeat_) + ")";
        return true;
    } catch (const std::exception & error) {
        reason = std::string("waypoint replan failed: ") + error.what();
        return false;
    }
}

std::optional<ManeuverServer::TransitFollowingErrorPhase>
FollowWaypointPathManeuverServer::transitFollowingErrorPhase() const {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (has_failed_ || terminal_hold_ || plan_.prefix.empty()) return std::nullopt;
    std::optional<iii_drone::types::point_t> target;
    if (!active_repeat_ && !plan_.prefix.references.empty()) {
        target = plan_.prefix.references.back().position();
    }
    return TransitFollowingErrorPhase{"waypoint path", target};
}

Reference FollowWaypointPathManeuverServer::computeReference(const State & state) {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (has_failed_ || plan_.prefix.empty()) {
        return Reference(state);
    }
    if (terminal_hold_) return terminal_hold_->GetReference();
    const double elapsed_s = (node()->now() - execution_start_time_).seconds();
    active_sample_ = plan_.sample(elapsed_s);
    if (!active_repeat_ && elapsed_s >= plan_.prefixDurationS() &&
        !plan_.prefix.references.empty()) {
        const Reference nominal = plan_.prefix.references.back();
        if (nominal.position().allFinite() && nominal.velocity().allFinite() &&
            nominal.acceleration().allFinite() &&
            nominal.velocity().norm() <= 1.0e-5 &&
            nominal.acceleration().norm() <= 1.0e-5 &&
            std::isfinite(nominal.yaw_rate()) && std::abs(nominal.yaw_rate()) <= 1.0e-5 &&
            std::isfinite(nominal.yaw_acceleration()) &&
            std::abs(nominal.yaw_acceleration()) <= 1.0e-5 &&
            // A vehicle still farther than the transit following-error limit
            // from the endpoint keeps the nominal endpoint (the guard watches).
            !transitFollowingErrorDefersTerminalStart(state, nominal)) {
            try {
                terminal_hold_ = createTerminalHold(
                    nominal, current_maneuver().Load().requestIdentity(), false);
                RCLCPP_INFO(node()->get_logger(),  // log: once-per-goal (terminal tracking starts once)
                    "FollowWaypointPath terminal tracking started: nominal error %.3f m, correction authority 0.4 m",
                    (state.position() - nominal.position()).norm());
                return terminal_hold_->GetReference();
            } catch (const std::exception & error) {
                has_failed_ = true;
                noteFailure(iii_drone::control::maneuver::ReasonCode::TERMINAL_TRACKING_FAILED, std::string("terminal tracking could not start: ") + error.what());
                RCLCPP_ERROR(node()->get_logger(),  // log: once-per-goal (the maneuver fails)
                    "FollowWaypointPath terminal tracking failed to start: %s", error.what());
            }
        }
    }
    return active_sample_.reference.CopyWithNewStamp(node()->now());
}

bool FollowWaypointPathManeuverServer::terminalBlocked(
    const char * reason, double position_error, double yaw_error
) {
    const auto now = std::chrono::steady_clock::now();
    if (!terminal_blocked_since_) {
        terminal_blocked_since_ = now;
    }
    const double blocked_s = std::chrono::duration<double>(now - *terminal_blocked_since_).count();
    // Field 2026-12-08: spline holds of 10-15 s inside the arrival thresholds
    // logged nothing before 30 s. Name the blocking check once the terminal
    // phase has lasted 1 s, at most once per second.
    if (blocked_s >= 1.0 && now - terminal_block_logged_at_ >= std::chrono::seconds(1)) {
        terminal_block_logged_at_ = now;
        const State state = awareness_handler()->GetState();
        RCLCPP_INFO(node()->get_logger(),
            "FollowWaypointPath terminal phase blocked for %.1f s: %s "
            "(position error %.3f m, yaw error %.3f rad, speed %.3f m/s, "
            "yaw rate %.3f rad/s, filtered yaw rate %.3f rad/s, hold phase %d)",
            blocked_s, reason, position_error, yaw_error,
            static_cast<double>(state.velocity().norm()),
            static_cast<double>(state.angular_velocity()(2)),
            terminal_stop_proof_.filteredYawRateRadS(),
            terminal_hold_ ? static_cast<int>(terminal_hold_->phase()) : -1);
    }
    return false;
}

bool FollowWaypointPathManeuverServer::hasSucceeded(Maneuver & maneuver) {
    const auto params = follow_waypoint_path_maneuver_params_t(maneuver.maneuver_params());
    if (params.repeat) {
        return false;
    }
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (has_failed_ || plan_.prefix.references.empty()) {
        terminal_stop_proof_.reset();
        terminal_blocked_since_.reset();
        return false;
    }
    const double elapsed_s = (node()->now() - execution_start_time_).seconds();
    if (elapsed_s < plan_.prefixDurationS()) {
        terminal_stop_proof_.reset();
        terminal_blocked_since_.reset();
        return false;
    }
    const State state = awareness_handler()->GetState();
    const Reference target = plan_.prefix.references.back();
    const double position_error = (state.position() - target.position()).norm();
    const double yaw_error = std::abs(shortestYawError(state.yaw(), target.yaw()));
    if (params.mission_end_arrival) {
        // The mission's final maneuver: PX4 Hold takes over at the end, so
        // near the endpoint and slow is enough (no precise settle).
        const double speed = state.velocity().allFinite() ? state.velocity().norm()
            : std::numeric_limits<double>::infinity();
        if (MissionEndArrivalReached(
                position_error, speed, yaw_error,
                configuration_->GetParameter(
                    "/control/maneuver_controller/mission_end_arrival_distance_m").as_double(),
                configuration_->GetParameter(
                    "/control/maneuver_controller/mission_end_arrival_max_speed_m_s").as_double(),
                configuration_->GetParameter(
                    "/control/maneuver_controller/reached_yaw_error_threshold").as_double())) {
            RCLCPP_INFO(node()->get_logger(),
                "FollowWaypointPath completed (mission-end arrival) %.2f s after the planned end "
                "(position error %.3f m, speed %.3f m/s, yaw error %.3f rad)",
                elapsed_s - plan_.prefixDurationS(), position_error, speed, yaw_error);
            terminal_stop_proof_.reset();
            terminal_blocked_since_.reset();
            return true;
        }
        return terminalBlocked("mission-end arrival: not yet near and slow", position_error, yaw_error);
    }
    if (!terminal_hold_ && target.velocity().allFinite() &&
        target.acceleration().allFinite() &&
        target.velocity().norm() <= 1.0e-5 &&
        target.acceleration().norm() <= 1.0e-5) {
        // computeReference starts the terminal hold at the stationary end.
        terminal_stop_proof_.reset();
        return terminalBlocked("terminal hold not started", position_error, yaw_error);
    }
    if (terminal_hold_ && terminal_hold_->phase() != TerminalTrackingHold::Phase::Tracking) {
        terminal_stop_proof_.reset();
        return terminalBlocked("terminal hold not tracking", position_error, yaw_error);
    }
    // The same completion as FlyToPosition: the planned path has been
    // streamed to its end, the terminal hold tracks it, and the vehicle is
    // within the arrival thresholds. A short settle (speed, and the
    // windowed-mean yaw rate, under the controlled-stop thresholds for the
    // settle time) replaces the former rest handshake and one-second
    // measured-position proof, whose instantaneous yaw-rate gate restarted on
    // single noisy EKF samples (field 2026-12-08: 10-15 s holds).
    const bool terminal_pose_reached =
        position_error < configuration_->GetParameter(
            "/control/maneuver_controller/reached_position_euclidean_distance_threshold"
        ).as_double() &&
        yaw_error < configuration_->GetParameter(
            "/control/maneuver_controller/reached_yaw_error_threshold"
        ).as_double();
    if (!terminal_pose_reached) {
        terminal_stop_proof_.reset();
        return terminalBlocked("terminal pose not reached", position_error, yaw_error);
    }
    if (!terminal_stop_proof_.observe(
            true, state, controlledCancellationConfigFrom(configuration_),
            iii_drone::utils::VehicleNow(node()->get_clock()))) {
        return terminalBlocked(
            "settling (speed or filtered yaw rate above the controlled-stop thresholds)",
            position_error, yaw_error);
    }
    RCLCPP_INFO(node()->get_logger(),
        "FollowWaypointPath completed %.2f s after the planned end "
        "(position error %.3f m, yaw error %.3f rad, filtered yaw rate %.3f rad/s)",
        elapsed_s - plan_.prefixDurationS(), position_error, yaw_error,
        terminal_stop_proof_.filteredYawRateRadS());
    terminal_blocked_since_.reset();
    return true;
}

bool FollowWaypointPathManeuverServer::hasFailed(Maneuver &) {
    const auto awareness = awareness_handler()->adapter();
    {
        std::lock_guard<std::mutex> lock(plan_mutex_);
        if (terminal_hold_ &&
            (terminal_hold_->phase() == TerminalTrackingHold::Phase::Degraded ||
             terminal_hold_->phase() == TerminalTrackingHold::Phase::Unrecoverable)) {
            noteFailure(terminal_hold_->failureCode(), terminal_hold_->failureReason());
        RCLCPP_ERROR(node()->get_logger(),
            "FollowWaypointPath terminal tracking failed [reason_code=%s]: %s",
            terminal_hold_->failureCode().c_str(), terminal_hold_->failureReason().c_str());
            return true;
        }
    }
    if (has_failed_) {
        return true;
    }
    if (!awareness.offboard()) {
        noteFailure(iii_drone::control::maneuver::ReasonCode::NOT_IN_CONTROL, operatorNativeControl()
            ? "the operator selected a PX4-native mode"
            : "the stack is not in control of the aircraft (offboard / CustomOperation mode is not active)");
        return true;
    }
    if (!isFlightCapable(awareness) || !awareness.armed()) {
        noteFailure(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the vehicle is no longer flight-capable (not armed or not in flight)");
        return true;
    }
    return false;
}

std::shared_ptr<void> FollowWaypointPathManeuverServer::getFeedback(Maneuver &) {
    auto feedback = std::make_shared<FollowWaypointPath::Feedback>();
    std::lock_guard<std::mutex> lock(plan_mutex_);
    const auto preview = plan_.previewReferences();
    std::vector<Reference> reduced_preview;
    const std::size_t stride = std::max<std::size_t>(1, preview.size() / 500);
    for (std::size_t index = 0; index < preview.size(); index += stride) {
        reduced_preview.push_back(preview[index]);
    }
    if (!preview.empty() && (reduced_preview.empty() ||
        (reduced_preview.back().position() - preview.back().position()).norm() > 1.0e-6)) {
        reduced_preview.push_back(preview.back());
    }
    feedback->planned_path = ReferenceTrajectoryAdapter(
        ReferenceTrajectory(reduced_preview)
    ).ToPathMsg(configuration_->GetParameter("/tf/world_frame_id").as_string());
    feedback->vehicle_pose = StateAdapter(awareness_handler()->GetState()).ToPoseStampedMsg(
        configuration_->GetParameter("/tf/world_frame_id").as_string()
    );
    feedback->active_waypoint_index = active_sample_.waypoint_index;
    feedback->active_primitive_index = active_sample_.primitive_index;
    feedback->path_progress = static_cast<float>(active_sample_.progress);
    return feedback;
}

void FollowWaypointPathManeuverServer::publishResultAndFinalize(
    Maneuver & maneuver,
    maneuver_result_type_t result_type
) {
    auto result = std::make_shared<FollowWaypointPath::Result>();
    auto goal_handle = std::static_pointer_cast<GoalHandle>(maneuver.goal_handle());
    {
        std::lock_guard<std::mutex> lock(plan_mutex_);
        result->final_waypoint_index = active_sample_.waypoint_index;
        result->target_reference = ReferenceAdapter(
            result_type == MANEUVER_RESULT_TYPE_CANCEL
                ? controlledCancellationFinalReference().value_or(active_sample_.reference)
                : active_sample_.reference
        ).ToMsg();
    }
    result->success = result_type == MANEUVER_RESULT_TYPE_SUCCEED;
    // The stable code and, when there is one, the failure's message.
    fillResultReason(*result);
    if (result_type == MANEUVER_RESULT_TYPE_SUCCEED) {
        result->reason = "path completed";
        goal_handle->succeed(result);
    } else if (result_type == MANEUVER_RESULT_TYPE_CANCEL) {
        if (result->reason.empty()) result->reason = "path canceled after controlled stop";
        goal_handle->canceled(result);
    } else {
        if (result->reason.empty()) result->reason = "path aborted";
        goal_handle->abort(result);
    }
}

void FollowWaypointPathManeuverServer::registerReferenceCallbackOnSuccess(const Maneuver & maneuver) {
    const auto hover = std::static_pointer_cast<HoverManeuverServer>(
        registered_maneuvers().at(MANEUVER_TYPE_HOVER)
    );
    Reference final_reference;
    {
        std::lock_guard<std::mutex> lock(plan_mutex_);
        final_reference = active_sample_.reference;
    }
    std::shared_ptr<TerminalTrackingHold> hold;
    {
        std::lock_guard<std::mutex> lock(plan_mutex_);
        hold = terminal_hold_;
    }
    if (hold) hover->AdoptTerminalHold(hold, maneuver.requestIdentity());
    else hover->Update(final_reference);
    registerCallback(std::bind(&HoverManeuverServer::GetReference, hover, std::placeholders::_1));
}

bool FollowWaypointPathManeuverServer::validateManeuverParameters(
    const follow_waypoint_path_maneuver_params_t & params
) const {
    if (params.waypoints.empty()) {
        RCLCPP_WARN(node()->get_logger(), "FollowWaypointPath requires at least one waypoint");
        return false;
    }
    if (params.use_final_yaw && (params.repeat || !std::isfinite(params.final_yaw))) {
        RCLCPP_WARN(node()->get_logger(),
            "FollowWaypointPath final yaw requires a finite yaw and a non-repeating path");
        return false;
    }
    if (params.repeat && (
        params.repeat_from_index >= params.waypoints.size() ||
        params.waypoints.size() - params.repeat_from_index < 2
    )) {
        RCLCPP_WARN(node()->get_logger(), "FollowWaypointPath has invalid repeat_from_index");
        return false;
    }
    try {
        const auto waypoints = transformWaypoints(params);
        const double minimum_altitude = configuration_->GetParameter(
            "/control/maneuver_controller/minimum_target_altitude"
        ).as_double();
        // The ground estimate is where the vehicle last rested on the ground
        // (GroundAltitudeEstimator): Core has no terrain under the waypoints.
        const double ground = awareness_handler()->ground_altitude_estimate();
        for (std::size_t index = 0; index < waypoints.size(); ++index) {
            const auto & waypoint = waypoints[index];
            if (waypoint.position.z() - ground < minimum_altitude) {
                const std::string ground_source = awareness_handler()->GroundEstimateDescription();
                RCLCPP_WARN(node()->get_logger(),
                    "FollowWaypointPath waypoint %zu (z %.3f m) is %.3f m above ground estimate %.3f m, below the minimum altitude %.3f m; %s",
                    index, waypoint.position.z(), waypoint.position.z() - ground, ground, minimum_altitude,
                    ground_source.c_str());
                iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::BELOW_MINIMUM_ALTITUDE,
                    "waypoint %zu (z %.2f m) is %.2f m above the ground estimate %.2f m, below the minimum of %.2f m; %s",
                    index, waypoint.position.z(), waypoint.position.z() - ground, ground, minimum_altitude,
                    ground_source.c_str());
                return false;
            }
        }
        if (
            params.repeat &&
            waypoints[params.repeat_from_index].transition != WaypointTransition::Blend
        ) {
            RCLCPP_WARN(node()->get_logger(), "FollowWaypointPath repeat seam must be blended");
            return false;
        }
        (void)resolveConstraints();
    } catch (const std::exception & error) {
        RCLCPP_WARN(node()->get_logger(), "FollowWaypointPath parameters invalid: %s", error.what());
        return false;
    }
    return true;
}

std::vector<WaypointPathWaypoint> FollowWaypointPathManeuverServer::transformWaypoints(
    const follow_waypoint_path_maneuver_params_t & params
) const {
    const std::string world_frame = configuration_->GetParameter("/tf/world_frame_id").as_string();
    const double default_radius = configuration_->GetParameter(
        "/control/maneuver_controller/fly_to_position_blend_radius"
    ).as_double();
    std::vector<WaypointPathWaypoint> result;
    result.reserve(params.waypoints.size());

    for (const auto & waypoint : params.waypoints) {
        geometry_msgs::msg::PointStamped point;
        point.header.frame_id = params.frame_id;
        point.header.stamp = node()->now();
        point.point = waypoint.position;
        const auto transformed_point = params.frame_id == world_frame
            ? point
            : awareness_handler()->tf_buffer()->transform(point, world_frame);

        geometry_msgs::msg::QuaternionStamped orientation;
        orientation.header = point.header;
        orientation.quaternion = quaternionMsgFromQuaternion(
            eulToQuat(euler_angles_t(0.0, 0.0, waypoint.yaw))
        );
        const auto transformed_orientation = params.frame_id == world_frame
            ? orientation
            : awareness_handler()->tf_buffer()->transform(orientation, world_frame);

        if (
            waypoint.transition_mode != iii_drone_interfaces::msg::Waypoint::TRANSITION_STOP &&
            waypoint.transition_mode != iii_drone_interfaces::msg::Waypoint::TRANSITION_BLEND
        ) {
            throw std::invalid_argument("unknown waypoint transition mode");
        }
        result.push_back({
            pointFromPointMsg(transformed_point.point),
            quatToEul(quaternionFromQuaternionMsg(transformed_orientation.quaternion))(2),
            waypoint.transition_mode == iii_drone_interfaces::msg::Waypoint::TRANSITION_BLEND
                ? WaypointTransition::Blend
                : WaypointTransition::Stop,
            waypoint.blend_radius_m > 0.0F ? waypoint.blend_radius_m : default_radius,
            waypoint.speed_limit_m_s,
        });
    }
    if (params.use_final_yaw && !result.empty()) {
        // The final heading is flown along the last segment (the planner
        // turns with zero yaw rate at both of its ends), not as a separate
        // turn at the endpoint.
        geometry_msgs::msg::QuaternionStamped orientation;
        orientation.header.frame_id = params.frame_id;
        orientation.header.stamp = node()->now();
        orientation.quaternion = quaternionMsgFromQuaternion(
            eulToQuat(euler_angles_t(0.0, 0.0, params.final_yaw))
        );
        const auto transformed = params.frame_id == world_frame
            ? orientation
            : awareness_handler()->tf_buffer()->transform(orientation, world_frame);
        result.back().yaw = quatToEul(quaternionFromQuaternionMsg(transformed.quaternion))(2);
    }
    return result;
}

WaypointPathConstraints FollowWaypointPathManeuverServer::resolveConstraints() const {
    // Every path flies at the configured trajectory interpolation limits, the
    // same ones FlyToPosition uses; a goal cannot override them.
    // Speed, climb and descent stay below the runtime profile's PX4 limits.
    const FlightSpeedLimits speed_limits =
        ConfiguredFlightSpeedLimits(*configuration_, runtime_profile_);
    WaypointPathConstraints result;
    result.nominal_speed_m_s = speed_limits.max_speed_m_s;
    result.max_up_velocity_m_s = speed_limits.max_up_m_s;
    result.max_down_velocity_m_s = speed_limits.max_down_m_s;
    result.max_acceleration_m_s2 = configuration_->GetParameter(
        "/control/trajectory_interpolator/interpolation_max_acceleration_m_s2"
    ).as_double();
    result.max_jerk_m_s3 = configuration_->GetParameter(
        "/control/trajectory_interpolator/interpolation_max_jerk_m_s3"
    ).as_double();
    result.max_yaw_rate_rad_s = configuration_->GetParameter(
        "/control/trajectory_interpolator/interpolation_max_yaw_rate_rad_s"
    ).as_double();
    result.start_stop_skip_distance_m = configuration_->GetParameter(
        "/control/maneuver_controller/waypoint_path_start_tolerance_m"
    ).as_double();
    if (
        result.nominal_speed_m_s <= 0.0 ||
        result.max_acceleration_m_s2 <= 0.0 ||
        result.max_jerk_m_s3 <= 0.0 ||
        result.max_yaw_rate_rad_s <= 0.0 ||
        !(result.max_up_velocity_m_s > 0.0) || !(result.max_down_velocity_m_s > 0.0) ||
        !std::isfinite(result.nominal_speed_m_s) ||
        !std::isfinite(result.max_up_velocity_m_s) || !std::isfinite(result.max_down_velocity_m_s)
    ) {
        throw std::invalid_argument("path dynamics limits must be positive");
    }
    return result;
}
