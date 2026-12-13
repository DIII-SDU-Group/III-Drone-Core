#include <iii_drone_core/control/maneuver/cable_aware_fly_to_position_maneuver_server.hpp>

#include <iii_drone_core/control/cable_clearance.hpp>

#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <future>
#include <limits>
#include <string>

using namespace iii_drone::control::maneuver;
using namespace iii_drone::control;
using namespace iii_drone::types;
using namespace iii_drone::math;
using namespace iii_drone::adapters;

namespace {

double shortestYawError(double current_yaw, double target_yaw) {
    return std::atan2(std::sin(target_yaw - current_yaw), std::cos(target_yaw - current_yaw));
}

double yawClosestTo(double current_yaw, double target_yaw) {
    return current_yaw + shortestYawError(current_yaw, target_yaw);
}

double getDoubleParameter(
    const iii_drone::configuration::Configuration::SharedPtr & configuration,
    const std::string & name,
    double fallback
) {
    if (configuration->HasParameter(name)) {
        return configuration->GetParameter(name).as_double();
    }
    return fallback;
}

// A plan that delays the goal's start by more than this is logged at WARN
// (on the Pi the recorded worst case takes well under 0.1 s).
constexpr double kSlowPlanningWarnS = 1.0;
// The trajectory generator enforces the planning time limit itself and
// answers with a failure; this much longer without any answer means the
// request or its response was lost.
constexpr double kPlanningResponseAllowanceS = 2.0;
constexpr char kPlanningTimeLimitParameter[] =
    "/control/trajectory_generator/cable_aware_planning_time_limit_s";

bool isFlightCapableForPositionFlight(const CombinedDroneAwarenessAdapter & awareness) {
    return awareness.in_flight() || (
        awareness.armed()
        && awareness.on_cable()
        && awareness.gripper_open()
    );
}

}  // namespace

CableAwareFlyToPositionManeuverServer::CableAwareFlyToPositionManeuverServer(
    rclcpp_lifecycle::LifecycleNode * node,
    CombinedDroneAwarenessHandler::SharedPtr combined_drone_awareness_handler,
    const std::string & action_name,
    unsigned int wait_for_execute_poll_ms,
    unsigned int evaluate_done_poll_ms,
    iii_drone::configuration::Configuration::SharedPtr parameters,
    iii_drone::control::TrajectoryGeneratorClient::SharedPtr trajectory_generator_client
) : ManeuverServer(
    node,
    combined_drone_awareness_handler,
    action_name,
    wait_for_execute_poll_ms,
    evaluate_done_poll_ms
),  configuration_(parameters),
    trajectory_generator_client_(trajectory_generator_client) {

    powerline_overview_client_cb_group_ = node->create_callback_group(
        rclcpp::CallbackGroupType::Reentrant
    );
    get_powerline_overview_client_ = node->create_client<iii_drone_interfaces::srv::GetPowerlineOverview>(
        "/mission/powerline_overview_provider/get_powerline_overview",
        rclcpp::ServicesQoS(),
        powerline_overview_client_cb_group_
    );

    EnableTransitFollowingErrorGuard(configuration_);

    createServer<iii_drone_interfaces::action::CableAwareFlyToPosition>();
}

bool CableAwareFlyToPositionManeuverServer::CanExecuteManeuver(
    const Maneuver & maneuver,
    const iii_drone::adapters::CombinedDroneAwarenessAdapter & drone_awareness
) const {
    if (maneuver.maneuver_type() != MANEUVER_TYPE_CABLE_AWARE_FLY_TO_POSITION) {
        RCLCPP_WARN(node()->get_logger(), "CableAwareFlyToPositionManeuverServer::CanExecuteManeuver(): Maneuver type is not CableAwareFlyToPosition");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "maneuver type is not CableAwareFlyToPosition");
        return false;
    }
    if (!isFlightCapableForPositionFlight(drone_awareness)) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::CanExecuteManeuver(): Drone is not flight-capable"
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the aircraft is not armed and flying with a valid position");
        return false;
    }
    if (!drone_awareness.offboard()) {
        logNotOffboard("CableAwareFlyToPositionManeuverServer::CanExecuteManeuver(): Drone is not in offboard mode");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::NOT_IN_CONTROL, "the aircraft is not under offboard (external mode) control");
        return false;
    }

    fly_to_position_maneuver_params_t maneuver_params(maneuver.maneuver_params());
    if (!validateManeuverParameters(maneuver_params)) {
        RCLCPP_WARN(node()->get_logger(), "CableAwareFlyToPositionManeuverServer::CanExecuteManeuver(): Maneuver parameters are invalid");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "maneuver parameters are invalid");
        return false;
    }
    const auto stored_powerline = storedPowerlineOverview();
    if (!stored_powerline.has_value()) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::CanExecuteManeuver(): No stored powerline overview available; rejecting cable-aware fly-to-position"
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::NO_POWERLINE_OVERVIEW, "no stored powerline overview to keep the clearance against");
        return false;
    }
    if (!targetSatisfiesCableClearance(maneuver_params, stored_powerline.value())) {
        return false;
    }
    return true;
}

iii_drone::adapters::CombinedDroneAwarenessAdapter CableAwareFlyToPositionManeuverServer::ExpectedAwarenessAfterExecution(const Maneuver & maneuver) {
    iii_drone::adapters::CombinedDroneAwarenessAdapter awareness_after;
    awareness_after.armed() = true;
    awareness_after.offboard() = true;
    awareness_after.target_adapter() = TargetAdapter();
    awareness_after.target_position_known() = false;
    awareness_after.drone_location() = DRONE_LOCATION_IN_FLIGHT;

    fly_to_position_maneuver_params_t maneuver_params(maneuver.maneuver_params());
    auto cda_handler = awareness_handler();
    point_t target_position_in_world_frame = maneuver_params.transform_target_position(
        configuration_->GetParameter("/tf/world_frame_id").as_string(),
        cda_handler->tf_buffer()
    );
    quaternion_t target_orientation = eulToQuat(euler_angles_t(
        0.0,
        0.0,
        maneuver_params.transform_target_yaw(configuration_->GetParameter("/tf/world_frame_id").as_string(), cda_handler->tf_buffer())
    ));
    awareness_after.state() = State(target_position_in_world_frame, vector_t(0, 0, 0), target_orientation, vector_t(0, 0, 0));
    return awareness_after;
}

maneuver_type_t CableAwareFlyToPositionManeuverServer::maneuver_type() const {
    return MANEUVER_TYPE_CABLE_AWARE_FLY_TO_POSITION;
}

void CableAwareFlyToPositionManeuverServer::startExecution(Maneuver & maneuver) {
    RCLCPP_INFO(node()->get_logger(), "CableAwareFlyToPositionManeuverServer::startExecution(): Starting execution of maneuver.");

    auto cda_handler = awareness_handler();
    fly_to_position_maneuver_params_t maneuver_params(maneuver.maneuver_params());
    State state = cda_handler->GetState();
    point_t target_position_in_world_frame = maneuver_params.transform_target_position(
        configuration_->GetParameter("/tf/world_frame_id").as_string(),
        cda_handler->tf_buffer()
    );
    const double raw_target_yaw_in_world_frame = maneuver_params.transform_target_yaw(
        configuration_->GetParameter("/tf/world_frame_id").as_string(),
        cda_handler->tf_buffer()
    );
    const double target_yaw_in_world_frame = yawClosestTo(
        state.yaw(),
        raw_target_yaw_in_world_frame
    );
    target_reference_ = iii_drone::control::Reference(target_position_in_world_frame, target_yaw_in_world_frame);

    RCLCPP_INFO(
        node()->get_logger(),
        "CableAwareFlyToPositionManeuverServer::startExecution(): Target position=[%.3f, %.3f, %.3f], raw target yaw=%.3f, shortest target yaw=%.3f, current yaw=%.3f, yaw error=%.3f",
        target_position_in_world_frame[0],
        target_position_in_world_frame[1],
        target_position_in_world_frame[2],
        raw_target_yaw_in_world_frame,
        target_yaw_in_world_frame,
        state.yaw(),
        shortestYawError(state.yaw(), target_yaw_in_world_frame)
    );

    if (trajectory_generator_client_->busy()) {
        std::string error_message = "CableAwareFlyToPositionManeuverServer::startExecution(): Trajectory generator client is busy, cannot start execution of maneuver.";
        RCLCPP_FATAL(node()->get_logger(), error_message.c_str());
        throw std::runtime_error(error_message);
    }

    first_iteration_ = true;
    waiting_for_initial_plan_ = false;
    has_failed_ = false;
    {
        std::lock_guard<std::mutex> lock(planning_mutex_);
        planning_anchor_.reset();
        plans_requested_ = 0;
    }
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        terminal_hold_.reset();
        execution_powerline_ = storedPowerlineOverview();
    }
    {
        std::lock_guard<std::mutex> lock(terminal_seed_mutex_);
        terminal_seed_ = consumeTerminalStartReference(maneuver.requestIdentity());
    }
    cda_handler->ClearTarget();
}

Reference CableAwareFlyToPositionManeuverServer::planningAnchor(const State & state) const {
    {
        std::lock_guard<std::mutex> lock(terminal_seed_mutex_);
        if (terminal_seed_) return terminal_seed_->CopyWithNewStamp(node()->now());
    }
    // Hold where the vehicle is, at rest. Until 2026-12-12 the hold followed
    // the measured state (position and velocity) at every update, so the
    // vehicle drifted freely while it planned (0.1 m/s in SIM, the wind's
    // speed in the field), and the plan, computed from where planning began,
    // started up to 0.74 m away: the consumer rejected the jump and the goal
    // was planned again after a bounded stop (N79 SIM: one goal planned four
    // times, 6.2 to 7.4 s each).
    return Reference(state.position(), state.yaw(), vector_t::Zero(), 0.0,
        vector_t::Zero(), 0.0, node()->now());
}

Reference CableAwareFlyToPositionManeuverServer::planningHoldReference() const {
    std::lock_guard<std::mutex> lock(planning_mutex_);
    return planning_anchor_ ? planning_anchor_->CopyWithNewStamp(node()->now())
        : Reference(awareness_handler()->GetState());
}

State CableAwareFlyToPositionManeuverServer::planningStartState(
    const Reference & anchor,
    const State & state
) const {
    const vector_t velocity = anchor.velocity().allFinite() ? anchor.velocity() : vector_t::Zero();
    return State(anchor.position(), velocity, anchor.yaw(), vector_t::Zero(), state.stamp());
}

std::optional<double> CableAwareFlyToPositionManeuverServer::planningAltitudeFloor() const {
    const std::string name = "/control/maneuver_controller/minimum_target_altitude";
    if (!configuration_->HasParameter(name)) return std::nullopt;
    return awareness_handler()->ground_altitude_estimate() +
        configuration_->GetParameter(name).as_double();
}

double CableAwareFlyToPositionManeuverServer::planningTimeLimit() const {
    return getDoubleParameter(configuration_, kPlanningTimeLimitParameter, 0.0);
}

double CableAwareFlyToPositionManeuverServer::planningElapsed() const {
    std::lock_guard<std::mutex> lock(planning_mutex_);
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - planning_started_).count();
}

bool CableAwareFlyToPositionManeuverServer::canCancel() {
    return true;
}

std::optional<ControlledCancellationConfig>
CableAwareFlyToPositionManeuverServer::controlledCancellationConfig() const {
    return controlledCancellationConfigFrom(configuration_);
}

bool CableAwareFlyToPositionManeuverServer::rebaseExecution(
    const State &,
    std::string & reason
) {
    if (trajectory_generator_client_->busy()) {
        reason = "cable-aware trajectory generator is busy";
        return false;
    }
    first_iteration_ = true;
    waiting_for_initial_plan_ = false;
    has_failed_ = false;
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        terminal_hold_.reset();
    }
    reason = "replanned cable-aware flight from stopped state";
    return true;
}

std::optional<ManeuverServer::TransitFollowingErrorPhase>
CableAwareFlyToPositionManeuverServer::transitFollowingErrorPhase() const {
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        if (terminal_hold_) return std::nullopt;
    }
    // The planning hold (before the A* path arrives) is not a transit.
    if (has_failed_ || first_iteration_ || waiting_for_initial_plan_) return std::nullopt;
    return TransitFollowingErrorPhase{"cable-aware path", target_reference_.Load().position()};
}

Reference CableAwareFlyToPositionManeuverServer::computeReference(const State & state) {
    try {
        {
            std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
            if (terminal_hold_) {
                return terminal_hold_->GetReference();
            }
        }
        if (first_iteration_) {
            // Planning is part of the goal's start-up: the vehicle holds the
            // anchor, the plan starts at the anchor, and the stream begins
            // when the plan arrives, continuous with the hold however long
            // the plan took (bounded by the planning time limit).
            const Reference anchor = planningAnchor(state);
            const State plan_start = planningStartState(anchor, state);
            const std::optional<double> altitude_floor = planningAltitudeFloor();
            int plan_number = 0;
            {
                std::lock_guard<std::mutex> lock(planning_mutex_);
                planning_anchor_ = anchor;
                planning_started_ = std::chrono::steady_clock::now();
                plan_number = ++plans_requested_;
            }
            trajectory_generator_client_->Reset(plan_start);
            trajectory_generator_client_->ComputeReferenceTrajectoryAsync(
                plan_start,
                target_reference_,
                true,
                true,
                trajectory_mode_t::cable_aware,
                altitude_floor
            );
            first_iteration_ = false;
            waiting_for_initial_plan_ = true;
            bool seeded = false;
            {
                std::lock_guard<std::mutex> lock(terminal_seed_mutex_);
                seeded = terminal_seed_.has_value();
            }
            // The floor names its ground: the record shows where the ground
            // estimate came from and how old it is.
            std::string floor_text = "the lower terminal";
            if (altitude_floor) {
                char text[64];
                std::snprintf(text, sizeof(text), "z %.2f m = minimum_target_altitude above the ", *altitude_floor);
                floor_text = text + awareness_handler()->GroundEstimateDescription();
            }
            RCLCPP_INFO(  // log: once-per-goal (first iteration; again only after a rebase)
                node()->get_logger(),
                "CableAwareFlyToPositionManeuverServer::computeReference(): Launched initial cable-aware A* request %d for request %s; holding %s at [%.3f, %.3f, %.3f] (yaw %.3f) until the trajectory is available; the plan starts there (altitude floor %s, planning time limit %.1f s).",
                plan_number,
                current_maneuver().Load().requestIdentity().c_str(),
                seeded ? "the predecessor's terminal rest command" : "the measured position at rest",
                anchor.position().x(), anchor.position().y(), anchor.position().z(), anchor.yaw(),
                floor_text.c_str(),
                planningTimeLimit()
            );
            return planningHoldReference();
        }

        if (waiting_for_initial_plan_) {
            if (!trajectory_generator_client_->done()) {
                const double limit_s = planningTimeLimit();
                const double elapsed_s = planningElapsed();
                if (limit_s > 0.0 && elapsed_s > limit_s + kPlanningResponseAllowanceS) {
                    char buffer[400];
                    std::snprintf(buffer, sizeof(buffer),
                        "the initial cable-aware trajectory did not arrive within %.1f s (the %.1f s "
                        "planning time limit, %s, plus %.1f s for the request); the trajectory "
                        "generator did not answer",
                        elapsed_s, limit_s, kPlanningTimeLimitParameter, kPlanningResponseAllowanceS);
                    noteAndPublishFailure(iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED, buffer);
                    throw std::runtime_error(buffer);
                }
                RCLCPP_DEBUG(
                    node()->get_logger(),
                    "CableAwareFlyToPositionManeuverServer::computeReference(): Waiting for initial cable-aware trajectory; holding."
                );
                return planningHoldReference();
            }
            const double elapsed_s = planningElapsed();
            if (!trajectory_generator_client_->lastRequestSucceeded()) {
                char buffer[120];
                std::snprintf(buffer, sizeof(buffer),
                    "initial cable-aware trajectory generation failed after %.2f s: ", elapsed_s);
                const std::string reason = buffer + trajectory_generator_client_->lastErrorMessage();
                const std::string code = trajectory_generator_client_->lastErrorCode();
                noteAndPublishFailure(code.empty() ? iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED : code, reason);
                throw std::runtime_error(reason);
            }
            waiting_for_initial_plan_ = false;
            {
                std::lock_guard<std::mutex> lock(terminal_seed_mutex_);
                terminal_seed_.reset();
            }
            int plan_number = 0;
            {
                std::lock_guard<std::mutex> lock(planning_mutex_);
                plan_number = plans_requested_;
            }
            const std::string summary = trajectory_generator_client_->lastPlanSummary();
            if (elapsed_s > kSlowPlanningWarnS) {
                RCLCPP_WARN(  // log: edge waiting_for_initial_plan_ (once per plan)
                    node()->get_logger(),
                    "CableAwareFlyToPositionManeuverServer::computeReference(): Initial cable-aware trajectory %d for request %s ready after %.3f s, slower than %.1f s (the vehicle held its anchor meanwhile); streaming planned references. Plan: %s",
                    plan_number, current_maneuver().Load().requestIdentity().c_str(), elapsed_s,
                    kSlowPlanningWarnS, summary.empty() ? "no summary" : summary.c_str());
            } else {
                RCLCPP_INFO(  // log: edge waiting_for_initial_plan_ (once per plan)
                    node()->get_logger(),
                    "CableAwareFlyToPositionManeuverServer::computeReference(): Initial cable-aware trajectory %d for request %s ready after %.3f s; streaming planned references. Plan: %s",
                    plan_number, current_maneuver().Load().requestIdentity().c_str(), elapsed_s,
                    summary.empty() ? "no summary" : summary.c_str());
            }
        } else if (trajectory_generator_client_->done() && !trajectory_generator_client_->lastRequestSucceeded()) {
            const std::string reason = "Cable-aware trajectory update failed: " +
                trajectory_generator_client_->lastErrorMessage();
            const std::string code = trajectory_generator_client_->lastErrorCode();
            noteAndPublishFailure(code.empty() ? iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED : code, reason);
            throw std::runtime_error(reason);
        }

        const ReferenceTrajectory trajectory = trajectory_generator_client_->GetReferenceTrajectory();
        if (trajectory.references().empty()) {
            throw std::runtime_error("Cable-aware trajectory response contained no references.");
        }

        Reference ref = trajectory.references().front();

        // The planner's stationary nominal endpoint is the only entry to the
        // bounded terminal correction. Transit and cable-relative control
        // retain their existing reference generation.
        const bool terminal_reference =
            (ref.position() - target_reference_->position()).norm() <= 1.0e-4 &&
            ref.velocity().allFinite() && ref.velocity().norm() <= 1.0e-5 &&
            ref.acceleration().allFinite() && ref.acceleration().norm() <= 1.0e-5 &&
            std::isfinite(ref.yaw_rate()) && std::abs(ref.yaw_rate()) <= 1.0e-5 &&
            std::isfinite(ref.yaw_acceleration()) &&
            std::abs(ref.yaw_acceleration()) <= 1.0e-5;
        // A vehicle still farther than the transit following-error limit
        // from the endpoint keeps the nominal endpoint (the guard watches).
        if (terminal_reference && execution_powerline_ &&
            !transitFollowingErrorDefersTerminalStart(state, ref)) {
            const auto powerline = *execution_powerline_;
            auto clearance = [this, powerline](const point_t & point) {
                double minimum = std::numeric_limits<double>::infinity();
                for (const auto & line : powerline.single_line_adapters()) {
                    minimum = std::min(minimum, distanceToCable(point, powerline, line));
                }
                return minimum;
            };
            // The hold (and the Hover that adopts it) reads the clearance and
            // the arrival tolerance at every evaluation.
            const auto configuration = configuration_;
            auto hold = std::make_shared<TerminalTrackingHold>(
                target_reference_, awareness_handler(), node()->get_clock(),
                std::move(clearance),
                [configuration] {
                    return getDoubleParameter(configuration,
                        "/control/trajectory_generator/cable_aware_clearance_m", 1.0);
                },
                [configuration] {
                    return configuration->GetParameter(
                        "/control/maneuver_controller/reached_position_euclidean_distance_threshold"
                    ).as_double();
                }
            );
            {
                std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
                terminal_hold_ = hold;
            }
            std::static_pointer_cast<HoverManeuverServer>(
                registered_maneuvers().at(MANEUVER_TYPE_HOVER))
                ->AdoptTerminalHold(hold, current_maneuver().Load().requestIdentity());
            return hold->GetReference();
        }

        if (!trajectory_generator_client_->busy()) {
            trajectory_generator_client_->ComputeReferenceTrajectoryAsync(
                state,
                target_reference_,
                false,
                false,
                trajectory_mode_t::cable_aware
            );
        } else {
            RCLCPP_DEBUG(
                node()->get_logger(),
                "CableAwareFlyToPositionManeuverServer::computeReference(): Cable-aware trajectory update still running; reusing latest cable-aware reference."
            );
        }

        return ref;
    } catch (std::runtime_error & e) {
        // A planning failure noted its own code above; anything else is generic.
        noteFailure(iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED, e.what());
        RCLCPP_ERROR(node()->get_logger(), "CableAwareFlyToPositionManeuverServer::computeReference() [reason_code=%s]: %s",  // log: once-per-goal (the maneuver fails)
            noted_failure().code.c_str(), e.what());
        has_failed_ = true;
        return Reference(state);
    }
}

bool CableAwareFlyToPositionManeuverServer::hasSucceeded(Maneuver &) {
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        if (terminal_hold_ && terminal_hold_->phase() != TerminalTrackingHold::Phase::Tracking) {
            return false;
        }
    }
    auto cda_handler = awareness_handler();
    State state = cda_handler->GetState();
    double distance = (state.position() - target_reference_->position()).norm();
    double yaw_error = std::abs(shortestYawError(state.yaw(), target_reference_->yaw()));
    bool succeeded = distance < configuration_->GetParameter("/control/maneuver_controller/reached_position_euclidean_distance_threshold").as_double()
        && yaw_error < configuration_->GetParameter("/control/maneuver_controller/reached_yaw_error_threshold").as_double();
    if (succeeded) {
        RCLCPP_INFO(node()->get_logger(), "CableAwareFlyToPositionManeuverServer::hasSucceeded(): distance=%.3f, yaw_error=%.3f", distance, yaw_error);
    }
    return succeeded;
}

bool CableAwareFlyToPositionManeuverServer::hasFailed(Maneuver &) {
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        if (terminal_hold_ &&
            (terminal_hold_->phase() == TerminalTrackingHold::Phase::Degraded ||
             terminal_hold_->phase() == TerminalTrackingHold::Phase::Unrecoverable)) {
            noteFailure(terminal_hold_->failureCode(), terminal_hold_->failureReason());
        RCLCPP_ERROR(node()->get_logger(),
            "CableAware terminal tracking failed [reason_code=%s]: %s",
            terminal_hold_->failureCode().c_str(), terminal_hold_->failureReason().c_str());
            return true;
        }
    }
    auto cda_handler = awareness_handler();
    const auto drone_awareness = cda_handler->adapter();
    if (!isFlightCapableForPositionFlight(drone_awareness)) {
        noteFailure(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the vehicle is no longer flight-capable (not armed, not in flight or gripper not open)");
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::hasFailed(): Drone is not flight-capable (location=%d, armed=%d, gripper_open=%d)",
            static_cast<int>(drone_awareness.drone_location()),
            drone_awareness.armed(),
            drone_awareness.gripper_open()
        );
        return true;
    }
    if (!cda_handler->offboard()) {
        noteNotInControl();
        logNotOffboard("CableAwareFlyToPositionManeuverServer::hasFailed(): Drone is not in offboard mode");
        return true;
    }
    if (!cda_handler->armed()) {
        noteFailure(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the vehicle was disarmed");
        RCLCPP_WARN(node()->get_logger(), "CableAwareFlyToPositionManeuverServer::hasFailed(): Drone is not armed");
        return true;
    }
    if (has_failed_) {
        RCLCPP_WARN(node()->get_logger(), "CableAwareFlyToPositionManeuverServer::hasFailed(): Maneuver failed flag is set");
        return true;
    }
    return false;
}

std::shared_ptr<void> CableAwareFlyToPositionManeuverServer::getFeedback(Maneuver &) {
    auto feedback = std::make_shared<iii_drone_interfaces::action::CableAwareFlyToPosition::Feedback>();
    ReferenceTrajectory reference_trajectory = trajectory_generator_client_->GetReferenceTrajectory();
    ReferenceTrajectoryAdapter reference_trajectory_adapter(reference_trajectory);
    feedback->planned_path = reference_trajectory_adapter.ToPathMsg(configuration_->GetParameter("/tf/world_frame_id").as_string());
    feedback->vehicle_pose = StateAdapter(awareness_handler()->GetState()).ToPoseStampedMsg(configuration_->GetParameter("/tf/world_frame_id").as_string());
    return std::static_pointer_cast<void>(feedback);
}

void CableAwareFlyToPositionManeuverServer::publishResultAndFinalize(
    Maneuver & maneuver,
    maneuver_result_type_t maneuver_result_type
) {
    auto result = std::make_shared<iii_drone_interfaces::action::CableAwareFlyToPosition::Result>();
    // Why it did not succeed: the stable code and message (empty on success).
    fillResultReason(*result);
    auto goal_handle = std::static_pointer_cast<GoalHandleCableAwareFlyToPosition>(maneuver.goal_handle());

    switch (maneuver_result_type) {
        case MANEUVER_RESULT_TYPE_SUCCEED:
            result->success = true;
            result->target_reference = ReferenceAdapter(target_reference_).ToMsg();
            goal_handle->succeed(result);
            break;
        case MANEUVER_RESULT_TYPE_ABORT:
            result->success = false;
            result->target_reference = ReferenceAdapter(target_reference_).ToMsg();
            goal_handle->abort(result);
            break;
        case MANEUVER_RESULT_TYPE_CANCEL:
            result->success = false;
            result->target_reference = ReferenceAdapter(
                controlledCancellationFinalReference().value_or(target_reference_.Load())
            ).ToMsg();
            goal_handle->canceled(result);
            break;
    }
}

void CableAwareFlyToPositionManeuverServer::registerReferenceCallbackOnSuccess(const Maneuver & maneuver) {
    // registered_maneuvers() returns a copy: take the server within this
    // statement, never an iterator into the temporary map.
    std::shared_ptr<HoverManeuverServer> hover_maneuver_server = std::static_pointer_cast<HoverManeuverServer>(
        registered_maneuvers().at(MANEUVER_TYPE_HOVER));
    std::shared_ptr<TerminalTrackingHold> hold;
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        hold = terminal_hold_;
    }
    if (hold) {
        hover_maneuver_server->AdoptTerminalHold(std::move(hold), maneuver.requestIdentity());
    } else {
        hover_maneuver_server->Update(target_reference_);
    }
    registerCallback(std::bind(&HoverManeuverServer::GetReference, hover_maneuver_server, std::placeholders::_1));
}

bool CableAwareFlyToPositionManeuverServer::validateManeuverParameters(const fly_to_position_maneuver_params_t & maneuver_params) const {
    auto cda_handler = awareness_handler();
    point_t target_position_in_world_frame;
    try {
        target_position_in_world_frame = maneuver_params.transform_target_position(
            configuration_->GetParameter("/tf/world_frame_id").as_string(),
            cda_handler->tf_buffer()
        );
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::validateManeuverParameters(): Could not transform target from frame '%s': %s",
            maneuver_params.frame_id.c_str(),
            ex.what()
        );
        return false;
    }
    if (maneuver_params.ignore_altitude) {
        RCLCPP_INFO(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::validateManeuverParameters(): Minimum target altitude check bypassed by goal"
        );
        return true;
    }
    // The ground estimate is where the vehicle last rested on the ground
    // (GroundAltitudeEstimator): Core has no terrain under the target.
    const double ground = cda_handler->ground_altitude_estimate();
    const double minimum = configuration_->GetParameter("/control/maneuver_controller/minimum_target_altitude").as_double();
    const double target_height = target_position_in_world_frame[2] - ground;
    bool target_position_valid = target_height >= minimum;
    if (!target_position_valid) {
        const std::string ground_source = cda_handler->GroundEstimateDescription();
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::validateManeuverParameters(): Target altitude %.3f m above ground estimate %.3f m is below minimum %.3f m (target z %.3f m); %s",
            target_height,
            ground,
            minimum,
            target_position_in_world_frame[2],
            ground_source.c_str()
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::BELOW_MINIMUM_ALTITUDE,
            "the target z %.2f m is %.2f m above the ground estimate %.2f m, below the minimum of %.2f m; %s",
            target_position_in_world_frame[2], target_height, ground, minimum, ground_source.c_str());
    }
    return target_position_valid;
}

bool CableAwareFlyToPositionManeuverServer::hasStoredPowerlineOverview() const {
    return storedPowerlineOverview().has_value();
}

std::optional<PowerlineAdapter> CableAwareFlyToPositionManeuverServer::storedPowerlineOverview() const {
    if (!get_powerline_overview_client_) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::hasStoredPowerlineOverview(): Powerline overview client is not initialized."
        );
        return std::nullopt;
    }

    if (!get_powerline_overview_client_->wait_for_service(std::chrono::milliseconds(500))) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::hasStoredPowerlineOverview(): Stored powerline overview service is unavailable."
        );
        return std::nullopt;
    }

    auto request = std::make_shared<iii_drone_interfaces::srv::GetPowerlineOverview::Request>();
    auto future = get_powerline_overview_client_->async_send_request(request);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);

    while (rclcpp::ok() && future.wait_for(std::chrono::milliseconds(20)) != std::future_status::ready) {
        if (std::chrono::steady_clock::now() >= deadline) {
            RCLCPP_WARN(
                node()->get_logger(),
                "CableAwareFlyToPositionManeuverServer::hasStoredPowerlineOverview(): Timed out waiting for stored powerline overview."
            );
            return std::nullopt;
        }
    }

    if (future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::hasStoredPowerlineOverview(): Stored powerline overview request did not complete."
        );
        return std::nullopt;
    }

    auto response = future.get();
    if (!response->success) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::hasStoredPowerlineOverview(): Stored powerline overview provider returned success=false."
        );
        return std::nullopt;
    }
    if (response->stored_powerline.lines.empty()) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::hasStoredPowerlineOverview(): Stored powerline overview has no lines."
        );
        return std::nullopt;
    }

    RCLCPP_DEBUG(
        node()->get_logger(),
        "CableAwareFlyToPositionManeuverServer::hasStoredPowerlineOverview(): Stored powerline overview available with %zu line(s).",
        response->stored_powerline.lines.size()
    );
    return PowerlineAdapter(response->stored_powerline);
}

bool CableAwareFlyToPositionManeuverServer::targetSatisfiesCableClearance(
    const fly_to_position_maneuver_params_t & maneuver_params,
    const PowerlineAdapter & powerline
) const {
    auto cda_handler = awareness_handler();
    point_t target_position_in_world_frame;
    try {
        target_position_in_world_frame = maneuver_params.transform_target_position(
            configuration_->GetParameter("/tf/world_frame_id").as_string(),
            cda_handler->tf_buffer()
        );
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::targetSatisfiesCableClearance(): Could not transform target from frame '%s': %s",
            maneuver_params.frame_id.c_str(),
            ex.what()
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID,
            "the target cannot be transformed from frame '%s' into the world frame: %s",
            maneuver_params.frame_id.c_str(), ex.what());
        return false;
    }

    const double clearance_m = getDoubleParameter(
        configuration_,
        "/control/trajectory_generator/cable_aware_clearance_m",
        1.0
    );
    if (!configuration_->HasParameter("/control/trajectory_generator/cable_aware_clearance_m")) {
        RCLCPP_WARN_ONCE(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::targetSatisfiesCableClearance(): Missing /control/trajectory_generator/cable_aware_clearance_m in maneuver configuration; using fallback 1.000 m. Check node parameter bundle wiring."
        );
    }
    double minimum_distance_m = std::numeric_limits<double>::infinity();
    int closest_line_id = -1;
    for (const auto & line : powerline.single_line_adapters()) {
        const double distance_m = distanceToCable(target_position_in_world_frame, powerline, line);
        if (distance_m < minimum_distance_m) {
            minimum_distance_m = distance_m;
            closest_line_id = line.id();
        }
    }

    // The target is where the terminal hold holds the vehicle. The hold
    // fails once the measured position is not at least the clearance plus
    // cable_clearance::kPlanningMarginM (1 mm) from every conductor, and the
    // vehicle counts as arrived anywhere within the arrival tolerance of the
    // target. So the whole arrival ball must lie outside the clearance: a
    // target closer than that is refused here, at once, instead of failing
    // the hold on ordinary arrival error (N76 SIM 2026-12-12: a target
    // 2.023 m from conductor 4 at a 2.0 m clearance; the vehicle arrived
    // 0.055 m off it, 1.989 m from the conductor, and the hold failed 14 s in).
    const double arrival_tolerance_m = configuration_->GetParameter(
        "/control/maneuver_controller/reached_position_euclidean_distance_threshold").as_double();
    const double required_m = clearance_m + std::max(0.0, arrival_tolerance_m) +
        iii_drone::control::cable_clearance::kPlanningMarginM;
    if (minimum_distance_m < required_m) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableAwareFlyToPositionManeuverServer::targetSatisfiesCableClearance(): Rejecting target [%.4f, %.4f, %.4f]; nearest stored conductor id=%d distance=%.4f m is below the required %.4f m (cable clearance %.3f m + arrival tolerance %.3f m + 1 mm terminal-hold margin)",
            target_position_in_world_frame.x(),
            target_position_in_world_frame.y(),
            target_position_in_world_frame.z(),
            closest_line_id,
            minimum_distance_m,
            required_m,
            clearance_m,
            arrival_tolerance_m
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_TOO_CLOSE_TO_CONDUCTOR,
            "the target is %.4f m from conductor %d; a cable-aware target must be at least %.4f m from every conductor "
            "(the %.3f m cable clearance + the %.3f m arrival tolerance + 1 mm terminal-hold margin)",
            minimum_distance_m, closest_line_id, required_m, clearance_m, arrival_tolerance_m);
        return false;
    }

    return true;
}

Eigen::Vector3d CableAwareFlyToPositionManeuverServer::cableDirection(
    const PowerlineAdapter & powerline,
    const SingleLineAdapter & line
) const {
    // As the planner (CableAwareTrajectoryPlanner::lineDirection): the
    // projection plane's normal, horizontal, in double precision.
    if (const auto direction = iii_drone::control::cable_clearance::HorizontalUnitDirection(
            powerline.projection_plane().normal)) {
        return *direction;
    }
    const Eigen::Vector3d line_x = iii_drone::math::quatToMat(line.quaternion()).col(0).cast<double>();
    if (!(line_x.norm() > 1.0e-6)) {
        return Eigen::Vector3d::UnitX();
    }
    return line_x.normalized();
}

double CableAwareFlyToPositionManeuverServer::distanceToCable(
    const point_t & point,
    const PowerlineAdapter & powerline,
    const SingleLineAdapter & line
) const {
    return iii_drone::control::cable_clearance::DistanceToLine(
        point.cast<double>(), line.position().cast<double>(), cableDirection(powerline, line));
}
