/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_core/control/maneuver/fly_to_position_maneuver_server.hpp>

#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>

#include <cmath>
#include <utility>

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

constexpr double kFinalReferencePositionToleranceM = 1.0e-3;
constexpr double kFinalReferenceYawToleranceRad = 1.0e-3;
constexpr double kFinalReferenceVelocityToleranceMps = 1.0e-3;
constexpr double kFinalReferenceYawRateToleranceRadps = 1.0e-3;
constexpr double kFinalReferenceAccelerationToleranceMps2 = 1.0e-3;
constexpr double kFinalReferenceYawAccelerationToleranceRadps2 = 1.0e-3;
constexpr double kBlendStartReferenceMaxAgeS = 2.0;

bool isFlightCapableForPositionFlight(const CombinedDroneAwarenessAdapter & awareness) {
    return awareness.in_flight() || (
        awareness.armed()
        && awareness.on_cable()
        && awareness.gripper_open()
    );
}

}  // namespace

/*****************************************************************************/
// Implementation
/*****************************************************************************/

FlyToPositionManeuverServer::FlyToPositionManeuverServer(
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

    stored_powerline_overview_ = std::make_shared<StoredPowerlineOverviewReader>(node);

    EnableTransitFollowingErrorGuard(configuration_);

    createServer<iii_drone_interfaces::action::FlyToPosition>();

}

void FlyToPositionManeuverServer::RegisterBlendReferenceAppliedCallback(
    std::function<bool(const std::string &)> callback
) {
    blend_reference_applied_ = std::move(callback);
}

bool FlyToPositionManeuverServer::CanExecuteManeuver(
    const Maneuver & maneuver,
    const iii_drone::adapters::CombinedDroneAwarenessAdapter & drone_awareness
) const {

    if (maneuver.maneuver_type() != MANEUVER_TYPE_FLY_TO_POSITION) {
        RCLCPP_WARN(
            node()->get_logger(),
            "FlyToPositionManeuverServer::CanExecuteManeuver(): Maneuver type is not FlyToPosition"
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "maneuver type is not FlyToPosition");
        return false;
    }

    if (!isFlightCapableForPositionFlight(drone_awareness)) {
        RCLCPP_WARN(
            node()->get_logger(),
            "FlyToPositionManeuverServer::CanExecuteManeuver(): Drone is not flight-capable"
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the aircraft is not armed and flying with a valid position");
        return false;
    }

    if (!drone_awareness.offboard()) {
        logNotOffboard("FlyToPositionManeuverServer::CanExecuteManeuver(): Drone is not in offboard mode");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::NOT_IN_CONTROL, "the aircraft is not under offboard (external mode) control");
        return false;
    }

    fly_to_position_maneuver_params_t fly_to_position_maneuver_params(maneuver.maneuver_params());

    bool maneuver_params_valid = validateManeuverParameters(fly_to_position_maneuver_params);

    if (!maneuver_params_valid) {
        RCLCPP_WARN(
            node()->get_logger(),
            "FlyToPositionManeuverServer::CanExecuteManeuver(): Maneuver parameters are invalid"
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "maneuver parameters are invalid");
        return false;
    }

    return straightPathClearOfStoredConductors(fly_to_position_maneuver_params, drone_awareness);

}

bool FlyToPositionManeuverServer::straightPathClearOfStoredConductors(
    const fly_to_position_maneuver_params_t & maneuver_params,
    const CombinedDroneAwarenessAdapter & drone_awareness
) const {
    // Read at use: an operator change applies to the next goal.
    const double guard_m = configuration_->GetParameter(
        "/control/maneuver_controller/straight_path_min_cable_distance_m").as_double();
    if (!(guard_m > 0.0)) {
        return true;
    }
    point_t target_position_in_world_frame;
    try {
        target_position_in_world_frame = maneuver_params.transform_target_position(
            configuration_->GetParameter("/tf/world_frame_id").as_string(),
            awareness_handler()->tf_buffer());
    } catch (const tf2::TransformException & error) {
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID,
            "the target cannot be transformed into the world frame for the conductor guard: %s",
            error.what());
        return false;
    }
    std::string skipped_reason;
    const auto rejection = stored_powerline_overview_->CheckStraightLeg(
        drone_awareness.state().position(), target_position_in_world_frame, guard_m, skipped_reason);
    if (!rejection) {
        if (!skipped_reason.empty()) {
            RCLCPP_DEBUG(node()->get_logger(),
                "FlyToPosition: straight-path conductor guard skipped: %s", skipped_reason.c_str());
        }
        return true;
    }
    iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::STRAIGHT_PATH_CONDUCTOR_GUARD, "%s", rejection->c_str());
    return false;
}

iii_drone::adapters::CombinedDroneAwarenessAdapter FlyToPositionManeuverServer::ExpectedAwarenessAfterExecution(const Maneuver &maneuver) {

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

    quaternion_t target_orientation = eulToQuat(
        euler_angles_t(
            0.0, 
            0.0, 
            maneuver_params.transform_target_yaw(
                configuration_->GetParameter("/tf/world_frame_id").as_string(),
                cda_handler->tf_buffer()
            )
        )
    );

    awareness_after.state() = State(
        target_position_in_world_frame,
        vector_t(0,0,0),
        target_orientation,
        vector_t(0,0,0)
    );

    return awareness_after;

}

maneuver_type_t FlyToPositionManeuverServer::maneuver_type() const {
    return MANEUVER_TYPE_FLY_TO_POSITION;
}

void FlyToPositionManeuverServer::startExecution(Maneuver & maneuver) {

    std::lock_guard<std::mutex> reference_generation_lock(reference_generation_mutex_);

    RCLCPP_DEBUG(
        node()->get_logger(),
        "FlyToPositionManeuverServer::startExecution(): Starting execution of maneuver."
    );

    auto cda_handler = awareness_handler();

    fly_to_position_maneuver_params_t fly_to_position_maneuver_params(maneuver.maneuver_params());

    State state = cda_handler->GetState();

    // RCLCPP_DEBUG(node()->get_logger(), "FlyToPositionManeuverServer::startExecution(): State: %f, %f, %f, %f", state.position()[0], state.position()[1], state.position()[2], state.yaw());

    point_t target_position_in_world_frame = fly_to_position_maneuver_params.transform_target_position(
        configuration_->GetParameter("/tf/world_frame_id").as_string(),
        cda_handler->tf_buffer()
    );

    // RCLCPP_DEBUG(node()->get_logger(), "FlyToPositionManeuverServer::startExecution(): Target position in world frame: %f, %f, %f", target_position_in_world_frame[0], target_position_in_world_frame[1], target_position_in_world_frame[2]);

    const double raw_target_yaw_in_world_frame = fly_to_position_maneuver_params.transform_target_yaw(
        configuration_->GetParameter("/tf/world_frame_id").as_string(),
        cda_handler->tf_buffer()
    );
    const double target_yaw_in_world_frame = yawClosestTo(
        state.yaw(),
        raw_target_yaw_in_world_frame
    );

    // RCLCPP_DEBUG(node()->get_logger(), "FlyToPositionManeuverServer::startExecution(): Target yaw in world frame: %f", target_yaw_in_world_frame);

    target_reference_ = iii_drone::control::Reference(
        target_position_in_world_frame,
        target_yaw_in_world_frame
    );

    RCLCPP_INFO(
        node()->get_logger(),
        "fly_to_position started: target [%.3f, %.3f, %.3f] m, raw target yaw %.3f rad, shortest target yaw %.3f rad, current yaw %.3f rad, yaw error %.3f rad",
        target_position_in_world_frame[0],
        target_position_in_world_frame[1],
        target_position_in_world_frame[2],
        raw_target_yaw_in_world_frame,
        target_yaw_in_world_frame,
        state.yaw(),
        shortestYawError(state.yaw(), target_yaw_in_world_frame)
    );

    if (trajectory_generator_client_->busy()) {

        std::string error_message = "FlyToPositionManeuverServer::startExecution(): Trajectory generator client is busy, cannot start execution of maneuver.";

        RCLCPP_FATAL(node()->get_logger(), error_message.c_str());

        throw std::runtime_error(error_message);

    }

    first_iteration_ = true;
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        terminal_hold_.reset();
    }
    has_failed_ = false;
    active_blend_to_next_ = fly_to_position_maneuver_params.blend_to_next;
    active_completion_position_tolerance_m_ =
        fly_to_position_maneuver_params.completion_position_tolerance_m;
    maneuver_start_time_ = node()->now();
    threshold_reached_logged_ = false;
    final_reference_streamed_logged_ = false;
    success_timing_logged_ = false;

    Reference blend_start_reference;
    // Take the blended predecessor's start before clearing its latest
    // streamed reference: the handover continues from where it is now.
    const bool has_blend_start = consumePendingBlendStartReference(blend_start_reference);
    {
        std::lock_guard<std::mutex> lock(blend_mutex_);
        latest_streamed_reference_.reset();
        blend_completion_reference_.reset();
        initial_blend_start_reference_.reset();
    }
    if (has_blend_start) {
        std::lock_guard<std::mutex> lock(blend_mutex_);
        initial_blend_start_reference_ = blend_start_reference;
        latest_streamed_reference_ = blend_start_reference;
        RCLCPP_DEBUG(
            node()->get_logger(),
            "FlyToPositionManeuverServer::startExecution(): Consuming pending blend start reference. position=[%.3f, %.3f, %.3f], yaw=%.3f, velocity=[%.3f, %.3f, %.3f], yaw_rate=%.3f, acceleration=[%.3f, %.3f, %.3f], yaw_acceleration=%.3f",
            blend_start_reference.position()(0),
            blend_start_reference.position()(1),
            blend_start_reference.position()(2),
            blend_start_reference.yaw(),
            blend_start_reference.velocity()(0),
            blend_start_reference.velocity()(1),
            blend_start_reference.velocity()(2),
            blend_start_reference.yaw_rate(),
            blend_start_reference.acceleration()(0),
            blend_start_reference.acceleration()(1),
            blend_start_reference.acceleration()(2),
            blend_start_reference.yaw_acceleration()
        );
    }
    if (const auto terminal_seed = consumeTerminalStartReference(maneuver.requestIdentity())) {
        if (active_blend_to_next_) {
            has_failed_ = true;
            RCLCPP_ERROR(node()->get_logger(),
                "FlyToPosition: a terminal hold cannot seed a blended goal");
            return;
        }
        std::lock_guard<std::mutex> lock(blend_mutex_);
        initial_blend_start_reference_ = *terminal_seed;
        latest_streamed_reference_ = *terminal_seed;
    }

    cda_handler->ClearTarget();

}

bool FlyToPositionManeuverServer::canCancel() {
    return true;
}

std::optional<ControlledCancellationConfig>
FlyToPositionManeuverServer::controlledCancellationConfig() const {
    return controlledCancellationConfigFrom(configuration_);
}

Reference FlyToPositionManeuverServer::initializationReference(const State & state) const {
    const rclcpp::Time now = node()->now();
    const auto terminal_initialization = ManeuverServer::initializationReference(state);
    if (terminal_initialization.position().allFinite() &&
        terminal_initialization.velocity().allFinite() &&
        terminal_initialization.acceleration().allFinite()) {
        return terminal_initialization.CopyWithNewStamp(now);
    }
    {
        std::lock_guard<std::mutex> lock(blend_mutex_);
        double age_s = 0.0;
        if (hasFreshPendingBlendStartReferenceLocked(now, age_s)) {
            return blendStartReferenceLocked(now).CopyWithNans();
        }
        if (pending_blend_start_reference_) {
            RCLCPP_DEBUG(
                node()->get_logger(),
                "FlyToPositionManeuverServer::initializationReference(): Ignoring stale pending blend reference. age=%.3f s",
                age_s
            );
        }
    }
    return ManeuverServer::initializationReference(state);
}

bool FlyToPositionManeuverServer::rebaseExecution(
    const State & stopped_state,
    std::string & reason
) {
    std::lock_guard<std::mutex> generation_lock(reference_generation_mutex_);
    if (trajectory_generator_client_->busy()) {
        reason = "trajectory generator is busy";
        return false;
    }
    const Reference anchor(stopped_state);
    first_iteration_ = true;
    has_failed_ = false;
    maneuver_start_time_ = node()->now();
    {
        std::lock_guard<std::mutex> blend_lock(blend_mutex_);
        initial_blend_start_reference_ = anchor;
        latest_streamed_reference_ = anchor;
        blend_completion_reference_.reset();
    }
    reason = "replanned fly-to-position from stopped state";
    return true;
}

Reference FlyToPositionManeuverServer::computeReference(const State & state) {

    std::lock_guard<std::mutex> reference_generation_lock(reference_generation_mutex_);
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        if (terminal_hold_) return terminal_hold_->GetReference();
    }

    const bool reset = first_iteration_;
    const bool set_reference = first_iteration_;
    Reference target_reference = target_reference_;

    RCLCPP_DEBUG(
        node()->get_logger(),
        "FlyToPositionManeuverServer::computeReference(): Using interpolation"
    );

    Reference ref;
    
    try {
        std::optional<Reference> computation_start_reference;
        {
            std::lock_guard<std::mutex> lock(blend_mutex_);
            if (first_iteration_ && initial_blend_start_reference_) {
                computation_start_reference = *initial_blend_start_reference_;
                initial_blend_start_reference_.reset();
            }
        }
        if (computation_start_reference) {
            RCLCPP_DEBUG(
                node()->get_logger(),
                "FlyToPositionManeuverServer::computeReference(): Generating blended interpolation from full start reference. acceleration=[%.3f, %.3f, %.3f], yaw_acceleration=%.3f",
                computation_start_reference->acceleration()(0),
                computation_start_reference->acceleration()(1),
                computation_start_reference->acceleration()(2),
                computation_start_reference->yaw_acceleration()
            );
            ref = trajectory_generator_client_->ComputeReference(
                *computation_start_reference,
                target_reference,
                set_reference,
                reset,
                trajectory_mode_t::positional
            );
        } else {
            ref = trajectory_generator_client_->ComputeReference(
                state,
                target_reference,
                set_reference,
                reset,
                trajectory_mode_t::positional
            );
        }
    } catch (std::runtime_error & e) {
        noteFailure(iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED, std::string("trajectory interpolation failed: ") + e.what());
        RCLCPP_ERROR(  // log: once-per-goal (the maneuver fails)
            node()->get_logger(),
            "FlyToPositionManeuverServer::computeReference() [reason_code=%s]: %s",
            noted_failure().code.c_str(),
            e.what()
        );

        has_failed_ = true;
        
        ref = Reference(state,true,true);
    }

    if (first_iteration_) {

        first_iteration_ = false;

    }

    storeLatestStreamedReference(ref);

    // The nominal interpolation must have reached its original stationary
    // endpoint before correction begins.
    // The normal FTP contract has no CableAware clearance envelope.
    // A vehicle still farther than the transit following-error limit from
    // that endpoint keeps the nominal endpoint (the guard keeps watching).
    if (!has_failed_ && !active_blend_to_next_ &&
        interpolationFinalReferenceStreamed(target_reference_) &&
        (ref.position() - target_reference_->position()).norm() <= kFinalReferencePositionToleranceM &&
        ref.velocity().norm() <= kFinalReferenceVelocityToleranceMps &&
        ref.acceleration().norm() <= kFinalReferenceAccelerationToleranceMps2 &&
        !transitFollowingErrorDefersTerminalStart(state, ref)) {
        auto limits = TerminalPositionTrackingController::Limits{};
        limits.arrival_tolerance_m = active_completion_position_tolerance_m_ > 0.0
            ? active_completion_position_tolerance_m_
            : configuration_->GetParameter(
                "/control/maneuver_controller/reached_position_euclidean_distance_threshold").as_double();
        auto hold = std::make_shared<TerminalTrackingHold>(
            target_reference_, awareness_handler(), node()->get_clock(),
            TerminalTrackingHold::Clearance{}, 0.0, limits);
        {
            std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
            terminal_hold_ = hold;
        }
        auto hover = std::static_pointer_cast<HoverManeuverServer>(
            registered_maneuvers().at(MANEUVER_TYPE_HOVER));
        hover->AdoptTerminalHold(hold, current_maneuver().Load().requestIdentity());
        RCLCPP_INFO(node()->get_logger(),  // log: once-per-goal (terminal tracking starts once)
            "FlyToPosition terminal tracking started: nominal error %.3f m, correction authority %.3f m",
            (state.position() - target_reference_->position()).norm(), limits.max_offset_m);
        return hold->GetReference();
    }

    return ref;

}

std::optional<ManeuverServer::TransitFollowingErrorPhase>
FlyToPositionManeuverServer::transitFollowingErrorPhase() const {
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        // The terminal hold has its own authority and clearance checks.
        if (terminal_hold_) return std::nullopt;
    }
    if (has_failed_) return std::nullopt;
    return TransitFollowingErrorPhase{"straight leg", target_reference_.Load().position()};
}

bool FlyToPositionManeuverServer::hasSucceeded(Maneuver & maneuver) {

    auto cda_handler = awareness_handler();

    State state = cda_handler->GetState();

    double distance = (state.position() - target_reference_->position()).norm();
    double yaw_error = std::abs(shortestYawError(state.yaw(), target_reference_->yaw()));

    const double reached_position_threshold =
        configuration_->GetParameter("/control/maneuver_controller/reached_position_euclidean_distance_threshold").as_double();
    const double blend_radius =
        configuration_->GetParameter("/control/maneuver_controller/fly_to_position_blend_radius").as_double();
    const double terminal_position_threshold = active_completion_position_tolerance_m_ > 0.0
        ? active_completion_position_tolerance_m_
        : reached_position_threshold;
    const double active_position_threshold = active_blend_to_next_ ? blend_radius : terminal_position_threshold;

    const bool vehicle_reached_target =
        distance < active_position_threshold
        && yaw_error < configuration_->GetParameter("/control/maneuver_controller/reached_yaw_error_threshold").as_double();

    bool succeeded = vehicle_reached_target;
    Reference final_target_reference = target_reference_;
    bool final_reference_streamed = false;

    if (vehicle_reached_target && !threshold_reached_logged_) {
        threshold_reached_logged_ = true;
        RCLCPP_DEBUG(
            node()->get_logger(),
            "FlyToPositionManeuverServer::hasSucceeded(): timing: vehicle reached threshold after %.3f s. distance=%.3f threshold=%.3f yaw_error=%.3f blend_to_next=%s",
            (node()->now() - maneuver_start_time_).seconds(),
            distance,
            active_position_threshold,
            yaw_error,
            active_blend_to_next_ ? "true" : "false"
        );
    }

    if (active_blend_to_next_ && vehicle_reached_target) {
        if (!blend_reference_applied_ || !blend_reference_applied_(maneuver.requestIdentity())) {
            return false;
        }
        prepareBlendCompletionReference(state);
        if (!success_timing_logged_) {
            success_timing_logged_ = true;
            RCLCPP_INFO(
                node()->get_logger(),
                "FlyToPositionManeuverServer::hasSucceeded(): blend_to_next succeeded early after %.3f s. distance=%.3f yaw_error=%.3f final_reference_streamed=%s",
                (node()->now() - maneuver_start_time_).seconds(),
                distance,
                yaw_error,
                final_reference_streamed ? "true" : "false"
            );
        }
        return true;
    }

    final_reference_streamed = interpolationFinalReferenceStreamed(final_target_reference);
    if (final_reference_streamed && !final_reference_streamed_logged_) {
        final_reference_streamed_logged_ = true;
        RCLCPP_DEBUG(
            node()->get_logger(),
            "FlyToPositionManeuverServer::hasSucceeded(): timing: interpolation final reference streamed after %.3f s. distance=%.3f yaw_error=%.3f vehicle_reached_threshold=%s",
            (node()->now() - maneuver_start_time_).seconds(),
            distance,
            yaw_error,
            vehicle_reached_target ? "true" : "false"
        );
    }
    succeeded = vehicle_reached_target && final_reference_streamed;
    if (vehicle_reached_target && !succeeded) {
        RCLCPP_DEBUG(
            node()->get_logger(),
            "FlyToPositionManeuverServer::hasSucceeded(): vehicle is within threshold, waiting for interpolation final reference to stream."
        );
    }

    if (!active_blend_to_next_) {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        succeeded = succeeded && terminal_hold_ &&
            terminal_hold_->phase() == TerminalTrackingHold::Phase::Tracking;
    }

    if (succeeded) {
        if (!success_timing_logged_) {
            success_timing_logged_ = true;
            RCLCPP_INFO(
                node()->get_logger(),
                "FlyToPositionManeuverServer::hasSucceeded(): timing: succeeded after %.3f s. distance=%.3f yaw_error=%.3f final_reference_streamed=%s",
                (node()->now() - maneuver_start_time_).seconds(),
                distance,
                yaw_error,
                final_reference_streamed ? "true" : "false"
            );
        }
    }

    return succeeded;

}

bool FlyToPositionManeuverServer::interpolationFinalReferenceStreamed(
    const iii_drone::control::Reference & target_reference
) const {

    ReferenceTrajectory trajectory;
    try {
        trajectory = trajectory_generator_client_->GetReferenceTrajectory();
    } catch (const std::runtime_error & e) {
        RCLCPP_DEBUG(
            node()->get_logger(),
            "FlyToPositionManeuverServer::interpolationFinalReferenceStreamed(): No trajectory available yet: %s",
            e.what()
        );
        return false;
    }

    if (trajectory.references().empty()) {
        return false;
    }

    const Reference streamed_reference = trajectory.references().front();

    const double position_error = (streamed_reference.position() - target_reference.position()).norm();
    const double yaw_error = std::abs(shortestYawError(streamed_reference.yaw(), target_reference.yaw()));
    const double velocity_norm = streamed_reference.velocity().norm();
    const double yaw_rate_abs = std::abs(streamed_reference.yaw_rate());
    const double acceleration_norm = streamed_reference.acceleration().norm();
    const double yaw_acceleration_abs = std::abs(streamed_reference.yaw_acceleration());

    const bool final_reference_streamed =
        position_error <= kFinalReferencePositionToleranceM &&
        yaw_error <= kFinalReferenceYawToleranceRad &&
        velocity_norm <= kFinalReferenceVelocityToleranceMps &&
        yaw_rate_abs <= kFinalReferenceYawRateToleranceRadps &&
        acceleration_norm <= kFinalReferenceAccelerationToleranceMps2 &&
        yaw_acceleration_abs <= kFinalReferenceYawAccelerationToleranceRadps2;

    if (!final_reference_streamed) {
        RCLCPP_DEBUG(
            node()->get_logger(),
            "FlyToPositionManeuverServer::interpolationFinalReferenceStreamed(): position_error=%.4f yaw_error=%.4f velocity_norm=%.4f yaw_rate=%.4f acceleration_norm=%.4f yaw_acceleration=%.4f",
            position_error,
            yaw_error,
            velocity_norm,
            yaw_rate_abs,
            acceleration_norm,
            yaw_acceleration_abs
        );
    }

    return final_reference_streamed;

}

bool FlyToPositionManeuverServer::hasFailed(Maneuver &) {

    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        if (terminal_hold_ &&
            (terminal_hold_->phase() == TerminalTrackingHold::Phase::Degraded ||
             terminal_hold_->phase() == TerminalTrackingHold::Phase::Unrecoverable)) {
            noteFailure(terminal_hold_->failureCode(), terminal_hold_->failureReason());
            RCLCPP_ERROR(node()->get_logger(),
                "FlyToPosition terminal tracking failed [reason_code=%s]: %s",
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
            "FlyToPositionManeuverServer::hasFailed(): Drone is not flight-capable (location=%d, armed=%d, gripper_open=%d)"
            ,
            static_cast<int>(drone_awareness.drone_location()),
            drone_awareness.armed(),
            drone_awareness.gripper_open()
        );
        return true;
    }

    if (!cda_handler->offboard()) {
        noteNotInControl();
        logNotOffboard("FlyToPositionManeuverServer::hasFailed(): Drone is not in offboard mode");
        return true;
    }

    if (!cda_handler->armed()) {
        noteFailure(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the vehicle was disarmed");
        RCLCPP_WARN(
            node()->get_logger(),
            "FlyToPositionManeuverServer::hasFailed(): Drone is not armed"
        );
        return true;
    }

    if (has_failed_) {
        RCLCPP_WARN(
            node()->get_logger(),
            "FlyToPositionManeuverServer::hasFailed(): Maneuver failed flag is set"
        );
        return true;
    }

    return false;

}

std::shared_ptr<void> FlyToPositionManeuverServer::getFeedback(Maneuver &) {

    auto feedback = std::make_shared<iii_drone_interfaces::action::FlyToPosition::Feedback>();

    ReferenceTrajectory reference_trajectory = trajectory_generator_client_->GetReferenceTrajectory();

    ReferenceTrajectoryAdapter reference_trajectory_adapter(reference_trajectory);

    feedback->planned_path = reference_trajectory_adapter.ToPathMsg(configuration_->GetParameter("/tf/world_frame_id").as_string());
    feedback->vehicle_pose = StateAdapter(awareness_handler()->GetState()).ToPoseStampedMsg(configuration_->GetParameter("/tf/world_frame_id").as_string());

    return std::static_pointer_cast<void>(feedback);

}

void FlyToPositionManeuverServer::publishResultAndFinalize(
    Maneuver & maneuver,
    maneuver_result_type_t maneuver_result_type
) {

    auto result = std::make_shared<iii_drone_interfaces::action::FlyToPosition::Result>();
    // Why it did not succeed: the stable code and message (empty on success).
    fillResultReason(*result);
    auto goal_handle = std::static_pointer_cast<GoalHandleFlyToPosition>(maneuver.goal_handle());

    switch (maneuver_result_type) {
        case MANEUVER_RESULT_TYPE_SUCCEED:
            result->success = true;
            result->target_reference = ReferenceAdapter(successReferenceForResult()).ToMsg();
            goal_handle->succeed(result);
            break;
        case MANEUVER_RESULT_TYPE_ABORT:
            result->success = false;
            result->target_reference = ReferenceAdapter(target_reference_.Load()).ToMsg();
            goal_handle->abort(result);
            break;
        case MANEUVER_RESULT_TYPE_CANCEL:
            result->success = false;
            result->target_reference = ReferenceAdapter(
                controlledCancellationFinalReference().value_or(
                    target_reference_.Load()
                )
            ).ToMsg();
            goal_handle->canceled(result);
            break;
    }

}

void FlyToPositionManeuverServer::registerReferenceCallbackOnSuccess(const Maneuver & maneuver) {

    if (active_blend_to_next_) {
        RCLCPP_DEBUG(
            node()->get_logger(),
            "FlyToPositionManeuverServer::registerReferenceCallbackOnSuccess(): Keeping FTP reference callback active for blended successor."
        );
        return;
    }

    // registered_maneuvers() returns a copy: take the server within this
    // statement, never an iterator into the temporary map.
    std::shared_ptr<HoverManeuverServer> hover_maneuver_server = std::static_pointer_cast<HoverManeuverServer>(
        registered_maneuvers().at(MANEUVER_TYPE_HOVER));

    std::shared_ptr<TerminalTrackingHold> hold;
    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        hold = terminal_hold_;
    }
    if (hold) hover_maneuver_server->AdoptTerminalHold(hold, maneuver.requestIdentity());
    else hover_maneuver_server->Update(successReferenceForResult());

    registerCallback(
        std::bind(
            &HoverManeuverServer::GetReference,
            hover_maneuver_server,
            std::placeholders::_1
        )
    );

}

bool FlyToPositionManeuverServer::hasFreshPendingBlendStartReferenceLocked(
    const rclcpp::Time & now,
    double & age_s
) const {
    if (!pending_blend_start_reference_) {
        return false;
    }
    age_s = (now - pending_blend_start_time_).seconds();
    return std::isfinite(age_s) && age_s >= 0.0 && age_s <= kBlendStartReferenceMaxAgeS;
}

bool FlyToPositionManeuverServer::consumePendingBlendStartReference(Reference & start_reference) {

    std::lock_guard<std::mutex> lock(blend_mutex_);

    if (!pending_blend_start_reference_) {
        return false;
    }

    const rclcpp::Time now = node()->now();
    double age_s = 0.0;
    if (!hasFreshPendingBlendStartReferenceLocked(now, age_s)) {
        RCLCPP_WARN(
            node()->get_logger(),
            "FlyToPositionManeuverServer::consumePendingBlendStartReference(): Discarding stale blend start reference. age=%.3f s",
            age_s
        );
        pending_blend_start_reference_.reset();
        return false;
    }

    start_reference = blendStartReferenceLocked(now);
    pending_blend_start_reference_.reset();
    return true;

}

bool FlyToPositionManeuverServer::HasPendingBlendHandover() const {

    std::lock_guard<std::mutex> lock(blend_mutex_);
    double age_s = 0.0;
    return hasFreshPendingBlendStartReferenceLocked(node()->now(), age_s);

}

Reference FlyToPositionManeuverServer::blendStartReferenceLocked(const rclcpp::Time & now) const {

    Reference base = *pending_blend_start_reference_;
    if (latest_streamed_reference_) {
        try {
            if (latest_streamed_reference_->stamp() >= base.stamp()) {
                base = *latest_streamed_reference_;
            }
        } catch (const std::runtime_error &) {
            // Different clock sources: keep the stored handover reference.
        }
    }
    double dt = 0.0;
    try {
        dt = (now - base.stamp()).seconds();
    } catch (const std::runtime_error &) {
        dt = 0.0;
    }
    if (!std::isfinite(dt) || dt < 0.0) dt = 0.0;
    dt = std::min(dt, kBlendStartReferenceMaxAgeS);
    const bool derivatives_finite = base.velocity().allFinite() &&
        base.acceleration().allFinite() && std::isfinite(base.yaw_rate()) &&
        std::isfinite(base.yaw_acceleration());
    if (!derivatives_finite || !base.position().allFinite() || !std::isfinite(base.yaw())) {
        return base.CopyWithNewStamp(now);
    }
    return Reference(
        base.position() + base.velocity() * dt + 0.5 * base.acceleration() * dt * dt,
        base.yaw() + base.yaw_rate() * dt + 0.5 * base.yaw_acceleration() * dt * dt,
        base.velocity() + base.acceleration() * dt,
        base.yaw_rate() + base.yaw_acceleration() * dt,
        base.acceleration(),
        base.yaw_acceleration(),
        now
    );

}

Reference FlyToPositionManeuverServer::latestStreamedReferenceOrState(const State & state) const {

    std::lock_guard<std::mutex> lock(blend_mutex_);
    if (latest_streamed_reference_) {
        return latest_streamed_reference_->CopyWithNewStamp(node()->now());
    }
    return Reference(state).CopyWithNewStamp(node()->now());

}

void FlyToPositionManeuverServer::storeLatestStreamedReference(const Reference & reference) {

    std::lock_guard<std::mutex> lock(blend_mutex_);
    latest_streamed_reference_ = reference.CopyWithNewStamp(node()->now());

}

void FlyToPositionManeuverServer::prepareBlendCompletionReference(const State & state) {

    Reference blend_reference = latestStreamedReferenceOrState(state);

    std::lock_guard<std::mutex> lock(blend_mutex_);
    blend_completion_reference_ = blend_reference;
    pending_blend_start_reference_ = blend_reference;
    pending_blend_start_time_ = node()->now();

    RCLCPP_DEBUG(
        node()->get_logger(),
        "FlyToPositionManeuverServer::prepareBlendCompletionReference(): Stored blend handoff reference. position=[%.3f, %.3f, %.3f], yaw=%.3f, velocity=[%.3f, %.3f, %.3f], yaw_rate=%.3f",
        blend_reference.position()(0),
        blend_reference.position()(1),
        blend_reference.position()(2),
        blend_reference.yaw(),
        blend_reference.velocity()(0),
        blend_reference.velocity()(1),
        blend_reference.velocity()(2),
        blend_reference.yaw_rate()
    );

}

Reference FlyToPositionManeuverServer::successReferenceForResult() const {

    std::lock_guard<std::mutex> lock(blend_mutex_);
    if (blend_completion_reference_) {
        return blend_completion_reference_->CopyWithNewStamp(node()->now());
    }
    return target_reference_.Load();

}

bool FlyToPositionManeuverServer::validateManeuverParameters(const fly_to_position_maneuver_params_t & maneuver_params) const {

    auto cda_handler = awareness_handler();

    if (!std::isfinite(maneuver_params.completion_position_tolerance_m)
        || maneuver_params.completion_position_tolerance_m < 0.0F) {
        RCLCPP_WARN(
            node()->get_logger(),
            "FlyToPositionManeuverServer::validateManeuverParameters(): Invalid completion position tolerance %.3f m",
            static_cast<double>(maneuver_params.completion_position_tolerance_m)
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS,
            "invalid completion position tolerance %.3f m",
            static_cast<double>(maneuver_params.completion_position_tolerance_m));
        return false;
    }

    point_t target_position_in_world_frame;
    try {
        target_position_in_world_frame = maneuver_params.transform_target_position(
            configuration_->GetParameter("/tf/world_frame_id").as_string(),
            cda_handler->tf_buffer()
        );
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(
            node()->get_logger(),
            "FlyToPositionManeuverServer::validateManeuverParameters(): Could not transform target from frame '%s': %s",
            maneuver_params.frame_id.c_str(),
            ex.what()
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID,
            "the target frame '%s' is not available", maneuver_params.frame_id.c_str());
        return false;
    }

    if (maneuver_params.ignore_altitude) {
        RCLCPP_INFO(
            node()->get_logger(),
            "FlyToPositionManeuverServer::validateManeuverParameters(): Minimum target altitude check bypassed by goal"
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
            "FlyToPositionManeuverServer::validateManeuverParameters(): Target altitude %.3f m above ground estimate %.3f m is below minimum %.3f m (target z %.3f m); %s",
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
