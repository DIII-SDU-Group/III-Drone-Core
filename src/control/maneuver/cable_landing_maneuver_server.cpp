/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <cstdio>

#include <iii_drone_core/control/cable_clearance.hpp>
#include <iii_drone_core/control/maneuver/cable_landing_maneuver_server.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

using namespace iii_drone::control::maneuver;
using namespace iii_drone::control;
using namespace iii_drone::types;
using namespace iii_drone::math;
using namespace iii_drone::utils;
using namespace iii_drone::adapters;

namespace {

double shortestYawError(double current_yaw, double target_yaw) {
    return std::atan2(std::sin(target_yaw - current_yaw), std::cos(target_yaw - current_yaw));
}

double shortestCableAxisYawError(double current_yaw, double target_yaw) {
    double error = shortestYawError(current_yaw, target_yaw);
    if (error > M_PI_2) {
        error -= M_PI;
    } else if (error < -M_PI_2) {
        error += M_PI;
    }
    return error;
}

double clampMagnitude(double value, double limit) {
    const double abs_limit = std::abs(limit);
    return std::clamp(value, -abs_limit, abs_limit);
}

}  // namespace

/*****************************************************************************/
// Implementation
/*****************************************************************************/

CableLandingManeuverServer::CableLandingManeuverServer(
    rclcpp_lifecycle::LifecycleNode * node,
    CombinedDroneAwarenessHandler::SharedPtr combined_drone_awareness_handler,
    const std::string & action_name,
    unsigned int wait_for_execute_poll_ms,
    unsigned int evaluate_done_poll_ms,
    iii_drone::configuration::Configuration::SharedPtr parameters
) : ManeuverServer(
    node,
    combined_drone_awareness_handler,
    action_name,
    wait_for_execute_poll_ms,
    evaluate_done_poll_ms
),  configuration_(parameters) {

    createServer<iii_drone_interfaces::action::CableLanding>();

}

bool CableLandingManeuverServer::CanExecuteManeuver(
    const Maneuver & maneuver,
    const iii_drone::adapters::CombinedDroneAwarenessAdapter & drone_awareness
) const {

    RCLCPP_DEBUG(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver()");

    cable_landing_maneuver_params_t cable_landing_maneuver_params(maneuver.maneuver_params());

    if (maneuver.maneuver_type() != MANEUVER_TYPE_CABLE_LANDING) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Maneuver type is not MANEUVER_TYPE_CABLE_LANDING.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "maneuver type is not MANEUVER_TYPE_CABLE_LANDING");
        return false;
    }

    // R1: a cable landing starts only with the magnetic gripper armed (the
    // charger/gripper node commands CLOSE) and a fresh board status, so the
    // latch that ends the landing can be seen. Without it the line PID would
    // climb into the conductor with nothing to hold it.
    {
        const std::string gripper_refusal = awareness_handler()->gripper_cable_landing_refusal();
        if (!gripper_refusal.empty()) {
            iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::GRIPPER_NOT_READY,
                "cable landing refused: %s", gripper_refusal.c_str());
            RCLCPP_WARN(
                node()->get_logger(),
                "CableLandingManeuverServer::CanExecuteManeuver(): Cable landing refused: %s",
                gripper_refusal.c_str()
            );
            return false;
        }
    }

    if (!drone_awareness.armed()) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Drone is not armed.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "drone is not armed");
        return false;
    }

    if (!drone_awareness.offboard()) {
        logNotOffboard("CableLandingManeuverServer::CanExecuteManeuver(): Drone is not offboard.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::NOT_IN_CONTROL, "the aircraft is not under offboard (external mode) control");
        return false;
    }

    if (!drone_awareness.in_flight()) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Drone is not in flight.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "drone is not in flight");
        return false;
    }

    if (!drone_awareness.has_target()) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Drone does not have a target.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "drone does not have a target");
        return false;
    }

    if (drone_awareness.target_adapter().target_type() != TARGET_TYPE_CABLE) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Target type is not TARGET_TYPE_CABLE.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "target type is not TARGET_TYPE_CABLE");
        return false;
    }

    if (drone_awareness.target_adapter().target_id() != cable_landing_maneuver_params.target_cable_id) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableLandingManeuverServer::CanExecuteManeuver(): Requested target id %d differs from active target id %d; accepting active cable target after cable reacquisition.",
            cable_landing_maneuver_params.target_cable_id,
            drone_awareness.target_adapter().target_id()
        );
    }

    if (!drone_awareness.target_position_known()) {
        if (line_pid_has_last_cable_pose_ && line_pid_lock_retry_eligible_.Load()) {
            const vector_t delta_to_locked_target = line_pid_last_cable_pose_world_.position - drone_awareness.state().position();
            const quaternion_t target_quat_world = line_pid_last_cable_pose_world_.orientation;
            const quaternion_t quat_drone_to_target = quatMultiply(
                quatInv(drone_awareness.state().quaternion()),
                target_quat_world
            );
            const double axis_yaw_error = shortestCableAxisYawError(0.0, quatToEul(quat_drone_to_target)(2));
            const double max_initial_distance = configuration_->GetParameter(
                "/control/maneuver_controller/cable_landing_max_initial_distance_error"
            ).as_double();
            const double max_initial_yaw = configuration_->GetParameter(
                "/control/maneuver_controller/cable_landing_max_initial_yaw_error"
            ).as_double();

            if (delta_to_locked_target.norm() <= max_initial_distance && std::abs(axis_yaw_error) <= max_initial_yaw) {
                RCLCPP_INFO(
                    node()->get_logger(),
                    "CableLandingManeuverServer::CanExecuteManeuver(): Target position is not currently known; accepting retry using locked cable pose. distance=%.3f axis_yaw_error=%.3f",
                    delta_to_locked_target.norm(),
                    axis_yaw_error
                );
                return true;
            }

            RCLCPP_WARN(
                node()->get_logger(),
                "CableLandingManeuverServer::CanExecuteManeuver(): Locked cable pose is too far for retry. distance=%.3f threshold=%.3f axis_yaw_error=%.3f threshold=%.3f",
                delta_to_locked_target.norm(),
                max_initial_distance,
                axis_yaw_error,
                max_initial_yaw
            );
        } else {
            RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Target position is not known.");
            iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "target position is not known");
        }
        return false;
    }

    CombinedDroneAwarenessHandler::SharedPtr cda_handler = awareness_handler();

    transform_matrix_t current_target_transform = drone_awareness.target_adapter().target_transform();

    vector_t current_target_translation = current_target_transform.block<3, 1>(0, 3);

    geometry_msgs::msg::Vector3Stamped current_target_translation_drone_to_cable;
    current_target_translation_drone_to_cable.vector = vectorMsgFromVector(current_target_translation);
    current_target_translation_drone_to_cable.header.frame_id = drone_awareness.target_adapter().reference_frame_id();

    try {
        current_target_translation_drone_to_cable = cda_handler->tf_buffer()->transform(
            current_target_translation_drone_to_cable,
            configuration_->GetParameter("/tf/drone_frame_id").as_string()
        );
    } catch (const tf2::TransformException &e) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Could not transform translation.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "could not transform translation");
        return false;
    }

    current_target_translation = vectorFromVectorMsg(current_target_translation_drone_to_cable.vector);

    if (current_target_translation(0) != 0 || current_target_translation(1) != 0) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Target translation is not 0,0,0.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "target translation is not 0,0,0");
        return false;
    }

    // The target translation is single precision and is set from the
    // float32 cable distance of the approach (HoverByObject at
    // /behavior/target_cable_distance): a distance equal to a limit may
    // round a few ulps past it, so the limits allow that rounding.
    const double min_z_distance = configuration_->GetParameter("/control/maneuver_controller/cable_landing_min_z_distance").as_double();
    if (!iii_drone::control::cable_clearance::AtLeastLimit(current_target_translation(2), min_z_distance)) {
        RCLCPP_WARN(node()->get_logger(),
            "CableLandingManeuverServer::CanExecuteManeuver(): Target translation z %.4f m is less than cable_landing_min_z_distance %.4f m.",
            static_cast<double>(current_target_translation(2)), min_z_distance);
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID,
            "target translation z %.4f m is less than cable_landing_min_z_distance %.4f m",
            static_cast<double>(current_target_translation(2)), min_z_distance);
        return false;
    }

    const double max_z_distance = configuration_->GetParameter("/control/maneuver_controller/cable_landing_max_z_distance").as_double();
    if (!iii_drone::control::cable_clearance::AtMostLimit(current_target_translation(2), max_z_distance)) {
        RCLCPP_WARN(node()->get_logger(),
            "CableLandingManeuverServer::CanExecuteManeuver(): Target translation z %.4f m is greater than cable_landing_max_z_distance %.4f m.",
            static_cast<double>(current_target_translation(2)), max_z_distance);
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID,
            "target translation z %.4f m is greater than cable_landing_max_z_distance %.4f m",
            static_cast<double>(current_target_translation(2)), max_z_distance);
        return false;
    }

    quaternion_t current_target_quat = matToQuat(current_target_transform.block<3, 3>(0, 0));

    geometry_msgs::msg::QuaternionStamped current_target_quat_gripper_to_cable_msg;
    current_target_quat_gripper_to_cable_msg.quaternion = quaternionMsgFromQuaternion(current_target_quat);
    current_target_quat_gripper_to_cable_msg.header.frame_id = drone_awareness.target_adapter().reference_frame_id();

    try {
        current_target_quat_gripper_to_cable_msg = cda_handler->tf_buffer()->transform(
            current_target_quat_gripper_to_cable_msg,
            configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string()
        );
    } catch (const tf2::TransformException &e) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Could not transform quaternion.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "could not transform quaternion");
        return false;
    }

    // quaternion_t current_target_quat_drone_to_cable = quaternionFromQuaternionMsg(current_target_quat_drone_to_cable_msg.quaternion);

    // quaternion_t target_quat_drone_to_cable = quaternionFromQuaternionMsg(target_quat_drone_to_cable.quaternion);

    // quaternion_t target_transform_quat = matToQuat(target_transform.block<3, 3>(0, 0));

    // if (target_quat_drone_to_cable_quat != target_transform_quat) {
    //     return false;
    // }

    quaternion_t current_target_quat_gripper_to_cable = quaternionFromQuaternionMsg(current_target_quat_gripper_to_cable_msg.quaternion);

    // The active cable target must put the gripper along the conductor: in
    // the gripper frame its cable axis must match the gripper's axis (modulo
    // pi). The previous norm test against 1e3 could never fire. Only the yaw
    // is checked (see detail::CableTargetAxisYawInGripper); the tolerance is
    // the yaw error the landing accepts for the vehicle itself.
    const double max_initial_yaw_error = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_max_initial_yaw_error"
    ).as_double();
    double target_axis_yaw_in_gripper = 0.0;
    if (!detail::CableTargetAlignedWithGripper(
            current_target_quat_gripper_to_cable,
            max_initial_yaw_error,
            &target_axis_yaw_in_gripper)) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableLandingManeuverServer::CanExecuteManeuver(): Target cable axis is not aligned with the gripper. q_gripper_target=[w=%.4f, x=%.4f, y=%.4f, z=%.4f] axis_yaw=%.4f threshold=%.4f",
            current_target_quat_gripper_to_cable(0),
            current_target_quat_gripper_to_cable(1),
            current_target_quat_gripper_to_cable(2),
            current_target_quat_gripper_to_cable(3),
            target_axis_yaw_in_gripper,
            max_initial_yaw_error
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "target cable axis is not aligned with the gripper. q_gripper_target=[w=%.4f, x=%.4f, y=%.4f, z=%.4f] axis_yaw=%.4f threshold=%.4f",
            current_target_quat_gripper_to_cable(0),
            current_target_quat_gripper_to_cable(1),
            current_target_quat_gripper_to_cable(2),
            current_target_quat_gripper_to_cable(3),
            target_axis_yaw_in_gripper,
            max_initial_yaw_error);
        return false;
    }

    vector_t pos_world_to_drone = drone_awareness.state().position();

    transform_matrix_t current_target_transform_world_to_drone;
    try {
        current_target_transform_world_to_drone = cda_handler->ComputeTargetTransform(drone_awareness.target_adapter());
    } catch (const std::runtime_error &e) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Could not compute target transform.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "could not compute target transform");
        return false;
    }

    vector_t current_target_pos_world_to_drone = current_target_transform_world_to_drone.block<3, 1>(0, 3);

    vector_t p_drone_to_target = current_target_pos_world_to_drone - pos_world_to_drone;

    if (p_drone_to_target.norm() > configuration_->GetParameter("/control/maneuver_controller/cable_landing_max_initial_distance_error").as_double()) {
        RCLCPP_WARN(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Initial distance error is too large.");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "initial distance error is too large");
        return false;
    }

    // geometry_msgs::msg::QuaternionStamped current_world_to_target_quat;
    // current_world_to_target_quat.quaternion = quaternionMsgFromQuaternion(current_target_pose.orientation);
    // current_world_to_target_quat.header.frame_id = drone_awareness.target_adapter.reference_frame_id();

    // geometry_msgs::msg::QuaternionStamped current_world_to_target_quat = cda_handler->tf_buffer()->transform(
    //     current_target_pose.orientation,
    //     configuration_->GetParameter("/tf/drone_frame_id").as_string()
    // );

    quaternion_t current_target_quat_world_to_drone = matToQuat(current_target_transform_world_to_drone.block<3, 3>(0, 0));
    quaternion_t quat_world_to_drone = drone_awareness.state().quaternion();

    quaternion_t quat_drone_to_target = quatMultiply(
        quatInv(quat_world_to_drone),
        current_target_quat_world_to_drone
    );

    euler_angles_t eul_drone_to_target = quatToEul(quat_drone_to_target);

    const double initial_axis_yaw_error = shortestCableAxisYawError(0.0, eul_drone_to_target(2));
    if (abs(initial_axis_yaw_error) > configuration_->GetParameter("/control/maneuver_controller/cable_landing_max_initial_yaw_error").as_double()) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableLandingManeuverServer::CanExecuteManeuver(): Initial yaw axis error is too large. raw_yaw_error=%.4f axis_yaw_error=%.4f threshold=%.4f",
            eul_drone_to_target(2),
            initial_axis_yaw_error,
            configuration_->GetParameter("/control/maneuver_controller/cable_landing_max_initial_yaw_error").as_double()
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "initial yaw axis error is too large. raw_yaw_error=%.4f axis_yaw_error=%.4f threshold=%.4f",
            eul_drone_to_target(2),
            initial_axis_yaw_error,
            configuration_->GetParameter("/control/maneuver_controller/cable_landing_max_initial_yaw_error").as_double());
        return false;
    }

    RCLCPP_DEBUG(node()->get_logger(), "CableLandingManeuverServer::CanExecuteManeuver(): Cable landing maneuver can be executed.");

    return true;

}

iii_drone::adapters::CombinedDroneAwarenessAdapter CableLandingManeuverServer::ExpectedAwarenessAfterExecution(const Maneuver & maneuver) {

    cable_landing_maneuver_params_t cable_landing_maneuver_params(maneuver.maneuver_params());
    int effective_target_cable_id = cable_landing_maneuver_params.target_cable_id;
    const auto current_awareness = awareness_handler()->adapter();

    if (
        current_awareness.has_target() &&
        current_awareness.target_adapter().target_type() == TARGET_TYPE_CABLE &&
        current_awareness.target_adapter().target_id() != cable_landing_maneuver_params.target_cable_id
    ) {
        effective_target_cable_id = current_awareness.target_adapter().target_id();
        RCLCPP_WARN(
            node()->get_logger(),
            "CableLandingManeuverServer::ExpectedAwarenessAfterExecution(): using active target id %d instead of requested id %d after cable reacquisition.",
            effective_target_cable_id,
            cable_landing_maneuver_params.target_cable_id
        );
    }

    TargetAdapter target_adapter = TargetAdapter(
        TARGET_TYPE_CABLE,
        effective_target_cable_id,
        configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string(),
        transform_matrix_t::Identity()
    );

    transform_matrix_t target_transform = awareness_handler()->ComputeTargetTransform(target_adapter);

    State state(
        target_transform.block<3, 1>(0, 3),
        vector_t::Zero(),
        matToQuat(target_transform.block<3, 3>(0, 0)),
        vector_t::Zero()
    );

    iii_drone::adapters::CombinedDroneAwarenessAdapter awareness_after;

    awareness_after.armed() = true;
    awareness_after.offboard() = true;
    awareness_after.target_position_known() = true;
    awareness_after.drone_location() = DRONE_LOCATION_ON_CABLE;
    awareness_after.target_adapter() = target_adapter;
    awareness_after.state() = state;

    return awareness_after;

}

maneuver_type_t CableLandingManeuverServer::maneuver_type() const {
    return MANEUVER_TYPE_CABLE_LANDING;
}

void CableLandingManeuverServer::startExecution(Maneuver & maneuver) {

    RCLCPP_INFO(
        node()->get_logger(),
        "CableLandingManeuverServer::startExecution(): Starting execution of maneuver."
    );

    // Only a lock left by an aborted execution seeds this one. Clear the
    // eligibility first so a startup rejection cannot promote an old lock.
    const bool retry_after_abort = line_pid_lock_retry_eligible_.Load();
    line_pid_lock_retry_eligible_ = false;
    line_pid_lock_owned_by_execution_ = false;

    auto cda_handler = awareness_handler();
    object_transition_start_reference_ = consumeTerminalStartReference(
        maneuver.requestIdentity());
    if (object_transition_start_reference_) {
        PrimeOwnedManagedReference(*object_transition_start_reference_);
    }

    cable_landing_maneuver_params_t cable_landing_maneuver_params(maneuver.maneuver_params());
    int effective_target_cable_id = cable_landing_maneuver_params.target_cable_id;
    const auto current_awareness = cda_handler->adapter();

    if (
        current_awareness.has_target() &&
        current_awareness.target_adapter().target_type() == TARGET_TYPE_CABLE &&
        current_awareness.target_adapter().target_id() != cable_landing_maneuver_params.target_cable_id
    ) {
        effective_target_cable_id = current_awareness.target_adapter().target_id();
        RCLCPP_WARN(
            node()->get_logger(),
            "CableLandingManeuverServer::startExecution(): using active target id %d instead of requested id %d after cable reacquisition.",
            effective_target_cable_id,
            cable_landing_maneuver_params.target_cable_id
        );
    }

    target_adapter_ = TargetAdapter(
        TARGET_TYPE_CABLE,
        effective_target_cable_id,
        configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string(),
        transform_matrix_t::Identity()
    );

    RCLCPP_DEBUG(
        node()->get_logger(),
        "CableLandingManeuverServer::startExecution(): target_cable_id=%d reference_frame=%s target_transform=identity",
        target_adapter_->target_id(),
        target_adapter_->reference_frame_id().c_str()
    );

    const bool had_locked_pose = retry_after_abort && line_pid_has_last_cable_pose_;
    const pose_t previous_locked_pose = line_pid_last_cable_pose_world_;

    first_iteration_ = true;
    has_failed_ = false;
    line_pid_initialized_ = false;
    line_pid_heading_lock_.reset();
    line_pid_target_lock_initialized_ = false;
    line_pid_has_last_cable_pose_ = false;
    line_pid_along_pid_ = PidState();
    line_pid_cross_pid_ = PidState();
    line_pid_yaw_pid_ = PidState();
    gripper_v_gate_violation_active_ = false;
    conductor_estimate_frozen_ = false;
    conductor_freeze_z_gripper_ = std::numeric_limits<double>::quiet_NaN();

    {
        // A retry keeps the locked estimate, and with it the estimate's age.
        std::lock_guard<std::mutex> lock(landing_diagnostics_mutex_);
        if (!had_locked_pose) {
            cable_estimate_updated_at_.reset();
        }
        conductor_frozen_at_.reset();
        cable_estimate_last_jump_m_ = 0.0;
        cable_estimate_largest_jump_m_ = 0.0;
        approach_reference_velocity_ = vector_t::Constant(std::numeric_limits<float>::quiet_NaN());
    }

    if (had_locked_pose) {
        line_pid_last_cable_pose_world_ = previous_locked_pose;
        line_pid_has_last_cable_pose_ = true;
        RCLCPP_INFO(
            node()->get_logger(),
            "CableLandingManeuverServer::startExecution(): Preserving locked cable pose for retry: [%.3f, %.3f, %.3f]",
            previous_locked_pose.position(0),
            previous_locked_pose.position(1),
            previous_locked_pose.position(2)
        );
    }
    line_pid_lock_owned_by_execution_ = true;

    {
        std::lock_guard<std::mutex> lock(latch_deadline_mutex_);
        latch_deadline_.Start(vehicle_now());
        latch_deadline_failure_logged_ = false;
    }

    // Every landing, push, rise-guard, stall, latch and hold-check parameter
    // is read here, at the start of each landing, and kept for it.
    const LandingParams landing_params = readLandingParams();
    {
        std::lock_guard<std::mutex> lock(landing_params_mutex_);
        // iii-parameter-snapshot: /control/maneuver_controller/cable_* read at the start of each landing and kept for that landing (cable landing rework 2026-12-11)
        landing_params_ = landing_params;
    }

    {
        std::lock_guard<std::mutex> lock(latch_phase_mutex_);
        latch_phase_ = LatchPhase::kApproach;
        latch_push_.reset();
        latch_push_rise_guard_ = CablePushRiseGuard();
        latch_push_sequence_ = CableLatchPush();
        // iii-parameter-snapshot: /control/maneuver_controller/cable_* the re-entry cap of this landing, read at its start
        hold_check_reentries_.Reset(landing_params.hold_check_max_reentries);
        latch_stall_.Reset();
        hold_check_ = CableHoldCheck();
        latch_push_acceleration_ = std::nan("");
        hold_check_ramp_ = CableHoldCheck::AccelerationRamp();
        hold_check_settling_ = false;
        latch_failure_ramp_ = CableHoldCheck::AccelerationRamp();
        latch_failure_ramping_ = false;
        latch_phase_failure_.clear();
        latch_phase_failure_logged_ = false;
        routed_failure_.reset();
        routed_failure_code_ = iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED;
        latch_phase_failure_code_ = iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED;
        recheck_wait_reason_.clear();
        recheck_wait_code_ = iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED;
        recheck_wait_ramp_ = CableHoldCheck::AccelerationRamp();
        latch_phase_success_logged_ = false;
        // The hold check refers its thrust stages to the hover thrust of the
        // free flight before the landing (PX4's estimate drifts against the
        // conductor, and nothing is measured while pressed against it).
        // Field 2026-12-14: PX4's own hover thrust (its estimator handles
        // wind; the steady-flight meter often measures nothing outdoors),
        // from the free flight before the landing; the meter is logged for
        // comparison.
        const auto measured = cda_handler->measured_hover_thrust();
        const auto px4_free = cda_handler->px4_free_flight_hover_thrust();
        landing_hover_thrust_.reset();
        const char * source = "none";
        if (px4_free) {
            landing_hover_thrust_ = px4_free->hover_thrust;
            source = "PX4's free-flight hover thrust";
        } else if (const auto setpoint = cda_handler->px4_thrust_setpoint()) {
            const double denominator = 1.0 + setpoint->acceleration_up / 9.80665;
            const double px4_hover = denominator > 0.05 ? setpoint->thrust_up / denominator : std::nan("");
            if (std::isfinite(px4_hover) && px4_hover > 0.05 && px4_hover < 1.0) {
                landing_hover_thrust_ = px4_hover;
                source = "PX4's current hover thrust";
            }
        }
        if (!landing_hover_thrust_ && measured) {
            landing_hover_thrust_ = measured->hover_thrust;
            source = "the steady-flight meter";
        }
        RCLCPP_INFO(
            node()->get_logger(),
            "CableLandingManeuverServer: landing hover thrust %s from %s (PX4 free flight %s, steady-flight meter %s).",
            landing_hover_thrust_ ? std::to_string(*landing_hover_thrust_).c_str() : "unknown", source,
            px4_free ? std::to_string(px4_free->hover_thrust).c_str() : "none",
            measured ? std::to_string(measured->hover_thrust).c_str() : "none");
    }
    cda_handler->SetCableContact(false);

    cda_handler->SetTarget(target_adapter_);

}

Reference CableLandingManeuverServer::initializationReference(const State & state) const {
    const auto binding = currentReferenceBinding();
    if (const auto seed = terminalStartReferenceFor(binding.request_identity)) {
        return seed->CopyWithNewStamp(node()->now());
    }
    return ManeuverServer::initializationReference(state);
}

bool CableLandingManeuverServer::canCancel() {
    State state = awareness_handler()->GetState();
    Reference target_reference = getUpdatedTargetReference(state);

    return !isWithinSafetyZone(
        state,
        target_reference
    );
}

Reference CableLandingManeuverServer::computeApproachReference(const State & state) {

    // The line PID is the only cable-landing controller.
    return computeLinePidReference(state);

}

ReferenceStreamRecoveryDisposition CableLandingManeuverServer::referenceLossRecoveryDisposition(
    const State &,
    std::string & reason
) {
    reason = "cable landing aborted after bounded reference-loss stop; behavior tree must re-approach";
    return ReferenceStreamRecoveryDisposition::ABORT_ACTION;
}

Reference CableLandingManeuverServer::computeLinePidReference(const State & state) {

    auto cda_handler = awareness_handler();

    pose_t cable_pose;
    if (!getStableCablePose(cable_pose)) {
        has_failed_ = true;
        return Reference(state, true, true);
    }

    const Reference target_reference = getUpdatedTargetReference(state, true);
    if (has_failed_) {
        return Reference(state, true, true);
    }
    first_iteration_ = false;

    point_t gripper_position_world;
    if (!getGripperPositionInWorld(gripper_position_world)) {
        has_failed_ = true;
        return Reference(state, true, true);
    }

    const double raw_cable_pose_yaw = quatToEul(cable_pose.orientation)(2);
    const double target_yaw = target_reference.yaw();
    vector_t cable_direction_world;
    if (line_pid_heading_lock_.locked()) {
        // Live line orientation may still update the position target, but it
        // must not rotate the world-frame yaw reference during the approach.
        cable_direction_world = line_pid_heading_lock_.directionWorld();
        cable_direction_world(2) = 0.0;
        if (!cable_direction_world.allFinite() || cable_direction_world.norm() < 1e-6) {
            has_failed_ = true;
            return Reference(state, true, true);
        }
        cable_direction_world.normalize();
    } else {
        cable_direction_world = vector_t(
            std::cos(target_yaw),
            std::sin(target_yaw),
            0.0
        );
        if (cable_direction_world.norm() < 1e-6) {
            cable_direction_world = vector_t::UnitX();
        } else {
            cable_direction_world.normalize();
        }

        // Freeze the aligned world heading and choose its cable-axis
        // equivalent nearest the vehicle's current yaw exactly once.
        if (!line_pid_heading_lock_.capture(target_yaw, state.yaw())) {
            has_failed_ = true;
            return Reference(state, true, true);
        }
        cable_direction_world = line_pid_heading_lock_.directionWorld();
    }

    const vector_t world_up = vector_t::UnitZ();
    vector_t cable_cross_world = world_up.cross(cable_direction_world);
    if (cable_cross_world.norm() < 1e-6) {
        cable_cross_world = vector_t::UnitY();
    } else {
        cable_cross_world.normalize();
    }

    vector_t target_point_gripper;
    if (!getTargetPointInCableGripperFrame(target_point_gripper)) {
        has_failed_ = true;
        return Reference(state, true, true);
    }

    vector_t gripper_y_axis_world = cable_cross_world;
    try {
        const auto world_T_gripper_msg = awareness_handler()->tf_buffer()->lookupTransform(
            configuration_->GetParameter("/tf/world_frame_id").as_string(),
            configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string(),
            tf2::TimePointZero
        );
        const transform_matrix_t world_T_gripper = transformMatrixFromTransformMsg(world_T_gripper_msg.transform);
        gripper_y_axis_world = world_T_gripper.block<3, 3>(0, 0).col(1);
        if (gripper_y_axis_world.norm() < 1e-6) {
            gripper_y_axis_world = cable_cross_world;
        } else {
            gripper_y_axis_world.normalize();
        }
    } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLanding: could not transform the gripper axis to world: %s; the landing fails",
            e.what()
        );
        has_failed_ = true;
        return Reference(state, true, true);
    }

    if (!line_pid_initialized_) {
        const vector_t cable_to_gripper = gripper_position_world - cable_pose.position;
        line_pid_anchor_point_world_ = cable_pose.position + cable_to_gripper.dot(cable_direction_world) * cable_direction_world;
        line_pid_position_reference_world_ = object_transition_start_reference_
            ? object_transition_start_reference_->position() : state.position();
        line_pid_last_stamp_ = state.stamp();
        line_pid_last_cable_pose_world_ = cable_pose;
        line_pid_has_last_cable_pose_ = true;
        line_pid_target_lock_initialized_ = true;
        line_pid_initialized_ = true;

        RCLCPP_INFO(
            node()->get_logger(),
            "CableLandingManeuverServer::computeLinePidReference(): Initialized line PID anchor=[%.3f, %.3f, %.3f] gripper=[%.3f, %.3f, %.3f] cable=[%.3f, %.3f, %.3f] cable_yaw=%.3f",
            line_pid_anchor_point_world_(0),
            line_pid_anchor_point_world_(1),
            line_pid_anchor_point_world_(2),
            gripper_position_world(0),
            gripper_position_world(1),
            gripper_position_world(2),
            cable_pose.position(0),
            cable_pose.position(1),
            cable_pose.position(2),
            std::atan2(cable_direction_world(1), cable_direction_world(0))
        );

        RCLCPP_DEBUG_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::computeLinePidReference(): Cable yaw source comparison: target_reference_yaw=%.3f raw_cable_pose_yaw=%.3f",
            target_yaw,
            raw_cable_pose_yaw
        );
    }

    double dt = (state.stamp() - line_pid_last_stamp_).seconds();
    const double default_dt = configuration_->GetParameter(
        "/control/maneuver_controller/maneuver_execution_period_ms"
    ).as_int() / 1000.0;
    const double max_dt = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_line_pid_max_dt_s"
    ).as_double();
    if (!std::isfinite(dt) || dt <= 0.0) {
        dt = default_dt;
    }
    dt = std::clamp(dt, 1e-3, max_dt);
    line_pid_last_stamp_ = state.stamp();

    const double along_error = (line_pid_anchor_point_world_ - gripper_position_world).dot(cable_direction_world);
    const double gripper_v_gate_center_y = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_gripper_v_gate_center_y"
    ).as_double();
    const double cross_error = target_point_gripper(1) - gripper_v_gate_center_y;

    const double along_velocity = computePidOutput(
        line_pid_along_pid_,
        along_error,
        dt,
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_along_kp").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_along_ki").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_along_kd").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_along_integral_limit").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_max_along_velocity").as_double()
    );

    // The cross velocity moves the position reference that PX4 tracks with a
    // lag. Driving it with the vehicle's error keeps it moving after it has
    // reached the conductor and overshoots by the lag (+-9 cm in HIL); drive
    // it with the reference's own remaining error so it settles on the line.
    const double reference_cross_error = detail::ReferenceCrossError(
        cross_error,
        state.position(),
        line_pid_position_reference_world_,
        gripper_y_axis_world
    );
    const double cross_velocity = computePidOutput(
        line_pid_cross_pid_,
        reference_cross_error,
        dt,
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_cross_kp").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_cross_ki").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_cross_kd").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_cross_integral_limit").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_max_cross_velocity").as_double()
    );

    const double continuous_target_yaw = std::atan2(cable_direction_world(1), cable_direction_world(0));
    const double yaw_error = shortestYawError(state.yaw(), continuous_target_yaw);
    const double yaw_rate = computePidOutput(
        line_pid_yaw_pid_,
        yaw_error,
        dt,
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_yaw_kp").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_yaw_ki").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_yaw_kd").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_yaw_integral_limit").as_double(),
        configuration_->GetParameter("/control/maneuver_controller/cable_landing_line_pid_max_yaw_rate").as_double()
    );

    const double configured_ascent_velocity = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_line_pid_ascent_velocity"
    ).as_double();
    // The V gate narrows as the conductor advances into the gripper.  Holding
    // a fixed 0.15 m cross-track allowance here allowed vertical motion to
    // continue after the same conductor point had already left the physical
    // aperture.  Gate vertical motion by the opening at the *current* target
    // height, using the same geometry as isTargetWithinGripperVGate().
    const double gate_apex_z = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_gripper_v_gate_apex_z"
    ).as_double();
    const double gate_reference_z = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_gripper_v_gate_reference_z"
    ).as_double();
    const double gate_half_width_at_reference_z = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_gripper_v_gate_half_width_at_reference_z"
    ).as_double();
    const double gate_height = gate_reference_z - gate_apex_z;
    // HIL: holding only at the full opening left no room to re-centre within
    // the gate's grace; the vehicle met the funnel lip off-centre and the
    // gate failed the landing. Hold with a margin inside the opening.
    const double ascent_cross_error_threshold = gate_height > 0.0
        ? detail::AscentHoldCrossErrorThreshold(
            (gateHeight(target_point_gripper(2)) - gate_apex_z) * gate_half_width_at_reference_z / gate_height
        )
        : 0.0;
    // Off centre the climb slows to the stall floor instead of stopping, so
    // it always makes progress (and a stall at the conductor can be judged).
    const bool centred = std::abs(cross_error) <= ascent_cross_error_threshold;
    const double ascent_floor = landingParams().stall.min_commanded_ascent;
    const double ascent_velocity = detail::LinePidAscentVelocity(
        centred, configured_ascent_velocity, ascent_floor);
    if (!centred) {
        // The designed gate response, not a fault: a persistent hold ends in
        // the V-gate safety failure or the landing timeout, which warn.
        RCLCPP_INFO_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::computeLinePidReference(): Climbing at the stall floor %.3f m/s until the cross error is centred. cross_error=%.4f threshold=%.4f configured_ascent_velocity=%.4f",
            ascent_velocity,
            cross_error,
            ascent_cross_error_threshold,
            configured_ascent_velocity
        );
    }

    vector_t velocity_world =
        static_cast<float>(along_velocity) * cable_direction_world +
        static_cast<float>(cross_velocity) * gripper_y_axis_world +
        static_cast<float>(ascent_velocity) * world_up;

    line_pid_position_reference_world_ += static_cast<float>(dt) * velocity_world;
    {
        std::lock_guard<std::mutex> lock(landing_diagnostics_mutex_);
        approach_reference_velocity_ = velocity_world;
    }

    point_t position_reference = line_pid_position_reference_world_;
    position_reference(2) = std::numeric_limits<float>::quiet_NaN();

    vector_t velocity_reference = vector_t::Constant(std::numeric_limits<float>::quiet_NaN());
    velocity_reference(2) = static_cast<float>(ascent_velocity);

    vector_t acceleration_reference = vector_t::Constant(std::numeric_limits<float>::quiet_NaN());

    RCLCPP_DEBUG_THROTTLE(
        node()->get_logger(),
        *node()->get_clock(),
        1000,
        "CableLandingManeuverServer::computeLinePidReference(): dt=%.3f errors[along=%.4f cross=%.4f yaw=%.4f] velocities[along=%.4f cross=%.4f z=%.4f yaw=%.4f] position_ref=[%.4f, %.4f, nan] cable=[%.4f, %.4f, %.4f] gripper=[%.4f, %.4f, %.4f] target_gripper=[%.4f, %.4f, %.4f] gripper_y_axis_world=[%.4f, %.4f, %.4f]",
        dt,
        along_error,
        cross_error,
        yaw_error,
        along_velocity,
        cross_velocity,
        ascent_velocity,
        yaw_rate,
        position_reference(0),
        position_reference(1),
        cable_pose.position(0),
        cable_pose.position(1),
        cable_pose.position(2),
        gripper_position_world(0),
        gripper_position_world(1),
        gripper_position_world(2),
        target_point_gripper(0),
        target_point_gripper(1),
        target_point_gripper(2),
        gripper_y_axis_world(0),
        gripper_y_axis_world(1),
        gripper_y_axis_world(2)
    );

    return Reference(
        position_reference,
        continuous_target_yaw,
        velocity_reference,
        yaw_rate,
        acceleration_reference,
        std::numeric_limits<double>::quiet_NaN(),
        state.stamp()
    );

}

bool CableLandingManeuverServer::getGripperPositionInWorld(
    iii_drone::types::point_t & gripper_position_world
) const {

    try {
        const auto world_T_gripper = awareness_handler()->tf_buffer()->lookupTransform(
            configuration_->GetParameter("/tf/world_frame_id").as_string(),
            configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string(),
            tf2::TimePointZero
        );

        gripper_position_world = vectorFromTransformMsg(world_T_gripper.transform);
        return true;
    } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLanding: could not transform the gripper to world: %s",
            e.what()
        );
        return false;
    }

}

bool CableLandingManeuverServer::isCablePoseConsistentWithLock(
    const iii_drone::types::point_t & cable_position_world,
    double & orthogonal_distance
) const {

    if (!line_pid_target_lock_initialized_) {
        orthogonal_distance = 0.0;
        return true;
    }

    vector_t cable_direction_world = line_pid_heading_lock_.directionWorld();
    if (cable_direction_world.norm() < 1e-6) {
        cable_direction_world = vector_t::UnitX();
    } else {
        cable_direction_world.normalize();
    }

    const vector_t delta = cable_position_world - line_pid_anchor_point_world_;
    const vector_t orthogonal_delta = delta - delta.dot(cable_direction_world) * cable_direction_world;
    orthogonal_distance = orthogonal_delta.norm();

    double max_orthogonal_distance = 0.20;
    try {
        max_orthogonal_distance = configuration_->GetParameter(
            "/control/maneuver_controller/cable_landing_target_lock_max_orthogonal_distance"
        ).as_double();
    } catch (const std::runtime_error & e) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            5000,
            "CableLandingManeuverServer::isCablePoseConsistentWithLock(): Missing target lock parameter, using default %.3f m: %s",
            max_orthogonal_distance,
            e.what()
        );
    }

    return orthogonal_distance <= max_orthogonal_distance;

}

bool CableLandingManeuverServer::nearLockedConductor() const {
    if (!line_pid_has_last_cable_pose_) {
        return false;
    }
    try {
        const double radius = configuration_->GetParameter(
            "/control/maneuver_controller/cable_landing_safety_zone_radius"
        ).as_double();
        // Measured at the gripper, the part that meets the conductor (the
        // body sits ~0.4 m below it), consistent with the landing's own zone.
        iii_drone::types::vector_t lock_in_gripper;
        return getTargetPointInCableGripperFrame(lock_in_gripper) &&
            lock_in_gripper.norm() <= radius;
    } catch (const std::runtime_error &) {
        return false;  // Unknown zone: keep the warning level.
    }
}

bool CableLandingManeuverServer::getStableCablePose(
    iii_drone::types::pose_t & cable_pose_world
) {

    auto cda_handler = awareness_handler();
    double orthogonal_distance = 0.0;
    // Within the near-cable zone the mmWave is effectively at the conductor and
    // below its useful range, so perception disagreeing with the lock is the
    // expected physics the lock fallback exists for; elsewhere it is a warning.
    const bool near_contact = nearLockedConductor();
    auto log_lock_event = [&](const std::string & text) {
        if (near_contact) {
            RCLCPP_INFO_THROTTLE(node()->get_logger(), *node()->get_clock(), 1000, "%s", text.c_str());
        } else {
            RCLCPP_WARN_THROTTLE(node()->get_logger(), *node()->get_clock(), 1000, "%s", text.c_str());
        }
    };

    // Inside the gripper the sensor no longer sees the conductor and its
    // estimate jumps by centimetres; the conductor does not move, so steer to
    // the last estimate seen before, using the vehicle's own odometry.
    if (conductorEstimateFrozen()) {
        cable_pose_world = line_pid_last_cable_pose_world_;
        return true;
    }

    // Leaving the sensor's view just below the gripper, the mapped conductor
    // jumps, and a brief spurious re-detection there jumps too: freeze the
    // last estimate seen at the first loss of view near the conductor.
    if (detail::FreezeConductorEstimateOnLossOfView(
            conductor_estimate_frozen_, near_contact, line_pid_has_last_cable_pose_, targetLineInView())) {
        conductor_estimate_frozen_ = true;
        noteConductorFrozen();
        vector_t frozen_in_gripper;
        if (getTargetPointInCableGripperFrame(frozen_in_gripper)) {
            conductor_freeze_z_gripper_ = frozen_in_gripper(2);
        }
        const auto & frozen = line_pid_last_cable_pose_world_.position;
        RCLCPP_INFO(
            node()->get_logger(),
            "CableLandingManeuverServer::getStableCablePose(): Conductor left the sensor view near the gripper; "
            "steering to its last estimate [%.3f, %.3f, %.3f] (world, gripper z %.3f) from here.",
            frozen(0),
            frozen(1),
            frozen(2),
            conductor_freeze_z_gripper_
        );
        cable_pose_world = line_pid_last_cable_pose_world_;
        return true;
    }

    try {
        pose_t candidate_pose = cda_handler->GetPoseOfTarget(target_adapter_);
        if (isCablePoseConsistentWithLock(candidate_pose.position, orthogonal_distance)) {
            cable_pose_world = candidate_pose;
            noteCableEstimate(line_pid_last_cable_pose_world_, line_pid_has_last_cable_pose_, candidate_pose);
            line_pid_last_cable_pose_world_ = candidate_pose;
            line_pid_has_last_cable_pose_ = true;
            return true;
        }

        char text[256];
        std::snprintf(text, sizeof(text),
            "CableLandingManeuverServer::getStableCablePose(): target id %d jumped %.3f m from locked conductor; attempting physical-line reacquisition.",
            target_adapter_->target_id(),
            orthogonal_distance);
        log_lock_event(text);
    } catch (const std::runtime_error & e) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::getStableCablePose(): Target id %d is not visible: %s",
            target_adapter_->target_id(),
            e.what()
        );
    }

    if (line_pid_target_lock_initialized_) {
        try {
            PowerlineAdapter powerline_adapter = cda_handler->GetPowerlineAdapter();
            powerline_adapter.Transform(
                configuration_->GetParameter("/tf/world_frame_id").as_string(),
                cda_handler->tf_buffer()
            );

            const auto lines = powerline_adapter.single_line_adapters();
            double best_distance = std::numeric_limits<double>::infinity();
            SingleLineAdapter best_line;
            bool has_best_line = false;

            for (const auto & line : lines) {
                double line_distance = 0.0;
                if (!isCablePoseConsistentWithLock(line.position(), line_distance)) {
                    if (line_distance < best_distance) {
                        best_distance = line_distance;
                    }
                    continue;
                }
                if (!has_best_line || line_distance < best_distance) {
                    best_line = line;
                    best_distance = line_distance;
                    has_best_line = true;
                }
            }

            if (has_best_line) {
                const TargetAdapter current_target = target_adapter_.Load();
                if (best_line.id() != current_target.target_id()) {
                    TargetAdapter reacquired_target(
                        TARGET_TYPE_CABLE,
                        best_line.id(),
                        current_target.reference_frame_id(),
                        current_target.target_transform()
                    );
                    target_adapter_ = reacquired_target;
                    cda_handler->SetTarget(reacquired_target);

                    RCLCPP_WARN(
                        node()->get_logger(),
                        "CableLandingManeuverServer::getStableCablePose(): Reacquired locked physical conductor as detected line id %d (previous id %d, orthogonal distance %.3f m).",
                        best_line.id(),
                        current_target.target_id(),
                        best_distance
                    );
                }

                cable_pose_world = poseFromPose(best_line.position(), best_line.quaternion());
                noteCableEstimate(line_pid_last_cable_pose_world_, line_pid_has_last_cable_pose_, cable_pose_world);
                line_pid_last_cable_pose_world_ = cable_pose_world;
                line_pid_has_last_cable_pose_ = true;
                return true;
            }

            char text[256];
            std::snprintf(text, sizeof(text),
                "CableLandingManeuverServer::getStableCablePose(): No detected line matched locked conductor; best orthogonal distance %.3f m.",
                best_distance);
            log_lock_event(text);
        } catch (const std::runtime_error & e) {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(),
                *node()->get_clock(),
                1000,
                "CableLandingManeuverServer::getStableCablePose(): Could not inspect current powerline for target reacquisition: %s",
                e.what()
            );
        }
    }

    if (line_pid_has_last_cable_pose_) {
        cable_pose_world = line_pid_last_cable_pose_world_;
        log_lock_event(
            "CableLandingManeuverServer::getStableCablePose(): Continuing with last locked cable pose while perception target is unavailable or inconsistent.");
        return true;
    }

    return false;

}

double CableLandingManeuverServer::computePidOutput(
    PidState & pid_state,
    double error,
    double dt,
    double kp,
    double ki,
    double kd,
    double integral_limit,
    double output_limit
) const {

    pid_state.integral += error * dt;
    pid_state.integral = clampMagnitude(pid_state.integral, integral_limit);

    double derivative = 0.0;
    if (pid_state.has_previous_error && dt > 0.0) {
        derivative = (error - pid_state.previous_error) / dt;
    }

    pid_state.previous_error = error;
    pid_state.has_previous_error = true;

    return clampMagnitude(kp * error + ki * pid_state.integral + kd * derivative, output_limit);

}

bool CableLandingManeuverServer::hasSucceeded(Maneuver &) {

    auto cda_handler = awareness_handler();

    if (configuration_->GetParameter("/control/maneuver_controller/use_gripper_status_condition").as_bool()) {

        // Only a confirmed latch whose conductor was seen carrying the
        // aircraft (CableHoldCheck), with the latch still confirmed now.
        const auto now = vehicle_now();
        std::lock_guard<std::mutex> lock(latch_phase_mutex_);
        if (latch_phase_ == LatchPhase::kPassed && cda_handler->gripper_latched(now)) {
            if (!latch_phase_success_logged_) {
                latch_phase_success_logged_ = true;
                RCLCPP_INFO(
                    node()->get_logger(),
                    "CableLandingManeuverServer::hasSucceeded(): latch confirmed (%s) and the conductor carries the "
                    "aircraft (thrust down to %.2f x hover thrust %.3f, largest sink %.3f m): succeeded.",
                    cda_handler->gripper_evidence().DescribeStatus(now).c_str(),
                    hold_check_.StageFraction(), hold_check_.hover_thrust(), hold_check_.max_sink_seen()
                );
            }
            return true;
        }

        return false;

    }

    State state = cda_handler->GetState();

    Reference target_reference = getUpdatedTargetReference(state);

    const double position_distance = (state.position() - target_reference.position()).norm();
    const double yaw_error = std::abs(shortestCableAxisYawError(state.yaw(), target_reference.yaw()));
    const double distance = std::hypot(position_distance, yaw_error);

    if(distance < configuration_->GetParameter("/control/maneuver_controller/cable_landing_reached_position_euclidean_distance_threshold").as_double()) {
        RCLCPP_INFO(
            node()->get_logger(),
            "CableLandingManeuverServer::hasSucceeded(): Reached position Euclidean distance threshold, succeeded."
        );
        return true;
    }

    return false;

}

bool CableLandingManeuverServer::hasFailed(Maneuver &) {

    auto cda_handler = awareness_handler();

    {
        std::lock_guard<std::mutex> lock(latch_phase_mutex_);
        if (latch_phase_ == LatchPhase::kFailed && latch_failure_ramping_) {
            // The push is still ramping down to hover (failureReference): at
            // most the ramp's duration plus a margin (about 2.8 s from the
            // largest push at the default envelope), in case no reference is
            // computed any more.
            if (vehicle_now() - latch_failure_ramp_started_ <
                    std::chrono::duration<double>(latch_failure_ramp_timeout_s_)) {
                return false;
            }
            latch_failure_ramping_ = false;
        }
        if (latch_phase_ == LatchPhase::kFailed) {
            // The code of the failure that ended the latch phase (a routed
            // failure keeps its own; a silent board at the re-check is
            // GRIPPER_NOT_READY; otherwise MANEUVER_FAILED).
            noteFailure(latch_phase_failure_code_, latch_phase_failure_);
            if (!latch_phase_failure_logged_) {
                latch_phase_failure_logged_ = true;
                RCLCPP_ERROR(
                    node()->get_logger(),
                    "CableLandingManeuverServer::hasFailed(): %s; holding position, no landing on the cable.",
                    latch_phase_failure_.c_str()
                );
            }
            return true;
        }
    }

    // The landing must end in a latched gripper within a bounded time: an
    // unarmed gripper (or one that never latches) would keep the vehicle
    // climbing into the conductor, also while the geometric on-cable test
    // below passes.
    {
        const auto now = vehicle_now();
        // From contact the latch push bounds the landing itself.
        bool latched = cda_handler->gripper_latched(now);
        {
            std::lock_guard<std::mutex> lock(latch_phase_mutex_);
            latched = latched || latch_phase_ != LatchPhase::kApproach;
        }
        // Contact as Core sees it: the (frozen) conductor estimate at the
        // gripper's capture height. The landing keeps ascending against the
        // conductor until the latch; only then does the window start.
        iii_drone::types::vector_t conductor_in_gripper;
        const bool at_capture_height =
            getTargetPointInCableGripperFrame(conductor_in_gripper) &&
            detail::ConductorEstimateShouldFreeze(conductor_in_gripper, landingParams().capture_z);
        const bool near_conductor = nearLockedConductor();
        std::lock_guard<std::mutex> lock(latch_deadline_mutex_);
        if (const auto failure = latch_deadline_.Update(now, at_capture_height, near_conductor, latched)) {
            noteFailure(iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED, *failure);
            if (!latch_deadline_failure_logged_) {
                latch_deadline_failure_logged_ = true;
                RCLCPP_ERROR(
                    node()->get_logger(),
                    "CableLandingManeuverServer::hasFailed(): %s (gripper commanded CLOSE: %s, board status age %.1f s).",
                    failure->c_str(),
                    cda_handler->gripper_commanded_close(now) ? "yes" : "no",
                    cda_handler->gripper_evidence().StatusAgeS(now)
                );
            }
            return true;
        }
    }

    // The gripper was disarmed (commanded OPEN) during the landing: a fresh
    // commanded state says so. A stale one is no evidence; the deadline
    // above still bounds the landing.
    if (cda_handler->gripper_evidence().CommandedNotClose(vehicle_now()) &&
        !cda_handler->gripper_latched()) {
        RCLCPP_ERROR_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::hasFailed(): The gripper is no longer commanded CLOSE: %s",
            cda_handler->gripper_cable_landing_refusal().c_str()
        );
        return failOrRouteToLatchPhase(iii_drone::control::maneuver::ReasonCode::GRIPPER_NOT_READY,
            "the gripper is no longer commanded CLOSE: " + cda_handler->gripper_cable_landing_refusal(), false);
    }

    Reference target_reference = getUpdatedTargetReference(cda_handler->GetState());

    if (cda_handler->on_cable()) {
        if (cda_handler->on_cable_id() != target_adapter_->target_id()) {
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(),
                *node()->get_clock(),
                1000,
                "CableLandingManeuverServer::hasFailed(): Drone is on cable but the on cable id is wrong."
            );
            return failOrRouteToLatchPhase(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "the vehicle is on a cable other than its target");
        }

        return false;
    }

    // return !cda_handler->in_flight() 
    //     || !cda_handler->offboard()
    //     || !cda_handler->armed()
    //     || cda_handler->target_adapter() != target_adapter_
    //     || !cda_handler->target_position_known()
    //     || has_failed_
    //     || !isWithinSafetyMargins(
    //         cda_handler->GetState(),
    //         target_reference
    //     );

    if (!cda_handler->in_flight()) {
        noteFailure(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the vehicle is neither in flight nor on the cable");
        RCLCPP_WARN(
            node()->get_logger(),
            "CableLandingManeuverServer::hasFailed(): Drone is not in flight and not on cable."
        );
        return true;
    }

    if (!cda_handler->offboard()) {
        noteNotInControl();
        logNotOffboard("CableLandingManeuverServer::hasFailed(): Drone is not offboard.");
        return true;
    }

    if (!cda_handler->armed()) {
        noteFailure(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the vehicle was disarmed");
        RCLCPP_WARN(
            node()->get_logger(),
            "CableLandingManeuverServer::hasFailed(): Drone is not armed."
        );
        return true;
    }

    if (cda_handler->target_adapter() != target_adapter_) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::hasFailed(): Target adapter does not match."
        );
        return failOrRouteToLatchPhase(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "the awareness target changed during the landing");
    }

    // Once the board has confirmed the latch, the push, the hold check and
    // the pre-failure CLOSED re-check decide the landing on the board state
    // and the sink alone (latchPhaseReference): the conductor sits in the
    // gripper, out of the sensor's view, and Core's on-cable view may lapse
    // between two board frames. Neither the target's visibility nor the
    // approach's geometric margins may fail the landing then; every failure
    // goes through the re-check (cable landing rework, D and E).
    bool latch_confirmed_in_latch_phase = false;
    {
        std::lock_guard<std::mutex> lock(latch_phase_mutex_);
        latch_confirmed_in_latch_phase = detail::LatchPhaseDecidesTheLanding(
            latch_phase_ == LatchPhase::kHoldCheck || latch_phase_ == LatchPhase::kPassed,
            latch_phase_ == LatchPhase::kPush && latch_push_sequence_.latched());
    }
    if (latch_confirmed_in_latch_phase) {
        return false;
    }
    {
        // The re-check waits for the board's next frame: it decides.
        std::lock_guard<std::mutex> lock(latch_phase_mutex_);
        if (latch_phase_ == LatchPhase::kRecheckWait) {
            return false;
        }
    }

    if (!cda_handler->target_position_known() && !line_pid_has_last_cable_pose_) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::hasFailed(): Target position is not known."
        );
        return failOrRouteToLatchPhase(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "the conductor's position is not known");
    }

    if (!cda_handler->target_position_known() && line_pid_has_last_cable_pose_) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::hasFailed(): Target position is not currently known; continuing with locked cable pose."
        );
    }

    if (has_failed_) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::hasFailed(): Has failed flag is set."
        );
        return failOrRouteToLatchPhase(iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED,
            "the landing's reference could not be computed (has-failed flag)");
    }

    bool latch_phase_started = false;
    {
        std::lock_guard<std::mutex> lock(latch_phase_mutex_);
        latch_phase_started = latch_phase_ != LatchPhase::kApproach;
    }
    if (!isWithinSafetyMargins(
        cda_handler->GetState(),
        target_reference,
        latch_phase_started
    )) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::hasFailed(): Drone is not within safety margins."
        );
        return failOrRouteToLatchPhase(iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED,
            "a safety margin failed (see the line before: the V gate, or the conductor not placeable in the gripper frame)");
    }

    return false;

}

bool CableLandingManeuverServer::failOrRouteToLatchPhase(
    const std::string & code, const std::string & reason, bool recheck) {

    std::lock_guard<std::mutex> lock(latch_phase_mutex_);
    const auto now = vehicle_now();
    const double pending_s = routed_failure_
        ? std::chrono::duration<double>(now - routed_failure_since_).count() : 0.0;
    // The reference loop takes a routed failure up within a period or two.
    constexpr double kRoutedFailurePendingLimitS = 1.0;
    switch (detail::RouteLandingFailure(
        latch_phase_ != LatchPhase::kApproach,
        latch_phase_ == LatchPhase::kRecheckWait || latch_phase_ == LatchPhase::kFailed,
        pending_s, kRoutedFailurePendingLimitS)) {
        case detail::LandingFailureRoute::kFailNow:
            // The approach (or a routed failure nobody took up): this failure
            // ends the landing with its own code; noteFailure keeps the first.
            if (routed_failure_) {
                noteFailure(routed_failure_code_, *routed_failure_);
            }
            noteFailure(code, reason);
            if (routed_failure_) {
                RCLCPP_ERROR(
                    node()->get_logger(),
                    "CableLandingManeuverServer::hasFailed(): %s; no reference took the failure up within %.1f s: "
                    "the landing fails now.",
                    routed_failure_->c_str(), kRoutedFailurePendingLimitS
                );
            }
            return true;
        case detail::LandingFailureRoute::kRoute:
            if (!routed_failure_) {
                routed_failure_ = reason;
                routed_failure_code_ = code;
                routed_failure_recheck_ = recheck;
                routed_failure_since_ = now;
                RCLCPP_WARN(
                    node()->get_logger(),
                    "CableLandingManeuverServer::hasFailed(): %s during the latch phase (%.2f s after contact): "
                    "ending it through the push's ramp-down to hover%s.",
                    reason.c_str(), std::chrono::duration<double>(now - latch_push_started_at_).count(),
                    recheck ? " and the CLOSED re-check" : " (no CLOSED re-check: the gripper is not commanded CLOSE)"
                );
            }
            return false;
        case detail::LandingFailureRoute::kAlreadyHandled:
        default:
            return false;
    }

}

std::shared_ptr<void> CableLandingManeuverServer::getFeedback(Maneuver &) {

    auto feedback = std::make_shared<iii_drone_interfaces::action::CableLanding::Feedback>();

    State state = awareness_handler()->GetState();

    Reference target_reference = getUpdatedTargetReference(state);

    std::string world_frame_id = configuration_->GetParameter("/tf/world_frame_id").as_string();

    // The line PID plans no trajectory: planned_path carries only its frame.
    feedback->planned_path.header.frame_id = world_frame_id;
    feedback->planned_path.header.stamp = node()->now();
    feedback->vehicle_pose = StateAdapter(awareness_handler()->GetState()).ToPoseStampedMsg(world_frame_id);
    feedback->distance_vehicle_to_cable = (state.position() - target_reference.position()).norm();

    return std::static_pointer_cast<void>(feedback);

}

void CableLandingManeuverServer::publishResultAndFinalize(
    Maneuver & maneuver,
    maneuver_result_type_t maneuver_result_type
) {

    // The reach_cable tree retries CableLanding only after ACTION_ABORTED.
    // Success or cancellation must not let a later cycle reuse this lock.
    line_pid_lock_retry_eligible_ =
        maneuver_result_type == MANEUVER_RESULT_TYPE_ABORT &&
        line_pid_lock_owned_by_execution_.Load() && line_pid_has_last_cable_pose_;
    line_pid_lock_owned_by_execution_ = false;

    awareness_handler()->SetCableContact(false);

    auto result = std::make_shared<iii_drone_interfaces::action::CableLanding::Result>();
    // Why it did not succeed: the stable code and message (empty on success).
    fillResultReason(*result);
    auto goal_handle = std::static_pointer_cast<GoalHandleCableLanding>(maneuver.goal_handle());

    switch (maneuver_result_type) {
        case MANEUVER_RESULT_TYPE_SUCCEED:
            result->success = true;
            goal_handle->succeed(result);
            break;
        case MANEUVER_RESULT_TYPE_ABORT:
            result->success = false;
            goal_handle->abort(result);
            break;
        case MANEUVER_RESULT_TYPE_CANCEL:
            result->success = false;
            goal_handle->canceled(result);
            awareness_handler()->ClearTarget();
            break;
    }

}

void CableLandingManeuverServer::registerReferenceCallbackOnSuccess(const Maneuver &) {

    // registered_maneuvers() returns a copy: take the server within this
    // statement, never an iterator into the temporary map.
    std::shared_ptr<HoverOnCableManeuverServer> hover_on_cable_maneuver_server = std::static_pointer_cast<HoverOnCableManeuverServer>(
        registered_maneuvers().at(MANEUVER_TYPE_HOVER_ON_CABLE));

    // HoverOnCable reads the default rates at every reference.
    hover_on_cable_maneuver_server->UpdateWithDefaultRates(target_adapter_->target_id());

    registerCallback(
        std::bind(
            &HoverOnCableManeuverServer::GetReference,
            hover_on_cable_maneuver_server,
            std::placeholders::_1
        ),
        hover_on_cable_maneuver_server->action_name()
    );

}

Reference CableLandingManeuverServer::getUpdatedTargetReference(
    const iii_drone::control::State & state,
    bool compute
) {

    static Atomic<Reference> target_reference;

    if (compute || first_iteration_) {

        auto cda_handler = awareness_handler();

        transform_matrix_t target_transform;

        auto targetTransformFromCablePose = [this, cda_handler](
            const pose_t & cable_pose_world
        ) -> transform_matrix_t {
            const TargetAdapter current_target = target_adapter_.Load();
            const transform_matrix_t w_T_c = createTransformMatrix(
                cable_pose_world.position,
                cable_pose_world.orientation
            );
            // The same frame-aware composition as the live target
            // (ComposeObjectTargetTransform): a body-frame target applies the
            // fixed body offset, a world-frame target never the drone's pose.
            try {
                return cda_handler->ComposeObjectTargetTransform(w_T_c, current_target);
            } catch (const std::runtime_error & e) {
                throw std::runtime_error(
                    "CableLandingManeuverServer::getUpdatedTargetReference(): "
                    "could not compose the cached cable pose with the target: " +
                    std::string(e.what())
                );
            }
        };

        try {

            if (conductor_estimate_frozen_ && line_pid_has_last_cable_pose_) {
                // The same frozen conductor the line PID steers to.
                target_transform = targetTransformFromCablePose(line_pid_last_cable_pose_world_);
            } else try {
                target_transform = cda_handler->ComputeTargetTransform(target_adapter_);
            } catch (const std::runtime_error & e) {
                if (!line_pid_has_last_cable_pose_) {
                    throw;
                }
                RCLCPP_WARN_THROTTLE(
                    node()->get_logger(),
                    *node()->get_clock(),
                    1000,
                    "CableLandingManeuverServer::getUpdatedTargetReference(): Live target transform unavailable, using cached cable pose fallback: %s",
                    e.what()
                );
                target_transform = targetTransformFromCablePose(line_pid_last_cable_pose_world_);
            }

        } catch (const std::runtime_error &e) {

            RCLCPP_WARN_THROTTLE(
                node()->get_logger(),
                *node()->get_clock(),
                1000,
                "CableLandingManeuverServer::getUpdatedTargetReference(): Target is not visible."
            );

            has_failed_ = true;

            return Reference(
                state.position(),
                state.yaw()
            );

        }

        double raw_target_yaw = quatToEul(matToQuat(target_transform.block<3, 3>(0, 0)))[2];
        const bool line_pid_heading_locked = line_pid_heading_lock_.locked();
        if (line_pid_heading_locked) {
            const vector_t & locked_direction = line_pid_heading_lock_.directionWorld();
            if (!locked_direction.allFinite() || locked_direction.norm() < 1e-6) {
                has_failed_ = true;
                return Reference(state, true, true);
            }
            raw_target_yaw = line_pid_heading_lock_.yawWorld();
        }
        double target_yaw = line_pid_heading_locked
            ? raw_target_yaw
            : state.yaw() + shortestCableAxisYawError(state.yaw(), raw_target_yaw);

        // The gripper frame is rolled and yawed relative to the drone.  Taking
        // yaw from the fully composed world-to-drone target transform therefore
        // does not preserve cable-axis equivalence and can request a large yaw
        // step immediately after the explicit gripper-alignment maneuver.  Use
        // the same gripper-frame cable-axis error as GetGripperAlignmentYaw so
        // the landing handoff is continuous.  Keep the composed-transform yaw
        // as a fallback for a transient perception/TF miss.
        if (!line_pid_heading_locked) {
            try {
                const PowerlineAdapter powerline = cda_handler->GetPowerlineAdapter();
                const SingleLineAdapter target_line = powerline.GetLine(target_adapter_->target_id());

                geometry_msgs::msg::QuaternionStamped source_q_cable;
                source_q_cable.header.frame_id = target_line.frame_id();
                source_q_cable.header.stamp = builtin_interfaces::msg::Time();
                source_q_cable.quaternion = quaternionMsgFromQuaternion(target_line.quaternion());

                const auto gripper_q_cable = cda_handler->tf_buffer()->transform(
                    source_q_cable,
                    target_adapter_->reference_frame_id()
                );
                const double raw_gripper_yaw_error = quatToEul(
                    quaternionFromQuaternionMsg(gripper_q_cable.quaternion)
                )(2);
                const double gripper_axis_yaw_error = shortestCableAxisYawError(
                    0.0,
                    raw_gripper_yaw_error
                );
                target_yaw = state.yaw() + gripper_axis_yaw_error;

                RCLCPP_DEBUG_THROTTLE(
                    node()->get_logger(),
                    *node()->get_clock(),
                    1000,
                    "CableLandingManeuverServer::getUpdatedTargetReference(): gripper-frame cable alignment raw_error=%.3f axis_error=%.3f target_yaw=%.3f composed_target_yaw=%.3f",
                    raw_gripper_yaw_error,
                    gripper_axis_yaw_error,
                    target_yaw,
                    raw_target_yaw
                );
            } catch (const tf2::TransformException & e) {
                RCLCPP_WARN_THROTTLE(
                    node()->get_logger(),
                    *node()->get_clock(),
                    1000,
                    "CableLandingManeuverServer::getUpdatedTargetReference(): Could not transform cable orientation into gripper frame; using composed target yaw: %s",
                    e.what()
                );
            } catch (const std::runtime_error & e) {
                RCLCPP_WARN_THROTTLE(
                    node()->get_logger(),
                    *node()->get_clock(),
                    1000,
                    "CableLandingManeuverServer::getUpdatedTargetReference(): Could not derive gripper-frame cable yaw; using composed target yaw: %s",
                    e.what()
                );
            }
        }

        target_reference = Reference(
            target_transform.block<3, 1>(0, 3),
            target_yaw
        );

        RCLCPP_DEBUG_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::getUpdatedTargetReference(): target_id=%d reference=[%.3f, %.3f, %.3f, raw_yaw=%.3f, axis_yaw=%.3f]",
            target_adapter_->target_id(),
            target_reference->position()(0),
            target_reference->position()(1),
            target_reference->position()(2),
            raw_target_yaw,
            target_reference->yaw()
        );

    }

    return target_reference;

}

bool CableLandingManeuverServer::isWithinSafetyZone(
    const iii_drone::control::State & state,
    const iii_drone::control::Reference & target_reference
) const {

    point_t drone_pos = state.position();
    point_t target_pos = target_reference.position();

    bool is_within_safety_zone = (drone_pos - target_pos).norm() <= configuration_->GetParameter("/control/maneuver_controller/cable_landing_safety_zone_radius").as_double();

    return is_within_safety_zone;

}

bool CableLandingManeuverServer::isWithinSafetyMargins(
    const iii_drone::control::State & state,
    const iii_drone::control::Reference & target_reference,
    bool latch_phase_started
) const {

    vector_t target_point_gripper;
    if (
        !getTargetPointInCableGripperFrame(target_point_gripper)
        || !isTargetWithinGripperVGate(target_point_gripper)
    ) {
        return false;
    }

    float cable_landing_safety_margin_max_xy_position_error = configuration_->GetParameter("/control/maneuver_controller/cable_landing_safety_margin_max_xy_position_error").as_double();
    float cable_landing_safety_margin_max_xy_velocity = configuration_->GetParameter("/control/maneuver_controller/cable_landing_safety_margin_max_xy_velocity").as_double();
    float cable_landing_safety_margin_max_yaw_error = configuration_->GetParameter("/control/maneuver_controller/cable_landing_safety_margin_max_yaw_error").as_double();
    float cable_landing_safety_margin_max_yaw_rate = configuration_->GetParameter("/control/maneuver_controller/cable_landing_safety_margin_max_yaw_rate").as_double();

    float cable_landing_safety_margin_max_negative_vertical_distance = configuration_->GetParameter("/control/maneuver_controller/cable_landing_safety_margin_max_negative_vertical_distance").as_double();
    float cable_landing_safety_margin_cone_slope = configuration_->GetParameter("/control/maneuver_controller/cable_landing_safety_margin_cone_slope").as_double();
    float cable_landing_safety_margin_cone_tolerance = configuration_->GetParameter("/control/maneuver_controller/cable_landing_safety_margin_cone_tolerance").as_double();

    point_t drone_pos = state.position();
    point_t target_pos = target_reference.position();

    vector_t cable_direction_xy(
        std::cos(target_reference.yaw()),
        std::sin(target_reference.yaw()),
        0.0
    );

    if (cable_direction_xy.norm() < 1e-6) {
        cable_direction_xy = vector_t::UnitX();
    } else {
        cable_direction_xy.normalize();
    }

    point_t drone_pos_xy = drone_pos;
    drone_pos_xy(2) = 0;

    point_t target_pos_xy = target_pos;
    target_pos_xy(2) = 0;

    vector_t xy_error_vector = drone_pos_xy - target_pos_xy;
    const double along_cable_position_error = xy_error_vector.dot(cable_direction_xy);
    vector_t perpendicular_position_error_vector = xy_error_vector - along_cable_position_error * cable_direction_xy;
    const double perpendicular_position_error = perpendicular_position_error_vector.norm();

    (void)cable_landing_safety_margin_max_xy_position_error;
    (void)along_cable_position_error;
    // Replaced by the cable-gripper-frame V gate. Keep the perpendicular error
    // calculation for safety cone history and debug context, but do not fail on it.

    float z_distance = drone_pos(2) - target_pos(2);

    if (detail::AboveTargetBoundViolated(
            z_distance, cable_landing_safety_margin_max_negative_vertical_distance, latch_phase_started)) {

        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::isWithinSafetyMargins(): Above-target distance violated: z_distance=%.4f threshold=%.4f drone_z=%.4f target_z=%.4f; %s",
            z_distance,
            cable_landing_safety_margin_max_negative_vertical_distance,
            drone_pos(2),
            target_pos(2),
            describeLandingContext().c_str()
        );
        return false;

    }

    if (!isWithinSafetyZone(
        state,
        target_reference
    )) {
        const double distance = (state.position() - target_reference.position()).norm();
        const double threshold = configuration_->GetParameter(
            "/control/maneuver_controller/cable_landing_safety_zone_radius"
        ).as_double();
        RCLCPP_INFO_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::isWithinSafetyMargins(): Outside near-cable safety zone; deferring tight lateral/yaw checks: distance=%.4f threshold=%.4f drone=[%.4f, %.4f, %.4f] target=[%.4f, %.4f, %.4f]",
            distance,
            threshold,
            state.position()(0),
            state.position()(1),
            state.position()(2),
            target_reference.position()(0),
            target_reference.position()(1),
            target_reference.position()(2)
        );
        return true;
    }

    z_distance = abs(z_distance);

    (void)z_distance;
    (void)perpendicular_position_error;
    (void)cable_landing_safety_margin_cone_tolerance;
    (void)cable_landing_safety_margin_cone_slope;
    // Safety cone replaced by the cable-gripper-frame V gate.

    vector_t drone_vel = state.velocity();
    const double perpendicular_velocity = detail::PerpendicularVelocity(drone_vel, target_reference.yaw());
    const double along_cable_velocity =
        static_cast<double>(drone_vel(0)) * cable_direction_xy(0) + static_cast<double>(drone_vel(1)) * cable_direction_xy(1);

    quaternion_t drone_quat = state.quaternion();
    quaternion_t target_quat = eulToQuat(
        euler_angles_t(
            0, 
            0, 
            target_reference.yaw()
        )
    );
    quaternion_t drone_quat_inv = quatInv(drone_quat);
    quaternion_t quat_error = quatMultiply(
        drone_quat_inv,
        target_quat
    );
    euler_angles_t eul_error = quatToEul(quat_error);
    const double yaw_error = shortestCableAxisYawError(0.0, eul_error(2));

    vector_t drone_angular_vel = state.angular_velocity();
    const double yaw_rate = drone_angular_vel(2);

    detail::ApproachMotionLimits limits;
    limits.max_perpendicular_velocity = cable_landing_safety_margin_max_xy_velocity;
    limits.max_yaw_error = cable_landing_safety_margin_max_yaw_error;
    limits.max_yaw_rate = cable_landing_safety_margin_max_yaw_rate;

    // The approach's motion margins judge the approach only; from contact on
    // the motion is the contact's (detail::ApproachMotionMarginViolated).
    switch (detail::ApproachMotionMarginViolated(
        perpendicular_velocity, yaw_error, yaw_rate, limits, latch_phase_started)) {
        case detail::ApproachMotionViolation::kPerpendicularVelocity:
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(),
                *node()->get_clock(),
                1000,
                "CableLandingManeuverServer::isWithinSafetyMargins(): Perpendicular velocity violated: perp_velocity=%.4f along_velocity=%.4f threshold=%.4f velocity=[%.4f, %.4f, %.4f] cable_dir_xy=[%.4f, %.4f]; %s",
                perpendicular_velocity,
                along_cable_velocity,
                cable_landing_safety_margin_max_xy_velocity,
                drone_vel(0),
                drone_vel(1),
                drone_vel(2),
                cable_direction_xy(0),
                cable_direction_xy(1),
                describeLandingContext().c_str()
            );
            return false;
        case detail::ApproachMotionViolation::kYawError:
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(),
                *node()->get_clock(),
                1000,
                "CableLandingManeuverServer::isWithinSafetyMargins(): Yaw axis error violated: raw_yaw_error=%.4f axis_yaw_error=%.4f threshold=%.4f target_yaw=%.4f; %s",
                eul_error(2),
                yaw_error,
                cable_landing_safety_margin_max_yaw_error,
                target_reference.yaw(),
                describeLandingContext().c_str()
            );
            return false;
        case detail::ApproachMotionViolation::kYawRate:
            RCLCPP_WARN_THROTTLE(
                node()->get_logger(),
                *node()->get_clock(),
                1000,
                "CableLandingManeuverServer::isWithinSafetyMargins(): Yaw rate violated: yaw_rate=%.4f threshold=%.4f angular_velocity=[%.4f, %.4f, %.4f]; %s",
                yaw_rate,
                cable_landing_safety_margin_max_yaw_rate,
                drone_angular_vel(0),
                drone_angular_vel(1),
                drone_angular_vel(2),
                describeLandingContext().c_str()
            );
            return false;
        case detail::ApproachMotionViolation::kNone:
        default:
            break;
    }

    return true;

}

void CableLandingManeuverServer::noteCableEstimate(
    const pose_t & previous,
    bool had_previous,
    const pose_t & estimate
) {

    double jump = 0.0;
    if (had_previous) {
        const vector_t direction = line_pid_heading_lock_.locked()
            ? line_pid_heading_lock_.directionWorld()
            : vector_t(vector_t::Constant(std::numeric_limits<float>::quiet_NaN()));
        jump = detail::ConductorEstimateJump(estimate.position - previous.position, direction);
    }
    std::lock_guard<std::mutex> lock(landing_diagnostics_mutex_);
    cable_estimate_updated_at_ = vehicle_now();
    cable_estimate_last_jump_m_ = jump;
    if (std::isfinite(jump)) {
        cable_estimate_largest_jump_m_ = std::max(cable_estimate_largest_jump_m_, jump);
    }

}

void CableLandingManeuverServer::noteConductorFrozen() {
    std::lock_guard<std::mutex> lock(landing_diagnostics_mutex_);
    conductor_frozen_at_ = vehicle_now();
}

std::string CableLandingManeuverServer::describeLandingContext() const {

    const auto now = vehicle_now();
    const auto seconds_since = [&now](std::chrono::steady_clock::time_point then) {
        return std::chrono::duration<double>(now - then).count();
    };

    detail::LandingContext context;
    {
        std::lock_guard<std::mutex> lock(latch_phase_mutex_);
        context.contact = latch_phase_ != LatchPhase::kApproach;
        if (context.contact) {
            context.since_contact_s = seconds_since(latch_push_started_at_);
            context.contact_cause = latch_push_cause_;
            context.latch_confirmed = latch_push_sequence_.latched() ||
                latch_phase_ == LatchPhase::kHoldCheck || latch_phase_ == LatchPhase::kPassed;
            context.reference_acceleration_z = latchPhaseAcceleration();
        }
    }
    context.board = awareness_handler()->gripper_evidence().DescribeStatus(now);
    {
        std::lock_guard<std::mutex> lock(landing_diagnostics_mutex_);
        context.estimate_known = cable_estimate_updated_at_.has_value();
        if (context.estimate_known) {
            context.estimate_age_s = seconds_since(*cable_estimate_updated_at_);
        }
        context.estimate_frozen = conductor_frozen_at_.has_value();
        if (context.estimate_frozen) {
            context.frozen_for_s = seconds_since(*conductor_frozen_at_);
        }
        context.estimate_last_jump_m = cable_estimate_last_jump_m_;
        context.estimate_largest_jump_m = cable_estimate_largest_jump_m_;
        context.reference_velocity = approach_reference_velocity_;
    }
    return detail::DescribeLandingContext(context);

}


bool CableLandingManeuverServer::getTargetPointInCableGripperFrame(
    iii_drone::types::vector_t & target_point_gripper
) const {

    auto cda_handler = awareness_handler();

    geometry_msgs::msg::PoseStamped target_pose_world;
    target_pose_world.header.frame_id = configuration_->GetParameter("/tf/world_frame_id").as_string();

    try {
        pose_t target_pose;
        if (line_pid_has_last_cable_pose_) {
            target_pose = line_pid_last_cable_pose_world_;
        } else {
            target_pose = cda_handler->GetPoseOfTarget(target_adapter_);
        }
        target_pose_world.pose.position.x = target_pose.position(0);
        target_pose_world.pose.position.y = target_pose.position(1);
        target_pose_world.pose.position.z = target_pose.position(2);
        target_pose_world.pose.orientation.w = 1.0;
    } catch (const std::runtime_error & e) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::getTargetPointInCableGripperFrame(): Could not get target pose: %s",
            e.what()
        );
        return false;
    }

    try {
        const auto target_pose_gripper = cda_handler->tf_buffer()->transform(
            target_pose_world,
            configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string()
        );

        target_point_gripper = vector_t(
            target_pose_gripper.pose.position.x,
            target_pose_gripper.pose.position.y,
            target_pose_gripper.pose.position.z
        );
    } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::getTargetPointInCableGripperFrame(): Could not transform target point to gripper frame: %s",
            e.what()
        );
        return false;
    }

    return true;

}

double CableLandingManeuverServer::gateHeight(double target_z_gripper) const {

    // Below the freeze height the V gate would keep narrowing to its apex,
    // demanding a precision the frozen estimate (a few cm) cannot give while
    // the gripper's slot centres the conductor. Hold the width the gate had
    // where the estimate froze: a real miss of the lips still fails it.
    return detail::VGateHeight(
        target_z_gripper,
        conductor_estimate_frozen_,
        conductor_freeze_z_gripper_,
        landingParams().capture_z
    );

}

bool CableLandingManeuverServer::targetLineInView() {
    try {
        return awareness_handler()->GetPowerlineAdapter().GetLine(target_adapter_->target_id()).in_fov();
    } catch (const std::runtime_error &) {
        // Unknown: let the regular target handling report it.
        return true;
    }
}

bool CableLandingManeuverServer::conductorEstimateFrozen() {

    if (conductor_estimate_frozen_) return true;
    if (!line_pid_has_last_cable_pose_) return false;

    vector_t target_point_gripper;
    if (!getTargetPointInCableGripperFrame(target_point_gripper)) return false;
    if (!detail::ConductorEstimateShouldFreeze(target_point_gripper, landingParams().capture_z)) return false;

    conductor_estimate_frozen_ = true;
    noteConductorFrozen();
    conductor_freeze_z_gripper_ = target_point_gripper(2);
    const auto & frozen = line_pid_last_cable_pose_world_.position;
    RCLCPP_INFO(
        node()->get_logger(),
        "CableLandingManeuverServer::conductorEstimateFrozen(): Conductor at the gripper (target_gripper=[%.4f, %.4f, %.4f]); "
        "steering to its last estimate [%.3f, %.3f, %.3f] (world) from here.",
        target_point_gripper(0),
        target_point_gripper(1),
        target_point_gripper(2),
        frozen(0),
        frozen(1),
        frozen(2)
    );
    return true;

}

bool CableLandingManeuverServer::isTargetWithinGripperVGate(
    const iii_drone::types::vector_t & target_point_gripper
) const {

    const double apex_z = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_gripper_v_gate_apex_z"
    ).as_double();
    const double reference_z = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_gripper_v_gate_reference_z"
    ).as_double();
    const double half_width_at_reference_z = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_gripper_v_gate_half_width_at_reference_z"
    ).as_double();
    const double center_y = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_gripper_v_gate_center_y"
    ).as_double();
    const double violation_grace_s = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_gripper_v_gate_violation_grace_s"
    ).as_double();

    const double height = reference_z - apex_z;
    if (height <= 0.0 || half_width_at_reference_z <= 0.0) {
        // A configuration fault, checked on every call: ERROR, once per 5 s.
        RCLCPP_ERROR_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            5000,
            "CableLanding: invalid V gate configuration: apex_z=%.4f reference_z=%.4f half_width_at_reference_z=%.4f; "
            "the target counts as outside the gate",
            apex_z,
            reference_z,
            half_width_at_reference_z
        );
        return false;
    }

    const double z_above_apex = gateHeight(target_point_gripper(2)) - apex_z;
    const double lateral_y = target_point_gripper(1) - center_y;
    const double allowed_lateral_y = z_above_apex * half_width_at_reference_z / height;

    const bool violated = z_above_apex < 0.0 || std::abs(lateral_y) > allowed_lateral_y;
    if (violated) {
        const auto now = node()->now();
        if (violation_grace_s > 0.0) {
            if (!gripper_v_gate_violation_active_) {
                gripper_v_gate_violation_started_ = now;
                gripper_v_gate_violation_active_ = true;
            }

            const double violation_duration_s = (now - gripper_v_gate_violation_started_).seconds();
            if (violation_duration_s < violation_grace_s) {
                // Tolerated by design; only a violation outlasting the grace
                // warns (below).
                RCLCPP_INFO_THROTTLE(
                    node()->get_logger(),
                    *node()->get_clock(),
                    1000,
                    "CableLandingManeuverServer::isTargetWithinGripperVGate(): Gripper V gate violated within grace: duration=%.3f grace=%.3f target_gripper=[%.4f, %.4f, %.4f] lateral_y=%.4f allowed_lateral_y=%.4f",
                    violation_duration_s,
                    violation_grace_s,
                    target_point_gripper(0),
                    target_point_gripper(1),
                    target_point_gripper(2),
                    lateral_y,
                    allowed_lateral_y
                );
                return true;
            }
        }

        RCLCPP_WARN_THROTTLE(
            node()->get_logger(),
            *node()->get_clock(),
            1000,
            "CableLandingManeuverServer::isTargetWithinGripperVGate(): Gripper V gate violated: target_gripper=[%.4f, %.4f, %.4f] apex_z=%.4f center_y=%.4f reference_z=%.4f half_width_at_reference_z=%.4f z_above_apex=%.4f lateral_y=%.4f allowed_lateral_y=%.4f grace=%.3f; %s",
            target_point_gripper(0),
            target_point_gripper(1),
            target_point_gripper(2),
            apex_z,
            center_y,
            reference_z,
            half_width_at_reference_z,
            z_above_apex,
            lateral_y,
            allowed_lateral_y,
            violation_grace_s,
            describeLandingContext().c_str()
        );
        return false;
    }

    gripper_v_gate_violation_active_ = false;

    RCLCPP_DEBUG_THROTTLE(
        node()->get_logger(),
        *node()->get_clock(),
        1000,
        "CableLandingManeuverServer::isTargetWithinGripperVGate(): Gripper V gate ok: target_gripper=[%.4f, %.4f, %.4f] lateral_y=%.4f allowed_lateral_y=%.4f",
        target_point_gripper(0),
        target_point_gripper(1),
        target_point_gripper(2),
        lateral_y,
        allowed_lateral_y
    );

    return true;

}

