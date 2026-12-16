/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_core/control/maneuver/hover_on_cable_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp>

#include <algorithm>

using namespace iii_drone::control::maneuver;
using namespace iii_drone::control;
using namespace iii_drone::types;
using namespace iii_drone::adapters;
using namespace iii_drone::configuration;

/*****************************************************************************/
// Implementation:
/*****************************************************************************/

HoverOnCableManeuverServer::HoverOnCableManeuverServer(
    rclcpp_lifecycle::LifecycleNode * node,
    CombinedDroneAwarenessHandler::SharedPtr combined_drone_awareness_handler,
    const std::string & action_name,
    unsigned int wait_for_execute_poll_ms,
    unsigned int evaluate_done_poll_ms,
    Configuration::SharedPtr parameters
) : ManeuverServer(
        node,
        combined_drone_awareness_handler,
        action_name,
        wait_for_execute_poll_ms,
        evaluate_done_poll_ms
    ),
    configuration_(parameters),
    has_on_fail_callback_(false),
    target_cable_id_(-1),
    target_z_velocity_(0.0),
    target_yaw_rate_(0.0) {

    createServer<HoverOnCable>();

}

bool HoverOnCableManeuverServer::CanExecuteManeuver(
    const Maneuver & maneuver,
    const iii_drone::adapters::CombinedDroneAwarenessAdapter & drone_awareness
) const {

    if (maneuver.maneuver_type() != MANEUVER_TYPE_HOVER_ON_CABLE) {
        return false;
    }

    hover_on_cable_maneuver_params_t params(maneuver.maneuver_params());

    if (params.target_z_velocity < 0.0) {
        RCLCPP_WARN(
            node()->get_logger(),
            "HoverOnCableManeuverServer::CanExecuteManeuver(): target_z_velocity must be non-negative."
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "target_z_velocity must be non-negative");
        return false;
    }

    if (!std::isfinite(params.push_upwards_acceleration) || params.push_upwards_acceleration < 0.0) {
        RCLCPP_WARN(
            node()->get_logger(),
            "HoverOnCableManeuverServer::CanExecuteManeuver(): push_upwards_acceleration must be finite and non-negative."
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "push_upwards_acceleration must be finite and non-negative");
        return false;
    }

    if (drone_awareness.target_adapter().target_type() != TARGET_TYPE_CABLE) {
        RCLCPP_WARN(
            node()->get_logger(),
            "HoverOnCableManeuverServer::CanExecuteManeuver(): target_type must be TARGET_TYPE_CABLE."
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::TARGET_INVALID, "target_type must be TARGET_TYPE_CABLE");
        return false;
    }

    if (drone_awareness.target_adapter().reference_frame_id() != configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string()) {
        RCLCPP_WARN(
            node()->get_logger(),
            "HoverOnCableManeuverServer::CanExecuteManeuver(): reference_frame_id must be gripper_frame_id."
        );
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "reference_frame_id must be gripper_frame_id");
        return false;
    }

    if (!drone_awareness.target_adapter().target_transform().isApprox(transform_matrix_t::Identity())) {
        RCLCPP_DEBUG(
            node()->get_logger(),
            "HoverOnCableManeuverServer::CanExecuteManeuver(): target_transform gripper to cable is not identity; accepting because on-cable/gripper state is authoritative."
        );
    }

    int effective_target_cable_id = params.target_cable_id;
    if (!validateAwareness(drone_awareness, effective_target_cable_id)) {
        const int awareness_target_id = drone_awareness.target_adapter().target_id();
        if (
            awareness_target_id != params.target_cable_id &&
            validateAwareness(drone_awareness, awareness_target_id)
        ) {
            effective_target_cable_id = awareness_target_id;
            RCLCPP_WARN(
                node()->get_logger(),
                "HoverOnCableManeuverServer::CanExecuteManeuver(): accepting active on-cable target id %d instead of requested id %d after cable reacquisition.",
                effective_target_cable_id,
                params.target_cable_id
            );
        } else {
            // One decision, one line: handleGoal logs the rejection with this reason.
            iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY,
                "the drone is not on target cable %d (awareness target %d)",
                params.target_cable_id, drone_awareness.target_adapter().target_id());
            return false;
        }
    }

    if (effective_target_cable_id != params.target_cable_id) {
        RCLCPP_WARN(
            node()->get_logger(),
            "HoverOnCableManeuverServer::CanExecuteManeuver(): maneuver requested stale target id %d; active target id %d will be used by execution.",
            params.target_cable_id,
            effective_target_cable_id
        );
    }

    return true;

}

iii_drone::adapters::CombinedDroneAwarenessAdapter HoverOnCableManeuverServer::ExpectedAwarenessAfterExecution(const Maneuver & maneuver) {

    hover_on_cable_maneuver_params_t params(maneuver.maneuver_params());

    int effective_target_cable_id = params.target_cable_id;
    auto current_awareness = awareness_handler()->adapter();
    if (
        current_awareness.on_cable() &&
        current_awareness.has_target() &&
        current_awareness.target_adapter().target_type() == TARGET_TYPE_CABLE &&
        current_awareness.target_adapter().reference_frame_id() == configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string() &&
        current_awareness.target_adapter().target_id() != params.target_cable_id
    ) {
        effective_target_cable_id = current_awareness.target_adapter().target_id();
        RCLCPP_WARN(
            node()->get_logger(),
            "HoverOnCableManeuverServer::ExpectedAwarenessAfterExecution(): using active on-cable target id %d instead of requested id %d.",
            effective_target_cable_id,
            params.target_cable_id
        );
    }

    TargetAdapter target_adapter = iii_drone::adapters::TargetAdapter(
        iii_drone::adapters::TARGET_TYPE_CABLE,
        effective_target_cable_id,
        configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string(),
        iii_drone::types::transform_matrix_t::Identity()
    );

    iii_drone::adapters::CombinedDroneAwarenessAdapter awareness_after = awareness_handler()->adapter();

    awareness_after.armed() = true;
    awareness_after.offboard() = true;
    awareness_after.target_adapter() = target_adapter;
    awareness_after.drone_location() = DRONE_LOCATION_ON_CABLE;

    try {
        awareness_after.state() = awareness_handler()->ComputeTargetState(target_adapter);
        awareness_after.target_position_known() = true;
    } catch (const std::runtime_error & e) {
        RCLCPP_DEBUG(
            node()->get_logger(),
            "HoverOnCableManeuverServer::ExpectedAwarenessAfterExecution(): Target state unavailable, preserving current state for on-cable projection: %s",
            e.what()
        );
    }

    return awareness_after;

}

void HoverOnCableManeuverServer::RegisterOnFailCallback(std::function<void()> on_fail_callback) {

    on_fail_callback_ = on_fail_callback;
    has_on_fail_callback_ = true;

}

bool HoverOnCableManeuverServer::Update(
    int target_cable_id,
    double target_z_velocity,
    double target_yaw_rate
) {

    if (target_z_velocity < 0.0) {
        return false;
    }

    if (!updateTarget(target_cable_id)) {
        return false;
    }

    target_z_velocity_ = target_z_velocity;
    target_yaw_rate_ = target_yaw_rate;
    use_default_rates_ = false;

    return true;

}

bool HoverOnCableManeuverServer::UpdateWithDefaultRates(int target_cable_id) {

    if (configuration_->GetParameter(
            "/control/maneuver_controller/hover_on_cable_default_z_velocity").as_double() < 0.0) {
        return false;
    }

    if (!updateTarget(target_cable_id)) {
        return false;
    }

    use_default_rates_ = true;

    return true;

}

void HoverOnCableManeuverServer::currentRates(double & z_velocity, double & yaw_rate) const {

    if (!use_default_rates_) {
        z_velocity = target_z_velocity_;
        yaw_rate = target_yaw_rate_;
        return;
    }

    z_velocity = configuration_->GetParameter(
        "/control/maneuver_controller/hover_on_cable_default_z_velocity").as_double();
    yaw_rate = configuration_->GetParameter(
        "/control/maneuver_controller/hover_on_cable_default_yaw_rate").as_double();
    if (!std::isfinite(z_velocity) || z_velocity < 0.0) {
        z_velocity = 0.0;
    }
    if (!std::isfinite(yaw_rate)) {
        yaw_rate = 0.0;
    }

}

bool HoverOnCableManeuverServer::updateTarget(int target_cable_id) {

    auto current_awareness = awareness_handler()->adapter();
    int effective_target_cable_id = target_cable_id;

    if(!validateAwareness(current_awareness, effective_target_cable_id)) {
        const int awareness_target_id = current_awareness.target_adapter().target_id();
        if (
            awareness_target_id != target_cable_id &&
            validateAwareness(current_awareness, awareness_target_id)
        ) {
            effective_target_cable_id = awareness_target_id;
            RCLCPP_WARN(
                node()->get_logger(),
                "HoverOnCableManeuverServer::Update(): using active on-cable target id %d instead of requested id %d after cable reacquisition.",
                effective_target_cable_id,
                target_cable_id
            );
        } else {
            return false;
        }
    }

    TargetAdapter target_adapter = iii_drone::adapters::TargetAdapter(
        iii_drone::adapters::TARGET_TYPE_CABLE,
        effective_target_cable_id,
        configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string(),
        iii_drone::types::transform_matrix_t::Identity()
    );

    awareness_handler()->SetTarget(target_adapter);
    
    target_cable_id_ = effective_target_cable_id;
    {
        std::lock_guard<std::mutex> lock(push_mutex_);
        push_.reset();
    }

    return true;

}

Reference HoverOnCableManeuverServer::GetReference(const State & state) {

    double target_z_velocity = 0.0;
    double target_yaw_rate = 0.0;
    currentRates(target_z_velocity, target_yaw_rate);

    // Only an executing HoverOnCable goal owns the on-cable failure check. A
    // callback retained after completion (or installed by CableLanding) has
    // no active hover to fail, and the scheduler ignores such stale failures.
    if (current_maneuver().Load().maneuver_type() == MANEUVER_TYPE_HOVER_ON_CABLE &&
        !validateAwareness(awareness_handler()->adapter(), target_cable_id_)) {

        on_fail_callback_();

    }

    {
        std::lock_guard<std::mutex> lock(push_mutex_);
        if (push_) {
            const auto now = vehicle_now();
            // Nothing holds the vehicle down once the gripper has opened (or
            // it slipped off the conductor): a rise trips the guard and the
            // push becomes a zero vertical velocity hold, so the vehicle never
            // accelerates upward without bound before CableTakeoff takes over.
            if (push_rise_guard_.Update(now, state.position()(2), state.velocity()(2))) {
                if (!push_rise_guard_logged_) {
                    push_rise_guard_logged_ = true;
                    RCLCPP_ERROR(
                        node()->get_logger(),
                        "HoverOnCableManeuverServer::GetReference(): the vehicle rose during the cable push "
                        "(vertical velocity %.2f m/s, %.2f m above the push start): nothing holds it at the "
                        "conductor; holding zero vertical velocity instead of pushing.",
                        push_rise_guard_.trip_vz(),
                        push_rise_guard_.trip_rise()
                    );
                }
                return Reference(
                    {NAN,NAN,NAN},
                    NAN,
                    vector_t(0.0, 0.0, 0.0),
                    target_yaw_rate,
                    {NAN,NAN,NAN},
                    NAN
                );
            }
            // Against the cable a vertical velocity setpoint would wind PX4's
            // integrator up to maximum thrust; an acceleration setpoint sets
            // the push force (thrust = hover thrust * (1 + a/g)).
            const auto px4 = px4Push(now);
            if (px4 == CablePushProfile::Px4::kPushing && !push_calibrated_) {
                calibratePush(now);
            }
            const double acceleration = push_->Update(now, px4);
            return Reference(
                {NAN,NAN,NAN},
                NAN,
                vector_t(0.0, 0.0, NAN),
                target_yaw_rate,
                vector_t(NAN, NAN, acceleration),
                NAN
            );
        }
    }

    return Reference(
        {NAN,NAN,NAN},
        NAN,
        vector_t(0.0, 0.0, target_z_velocity),
        target_yaw_rate,
        {NAN,NAN,NAN},
        NAN
    );

}

void HoverOnCableManeuverServer::calibratePush(std::chrono::steady_clock::time_point now) {

    const auto setpoint = awareness_handler()->px4_thrust_setpoint(now);
    if (!setpoint) return;
    push_calibrated_ = true;

    // PX4 realizes an acceleration setpoint as hover thrust * (1 + a/g) with
    // the hover thrust it assumes (MPC_THR_HOVER after a disarm).
    constexpr double g = 9.80665;
    const double px4_hover_thrust = setpoint->thrust_up / (1.0 + setpoint->acceleration_up / g);
    if (!(px4_hover_thrust > 0.0)) {
        RCLCPP_WARN(
            node()->get_logger(),
            "HoverOnCableManeuverServer::calibratePush(): PX4's hover thrust is unreadable; pushing at the "
            "configured %.2f m/s^2.",
            push_->target()
        );
        return;
    }
    // Field 2026-12-14: PX4's own hover thrust from the free flight before
    // the landing (PX4 restored MPC_THR_HOVER at the disarm on the cable),
    // else the steady-flight meter, else PX4's current value.
    auto measured = awareness_handler()->px4_free_flight_hover_thrust();
    if (!measured) measured = awareness_handler()->measured_hover_thrust();
    if (!measured) {
        // Nothing measured in steady free flight (wind): size the push from
        // the hover thrust PX4 assumes.
        RCLCPP_WARN(
            node()->get_logger(),
            "HoverOnCableManeuverServer::calibratePush(): no hover thrust measured in free flight; sizing the push "
            "from PX4's hover thrust %.3f.",
            px4_hover_thrust
        );
        measured = HoverThrustMeter::Estimate{px4_hover_thrust, now};
    }

    const double ratio = configuration_->GetParameter(
        "/control/maneuver_controller/hover_on_cable_push_thrust_over_hover").as_double();
    const double max_thrust = configuration_->GetParameter(
        "/control/maneuver_controller/cable_push_max_thrust").as_double();
    const double acceleration = CablePushProfile::CalibratedAcceleration(
        ratio, measured->hover_thrust, px4_hover_thrust, max_thrust,
        configuration_->GetParameter(
            "/control/maneuver_controller/cable_push_takeoff_request_acceleration").as_double());
    push_->SetTarget(acceleration);
    RCLCPP_INFO(
        node()->get_logger(),
        "HoverOnCableManeuverServer::calibratePush(): free-flight hover thrust %.3f (%.0f s ago), PX4 assumes %.3f: "
        "pushing at %.2f m/s^2 for thrust %.3f (%.2f x hover, cap %.2f).",
        measured->hover_thrust,
        std::chrono::duration<double>(now - measured->measured_at).count(),
        px4_hover_thrust,
        acceleration,
        px4_hover_thrust * (1.0 + acceleration / g),
        px4_hover_thrust * (1.0 + acceleration / g) / measured->hover_thrust,
        max_thrust
    );

}

CablePushProfile::Px4 HoverOnCableManeuverServer::px4Push(
    std::chrono::steady_clock::time_point now
) const {

    const auto land = awareness_handler()->px4_land_state();
    const auto setpoint = awareness_handler()->px4_thrust_setpoint(now);
    const bool fresh = land && setpoint &&
        now - land->received_at <= CombinedDroneAwarenessHandler::kPx4LandStateMaxAge;
    return CablePushProfile::Classify(
        fresh,
        fresh && !land->landed && !land->maybe_landed && !land->ground_contact,
        setpoint ? setpoint->thrust_up : 0.0
    );

}

maneuver_type_t HoverOnCableManeuverServer::maneuver_type() const {

    return MANEUVER_TYPE_HOVER_ON_CABLE;

}

void HoverOnCableManeuverServer::startExecution(Maneuver &maneuver) {

    if (!has_on_fail_callback_) {

        throw std::runtime_error("No on fail callback registered for HoverOnCableManeuverServer");

    }

    hover_on_cable_maneuver_params_t params(maneuver.maneuver_params());

    if (!Update(
        params.target_cable_id,
        params.target_z_velocity,
        params.target_yaw_rate
    )) {

        std::string msg = "HoverOnCableManeuverServer::startExecution(): Failed to update target.";

        RCLCPP_FATAL(node()->get_logger(), msg.c_str());

        throw std::runtime_error(msg);

    }

    hover_duration_s_ = params.duration_s;

    sustain_action_ = params.sustain_action;

    hover_start_time_ = rclcpp::Clock().now();

    if (params.push_upwards_acceleration > 0.0) {
        CablePushProfile::Limits limits;
        limits.takeoff_request_acceleration_m_s2 = configuration_->GetParameter(
            "/control/maneuver_controller/cable_push_takeoff_request_acceleration").as_double();
        // Never faster than the mission executor's reference continuity
        // envelope admits at its setpoint period (ReferenceContinuityRamp).
        limits.jerk_m_s3 = std::min(
            configuration_->GetParameter("/control/maneuver_controller/cable_push_jerk").as_double(),
            ReferenceContinuityRamp::MaxAccelerationJerk(*configuration_));
        limits.start_timeout = std::chrono::duration<double>(configuration_->GetParameter(
            "/control/maneuver_controller/cable_push_start_timeout_s").as_double());
        std::lock_guard<std::mutex> lock(push_mutex_);
        // iii-parameter-snapshot: /control/maneuver_controller/cable_push_* the limits of this push, read at its start
        push_.emplace(params.push_upwards_acceleration, limits, vehicle_now());
        push_calibrated_ = false;
        // The latch has vertical play (13 cm in the field, 2026-12-14 and
        // -16): the vehicle may rise through it before the gripper takes the
        // push, so the speed criterion applies only above the contact
        // allowance; max_rise still applies throughout.
        CablePushRiseGuard::Limits guard;
        guard.contact_allowance_m = configuration_->GetParameter(
            "/control/maneuver_controller/hover_on_cable_rise_guard_contact_allowance_m").as_double();
        guard.max_rise_velocity_m_s = configuration_->GetParameter(
            "/control/maneuver_controller/hover_on_cable_rise_guard_max_rise_velocity_m_s").as_double();
        guard.max_rise_m = configuration_->GetParameter(
            "/control/maneuver_controller/hover_on_cable_rise_guard_max_rise_m").as_double();
        // iii-parameter-snapshot: /control/maneuver_controller/hover_on_cable_rise_guard_* the guard of this push, read at its start
        push_rise_guard_ = CablePushRiseGuard(guard);
        push_rise_guard_logged_ = false;
        RCLCPP_INFO(
            node()->get_logger(),
            "HoverOnCableManeuverServer::startExecution(): rise guard: contact allowance %.2f m, max rise velocity "
            "%.2f m/s, max rise %.2f m.",
            guard.contact_allowance_m, guard.max_rise_velocity_m_s, guard.max_rise_m);
        RCLCPP_INFO(
            node()->get_logger(),
            "HoverOnCableManeuverServer::startExecution(): pushing up at %.2f m/s^2 once PX4 applies thrust "
            "(takeoff request %.2f m/s^2, jerk %.2f m/s^3).",
            params.push_upwards_acceleration,
            limits.takeoff_request_acceleration_m_s2,
            limits.jerk_m_s3
        );
    }

}

bool HoverOnCableManeuverServer::canCancel() {

    return true;

}

Reference HoverOnCableManeuverServer::computeReference(const State &state) {

    return GetReference(state);

}

bool HoverOnCableManeuverServer::hasSucceeded(Maneuver &) {

    if (!sustain_action_) {
        return true;
    }

    {
        // A sustained push succeeds once it holds the cable: PX4 airborne
        // and the push ramped to its target.
        std::lock_guard<std::mutex> lock(push_mutex_);
        if (push_) {
            if (push_->established()) {
                // PX4 realizes an acceleration setpoint as hover thrust *
                // (1 + a/g), so its commanded thrust shows the hover thrust
                // it assumes (MPC_THR_HOVER until its estimator converges in
                // flight): the push force is only right if that is.
                const auto setpoint = awareness_handler()->px4_thrust_setpoint();
                const double thrust = setpoint ? setpoint->thrust_up : NAN;
                const double px4_acceleration = setpoint ? setpoint->acceleration_up : NAN;
                RCLCPP_INFO(
                    node()->get_logger(),
                    "HoverOnCableManeuverServer::hasSucceeded(): push established: commanded %.2f m/s^2, PX4 "
                    "acceleration setpoint %.2f m/s^2, thrust %.3f, i.e. PX4 hover thrust %.3f.",
                    push_->acceleration(), px4_acceleration, thrust,
                    thrust / (1.0 + px4_acceleration / 9.80665)
                );
                return true;
            }
            return false;
        }
    }

    if (rclcpp::Clock().now() - hover_start_time_ >= rclcpp::Duration::from_seconds(hover_duration_s_)) {
        return true;
    }

    return false;

}

bool HoverOnCableManeuverServer::hasFailed(Maneuver &) {

    std::lock_guard<std::mutex> lock(push_mutex_);
    if (push_ && !push_->established() && push_rise_guard_.tripped()) {
        noteFailure(iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED,
            "push failed: the vehicle rose before the push was established (nothing holds it at the conductor)");
        RCLCPP_ERROR(
            node()->get_logger(),
            "HoverOnCableManeuverServer::hasFailed(): push failed: the vehicle rose before the push was "
            "established (nothing holds it at the conductor)."
        );
        return true;
    }
    const auto now = vehicle_now();
    if (push_ && push_->failed(now)) {
        // The record must show why PX4 did not push (soak-5 S014): its land
        // detector and its position controller's output at the failure.
        const auto land = awareness_handler()->px4_land_state();
        const auto setpoint = awareness_handler()->px4_thrust_setpoint(now);
        const std::string px4 = CablePushProfile::DescribePx4(
            land ? std::chrono::duration<double>(now - land->received_at).count() : -1.0,
            land && land->landed, land && land->maybe_landed, land && land->ground_contact,
            setpoint ? std::chrono::duration<double>(now - setpoint->received_at).count() : -1.0,
            setpoint ? setpoint->thrust_up : 0.0,
            setpoint ? setpoint->acceleration_up : 0.0);
        noteFailure(iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED, std::string("push failed: ") + (push_->pushingLost()
            ? "PX4 stopped applying it (landed, maybe landed, ground contact or no thrust); "
            : "PX4 did not apply it (airborne with thrust) within the timeout; ") + px4);
        RCLCPP_ERROR(
            node()->get_logger(),
            "HoverOnCableManeuverServer::hasFailed(): push failed: %s (acceleration %.2f of %.2f m/s^2); %s.",
            push_->pushingLost()
                ? "PX4 stopped applying it (landed, maybe landed, ground contact or no thrust)"
                : "PX4 did not apply it (airborne with thrust) within the timeout",
            push_->acceleration(),
            push_->target(),
            px4.c_str()
        );
        return true;
    }

    return false;

}

void HoverOnCableManeuverServer::publishResultAndFinalize(
    Maneuver &maneuver,
    maneuver_result_type_t maneuver_result_type
) {

    auto goal_handle = std::static_pointer_cast<rclcpp_action::ServerGoalHandle<HoverOnCable>>(maneuver.goal_handle());
    auto result = std::make_shared<HoverOnCable::Result>();
    // Why it did not succeed: the stable code and message (empty on success).
    fillResultReason(*result);

    switch (maneuver_result_type){

        case MANEUVER_RESULT_TYPE_SUCCEED:
            goal_handle->succeed(result);
            break;
        case MANEUVER_RESULT_TYPE_ABORT:
            goal_handle->abort(result);
            awareness_handler()->ClearTarget();
            break;
        case MANEUVER_RESULT_TYPE_CANCEL:
            goal_handle->canceled(result);
            awareness_handler()->ClearTarget();
            break;
    }

}

void HoverOnCableManeuverServer::registerReferenceCallbackOnSuccess(const Maneuver &) {
    
    registerCallback(
        std::bind(
            &HoverOnCableManeuverServer::GetReference,
            this,
            std::placeholders::_1
        )
    );

}

bool HoverOnCableManeuverServer::validateAwareness(
    iii_drone::adapters::CombinedDroneAwarenessAdapter drone_awareness,
    int expected_target_cable_id
) const {

    if (!drone_awareness.offboard()) {
        logNotOffboard("HoverOnCableManeuverServer::validateAwareness(): Drone is not offboard.");
        return false;
    }

    if (!drone_awareness.armed()) {
        RCLCPP_WARN(node()->get_logger(), "HoverOnCableManeuverServer::validateAwareness(): Drone is not armed.");
        return false;
    }

    if (!drone_awareness.on_cable()) {
        RCLCPP_DEBUG(node()->get_logger(), "HoverOnCableManeuverServer::validateAwareness(): Drone is not on cable.");
        return false;
    }

    if (!drone_awareness.has_target()) {
        RCLCPP_WARN(node()->get_logger(), "HoverOnCableManeuverServer::validateAwareness(): Drone does not have target.");
        return false;
    }

    if (drone_awareness.target_adapter().target_type() != TARGET_TYPE_CABLE) {
        RCLCPP_WARN(node()->get_logger(), "HoverOnCableManeuverServer::validateAwareness(): Target type is not cable.");
        return false;
    }

    if (drone_awareness.target_adapter().target_id() != expected_target_cable_id) {
        RCLCPP_WARN(
            node()->get_logger(),
            "HoverOnCableManeuverServer::validateAwareness(): Target id does not match expected target id. awareness_target_id=%d expected_target_id=%d stored_target_id=%d",
            drone_awareness.target_adapter().target_id(),
            expected_target_cable_id,
            target_cable_id_
        );
        return false;
    }

    if (drone_awareness.target_adapter().reference_frame_id() != configuration_->GetParameter("/tf/cable_gripper_frame_id").as_string()) {
        RCLCPP_WARN(node()->get_logger(), "HoverOnCableManeuverServer::validateAwareness(): Reference frame id is not gripper.");
        return false;
    }

    if (!drone_awareness.target_position_known()) {
        RCLCPP_DEBUG(
            node()->get_logger(),
            "HoverOnCableManeuverServer::validateAwareness(): Target position is not known, but on-cable gripper state is sufficient for hover-on-cable."
        );
    }

    return true;

}
