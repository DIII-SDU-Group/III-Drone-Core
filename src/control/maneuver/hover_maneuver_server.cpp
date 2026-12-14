/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_core/control/maneuver/hover_maneuver_server.hpp>

using namespace iii_drone::control::maneuver;
using namespace iii_drone::control;
using namespace iii_drone::types;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

HoverManeuverServer::HoverManeuverServer(
    rclcpp_lifecycle::LifecycleNode * node,
    CombinedDroneAwarenessHandler::SharedPtr combined_drone_awareness_handler,
    const std::string & action_name,
    unsigned int wait_for_execute_poll_ms,
    unsigned int evaluate_done_poll_ms,
    bool use_nans
) : ManeuverServer(
    node, 
    combined_drone_awareness_handler, 
    action_name, 
    wait_for_execute_poll_ms, 
    evaluate_done_poll_ms
),  use_nans_(use_nans) {

    createServer<Hover>();

}

bool HoverManeuverServer::CanExecuteManeuver(
    const Maneuver & maneuver,
    const iii_drone::adapters::CombinedDroneAwarenessAdapter & drone_awareness
) const {

    if (maneuver.maneuver_type() != MANEUVER_TYPE_HOVER) {

        RCLCPP_WARN(node()->get_logger(), "HoverManeuverServer::CanExecuteManeuver(): Maneuver is not of type hover, cannot execute");

        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "maneuver is not of type hover, cannot execute");
        return false;

    }

    if (!drone_awareness.offboard()) {

        logNotOffboard("HoverManeuverServer::CanExecuteManeuver(): Drone is not in offboard mode, cannot execute");

        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::NOT_IN_CONTROL, "the aircraft is not under offboard (external mode) control");
        return false;

    }

    if (!drone_awareness.armed()) {

        RCLCPP_WARN(node()->get_logger(), "HoverManeuverServer::CanExecuteManeuver(): Drone is not armed, cannot execute");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the aircraft is not armed");

        return false;

    }

    if (!drone_awareness.in_flight()) {

        RCLCPP_WARN(node()->get_logger(), "HoverManeuverServer::CanExecuteManeuver(): Drone is not in flight, cannot execute");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::VEHICLE_NOT_READY, "the aircraft is not in flight");

        return false;

    }

    hover_maneuver_params_t params(maneuver.maneuver_params());

    if (params.duration_s <= 0.0) {

        RCLCPP_WARN(node()->get_logger(), "HoverManeuverServer::CanExecuteManeuver(): Duration is not positive, cannot execute");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "the hover duration must be positive");

        return false;

    }

    if (params.duration_s < params.sustain_duration_s) {

        RCLCPP_WARN(node()->get_logger(), "HoverManeuverServer::CanExecuteManeuver(): Duration is less than sustain duration, cannot execute");
        iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS, "the hover duration is shorter than the sustain duration");

        return false;

    }

    // RCLCPP_DEBUG(node()->get_logger(), "HoverManeuverServer::CanExecuteManeuver(): Hover maneuver can be executed");

    return true;

}

iii_drone::adapters::CombinedDroneAwarenessAdapter HoverManeuverServer::ExpectedAwarenessAfterExecution(const Maneuver & ) {

    State state = awareness_handler()->GetState();

    State expected_state(
        state.position(),
        vector_t::Zero(),
        0.0,
        vector_t::Zero()
    );

    iii_drone::adapters::CombinedDroneAwarenessAdapter awareness_after = awareness_handler()->adapter();
    awareness_after.armed() = true;
    awareness_after.offboard() = true;
    awareness_after.target_adapter() = iii_drone::adapters::TargetAdapter();
    awareness_after.target_position_known() = false;
    awareness_after.drone_location() = iii_drone::adapters::DRONE_LOCATION_IN_FLIGHT;
    awareness_after.state() = expected_state;

    return awareness_after;

}

void HoverManeuverServer::Update(const State & hover_state) {

    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        terminal_hold_.reset();
        terminal_hold_request_identity_.clear();
    }

    point_t position = hover_state.position();
    double yaw = hover_state.yaw();

    vector_t velocity;
    vector_t acceleration;
    double yaw_rate;
    double yaw_acceleration;

    if(use_nans_) {
        velocity = vector_t(NAN, NAN, NAN);
        acceleration = vector_t(NAN, NAN, NAN);
        yaw_rate = NAN;
        yaw_acceleration = NAN;
    } else {
        velocity = vector_t(0.0, 0.0, 0.0);
        acceleration = vector_t(0.0, 0.0, 0.0);
        yaw_rate = 0.0;
        yaw_acceleration = 0.0;
    }

    hover_reference_ = iii_drone::control::Reference(
        position,
        yaw,
        velocity,
        yaw_rate,
        acceleration,
        yaw_acceleration
    );

}

void HoverManeuverServer::Update(const Reference & hover_reference) {

    {
        std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
        terminal_hold_.reset();
        terminal_hold_request_identity_.clear();
    }

    point_t position = hover_reference.position();
    double yaw = hover_reference.yaw();

    vector_t velocity;
    vector_t acceleration;
    double yaw_rate;
    double yaw_acceleration;

    if(use_nans_) {
        velocity = vector_t(NAN, NAN, NAN);
        acceleration = vector_t(NAN, NAN, NAN);
        yaw_rate = NAN;
        yaw_acceleration = NAN;
    } else {
        velocity = vector_t(0.0, 0.0, 0.0);
        acceleration = vector_t(0.0, 0.0, 0.0);
        yaw_rate = 0.0;
        yaw_acceleration = 0.0;
    }

    hover_reference_ = iii_drone::control::Reference(
        position,
        yaw,
        velocity,
        yaw_rate,
        acceleration,
        yaw_acceleration
    );

}

iii_drone::control::Reference HoverManeuverServer::GetReference(const iii_drone::control::State & ) {

    if (auto hold = terminalHold()) {
        return hold->GetReference();
    }

    //RCLCPP_DEBUG(node()->get_logger(), "HoverManeuverServer::GetReference(): Returning hover reference");

    hover_reference_ = hover_reference_->CopyWithNewStamp();

    return hover_reference_;

}

void HoverManeuverServer::AdoptTerminalHold(
    std::shared_ptr<TerminalTrackingHold> hold,
    const std::string & request_identity
) {
    std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
    terminal_hold_ = std::move(hold);
    terminal_hold_request_identity_ = request_identity;
}

std::shared_ptr<TerminalTrackingHold> HoverManeuverServer::terminalHold() const {
    std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
    return terminal_hold_;
}

HoverManeuverServer::TerminalHoldBinding HoverManeuverServer::terminalHoldBinding() const {
    std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
    return {terminal_hold_, terminal_hold_request_identity_};
}

iii_drone::control::Reference HoverManeuverServer::initializationReference(
    const iii_drone::control::State & state
) const {
    const auto staged = ManeuverServer::initializationReference(state);
    if (staged.position().allFinite() && staged.velocity().allFinite() &&
        staged.acceleration().allFinite()) return staged;
    if (const auto hold = terminalHold()) {
        return hold->lastCommand().CopyWithNewStamp(node()->now());
    }
    return staged;
}

void HoverManeuverServer::ClearTerminalHold() {
    std::lock_guard<std::mutex> lock(terminal_hold_mutex_);
    terminal_hold_.reset();
    terminal_hold_request_identity_.clear();
}

void HoverManeuverServer::RegisterFirstReferenceAppliedCallback(
    std::function<bool(const std::string &)> callback
) {
    first_reference_applied_ = std::move(callback);
}

maneuver_type_t HoverManeuverServer::maneuver_type() const {
    return MANEUVER_TYPE_HOVER;
}

void HoverManeuverServer::startExecution(Maneuver & maneuver) {

    hover_maneuver_params_t params(maneuver.maneuver_params());

    const auto staged_rest = consumeTerminalStartReference(maneuver.requestIdentity());

    if (const auto hold = terminalHold()) {
        AdoptTerminalHold(hold, maneuver.requestIdentity());
        // Nothing evaluated the hold while the predecessor handed over.
        hold->ResumeAfterHandover();
    } else if (staged_rest) {
        // The predecessor's certified object stop is a finite commanded
        // rest. Keep every finite channel even when ordinary Hover is
        // configured to omit velocity/acceleration with NaNs.
        Update(*staged_rest);
        hover_reference_ = staged_rest->CopyWithNewStamp(node()->now());
    } else {
        Update(awareness_handler()->GetState());
    }

    awareness_handler()->ClearTarget();

    hover_duration_s_ = params.duration_s;

    sustain_duration_s_ = params.sustain_duration_s;

    sustain_action_ = params.sustain_action;

    hover_start_time_ = rclcpp::Clock().now();

    RCLCPP_INFO(
        node()->get_logger(), 
        "HoverManeuverServer::startExecution(): Starting hover maneuver for %f seconds at time %f", 
        (float)hover_duration_s_,
        hover_start_time_->seconds()
    );

}

bool HoverManeuverServer::canCancel() {
    return true;
}

iii_drone::control::Reference HoverManeuverServer::computeReference(const iii_drone::control::State & state) {

    return GetReference(state);

}

bool HoverManeuverServer::rebaseExecution(
    const State & stopped_state,
    std::string & reason
) {
    Update(stopped_state);
    // The same clock as the start (system time): hasSucceeded() subtracts it
    // from rclcpp::Clock().now(), and mixed clock types throw.
    hover_start_time_ = rclcpp::Clock().now();
    reason = "hover anchored at stopped state";
    return true;
}

bool HoverManeuverServer::hasSucceeded(Maneuver & maneuver) {

    if (!sustain_action_ && sustain_duration_s_ <= 0.0) {

        // A same-target terminal correction remains a live commanded stream.
        // Its action result must not precede the consumer's first APPLIED
        // acknowledgement of this Hover execution, since Mission retains it
        // after success using that exact generation as ownership proof.
        const auto owner = terminalHoldBinding();
        if (owner.hold) {
            if (owner.request_identity != maneuver.requestIdentity() ||
                owner.hold->phase() != TerminalTrackingHold::Phase::Tracking ||
                !first_reference_applied_ ||
                !first_reference_applied_(maneuver.requestIdentity())) return false;
        }

        RCLCPP_INFO(node()->get_logger(), "HoverManeuverServer::hasSucceeded(): Hover maneuver not sustained, succeeding immediately");

        return true;

    }

    rclcpp::Duration elapsed_time = rclcpp::Clock().now() - (rclcpp::Time)hover_start_time_;

    if (sustain_action_) {

        if (elapsed_time.seconds() >= (float)hover_duration_s_) {

            RCLCPP_INFO(node()->get_logger(), "HoverManeuverServer::hasSucceeded(): Hover maneuver has succeeded after %f seconds", (float)hover_duration_s_);

            return true;
        }

        return false;

    }

    if (sustain_duration_s_ > 0.0) {

        if (elapsed_time.seconds() >= sustain_duration_s_) {

            RCLCPP_INFO(node()->get_logger(), "HoverManeuverServer::hasSucceeded(): Hover maneuver has succeeded after %f seconds", (float)(sustain_duration_s_));

            return true;

        }

        return false;

    }
    
    return false;

}

bool HoverManeuverServer::hasFailed(Maneuver & ) {
    if (const auto hold = terminalHold()) {
        const bool failed = hold->phase() == TerminalTrackingHold::Phase::Degraded ||
            hold->phase() == TerminalTrackingHold::Phase::Unrecoverable;
        if (failed) {
            noteFailure(hold->failureCode(), hold->failureReason());
        }
        return failed;
    }
    return false;
}

void HoverManeuverServer::publishResultAndFinalize(
    Maneuver & maneuver,
    maneuver_result_type_t maneuver_result_type
) {

    auto result = std::make_shared<Hover::Result>();
    // Why it did not succeed: the stable code and message (empty on success).
    fillResultReason(*result);
    auto goal_handle = std::static_pointer_cast<rclcpp_action::ServerGoalHandle<Hover>>(maneuver.goal_handle());

    switch (maneuver_result_type) {
        case MANEUVER_RESULT_TYPE_SUCCEED:
            goal_handle->succeed(result);
            break;
        case MANEUVER_RESULT_TYPE_ABORT:
            goal_handle->abort(result);
            break;
        case MANEUVER_RESULT_TYPE_CANCEL:
            goal_handle->canceled(result);
            break;
    }

}

void HoverManeuverServer::registerReferenceCallbackOnSuccess(const Maneuver &) {
    
    registerCallback(
        std::bind(
            &HoverManeuverServer::GetReference,
            this,
            std::placeholders::_1
        )
    );

}
