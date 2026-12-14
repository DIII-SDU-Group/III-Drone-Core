/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_core/control/maneuver/maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/maneuver_request_identity.hpp>
#include <iii_drone_core/control/maneuver/hover_maneuver_server.hpp>
#include <iii_drone_core/diagnostics/hil_trace.hpp>

using namespace iii_drone::control::maneuver;
using namespace iii_drone::control;
using namespace iii_drone::utils;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

#include <algorithm>
#include <cmath>

#include <iii_drone_core/utils/math.hpp>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace {

std::string goalUuidToString(const rclcpp_action::GoalUUID & uuid) {
    std::ostringstream stream;
    stream << std::hex << std::setfill('0');
    for (const auto byte : uuid) {
        stream << std::setw(2) << static_cast<unsigned int>(byte);
    }
    return stream.str();
}

enum class GoalTerminalState {
    Abort,
    Cancel
};

template <typename ActionT>
bool finalizeGoalSafely(
    rclcpp_lifecycle::LifecycleNode * node,
    const std::string & action_name,
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & goal_handle,
    GoalTerminalState terminal_state,
    const char * context,
    const iii_drone::control::maneuver::ReasonNote & note
) {
    auto result = std::make_shared<typename ActionT::Result>();
    result->reason_code = note.code;
    result->reason = note.reason;

    // The caller logs the decision and its cause once (logging conventions:
    // one decision, one line); the ROS transition itself is DEBUG. Only a
    // transition the caller did not ask for, or one ROS refuses, is logged
    // above DEBUG here.
    try {
        const bool was_executing = goal_handle->is_executing();
        const bool was_canceling = goal_handle->is_canceling();

        if (!was_executing && !was_canceling) {
            // Deferred action goals must be executing before ROS accepts a terminal transition.
            RCLCPP_DEBUG(
                node->get_logger(),
                "ManeuverServer::finalizeGoalSafely(): %s: Goal was accepted but not executing during %s; executing before terminal transition",
                action_name.c_str(),
                context
            );
            goal_handle->execute();
        }

        // Only a goal whose client asked to cancel may end canceled: ROS
        // rejects EXECUTING -> CANCELED, so a requested cancel of an
        // executing goal ends it aborted.
        if (goal_handle->is_canceling()) {
            RCLCPP_DEBUG(
                node->get_logger(),
                "ManeuverServer::finalizeGoalSafely(): %s: Finalizing goal as canceled during %s (requested %s, was_executing=%s, was_canceling=%s)",
                action_name.c_str(),
                context,
                terminal_state == GoalTerminalState::Cancel ? "cancel" : "abort",
                was_executing ? "true" : "false",
                was_canceling ? "true" : "false"
            );
            goal_handle->canceled(result);
        } else {
            if (terminal_state == GoalTerminalState::Cancel) {
                // The caller saw a client cancel that the goal handle no
                // longer reports: the client receives ABORTED, not CANCELED.
                RCLCPP_WARN(
                    node->get_logger(),
                    "ManeuverServer::finalizeGoalSafely(): %s: a cancel was requested during %s but the goal is not "
                    "canceling (was_executing=%s); ending it aborted",
                    action_name.c_str(),
                    context,
                    was_executing ? "true" : "false"
                );
            } else {
                RCLCPP_DEBUG(
                    node->get_logger(),
                    "ManeuverServer::finalizeGoalSafely(): %s: Finalizing goal as aborted during %s (was_executing=%s)",
                    action_name.c_str(),
                    context,
                    was_executing ? "true" : "false"
                );
            }
            goal_handle->abort(result);
        }

        return true;
    } catch (const rclcpp::exceptions::RCLError & e) {
        RCLCPP_ERROR(
            node->get_logger(),
            "ManeuverServer::finalizeGoalSafely(): %s: ROS action transition failed during %s: %s",
            action_name.c_str(),
            context,
            e.what()
        );
    } catch (const std::exception & e) {
        RCLCPP_ERROR(
            node->get_logger(),
            "ManeuverServer::finalizeGoalSafely(): %s: Goal finalization failed during %s: %s",
            action_name.c_str(),
            context,
            e.what()
        );
    }

    return false;
}

} // namespace

ManeuverServer::ManeuverServer(
    rclcpp_lifecycle::LifecycleNode * node,
    CombinedDroneAwarenessHandler::SharedPtr awareness_handler,
    const std::string & action_name,
    unsigned int wait_for_execute_poll_ms,
    unsigned int evaluate_done_poll_ms
) : node_(node),
    awareness_handler_(awareness_handler),
    action_name_(action_name),
    wait_for_execute_poll_ms_(wait_for_execute_poll_ms),
    evaluate_done_poll_ms_(evaluate_done_poll_ms),
    server_(nullptr) {
    // A plain (not lifecycle) publisher: refusals are reported in every state.
    goal_rejection_publisher_ = rclcpp::create_publisher<iii_drone_interfaces::msg::ManeuverGoalRejection>(
        node_->get_node_topics_interface(),
        "/control/maneuver_controller/goal_rejections",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable()
    );
}

void ManeuverServer::publishGoalRejection(
    const std::string & request_identity,
    const std::string & code,
    const std::string & reason,
    bool admission
) const {
    if (!goal_rejection_publisher_) {
        return;
    }
    iii_drone_interfaces::msg::ManeuverGoalRejection message;
    message.stamp = node_->now();
    message.endpoint = action_name();
    message.request_identity = request_identity;
    message.reason = reason;
    message.reason_code = code;
    message.admission = admission;
    goal_rejection_publisher_->publish(message);
}

void ManeuverServer::noteFailure(const std::string & code, const std::string & reason) const {
    if (goalAdmissionInProgress()) {
        iii_drone::control::maneuver::NoteGoalRejectionReason(code, "%s", reason.c_str());
        return;
    }
    std::lock_guard<std::mutex> lock(reason_note_mutex_);
    if (failure_note_.empty()) {
        failure_note_ = ReasonNote{code, reason};
    }
}

void ManeuverServer::noteAndPublishFailure(const std::string & code, const std::string & reason) const {
    noteFailure(code, reason);
    publishGoalRejection(current_maneuver_.Load().requestIdentity(), code, reason, false);
}

void ManeuverServer::noteNotInControl() const {
    noteFailure(iii_drone::control::maneuver::ReasonCode::NOT_IN_CONTROL,
        operatorNativeControl()
            ? "the operator selected a PX4-native mode (the stack is no longer in control of the aircraft)"
            : "the stack is not in control of the aircraft (offboard / CustomOperation mode is not active)");
}

ReasonNote ManeuverServer::noted_failure() const {
    std::lock_guard<std::mutex> lock(reason_note_mutex_);
    return failure_note_;
}

ReasonNote ManeuverServer::resultReasonNote() const {
    std::lock_guard<std::mutex> lock(reason_note_mutex_);
    return result_reason_note_;
}

void ManeuverServer::resetReasonNotes() {
    std::lock_guard<std::mutex> lock(reason_note_mutex_);
    failure_note_ = ReasonNote{};
    reference_fault_note_ = ReasonNote{};
    result_reason_note_ = ReasonNote{};
}

void ManeuverServer::setResultReasonNote(const ReasonNote & note) {
    std::lock_guard<std::mutex> lock(reason_note_mutex_);
    result_reason_note_ = note;
}

void ManeuverServer::Start(
    std::function<bool(Maneuver, bool &)> register_maneuver_function,
    std::function<bool(Maneuver)> update_manuever_function,
    std::function<bool(Maneuver)> cancel_maneuver_function,
    std::function<bool(Maneuver)> verify_maneuver_in_queue_function,
    std::function<bool(Maneuver)> verify_maneuver_active_function,
    std::function<void(Maneuver)> done_callback,
    ReferenceCallbackToken::SharedPtr reference_callback_token,
    std::map<iii_drone::control::maneuver::maneuver_type_t, std::shared_ptr<ManeuverServer>> registered_maneuvers
) {

    std::string action_name_ = action_name();

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::Start(): %s", action_name_.c_str());

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::Start(): %s: Setting callbacks", action_name_.c_str());

    register_maneuver_ = register_maneuver_function;
    update_maneuver_ = update_manuever_function;
    cancel_maneuver_ = cancel_maneuver_function;
    verify_maneuver_in_queue_ = verify_maneuver_in_queue_function;
    verify_maneuver_active_ = verify_maneuver_active_function;
    done_callback_ = done_callback;

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::Start(): %s: Setting reference callback token", action_name_.c_str());

    reference_callback_token_ = reference_callback_token;

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::Start(): %s: Setting registered maneuvers map", action_name_.c_str());

    registered_maneuvers_ = registered_maneuvers;

    running_ = true;

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::Start(): %s: Finished", action_name_.c_str());
}

ManeuverServer::~ManeuverServer() {
    callback_lifetime_.Close();
}

void ManeuverServer::Stop() {
    running_ = false;

    // Workers observe running_ within one poll period and finish their
    // cancel path through the callbacks and token cleared below.
    waitForExecutionWorkers();

    registered_maneuvers_.clear();

    reference_callback_token_.reset();
    reference_callback_token_ = nullptr;

    done_callback_ = nullptr;
    verify_maneuver_active_ = nullptr;
    verify_maneuver_in_queue_ = nullptr;
    cancel_maneuver_ = nullptr;
    update_maneuver_ = nullptr;
    register_maneuver_ = nullptr;

}

void ManeuverServer::waitForExecutionWorkers() {
    std::unique_lock<std::mutex> lock(workers_mutex_);
    while (!workers_cv_.wait_for(lock, std::chrono::seconds(1), [this]() { return active_workers_ == 0; })) {
        RCLCPP_WARN(
            node_->get_logger(),
            "ManeuverServer::Stop(): %s: waiting for %d execution worker(s) to finish",
            action_name_.c_str(),
            active_workers_
        );
    }
}

bool ManeuverServer::running() const {
    return running_;
}

void ManeuverServer::SetUnavailable(const std::string & reason) {
    unavailable_reason_.Store(reason);
}

bool ManeuverServer::available() const {
    return unavailable_reason_.Load().empty();
}

void ManeuverServer::PauseReferenceStream() {
    reference_stream_paused_.Store(true);
}

ReferenceStreamRecoveryDisposition ManeuverServer::PrepareReferenceStreamRecovery(
    const State & stopped_state,
    std::string & reason
) {
    if (!reference_stream_paused_.Load()) {
        reason = "reference stream must be paused before rebase";
        return ReferenceStreamRecoveryDisposition::REJECT;
    }
    const Maneuver maneuver = current_maneuver_;
    if (!running_ || !verify_maneuver_active_ || !verify_maneuver_active_(maneuver)) {
        // Scheduler state is authoritative. This private copy is reconstructed
        // after action execution begins, so its local started flag is stale.
        reason = "maneuver is no longer active in the scheduler";
        return ReferenceStreamRecoveryDisposition::REJECT;
    }
    resetControlledCancellation();
    resetTransitFollowingErrorWatch();
    return referenceLossRecoveryDisposition(stopped_state, reason);
}

void ManeuverServer::CommitReferenceStreamRebase() {
    reference_stream_paused_.Store(false);
}

void ManeuverServer::AbortAfterReferenceLoss(const std::string & code, const std::string & detail) {
    {
        std::lock_guard<std::mutex> lock(reason_note_mutex_);
        reference_fault_note_ = ReasonNote{code, detail};
    }
    abort_after_reference_loss_.Store(true);
    reference_stream_paused_.Store(false);
}

bool ManeuverServer::referenceStreamPaused() const {
    return reference_stream_paused_.Load();
}

bool ManeuverServer::startupRejected(
    const ReferenceCallbackBinding & binding) const {
    const StartupRejection rejection = startup_rejection_.Load();
    return binding.execution_id != 0 &&
        rejection.execution_id == binding.execution_id &&
        rejection.request_identity == binding.request_identity;
}

bool ManeuverServer::rebaseExecution(const State &, std::string & reason) {
    reason = action_name_ + " does not support safe transparent rebase";
    return false;
}

bool ManeuverServer::StageTerminalStartReference(
    const std::string & request_identity, const Reference & reference
) {
    if (!isValidManeuverRequestIdentity(request_identity) ||
        !reference.position().allFinite() || !reference.velocity().allFinite() ||
        !reference.acceleration().allFinite() || !std::isfinite(reference.yaw()) ||
        !std::isfinite(reference.yaw_rate()) ||
        !std::isfinite(reference.yaw_acceleration())) return false;
    std::lock_guard<std::mutex> lock(terminal_start_mutex_);
    terminal_start_request_identity_ = request_identity;
    terminal_start_reference_ = reference;
    return true;
}

std::optional<Reference> ManeuverServer::terminalStartReferenceFor(
    const std::string & request_identity
) const {
    std::lock_guard<std::mutex> lock(terminal_start_mutex_);
    return terminal_start_request_identity_ == request_identity
        ? terminal_start_reference_ : std::nullopt;
}

std::optional<Reference> ManeuverServer::consumeTerminalStartReference(
    const std::string & request_identity
) {
    std::lock_guard<std::mutex> lock(terminal_start_mutex_);
    if (terminal_start_request_identity_ != request_identity) return std::nullopt;
    auto reference = terminal_start_reference_;
    terminal_start_reference_.reset();
    terminal_start_request_identity_.clear();
    return reference;
}

Reference ManeuverServer::initializationReference(const State & state) const {
    if (reference_callback_token_) {
        const auto binding = reference_callback_token_->resource().snapshot();
        if (const auto seed = terminalStartReferenceFor(binding.request_identity)) {
            return seed->CopyWithNewStamp(node_->now());
        }
    }
    return Reference(state).CopyWithNans();
}

ReferenceCallbackBinding ManeuverServer::currentReferenceBinding() const {
    return reference_callback_token_ ? reference_callback_token_->resource().snapshot()
        : ReferenceCallbackBinding{};
}

ReferenceStreamRecoveryDisposition ManeuverServer::referenceLossRecoveryDisposition(
    const State & stopped_state,
    std::string & reason
) {
    return rebaseExecution(stopped_state, reason)
        ? ReferenceStreamRecoveryDisposition::REBASE
        : ReferenceStreamRecoveryDisposition::REJECT;
}

std::string ManeuverServer::action_name() const {
    return action_name_;
}

const CombinedDroneAwarenessHandler::SharedPtr &ManeuverServer::awareness_handler() const {
    return awareness_handler_;
}

void ManeuverServer::ReleaseConsumerScope(const ManeuverRequestScope & scope, const char * kind) {
    std::lock_guard<std::mutex> lock(released_consumer_mutex_);
    released_consumer_scope_ = scope;
    released_consumer_kind_ = kind != nullptr ? kind : "Consumer release";
}

const char * ManeuverServer::releasedConsumerKind() const {
    std::lock_guard<std::mutex> lock(released_consumer_mutex_);
    return released_consumer_kind_;
}

bool ManeuverServer::consumerReleased(const std::string & request_identity) const {
    std::lock_guard<std::mutex> lock(released_consumer_mutex_);
    return released_consumer_scope_.has_value() &&
        released_consumer_scope_->contains(request_identity);
}

namespace {
// Set on the thread admitting a goal (handleGoal -> scheduler -> CanExecute).
thread_local bool goal_admission_in_progress = false;
}  // namespace

bool ManeuverServer::goalAdmissionInProgress() {
    return goal_admission_in_progress;
}

ManeuverServer::GoalAdmissionScope::GoalAdmissionScope()
: previous_(goal_admission_in_progress) {
    goal_admission_in_progress = true;
}

ManeuverServer::GoalAdmissionScope::~GoalAdmissionScope() {
    goal_admission_in_progress = previous_;
}

bool ManeuverServer::operatorNativeControl() const {
    // Goal admission keeps its original classification; only maneuvers that
    // are already running are reclassified under operator native control.
    return !goal_admission_in_progress &&
        awareness_handler_ != nullptr && awareness_handler_->OperatorNativeControl();
}

void ManeuverServer::logNotOffboard(const char * message) const {
    // The refusal of a goal being admitted (a thread-local note). A running
    // maneuver's hasFailed notes its failure itself (noteNotInControl): the
    // scheduler also checks queued goals on its own thread.
    iii_drone::control::maneuver::NoteGoalRejectionReason(iii_drone::control::maneuver::ReasonCode::NOT_IN_CONTROL,
        "the stack is not in control of the aircraft (offboard / CustomOperation mode is not active)");
    if (operatorNativeControl()) {
        RCLCPP_INFO(node_->get_logger(),
            "%s (operator selected a PX4-native mode)", message);
    } else {
        RCLCPP_WARN(node_->get_logger(), "%s", message);
    }
}

const iii_drone::utils::Atomic<iii_drone::control::maneuver::Maneuver> & ManeuverServer::current_maneuver() const {
    return current_maneuver_;
}

std::map<iii_drone::control::maneuver::maneuver_type_t, std::shared_ptr<ManeuverServer>> ManeuverServer::registered_maneuvers() const {
    return registered_maneuvers_;
}

rclcpp_lifecycle::LifecycleNode * ManeuverServer::node() const {
    return node_;
}

std::shared_ptr<void> ManeuverServer::getFeedback(Maneuver &) {
    
    return nullptr;
}

std::optional<ControlledCancellationConfig> ManeuverServer::controlledCancellationConfig() const {
    return std::nullopt;
}

ControlledCancellationConfig ManeuverServer::controlledCancellationConfigFrom(
    const iii_drone::configuration::Configuration::SharedPtr & configuration
) {
    ControlledCancellationConfig config;
    config.limits.max_acceleration_m_s2 = configuration->GetParameter(
        "/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2"
    ).as_double();
    config.limits.max_jerk_m_s3 = configuration->GetParameter(
        "/control/maneuver_controller/controlled_cancel_max_jerk_m_s3"
    ).as_double();
    config.limits.max_yaw_acceleration_rad_s2 = configuration->GetParameter(
        "/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2"
    ).as_double();
    config.limits.max_yaw_jerk_rad_s3 = configuration->GetParameter(
        "/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3"
    ).as_double();
    config.velocity_threshold_m_s = configuration->GetParameter(
        "/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s"
    ).as_double();
    config.yaw_rate_threshold_rad_s = configuration->GetParameter(
        "/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s"
    ).as_double();
    config.settle_time_s = configuration->GetParameter(
        "/control/maneuver_controller/controlled_cancel_settle_time_s"
    ).as_double();
    return config;
}

Reference ManeuverServer::computeManagedReference(const State & state) {
    {
        std::lock_guard<std::mutex> lock(controlled_cancellation_mutex_);
        if (controlled_stop_trajectory_.has_value()) {
            const double elapsed_s = std::chrono::duration<double>(
                streamNow() - controlled_stop_start_time_
            ).count();
            return controlled_stop_trajectory_->sample(
                elapsed_s,
                node_->now()
            );
        }
    }

    Reference reference = computeReference(state);
    {
        std::lock_guard<std::mutex> lock(controlled_cancellation_mutex_);
        // Cancellation may have started while the derived callback was running.
        if (controlled_stop_trajectory_.has_value()) {
            const double elapsed_s = std::chrono::duration<double>(
                streamNow() - controlled_stop_start_time_
            ).count();
            return controlled_stop_trajectory_->sample(
                elapsed_s,
                node_->now()
            );
        }
        latest_managed_reference_ = reference;
    }
    observeTransitFollowingError(state, reference);
    return reference;
}

void ManeuverServer::EnableTransitFollowingErrorGuard(
    iii_drone::configuration::Configuration::SharedPtr configuration
) {
    // A view without the two parameters (a unit test's partial view) leaves
    // the guard off; the controller's views all hold them.
    const bool complete = configuration &&
        configuration->HasParameter("/control/maneuver_controller/transit_following_error_limit_m") &&
        configuration->HasParameter("/control/maneuver_controller/transit_following_error_duration_s");
    std::lock_guard<std::mutex> lock(following_error_mutex_);
    following_error_configuration_ = complete ? std::move(configuration) : nullptr;
}

TransitFollowingErrorLimits ManeuverServer::transitFollowingErrorLimits() const {
    TransitFollowingErrorLimits limits;
    if (!following_error_configuration_) {
        return limits;
    }
    // Read at use: an operator change applies at the next evaluation.
    limits.limit_m = following_error_configuration_->GetParameter(
        "/control/maneuver_controller/transit_following_error_limit_m").as_double();
    limits.duration_s = following_error_configuration_->GetParameter(
        "/control/maneuver_controller/transit_following_error_duration_s").as_double();
    return limits;
}

void ManeuverServer::beginTransitFollowingErrorWatch() {
    std::lock_guard<std::mutex> lock(following_error_mutex_);
    following_error_guard_.Reset();
    following_error_failure_.reset();
    following_error_terminal_wait_logged_ = false;
    following_error_watch_start_ = node_->now();
    following_error_watching_ = true;
}

void ManeuverServer::endTransitFollowingErrorWatch() {
    std::lock_guard<std::mutex> lock(following_error_mutex_);
    following_error_watching_ = false;
    following_error_guard_.Reset();
}

void ManeuverServer::resetTransitFollowingErrorWatch() {
    std::lock_guard<std::mutex> lock(following_error_mutex_);
    following_error_guard_.Reset();
    following_error_terminal_wait_logged_ = false;
}

std::optional<std::string> ManeuverServer::transitFollowingErrorFailure() const {
    std::lock_guard<std::mutex> lock(following_error_mutex_);
    return following_error_failure_;
}

std::string ManeuverServer::transitFollowingErrorAction() const {
    return "the maneuver fails (TRANSIT_FOLLOWING_ERROR) and the vehicle holds its measured position";
}

void ManeuverServer::onTransitFollowingErrorTrip(const std::string & reason) {
    std::lock_guard<std::mutex> lock(following_error_mutex_);
    following_error_failure_ = reason;
}

void ManeuverServer::observeTransitFollowingError(const State & state, const Reference & reference) {
    {
        std::lock_guard<std::mutex> lock(following_error_mutex_);
        if (!following_error_configuration_ || !following_error_watching_ ||
            following_error_guard_.tripped()) {
            return;
        }
    }
    // The derived phase takes the server's own locks: never under ours.
    const auto phase = transitFollowingErrorPhase();
    const bool watched = phase.has_value() && transitFollowingErrorApplies();

    std::optional<std::string> reason;
    {
        std::lock_guard<std::mutex> lock(following_error_mutex_);
        if (!following_error_watching_ || following_error_guard_.tripped()) {
            return;
        }
        if (!watched) {
            following_error_guard_.Reset();
            return;
        }
        TransitFollowingErrorSample sample;
        sample.time_s = node_->now().seconds();
        sample.reference_position = reference.position();
        sample.reference_velocity = reference.velocity();
        sample.vehicle_position = state.position();
        sample.vehicle_velocity = state.velocity();
        const auto attitude = iii_drone::math::quatToEul(state.quaternion());
        sample.vehicle_roll_rad = attitude.x();
        sample.vehicle_pitch_rad = attitude.y();
        sample.vehicle_yaw_rad = state.yaw();
        const auto trip = following_error_guard_.Observe(sample, transitFollowingErrorLimits());
        if (!trip) {
            return;
        }
        reason = TransitFollowingErrorGuard::Describe(
            *trip, action_name_, current_maneuver_.Load().requestIdentity(), phase->name,
            (node_->now() - following_error_watch_start_).seconds(), phase->target,
            transitFollowingErrorAction());
    }
    RCLCPP_ERROR(node_->get_logger(), "%s [reason_code=%s]",  // log: once-per-goal (the guard trips once)
        reason->c_str(), iii_drone::control::maneuver::ReasonCode::TRANSIT_FOLLOWING_ERROR.c_str());
    // The operator's client (the Custom Operation) shows the reason with the failed result.
    publishGoalRejection(current_maneuver_.Load().requestIdentity(),
        iii_drone::control::maneuver::ReasonCode::TRANSIT_FOLLOWING_ERROR, *reason, false);
    // An object session fails through its own stop: the result keeps this code.
    noteFailure(iii_drone::control::maneuver::ReasonCode::TRANSIT_FOLLOWING_ERROR, *reason);
    onTransitFollowingErrorTrip(*reason);
}

bool ManeuverServer::transitFollowingErrorApplies() const {
    // The vehicle flies free on Core's stream: in flight, not on a cable,
    // armed and offboard, and the consumer applies this stream (not paused
    // for its reference-loss stop).
    const auto & awareness = awareness_handler_;
    return awareness && awareness->state_available() &&
        awareness->in_flight() && !awareness->on_cable() &&
        awareness->armed() && awareness->offboard() &&
        !reference_stream_paused_.Load() && !abort_after_reference_loss_.Load();
}

bool ManeuverServer::transitFollowingErrorDefersTerminalStart(
    const State & state, const Reference & final_reference
) {
    TransitFollowingErrorLimits limits;
    {
        std::lock_guard<std::mutex> lock(following_error_mutex_);
        if (!following_error_watching_) {
            return false;
        }
        if (following_error_failure_) {
            // Failed: no terminal hold may take the command over.
            return true;
        }
        limits = transitFollowingErrorLimits();
    }
    if (!limits.enabled() || !transitFollowingErrorApplies() ||
        !final_reference.position().allFinite() || !state.position().allFinite()) {
        return false;
    }
    const double error_m = (final_reference.position() - state.position()).norm();
    if (!(error_m > limits.limit_m)) {
        return false;
    }
    bool log = false;
    {
        std::lock_guard<std::mutex> lock(following_error_mutex_);
        log = !following_error_terminal_wait_logged_;
        following_error_terminal_wait_logged_ = true;
    }
    if (log) {
        RCLCPP_INFO(node_->get_logger(),  // log: once-per-goal (following_error_terminal_wait_logged_)
            "%s: terminal tracking waits: the vehicle is %.2f m from the final reference, more than "
            "the %.2f m transit following-error limit; the guard fails the maneuver if it stays "
            "there for %.1f s",
            action_name_.c_str(), error_m, limits.limit_m, limits.duration_s);
    }
    return true;
}

void ManeuverServer::resetControlledCancellation() {
    std::lock_guard<std::mutex> lock(controlled_cancellation_mutex_);
    latest_managed_reference_.reset();
    controlled_stop_trajectory_.reset();
    controlled_stop_below_threshold_since_.reset();
}

void ManeuverServer::PrimeOwnedManagedReference(const Reference & reference) {
    std::lock_guard<std::mutex> lock(controlled_cancellation_mutex_);
    latest_managed_reference_ = reference;
}

bool ManeuverServer::startControlledCancellation(const ControlledCancellationConfig & config) {
    std::lock_guard<std::mutex> lock(controlled_cancellation_mutex_);
    if (controlled_stop_trajectory_.has_value()) {
        return true;
    }

    const State state = awareness_handler_->GetState();
    Reference initial = latest_managed_reference_.value_or(Reference(state));
    const auto finite_or = [](double value, double fallback) {
        return std::isfinite(value) ? value : fallback;
    };
    const auto finite_vector_or = [](const iii_drone::types::vector_t & value,
                                     const iii_drone::types::vector_t & fallback) {
        return value.allFinite() ? value : fallback;
    };
    iii_drone::types::vector_t initial_acceleration = finite_vector_or(
        initial.acceleration(), iii_drone::types::vector_t::Zero()
    );
    double initial_yaw_acceleration = finite_or(initial.yaw_acceleration(), 0.0);
    initial = Reference(
        finite_vector_or(initial.position(), state.position()),
        finite_or(initial.yaw(), state.yaw()),
        finite_vector_or(initial.velocity(), state.velocity()),
        finite_or(initial.yaw_rate(), state.angular_velocity()(2)),
        initial_acceleration,
        initial_yaw_acceleration,
        node_->now()
    );

    try {
        controlled_stop_trajectory_.emplace(initial, config.limits);
        std::string validation_reason;
        if (!validateControlledCancellationStop(
                initial, *controlled_stop_trajectory_, validation_reason)) {
            controlled_stop_trajectory_.reset();
            RCLCPP_ERROR(node_->get_logger(),
                "ManeuverServer::startControlledCancellation(): %s: unsafe owned stop: %s",
                action_name_.c_str(), validation_reason.c_str());
            return false;
        }
    } catch (const std::exception & error) {
        RCLCPP_ERROR(
            node_->get_logger(),
            "ManeuverServer::startControlledCancellation(): %s: Cannot construct bounded stop: %s",
            action_name_.c_str(),
            error.what()
        );
        return false;
    }
    controlled_stop_start_time_ = streamNow();
    controlled_stop_below_threshold_since_.reset();
    RCLCPP_INFO(
        node_->get_logger(),
        "ManeuverServer::startControlledCancellation(): %s: Retaining control for %.3f s bounded stop from speed %.3f m/s",
        action_name_.c_str(),
        controlled_stop_trajectory_->durationS(),
        initial.velocity().norm()
    );
    return true;
}

bool ManeuverServer::controlledCancellationComplete(const ControlledCancellationConfig & config) {
    std::lock_guard<std::mutex> lock(controlled_cancellation_mutex_);
    if (!controlled_stop_trajectory_.has_value()) {
        return false;
    }
    const auto now = streamNow();
    if (
        std::chrono::duration<double>(now - controlled_stop_start_time_).count() <
        controlled_stop_trajectory_->durationS()
    ) {
        controlled_stop_below_threshold_since_.reset();
        return false;
    }

    const State state = awareness_handler_->GetState();
    const bool below_threshold =
        state.velocity().allFinite() &&
        state.angular_velocity().allFinite() &&
        state.velocity().norm() <= config.velocity_threshold_m_s &&
        std::abs(state.angular_velocity()(2)) <= config.yaw_rate_threshold_rad_s;
    if (!below_threshold) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(),
            *node_->get_clock(),
            5000,
            "ManeuverServer::controlledCancellationComplete(): %s: Holding terminal stop; measured speed %.3f m/s (limit %.3f), yaw rate %.3f rad/s (limit %.3f)",
            action_name_.c_str(),
            state.velocity().norm(),
            config.velocity_threshold_m_s,
            std::abs(state.angular_velocity()(2)),
            config.yaw_rate_threshold_rad_s
        );
        controlled_stop_below_threshold_since_.reset();
        return false;
    }
    if (!controlled_stop_below_threshold_since_.has_value()) {
        controlled_stop_below_threshold_since_ = now;
        return config.settle_time_s <= 0.0;
    }
    return std::chrono::duration<double>(
        now - controlled_stop_below_threshold_since_.value()
    ).count() >= config.settle_time_s;
}

bool ManeuverServer::controlledCancellationProfileComplete() const {
    std::lock_guard<std::mutex> lock(controlled_cancellation_mutex_);
    return controlled_stop_trajectory_.has_value() &&
        std::chrono::duration<double>(
            streamNow() - controlled_stop_start_time_
        ).count() >= controlled_stop_trajectory_->durationS();
}

std::optional<Reference> ManeuverServer::controlledCancellationFinalReference() const {
    std::lock_guard<std::mutex> lock(controlled_cancellation_mutex_);
    if (!controlled_stop_trajectory_.has_value()) {
        return std::nullopt;
    }
    return controlled_stop_trajectory_->terminalReference(node_->now());
}

template <typename ActionT>
rclcpp_action::GoalResponse ManeuverServer::handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const typename ActionT::Goal> goal
) {

    std::string action_name_ = action_name();

    auto received = iii_drone::diagnostics::HilTrace::event("maneuver_server_goal_received");
    received.text("endpoint", action_name_);
    received.text("goal_id", goalUuidToString(uuid));
    received.commit();

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::handleGoal(): %s: Received goal", action_name_.c_str());

    // Checked first: the rejection does not depend on server or scheduler state.
    const std::string unavailable_reason = unavailable_reason_.Load();
    if (!unavailable_reason.empty()) {
        auto decision = iii_drone::diagnostics::HilTrace::event("maneuver_server_goal_decision");
        decision.text("endpoint", action_name_);
        decision.text("goal_id", goalUuidToString(uuid));
        decision.text("decision", "REJECT");
        decision.text("reason", "MANEUVER_UNAVAILABLE");
        decision.commit();
        RCLCPP_ERROR(node_->get_logger(), "%s goal rejected [reason_code=%s]: %s", action_name_.c_str(),
            iii_drone::control::maneuver::ReasonCode::SERVER_UNAVAILABLE.c_str(), unavailable_reason.c_str());
        publishGoalRejection(goal->request_identity,
            iii_drone::control::maneuver::ReasonCode::SERVER_UNAVAILABLE, unavailable_reason, true);
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (!running_) {
        auto decision = iii_drone::diagnostics::HilTrace::event("maneuver_server_goal_decision");
        decision.text("endpoint", action_name_);
        decision.text("goal_id", goalUuidToString(uuid));
        decision.text("decision", "REJECT");
        decision.text("reason", "SERVER_NOT_RUNNING");
        decision.commit();
        RCLCPP_WARN(node_->get_logger(), "%s goal rejected [reason_code=%s]: the maneuver server is not running",
            action_name_.c_str(), iii_drone::control::maneuver::ReasonCode::SERVER_UNAVAILABLE.c_str());
        publishGoalRejection(goal->request_identity, iii_drone::control::maneuver::ReasonCode::SERVER_UNAVAILABLE,
            "the " + action_name_ + " maneuver server is not running", true);
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (!isValidManeuverRequestIdentity(goal->request_identity)) {
        auto decision = iii_drone::diagnostics::HilTrace::event("maneuver_server_goal_decision");
        decision.text("endpoint", action_name_);
        decision.text("goal_id", goalUuidToString(uuid));
        decision.text("decision", "REJECT");
        decision.text("reason", "INVALID_REQUEST_IDENTITY");
        decision.commit();
        RCLCPP_WARN(
            node_->get_logger(),
            "%s goal rejected [reason_code=%s]: missing or malformed request identity '%s'",
            action_name_.c_str(), iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS.c_str(),
            goal->request_identity.c_str()
        );
        publishGoalRejection(goal->request_identity, iii_drone::control::maneuver::ReasonCode::INVALID_PARAMETERS,
            "missing or malformed request identity", true);
        return rclcpp_action::GoalResponse::REJECT;
    }

    Maneuver maneuver(
        maneuver_type(),
        uuid
    );

    maneuver.SetFromGoal<ActionT>(goal);

    bool executing_instantly;
    bool success = false;
    // Admission notes why it refuses (goal_rejection_reason.hpp).
    (void)iii_drone::control::maneuver::TakeGoalRejection();
    {
        // Admission keeps its rejection semantics and log levels in every
        // PX4 state; the Mission client withholds goals at a handover.
        GoalAdmissionScope admission;
        success = register_maneuver_(maneuver, executing_instantly);
    }

    if (!success) {

        auto decision = iii_drone::diagnostics::HilTrace::event("maneuver_server_goal_decision");
        decision.text("endpoint", action_name_);
        decision.text("goal_id", goalUuidToString(uuid));
        decision.text("decision", "REJECT");
        decision.text("reason", "MANEUVER_REGISTRATION_FAILED");
        decision.commit();

        ReasonNote rejection = iii_drone::control::maneuver::TakeGoalRejection();
        if (rejection.reason.empty()) {
            rejection.reason = "the maneuver controller could not schedule the " + action_name_ + " maneuver";
        }
        if (rejection.code.empty()) {
            rejection.code = iii_drone::control::maneuver::ReasonCode::GOAL_REFUSED;
        }
        RCLCPP_WARN(node_->get_logger(), "%s goal rejected [reason_code=%s]: %s",
            action_name_.c_str(), rejection.code.c_str(), rejection.reason.c_str());
        publishGoalRejection(goal->request_identity, rejection.code, rejection.reason, true);
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (executing_instantly) {
        auto decision = iii_drone::diagnostics::HilTrace::event("maneuver_server_goal_decision");
        decision.text("endpoint", action_name_);
        decision.text("goal_id", goalUuidToString(uuid));
        decision.text("decision", "ACCEPT_AND_EXECUTE");
        decision.commit();
        // INFO: the aircraft profiles log the controller at INFO; a goal's
        // acceptance with its request names which request held the server
        // when a later goal finds it busy (the 2026-12-11 lock race).
        RCLCPP_INFO(  // log: per-request
            node_->get_logger(), "%s goal accepted: request %s, executes now (goal %s)",
            action_name_.c_str(), goal->request_identity.c_str(), goalUuidToString(uuid).c_str());
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    RCLCPP_INFO(  // log: per-request
        node_->get_logger(), "%s goal accepted: request %s, queued behind the current maneuver (goal %s)",
        action_name_.c_str(), goal->request_identity.c_str(), goalUuidToString(uuid).c_str());

    auto decision = iii_drone::diagnostics::HilTrace::event("maneuver_server_goal_decision");
    decision.text("endpoint", action_name_);
    decision.text("goal_id", goalUuidToString(uuid));
    decision.text("decision", "ACCEPT_AND_DEFER");
    decision.commit();

    return rclcpp_action::GoalResponse::ACCEPT_AND_DEFER;

}

template <typename ActionT>
rclcpp_action::CancelResponse ManeuverServer::handleCancel(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle
) {

    std::string action_name_ = action_name();

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::handleCancel(): %s: Received cancel request", action_name_.c_str());

    (void)goal_handle;

    if (canCancel()) {
        RCLCPP_INFO(node_->get_logger(), "ManeuverServer::handleCancel(): %s: Accepting cancel", action_name_.c_str());
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    RCLCPP_WARN(node_->get_logger(), "ManeuverServer::handleCancel(): %s: Rejecting cancel", action_name_.c_str());
    return rclcpp_action::CancelResponse::REJECT;

}

template <typename ActionT>
void ManeuverServer::handleAccepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle
) {

    std::string action_name_ = action_name();

    auto accepted = iii_drone::diagnostics::HilTrace::event("maneuver_server_goal_accepted");
    accepted.text("endpoint", action_name_);
    accepted.text("goal_id", goalUuidToString(goal_handle->get_goal_id()));
    accepted.commit();

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::handleAccepted(): %s: Received accepted", action_name_.c_str());

    Maneuver maneuver = Maneuver::FromGoalHandle<ActionT>(goal_handle);

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::handleAccepted(): %s: Updating maneuver with the maneuver scheduler", action_name_.c_str());

    if (!update_maneuver_(maneuver)) {
        RCLCPP_WARN(node_->get_logger(), "ManeuverServer::handleAccepted(): %s: Could not update maneuver, aborting accepted", action_name_.c_str());
        finalizeGoalSafely<ActionT>(
            node_,
            action_name_,
            goal_handle,
            GoalTerminalState::Abort,
            "accepted-goal scheduler update failure",
            ReasonNote{iii_drone::control::maneuver::ReasonCode::MANEUVER_REMOVED,
                "the scheduler could not update the accepted goal (register/update timeout or removed)"}
        );
        return;
    }

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::handleAccepted(): %s: Starting async execution", action_name_.c_str());

    {
        std::lock_guard<std::mutex> workers_lock(workers_mutex_);
        ++active_workers_;
    }
    std::thread{
        [self = shared_from_this(), goal_handle]() {
            struct WorkerExit {
                ManeuverServer & server;
                ~WorkerExit() {
                    {
                        std::lock_guard<std::mutex> workers_lock(server.workers_mutex_);
                        --server.active_workers_;
                    }
                    server.workers_cv_.notify_all();
                }
            } worker_exit{*self};
            self->asyncExecute<ActionT>(goal_handle);
        }
    }.detach();

}

template <typename ActionT>
void ManeuverServer::asyncExecute(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle
) {

    std::string action_name_ = action_name();
    const std::string goal_id = goalUuidToString(goal_handle->get_goal_id());

    auto started = iii_drone::diagnostics::HilTrace::event("maneuver_server_execution_started");
    started.text("endpoint", action_name_);
    started.text("goal_id", goal_id);
    started.commit();

    RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::asyncExecute(): %s", action_name_.c_str());
    // One outcome line per maneuver, with its duration (the start line is the
    // maneuver server's startExecution()).
    const auto execution_started = std::chrono::steady_clock::now();
    const auto elapsed_s = [&execution_started]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - execution_started).count();
    };

    Maneuver maneuver = Maneuver::FromGoalHandle<ActionT>(goal_handle);

    rclcpp::Rate rate = rclcpp::Rate(std::chrono::milliseconds(wait_for_execute_poll_ms_));

    // The server's execution lock. Until this worker holds it another
    // execution of this server may still own current_maneuver_: a
    // pre-execution end leaves current_maneuver_ alone then.
    std::unique_lock<std::mutex> lock(mutex_, std::defer_lock);

    // A pre-execution end: the result carries its code and message.
    auto abort_maneuver = [this, &maneuver, &goal_handle, &lock](const ReasonNote & note) {
        finalizeGoalSafely<ActionT>(
            node_,
            action_name(),
            goal_handle,
            GoalTerminalState::Abort,
            "pre-execution abort",
            note
        );
        maneuver.Terminate(false);
        cancel_maneuver_(maneuver);
        if (lock.owns_lock()) current_maneuver_ = Maneuver();
    };

    auto cancel_maneuver = [this, &maneuver, &goal_handle, &lock](const ReasonNote & note) {
        finalizeGoalSafely<ActionT>(
            node_,
            action_name(),
            goal_handle,
            GoalTerminalState::Cancel,
            "pre-execution cancel",
            note
        );
        maneuver.Terminate(false);
        cancel_maneuver_(maneuver);
        if (lock.owns_lock()) current_maneuver_ = Maneuver();
    };

    while(!goal_handle->is_executing()) {
        // RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::asyncExecute(): Waiting for goal to start executing");
        rate.sleep();
        if (!running_) {
            const ReasonNote note{iii_drone::control::maneuver::ReasonCode::MANEUVER_REMOVED, "the " + action_name_ + " maneuver server stopped before execution"};
            RCLCPP_WARN(
                node_->get_logger(),
                "ManeuverServer::asyncExecute(): %s: Server stopped before execution, aborting goal [reason_code=%s]",
                action_name_.c_str(), note.code.c_str()
            );
            abort_maneuver(note);
            return;
        }
        const bool released = consumerReleased(maneuver.requestIdentity());
        if (released) {
            const ReasonNote note{iii_drone::control::maneuver::ReasonCode::CONSUMER_RELEASED,
                std::string("consumer released (") + releasedConsumerKind() + ") before execution"};
            RCLCPP_INFO(
                node_->get_logger(),
                "ManeuverServer::asyncExecute(): %s: Consumer released (%s) before execution, %s goal [reason_code=%s]",
                action_name_.c_str(), releasedConsumerKind(),
                maneuver.canceling() ? "canceling" : "aborting", note.code.c_str()
            );
            if (maneuver.canceling()) cancel_maneuver(note); else abort_maneuver(note);
            return;
        }
        // The client's cancel decides before the queue check: a cancel whose
        // goal the scheduler already dropped is still the client's cancel.
        if (maneuver.canceling()) {
            // An expected end: the client (a behavior-tree halt on a recharge
            // decision or a mode change, a newer goal) canceled a goal that is
            // still queued or waiting for its start (SIM soak S004: a
            // battery-low recharge halted Inspection Demo's waypoint path while
            // the scheduler quiesced the yaw alignment's terminal hold).
            RCLCPP_INFO(
                node_->get_logger(),
                "ManeuverServer::asyncExecute(): %s: request %s was canceled by its client before it started; "
                "ending it canceled [reason_code=%s]",
                action_name_.c_str(), maneuver.requestIdentity().c_str(), iii_drone::control::maneuver::ReasonCode::CANCELLED.c_str()
            );
            cancel_maneuver(ReasonNote{iii_drone::control::maneuver::ReasonCode::CANCELLED, action_name_ + " was cancelled by its client before it started"});
            return;
        }
        if (!verify_maneuver_in_queue_(maneuver)) {
            RCLCPP_WARN(
                node_->get_logger(),
                "ManeuverServer::asyncExecute(): %s: request %s was removed from the scheduler before it started; "
                "aborting it [reason_code=%s]",
                action_name_.c_str(), maneuver.requestIdentity().c_str(), iii_drone::control::maneuver::ReasonCode::MANEUVER_REMOVED.c_str()
            );
            abort_maneuver(ReasonNote{iii_drone::control::maneuver::ReasonCode::MANEUVER_REMOVED,
                action_name_ + " was removed from the scheduler before it started (a queue clear or a failed predecessor)"});
            return;
        }
    }

    RCLCPP_DEBUG(
        node_->get_logger(), 
        "ManeuverServer::asyncExecute(): %s: Starting execution",
        action_name_.c_str()
    
    );

    // Whether this goal is still wanted: the server runs, its consumer was
    // not released (Mission Exit / new run) and the scheduler still queues it
    // or runs it.
    const auto still_wanted = [this, &maneuver]() {
        return running_.Load() && !consumerReleased(maneuver.requestIdentity()) &&
            verify_maneuver_in_queue_ && verify_maneuver_in_queue_(maneuver);
    };
    // Ends a goal that is no longer wanted while it waits for its server or
    // its token, with one line naming the cause. A consumer release (Mission
    // Exit, new run, mode deactivated) is an expected end: INFO. A stopped
    // server or a goal the scheduler dropped is not: WARN.
    const auto end_unwanted = [&](const char * waiting_for) {
        const bool canceling = maneuver.canceling() || goal_handle->is_canceling();
        const char * outcome = canceling ? "canceling" : "aborting";
        ReasonNote note;
        if (!running_.Load()) {
            note = ReasonNote{iii_drone::control::maneuver::ReasonCode::MANEUVER_REMOVED,
                "the " + action_name_ + " maneuver server stopped while the goal waited for " + waiting_for};
            RCLCPP_WARN(
                node_->get_logger(),
                "ManeuverServer::asyncExecute(): %s: server stopped while request %s waited for %s; %s it [reason_code=%s]",
                action_name_.c_str(), maneuver.requestIdentity().c_str(), waiting_for, outcome, note.code.c_str()
            );
        } else if (consumerReleased(maneuver.requestIdentity())) {
            note = ReasonNote{iii_drone::control::maneuver::ReasonCode::CONSUMER_RELEASED,
                std::string("consumer released (") + releasedConsumerKind() + ") while the goal waited for " + waiting_for};
            RCLCPP_INFO(
                node_->get_logger(),
                "ManeuverServer::asyncExecute(): %s: consumer released (%s) while request %s waited for %s; %s it [reason_code=%s]",
                action_name_.c_str(), releasedConsumerKind(), maneuver.requestIdentity().c_str(),
                waiting_for, outcome, note.code.c_str()
            );
        } else {
            note = ReasonNote{iii_drone::control::maneuver::ReasonCode::MANEUVER_REMOVED,
                action_name_ + " was removed from the scheduler while it waited for " + waiting_for};
            RCLCPP_WARN(
                node_->get_logger(),
                "ManeuverServer::asyncExecute(): %s: request %s was removed from the scheduler while it waited "
                "for %s; %s it [reason_code=%s]",
                action_name_.c_str(), maneuver.requestIdentity().c_str(), waiting_for, outcome, note.code.c_str()
            );
        }
        if (canceling) cancel_maneuver(note); else abort_maneuver(note);
    };

    // The server executes one goal at a time. A goal accepted while the
    // outgoing execution of this server still winds down (it has reported its
    // result but not yet returned, or it waits for a token its maneuver will
    // never get) waits for it instead of aborting (SIM 2026-12-11,
    // ftp-blend-loop-test: "Could not acquire lock" right after a new run).
    (void)lock.try_lock();
    bool waited_for_lock = false;
    while (!lock.owns_lock()) {
        if (!still_wanted()) {
            end_unwanted("the server's previous execution to end");
            return;
        }
        if (!waited_for_lock) {
            waited_for_lock = true;
            RCLCPP_INFO(  // log: once-per-goal
                node_->get_logger(),
                "ManeuverServer::asyncExecute(): %s: waiting for the server's previous execution to end",
                action_name_.c_str()
            );
        }
        rate.sleep();
        (void)lock.try_lock();
    }

    current_maneuver_ = maneuver;

    resetControlledCancellation();
    reference_stream_paused_.Store(false);
    abort_after_reference_loss_.Store(false);
    resetReasonNotes();

    // The scheduler gives the token when this maneuver becomes current. A
    // queued maneuver removed from the queue (a consumer release clearing it)
    // is never answered: withdraw the request then, so this worker does not
    // keep the server's lock for good.
    if (!reference_callback_token_->Acquire(
            still_wanted, std::chrono::milliseconds(wait_for_execute_poll_ms_))) {
        if (!still_wanted()) {
            end_unwanted("the scheduler to start it");
            return;
        }
        RCLCPP_ERROR(
            node_->get_logger(), 
            "ManeuverServer::asyncExecute(): %s: Could not acquire reference callback token, aborting goal [reason_code=%s]",
            action_name_.c_str(), iii_drone::control::maneuver::ReasonCode::MANEUVER_BUSY.c_str()
        );
        abort_maneuver(ReasonNote{iii_drone::control::maneuver::ReasonCode::MANEUVER_BUSY, "could not acquire the reference callback token"});

        return;
    }

    const ReferenceCallbackBinding pending_binding = reference_callback_token_->resource().snapshot();
    if (
        pending_binding.execution_id == 0 ||
        pending_binding.reference_provider_name != action_name() ||
        pending_binding.request_identity != maneuver.requestIdentity()
    ) {
        RCLCPP_ERROR(
            node_->get_logger(),
            "ManeuverServer::asyncExecute(): %s: scheduler did not prepare this execution binding, aborting goal [reason_code=%s]",
            action_name_.c_str(), iii_drone::control::maneuver::ReasonCode::MANEUVER_BUSY.c_str()
        );
        abort_maneuver(ReasonNote{iii_drone::control::maneuver::ReasonCode::MANEUVER_BUSY, "the scheduler did not prepare this execution's reference binding"});
        if (pending_binding.lease) {
            pending_binding.lease->requestQuiescence();
            pending_binding.lease->waitUntilDrained();
            pending_binding.lease->retire();
        }
        reference_callback_token_->Release();
        return;
    }

    // Maneuver initialization may perform synchronous planning. Publish its
    // initialization hold under this maneuver's provider identity immediately
    // after acquiring the token. This is normally a current-pose hold; a
    // blended FlyToPosition may retain its fresh planned anchor. Replace it
    // with computeReference below so clients never see the previous
    // maneuver's callback or an invalid reference during initialization.
    startup_rejection_.Store(StartupRejection{});
    try {
        const Reference initialization_hold =
            initializationReference(awareness_handler_->GetState());
        reference_callback_token_->resource().set(
            [initialization_hold](const State &) {
                return initialization_hold.CopyWithNewStamp();
            },
            action_name(),
            pending_binding.execution_id,
            pending_binding.request_identity
        );

        startExecution(maneuver);
    } catch (const std::exception & error) {
        const auto initialization_binding = reference_callback_token_->resource().snapshot();
        if (initialization_binding.lease) {
            initialization_binding.lease->requestQuiescence();
            initialization_binding.lease->waitUntilDrained();
            initialization_binding.lease->retire();
        }
        startup_rejection_.Store(StartupRejection{
            pending_binding.request_identity, pending_binding.execution_id});
        // Object-session seed certification can reject a moving reference.
        // This worker is detached: an escaping exception would terminate the
        // controller process. No new computed reference is installed here;
        // the scheduler's exact finite predecessor seed (when present) stays
        // bound until its normal completion/failure callback handles ownership.
        noteFailure(iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED, std::string("startup rejected: ") + error.what());
        const ReasonNote startup_note = noted_failure();
        RCLCPP_ERROR(node_->get_logger(),
            "ManeuverServer::asyncExecute(): %s: startup rejected for request %s [reason_code=%s]: %s",
            action_name_.c_str(), maneuver.requestIdentity().c_str(), startup_note.code.c_str(), error.what());
        publishGoalRejection(maneuver.requestIdentity(), startup_note.code, startup_note.reason, false);
        setResultReasonNote(startup_note);
        publishResultAndFinalize(maneuver, MANEUVER_RESULT_TYPE_ABORT);
        maneuver.Terminate(false);
        done_callback_(maneuver);
        current_maneuver_ = Maneuver();
        reference_callback_token_->Release();
        return;
    }

    RCLCPP_DEBUG(
        node_->get_logger(), 
        "ManeuverServer::asyncExecute(): %s: Storing reference callback",
        action_name_.c_str()
    );

    // The in-transit following-error guard watches this execution's
    // references until the worker ends it (every return below).
    beginTransitFollowingErrorWatch();
    struct TransitFollowingErrorWatchEnd {
        ManeuverServer * server;
        ~TransitFollowingErrorWatchEnd() { server->endTransitFollowingErrorWatch(); }
    } transit_following_error_watch_end{this};

    reference_callback_token_->resource().set(
        std::bind(
            &ManeuverServer::computeManagedReference,
            this, 
            std::placeholders::_1
        ),
        action_name(),
        pending_binding.execution_id,
        pending_binding.request_identity
    );
    const auto managed_binding = reference_callback_token_->resource().snapshot();
    const auto managed_lease = managed_binding.lease;
    const auto drain_managed = [&managed_lease]() {
        if (managed_lease) {
            managed_lease->requestQuiescence();
            managed_lease->waitUntilDrained();
        }
    };

    bool success = false;
    bool canceling = false;
    bool controlled_cancel_started = false;
    std::string terminal_reason = "UNKNOWN";
    // A success that the recheck below keeps rejecting holds the goal open
    // without any server-specific diagnostic firing.
    std::optional<std::chrono::steady_clock::time_point> unconfirmed_success_since;
    std::chrono::steady_clock::time_point unconfirmed_success_logged_at{};

    while(true) {

        if (!running_ || !verify_maneuver_active_(maneuver)) {
            drain_managed();
            if (managed_lease) managed_lease->retire();

            const bool client_canceled_removed = goal_handle->is_canceling();
            if (consumerReleased(maneuver.requestIdentity())) {
                setResultReasonNote(ReasonNote{iii_drone::control::maneuver::ReasonCode::CONSUMER_RELEASED,
                    std::string("consumer released (") + releasedConsumerKind() + ")"});
                RCLCPP_INFO(
                    node_->get_logger(),
                    "ManeuverServer::asyncExecute(): %s: Released goal was removed from active maneuvers, cancelling goal [reason_code=%s]",
                    action_name_.c_str(), iii_drone::control::maneuver::ReasonCode::CONSUMER_RELEASED.c_str()
                );
            } else {
                setResultReasonNote(client_canceled_removed
                    ? ReasonNote{iii_drone::control::maneuver::ReasonCode::CANCELLED, action_name_ + " was cancelled by its client"}
                    : ReasonNote{iii_drone::control::maneuver::ReasonCode::MANEUVER_REMOVED, !running_
                        ? "the " + action_name_ + " maneuver server stopped"
                        : action_name_ + " was removed from the active maneuvers (a failed predecessor or a scheduler stop)"});
                RCLCPP_WARN(
                    node_->get_logger(), 
                    "ManeuverServer::asyncExecute(): %s: Goal was removed from active maneuvers, cancelling goal [reason_code=%s]",
                    action_name_.c_str(), resultReasonNote().code.c_str()
                );
            }
            // No client cancel request: the goal is still EXECUTING, and ROS
            // rejects EXECUTING -> CANCELED. The exception escaped this
            // detached worker and aborted the controller when HIL stopped
            // during a mission (2026-10-05); a Mission Exit that removes the
            // maneuver first takes this path in flight.
            const bool client_canceled = goal_handle->is_canceling();
            publishResultAndFinalize(
                maneuver,
                client_canceled ? MANEUVER_RESULT_TYPE_CANCEL : MANEUVER_RESULT_TYPE_ABORT
            );
            maneuver.Terminate(false);
            cancel_maneuver_(maneuver);
            current_maneuver_ = Maneuver();
            reference_callback_token_->Release();

            auto terminal = iii_drone::diagnostics::HilTrace::event("maneuver_server_execution_result");
            terminal.text("endpoint", action_name_);
            terminal.text("goal_id", goal_id);
            terminal.text("result_code", client_canceled ? "CANCELED" : "ABORTED");
            terminal.text("reason", "ACTIVE_MANEUVER_REMOVED_OR_SERVER_STOPPED");
            terminal.boolean("success", false);
            terminal.commit();

            return;
        }

        // Mission Exit: the consumer released its command authority. PX4 is
        // no longer applying Core's commands, so no controlled stop or ACK
        // proof can complete; end the goal now (as requested cancel, if any).
        if (consumerReleased(maneuver.requestIdentity())) {
            success = false;
            canceling = goal_handle->is_canceling();
            terminal_reason = "CONSUMER_RELEASED";
            break;
        }

        if (goal_handle->is_canceling()) {
            success = false;
            const auto hover_entry = registered_maneuvers_.find(MANEUVER_TYPE_HOVER);
            if (hover_entry != registered_maneuvers_.end()) {
                const auto owner = std::static_pointer_cast<HoverManeuverServer>(
                    hover_entry->second)->terminalHoldBinding();
                if (owner.hold && owner.request_identity == maneuver.requestIdentity()) {
                    if (!controlled_cancel_started) {
                        owner.hold->Fail("terminal action canceled");
                        controlled_cancel_started = true;
                    }
                    if (owner.hold->phase() == TerminalTrackingHold::Phase::Degraded) {
                        terminal_reason = "TERMINAL_COMMITTED_STOP_COMPLETE";
                        canceling = true;
                        break;
                    }
                    if (owner.hold->phase() == TerminalTrackingHold::Phase::Unrecoverable) {
                        terminal_reason = "TERMINAL_COMMITTED_STOP_UNRECOVERABLE";
                        break;
                    }
                    auto feedback = getFeedback(maneuver);
                    if (feedback == nullptr) {
                        feedback = std::static_pointer_cast<void>(
                            std::make_shared<typename ActionT::Feedback>());
                    }
                    maneuver.PublishFeedback<ActionT>(feedback);
                    rate.sleep();
                    continue;
                }
            }
            const auto cancel_config = controlledCancellationConfig();
            if (!cancel_config.has_value()) {
                terminal_reason = "ACTION_CANCEL_REQUEST";
                canceling = true;
                break;
            }
            if (!controlled_cancel_started) {
                controlled_cancel_started = startControlledCancellation(cancel_config.value());
                if (!controlled_cancel_started) {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "ManeuverServer::asyncExecute(): %s: Rejecting unsafe immediate control release after stop generation failure",
                        action_name_.c_str()
                    );
                }
            }
            if (
                controlled_cancel_started &&
                controlledCancellationComplete(cancel_config.value())
            ) {
                terminal_reason = "CONTROLLED_ACTION_CANCEL_COMPLETE";
                canceling = true;
                break;
            }
            if (controlled_cancel_started && controlledCancellationFailure()) {
                terminal_reason = "CONTROLLED_ACTION_CANCEL_PROOF_FAILED";
                break;
            }

            auto feedback = getFeedback(maneuver);
            if (feedback == nullptr) {
                feedback = std::static_pointer_cast<void>(
                    std::make_shared<typename ActionT::Feedback>()
                );
            }
            maneuver.PublishFeedback<ActionT>(feedback);
            rate.sleep();
            continue;
        }

        if (reference_stream_paused_.Load()) {
            auto feedback = getFeedback(maneuver);
            if (feedback == nullptr) {
                feedback = std::static_pointer_cast<void>(
                    std::make_shared<typename ActionT::Feedback>()
                );
            }
            maneuver.PublishFeedback<ActionT>(feedback);
            rate.sleep();
            continue;
        }

        if (abort_after_reference_loss_.Load()) {
            RCLCPP_WARN(
                node_->get_logger(),
                "ManeuverServer::asyncExecute(): %s: Aborting after bounded reference-loss stop",
                action_name_.c_str()
            );
            success = false;
            terminal_reason = "REFERENCE_LOSS_ABORT";
            break;
        }

        if (transitFollowingErrorFailure()) {
            // Logged with its reason when the guard tripped; the client
            // holds the measured position when it stops the failed action.
            success = false;
            terminal_reason = "TRANSIT_FOLLOWING_ERROR";
            break;
        }

        if (hasSucceeded(maneuver)) {
            // A timer/service may already be inside the managed callable.
            // Keep the worker's token until that invocation finishes, then
            // recheck the outcome before publishing a success or fallback.
            drain_managed();
            if (hasFailed(maneuver)) {
                success = false;
                terminal_reason = "MANEUVER_FAILED_DURING_COMPLETION_DRAIN";
                break;
            }
            if (!verify_maneuver_active_(maneuver) ||
                goal_handle->is_canceling() || !hasSucceeded(maneuver)) {
                const auto now = std::chrono::steady_clock::now();
                if (!unconfirmed_success_since) unconfirmed_success_since = now;
                if (now - *unconfirmed_success_since >= std::chrono::seconds(30) &&
                    now - unconfirmed_success_logged_at >= std::chrono::seconds(30)) {
                    unconfirmed_success_logged_at = now;
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "ManeuverServer::asyncExecute(): %s: success has not survived its recheck for %.0f s",
                        action_name_.c_str(),
                        std::chrono::duration<double>(now - *unconfirmed_success_since).count()
                    );
                }
                if (managed_lease) managed_lease->resume();
                rate.sleep();
                continue;
            }
            success = true;
            terminal_reason = "MANEUVER_HAS_SUCCEEDED";
            break;
        }
        unconfirmed_success_since.reset();

        if (hasFailed(maneuver)) {
            success = false;
            terminal_reason = "MANEUVER_HAS_FAILED";
            break;
        }

        // RCLCPP_DEBUG(node_->get_logger(), "ManeuverServer::asyncExecute(): Publishing feedback");

        auto feedback = getFeedback(maneuver);

        if (feedback == nullptr) {
            
            feedback = std::static_pointer_cast<void>(
                std::make_shared<typename ActionT::Feedback>()
            );
        
        }

        maneuver.PublishFeedback<ActionT>(feedback);

        rate.sleep();

    }

    drain_managed();
    if (success && hasFailed(maneuver)) {
        success = false;
        terminal_reason = "MANEUVER_FAILED_DURING_COMPLETION_DRAIN";
    }
    if (!success && managed_lease) managed_lease->retire();

    maneuver_result_type_t maneuver_result_type = MANEUVER_RESULT_TYPE_ABORT;

    // The result's stable code and message (empty on success).
    {
        TerminalOutcome outcome;
        outcome.terminal_reason = terminal_reason;
        outcome.success = success;
        outcome.canceling = canceling;
        outcome.noted_failure = noted_failure();
        {
            std::lock_guard<std::mutex> notes_lock(reason_note_mutex_);
            outcome.reference_fault = reference_fault_note_;
        }
        outcome.following_error = transitFollowingErrorFailure().value_or("");
        outcome.operator_native_control = !success && operatorNativeControl();
        outcome.consumer_kind = releasedConsumerKind();
        outcome.action_name = action_name_;
        setResultReasonNote(TerminalReasonNote(outcome));
    }
    const ReasonNote terminal_note = resultReasonNote();

    if (canceling) {

        RCLCPP_INFO(
            node_->get_logger(),
            "%s cancelled after %.1f s [reason_code=%s]: %s",
            action_name_.c_str(),
            elapsed_s(),
            terminal_note.code.c_str(),
            terminal_note.reason.c_str()
        );
        maneuver_result_type = MANEUVER_RESULT_TYPE_CANCEL;

    } else if (success) {

        RCLCPP_INFO(
            node_->get_logger(),
            "%s succeeded after %.1f s",
            action_name_.c_str(),
            elapsed_s()
        );

        registerReferenceCallbackOnSuccess(maneuver);

        // A blended FlyToPosition deliberately keeps its managed callback
        // through the successor boundary. Every other successful hook in the
        // current maneuver set replaces this binding. Resume only if the
        // hook left this exact request/execution/revision installed; a
        // replacement (including one with the same provider) is retired.
        const auto completed_binding = reference_callback_token_->resource().snapshot();
        if (managed_lease && completed_binding.lease == managed_lease &&
            completed_binding.revision == managed_binding.revision &&
            completed_binding.request_identity == managed_binding.request_identity &&
            completed_binding.execution_id == managed_binding.execution_id) {
            managed_lease->resume();
        }

        publishResultAndFinalize(
            maneuver,
            MANEUVER_RESULT_TYPE_SUCCEED
        );

    } else {

        if (terminal_reason == "CONSUMER_RELEASED") {
            RCLCPP_INFO(
                node_->get_logger(),
                "%s ended after %.1f s [reason_code=%s]: consumer released (%s)",
                action_name_.c_str(),
                elapsed_s(),
                terminal_note.code.c_str(),
                releasedConsumerKind()
            );
        } else if (terminal_reason == "MANEUVER_HAS_FAILED" && operatorNativeControl()) {
            RCLCPP_INFO(
                node_->get_logger(),
                "%s ended after %.1f s [reason_code=%s]: operator selected a PX4-native mode",
                action_name_.c_str(),
                elapsed_s(),
                terminal_note.code.c_str()
            );
        } else {
            RCLCPP_WARN(
                node_->get_logger(),
                "%s failed after %.1f s [reason_code=%s]: %s%s%s",
                action_name_.c_str(),
                elapsed_s(),
                terminal_note.code.c_str(),
                terminal_reason.c_str(),
                // The guard's own ERROR line holds its long description.
                terminal_reason == "TRANSIT_FOLLOWING_ERROR" ? "" : ": ",
                terminal_reason == "TRANSIT_FOLLOWING_ERROR" ? "" : terminal_note.reason.c_str()
            );
        }
        maneuver_result_type = MANEUVER_RESULT_TYPE_ABORT;

    }

    if (!success) {

        publishResultAndFinalize(
            maneuver,
            maneuver_result_type
        );

    }

    auto terminal = iii_drone::diagnostics::HilTrace::event("maneuver_server_execution_result");
    terminal.text("endpoint", action_name_);
    terminal.text("goal_id", goal_id);
    terminal.text("result_code", canceling ? "CANCELED" : (success ? "SUCCEEDED" : "ABORTED"));
    terminal.text("reason", terminal_reason);
    terminal.text("reason_code", terminal_note.code);
    terminal.boolean("success", success);
    terminal.commit();

    RCLCPP_DEBUG(
        node_->get_logger(), 
        "ManeuverServer::asyncExecute(): %s: Terminating maneuver.",
        action_name_.c_str()
    );

    maneuver.Terminate(success);

    done_callback_(maneuver);

    current_maneuver_ = Maneuver();

    reference_callback_token_->Release();

    RCLCPP_DEBUG(
        node_->get_logger(), 
        "ManeuverServer::asyncExecute(): %s: Released reference callback token",
        action_name_.c_str()
    );

    RCLCPP_DEBUG(
        node_->get_logger(),
        "ManeuverServer::asyncExecute(): %s: Finished",
        action_name_.c_str()
    );

}

void ManeuverServer::registerCallback(
    const ReferenceCallback & callback,
    const std::string & reference_provider_name
) {
    const ReferenceCallbackBinding binding = reference_callback_token_->resource().snapshot();
    reference_callback_token_->resource().set(
        callback,
        reference_provider_name.empty() ? action_name() : reference_provider_name,
        binding.execution_id,
        binding.request_identity
    );
}

template <typename ActionT>
void ManeuverServer::createServer() {
    
    // Create action server
    const auto lifetime = callback_lifetime_.token();
    std::shared_ptr<rclcpp_action::Server<ActionT>> server = rclcpp_action::create_server<ActionT>(
        node_,
        action_name_,
        [this, lifetime](
            const rclcpp_action::GoalUUID & uuid,
            std::shared_ptr<const typename ActionT::Goal> goal
        ) {
            const auto alive = lifetime.Enter();
            if (!alive.owns_lock()) return rclcpp_action::GoalResponse::REJECT;
            return handleGoal<ActionT>(uuid, goal);
        },
        [this, lifetime](const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle) {
            const auto alive = lifetime.Enter();
            if (!alive.owns_lock()) return rclcpp_action::CancelResponse::REJECT;
            return handleCancel<ActionT>(goal_handle);
        },
        [this, lifetime](const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle) {
            const auto alive = lifetime.Enter();
            if (!alive.owns_lock()) return;
            handleAccepted<ActionT>(goal_handle);
        }
    );

    server_ = std::static_pointer_cast<void>(server);

}

const rclcpp_lifecycle::LifecycleNode & ManeuverServer::node_handle() const {
    return *node_;
}



/*****************************************************************************/
// Explicit instantiation
/*****************************************************************************/

template rclcpp_action::GoalResponse iii_drone::control::maneuver::ManeuverServer::handleGoal<iii_drone_interfaces::action::FlyToPosition>(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const iii_drone_interfaces::action::FlyToPosition::Goal>
);
template rclcpp_action::GoalResponse iii_drone::control::maneuver::ManeuverServer::handleGoal<iii_drone_interfaces::action::FollowWaypointPath>(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const iii_drone_interfaces::action::FollowWaypointPath::Goal>
);
template rclcpp_action::GoalResponse iii_drone::control::maneuver::ManeuverServer::handleGoal<iii_drone_interfaces::action::CableAwareFlyToPosition>(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const iii_drone_interfaces::action::CableAwareFlyToPosition::Goal>
);
template rclcpp_action::GoalResponse iii_drone::control::maneuver::ManeuverServer::handleGoal<iii_drone_interfaces::action::FlyToObject>(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const iii_drone_interfaces::action::FlyToObject::Goal>
);
template rclcpp_action::GoalResponse iii_drone::control::maneuver::ManeuverServer::handleGoal<iii_drone_interfaces::action::CableLanding>(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const iii_drone_interfaces::action::CableLanding::Goal>
);
template rclcpp_action::GoalResponse iii_drone::control::maneuver::ManeuverServer::handleGoal<iii_drone_interfaces::action::CableTakeoff>(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const iii_drone_interfaces::action::CableTakeoff::Goal>
);
template rclcpp_action::GoalResponse iii_drone::control::maneuver::ManeuverServer::handleGoal<iii_drone_interfaces::action::Hover>(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const iii_drone_interfaces::action::Hover::Goal>
);
template rclcpp_action::GoalResponse iii_drone::control::maneuver::ManeuverServer::handleGoal<iii_drone_interfaces::action::HoverByObject>(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const iii_drone_interfaces::action::HoverByObject::Goal>
);
template rclcpp_action::GoalResponse iii_drone::control::maneuver::ManeuverServer::handleGoal<iii_drone_interfaces::action::HoverOnCable>(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const iii_drone_interfaces::action::HoverOnCable::Goal>
);

template rclcpp_action::CancelResponse iii_drone::control::maneuver::ManeuverServer::handleCancel<iii_drone_interfaces::action::FlyToPosition>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::FlyToPosition>>
);
template rclcpp_action::CancelResponse iii_drone::control::maneuver::ManeuverServer::handleCancel<iii_drone_interfaces::action::FollowWaypointPath>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::FollowWaypointPath>>
);
template rclcpp_action::CancelResponse iii_drone::control::maneuver::ManeuverServer::handleCancel<iii_drone_interfaces::action::CableAwareFlyToPosition>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::CableAwareFlyToPosition>>
);
template rclcpp_action::CancelResponse iii_drone::control::maneuver::ManeuverServer::handleCancel<iii_drone_interfaces::action::FlyToObject>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::FlyToObject>>
);
template rclcpp_action::CancelResponse iii_drone::control::maneuver::ManeuverServer::handleCancel<iii_drone_interfaces::action::CableLanding>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::CableLanding>>
);
template rclcpp_action::CancelResponse iii_drone::control::maneuver::ManeuverServer::handleCancel<iii_drone_interfaces::action::CableTakeoff>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::CableTakeoff>>
);
template rclcpp_action::CancelResponse iii_drone::control::maneuver::ManeuverServer::handleCancel<iii_drone_interfaces::action::Hover>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::Hover>>
);
template rclcpp_action::CancelResponse iii_drone::control::maneuver::ManeuverServer::handleCancel<iii_drone_interfaces::action::HoverByObject>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::HoverByObject>>
);
template rclcpp_action::CancelResponse iii_drone::control::maneuver::ManeuverServer::handleCancel<iii_drone_interfaces::action::HoverOnCable>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::HoverOnCable>>
);

template void iii_drone::control::maneuver::ManeuverServer::handleAccepted<iii_drone_interfaces::action::FlyToPosition>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::FlyToPosition>>
);
template void iii_drone::control::maneuver::ManeuverServer::handleAccepted<iii_drone_interfaces::action::FollowWaypointPath>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::FollowWaypointPath>>
);
template void iii_drone::control::maneuver::ManeuverServer::handleAccepted<iii_drone_interfaces::action::CableAwareFlyToPosition>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::CableAwareFlyToPosition>>
);
template void iii_drone::control::maneuver::ManeuverServer::handleAccepted<iii_drone_interfaces::action::FlyToObject>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::FlyToObject>>
);
template void iii_drone::control::maneuver::ManeuverServer::handleAccepted<iii_drone_interfaces::action::CableLanding>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::CableLanding>>
);
template void iii_drone::control::maneuver::ManeuverServer::handleAccepted<iii_drone_interfaces::action::CableTakeoff>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::CableTakeoff>>
);
template void iii_drone::control::maneuver::ManeuverServer::handleAccepted<iii_drone_interfaces::action::Hover>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::Hover>>
);
template void iii_drone::control::maneuver::ManeuverServer::handleAccepted<iii_drone_interfaces::action::HoverByObject>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::HoverByObject>>
);
template void iii_drone::control::maneuver::ManeuverServer::handleAccepted<iii_drone_interfaces::action::HoverOnCable>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::HoverOnCable>>
);

template void iii_drone::control::maneuver::ManeuverServer::asyncExecute<iii_drone_interfaces::action::FlyToPosition>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::FlyToPosition>>
);
template void iii_drone::control::maneuver::ManeuverServer::asyncExecute<iii_drone_interfaces::action::FollowWaypointPath>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::FollowWaypointPath>>
);
template void iii_drone::control::maneuver::ManeuverServer::asyncExecute<iii_drone_interfaces::action::CableAwareFlyToPosition>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::CableAwareFlyToPosition>>
);
template void iii_drone::control::maneuver::ManeuverServer::asyncExecute<iii_drone_interfaces::action::FlyToObject>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::FlyToObject>>
);
template void iii_drone::control::maneuver::ManeuverServer::asyncExecute<iii_drone_interfaces::action::CableLanding>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::CableLanding>>
);
template void iii_drone::control::maneuver::ManeuverServer::asyncExecute<iii_drone_interfaces::action::CableTakeoff>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::CableTakeoff>>
);
template void iii_drone::control::maneuver::ManeuverServer::asyncExecute<iii_drone_interfaces::action::Hover>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::Hover>>
);
template void iii_drone::control::maneuver::ManeuverServer::asyncExecute<iii_drone_interfaces::action::HoverByObject>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::HoverByObject>>
);
template void iii_drone::control::maneuver::ManeuverServer::asyncExecute<iii_drone_interfaces::action::HoverOnCable>(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<iii_drone_interfaces::action::HoverOnCable>>
);

template void iii_drone::control::maneuver::ManeuverServer::createServer<iii_drone_interfaces::action::FlyToPosition>();
template void iii_drone::control::maneuver::ManeuverServer::createServer<iii_drone_interfaces::action::FollowWaypointPath>();
template void iii_drone::control::maneuver::ManeuverServer::createServer<iii_drone_interfaces::action::CableAwareFlyToPosition>();
template void iii_drone::control::maneuver::ManeuverServer::createServer<iii_drone_interfaces::action::FlyToObject>();
template void iii_drone::control::maneuver::ManeuverServer::createServer<iii_drone_interfaces::action::CableLanding>();
template void iii_drone::control::maneuver::ManeuverServer::createServer<iii_drone_interfaces::action::CableTakeoff>();
template void iii_drone::control::maneuver::ManeuverServer::createServer<iii_drone_interfaces::action::Hover>();
template void iii_drone::control::maneuver::ManeuverServer::createServer<iii_drone_interfaces::action::HoverByObject>();
template void iii_drone::control::maneuver::ManeuverServer::createServer<iii_drone_interfaces::action::HoverOnCable>();
