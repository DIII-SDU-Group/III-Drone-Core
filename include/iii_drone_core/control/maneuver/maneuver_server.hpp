#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <chrono>
#include <memory>
#include <mutex>
#include <condition_variable>

#include <iii_drone_core/utils/callback_lifetime.hpp>
#include <optional>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/action/fly_to_position.hpp>
#include <iii_drone_interfaces/msg/maneuver_goal_rejection.hpp>
#include <iii_drone_interfaces/action/follow_waypoint_path.hpp>
#include <iii_drone_interfaces/action/fly_to_object.hpp>
#include <iii_drone_interfaces/action/cable_landing.hpp>
#include <iii_drone_interfaces/action/cable_takeoff.hpp>
#include <iii_drone_interfaces/action/hover.hpp>
#include <iii_drone_interfaces/action/hover_by_object.hpp>
#include <iii_drone_interfaces/action/hover_on_cable.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/token.hpp>
#include <iii_drone_core/utils/atomic.hpp>

#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>
#include <iii_drone_core/control/kinematic_stop_trajectory.hpp>
#include <iii_drone_core/control/reference.hpp>
#include <iii_drone_core/control/state.hpp>

#include <iii_drone_core/control/maneuver/maneuver.hpp>
#include <iii_drone_core/control/maneuver/stream_clock.hpp>
#include <iii_drone_core/control/maneuver/maneuver_types.hpp>
#include <iii_drone_core/control/maneuver/maneuver_request_identity.hpp>
#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>
#include <iii_drone_core/control/maneuver/reference_callback_token.hpp>
#include <iii_drone_core/control/maneuver/transit_following_error_guard.hpp>

#include <iii_drone_core/adapters/combined_drone_awareness_adapter.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    enum class ReferenceStreamRecoveryDisposition {
        REBASE,
        ABORT_ACTION,
        REJECT
    };

    /**
     * @brief Flight maneuver server abstract base class. 
     * Follows a defined interface for handling by the maneuver scheduler.
     * Underlyingly initializes an action server and handles the execution of the actions.
     * Any deriving class must implement the following methods:
     * - CanExecuteManeuver: Checks if a maneuver can be executed given an awareness.
     * - maneuver_type: Returns the maneuver type of the specific maneuver server.
     * - startExecution: Called when starting execution of a maneuver.
     * - canCancel: Returns whether a registered maneuver can be canceled.
     * - computeReference: Computes the next reference given the current state of the drone.
     * - hasSucceeded: Returns whether the maneuver has successfully completed.
     * - hasFailed: Returns whether the maneuver has failed.
     * - publishFeedback: Publishes feedback for the maneuver.
     * - publishResultAndFinalize: Publishes the result and finalizes the maneuver.
     * - registerReferenceCallbackOnSuccess: Registers a callback function for the reference.
     * Additionally, createServer() must be called in the constructor of the derived class.
     * 
     * After creation, the maneuver server must be started using the Start method from the maneuver scheduler, 
     * supplying function pointers for registering and updating maneuvers, and a done callback function.
     * Upon receiving a goal, the maneuver server will register the goal with the maneuver scheduler,
     * which through the function pointer will tell if the maneuver can execute immediately or be queued. 
     * The action will be accepted, defered or rejected accordingly.
     * When the action is executing, the maneuver server will register the reference callback function with the maneuver scheduler,
     * and will execute the maneuver. The maneuver server will then periodically check if the maneuver has succeeded or failed,
     * and publish feedback accordingly. When the maneuver is done, the maneuver server will call the done callback function,
     * and the maneuver scheduler will take back the reference callback token.
     */
    class ManeuverServer : public std::enable_shared_from_this<ManeuverServer> {
    public:
        /**
         * @brief Constructor
         * 
         * @param node Node pointer
         * @param awareness_handler Shared pointer to the combined drone awareness handler
         * @param action_name Action name
         * @param wait_for_execute_poll_ms Wait for execute poll milliseconds, default 1000
         * @param evaluate_done_poll_ms Evaluate done poll milliseconds, default 100
         */
        ManeuverServer(
            rclcpp_lifecycle::LifecycleNode * node,
            CombinedDroneAwarenessHandler::SharedPtr awareness_handler,
            const std::string & action_name,
            unsigned int wait_for_execute_poll_ms,
            unsigned int evaluate_done_poll_ms
        );

        virtual ~ManeuverServer();

        /**
         * @brief Method to start the maneuver server. The maneuver server will reject any new goals until started.
         * 
         * @param register_maneuver_function Function pointer for registering a maneuver. Must be supplied by the maneuver scheduler.
         * The function should take the maneuver to be registered, and a boolean reference which should be set to true if the maneuver can be executed instantly
         * and false if the maneuver can only be executed later. The function should return false if the maneuver can not be queued or executed, and true otherwise.
         * @param update_manuever_function Function pointer for updating a maneuver. Must be supplied by the maneuver scheduler.
         * The function takes a maneuver initiated with the goal handle, and should internally update the maneuver entry with the new goal handle.
         * This function will be executed at some time after the goal is accepted, and before the goal is executed.
         * Should return false if the maneuver can not be updated, in which case the goal will be aborted, and true otherwise.
         * @param cancel_maneuver_function Function pointer for canceling a maneuver. Must be supplied by the maneuver scheduler.
         * The function should take the maneuver to be canceled, and return true if the maneuver was canceled successfully, and false otherwise.
         * The maneuver object must be terminated using the Terminate() method before canceling with success=false.
         * @param verify_maneuver_in_queue_function Function pointer for verifying that the maneuver is in the queue, pending execution. Must be supplied by the maneuver scheduler.
         * The function should take the maneuver to be verified, and return true if the maneuver is in the queue or is the currently active maneuver, and false otherwise.
         * @param verify_maneuver_active_function Function pointer for verifying that the maneuver is currently active for execution. Must be supplied by the maneuver scheduler.
         * The function should take the maneuver to be verified, and return true if the maneuver is currently active, and false otherwise.
         * If the maneuver is not active, the action will be aborted. The queue integrity must be kept, as the maneuver will not return to the queue if it stops being active.
         * @param done_callback Function pointer for done callback. Must be supplied by the maneuver scheduler.
         * The function should take the maneuver. The maneuver object must be terminated using the Terminate() method.
         * Any cleanup or post-maneuver actions should be executed in this function.
         * The function must reacquire the reference callback token from the maneuver server 
         * and register an intermediate reference callback function with the token.
         * @param reference_callback_token Slave token shared pointer for the reference callback shared function pointer handle. 
         * This token will be acquired by the maneuver server upon beginning execution of a maneuver. The maneuver server will register
         * its own reference callback function with the token. The master is responsible for taking the token back when the maneuver is done or have failed.
         * @param registered_maneuvers The registered maneuver server map. Is used to register the reference callback of another maneuver server
         * upon the completion of the current maneuver, which is specific to the inheriting maneuver type.
         * 
         * @return void
         */
        void Start(
            std::function<bool(Maneuver, bool &)> register_maneuver_function,
            std::function<bool(Maneuver)> update_manuever_function,
            std::function<bool(Maneuver)> cancel_maneuver_function,
            std::function<bool(Maneuver)> verify_maneuver_in_queue_function,
            std::function<bool(Maneuver)> verify_maneuver_active_function,
            std::function<void(Maneuver)> done_callback,
            ReferenceCallbackToken::SharedPtr reference_callback_token,
            std::map<iii_drone::control::maneuver::maneuver_type_t, std::shared_ptr<ManeuverServer>> registered_maneuvers
        );

        /**
         * @brief Method to stop the maneuver server. The maneuver server will reject any new goals until started.
         * 
         * @return void
         */
        void Stop();

        /**
         * @brief Marks the maneuver unavailable, e.g. in the opti_track runtime
         * profile: every goal is then rejected immediately, before it reaches
         * the scheduler, and reason is logged as an ERROR. The action server
         * stays up, so a client gets a rejection instead of waiting for a
         * server that never appears.
         *
         * @param reason The rejection text, see ManeuverUnavailableMessage().
         */
        void SetUnavailable(const std::string & reason);

        /**
         * @brief Returns whether goals of this maneuver can be served (see SetUnavailable()).
         */
        bool available() const;

        /**
         * @brief Virtual function which checks if a maneuver can be executed given an awareness.
         * Must be implemented specific to the maneuver type.
         * Considers only the awareness, and not whether a maneuver is currently being executed.
         * 
         * @param maneuver Maneuver
         * @param awareness Combined drone awareness
         * 
         * @return bool True if the maneuver can be executed, false otherwise
         */
        virtual bool CanExecuteManeuver(
            const Maneuver & maneuver,
            const iii_drone::adapters::CombinedDroneAwarenessAdapter & awareness
        ) const = 0;

        /**
         * @brief Returns the expected combined drone awareness after successful execution of the maneuver.
         * Must be implemented specific to the maneuver type.
         * 
         * @param maneuver Maneuver
         * 
         * @return iii_drone::adapters::CombinedDroneAwarenessAdapter The expected combined drone awareness
         */
        virtual iii_drone::adapters::CombinedDroneAwarenessAdapter ExpectedAwarenessAfterExecution(const Maneuver & maneuver) = 0;

        /**
         * @brief Action name getter.
         * 
         * @return std::string The action name
         */
        std::string action_name() const;

        /**
         * @brief Returns whether the maneuver server is running.
         * 
         * @return bool True if the maneuver server is running, false otherwise
         */
        bool running() const;

        /** Suspend reference generation and maneuver completion evaluation. */
        void PauseReferenceStream();

        /** Select and prepare recovery after the consumer has completed a bounded stop. */
        ReferenceStreamRecoveryDisposition PrepareReferenceStreamRecovery(
            const State & stopped_state,
            std::string & reason
        );

        /** Release a successfully prepared reference generation. */
        void CommitReferenceStreamRebase();

        /**
         * Abort the paused action after the consumer confirms hover ownership.
         * code/detail: the consumer's fault (ManeuverReasonCode
         * CONTINUITY_REJECT or REFERENCE_LOSS), which the result carries.
         */
        void AbortAfterReferenceLoss(const std::string & code = "", const std::string & detail = "");

        bool referenceStreamPaused() const;

        /** Request/execution-fenced startup rejection, readable without the worker mutex. */
        bool startupRejected(const ReferenceCallbackBinding & binding) const;

        /** Scheduler-staged, request-fenced finite start command from a quiescent terminal hold. */
        bool StageTerminalStartReference(
            const std::string & request_identity, const Reference & reference
        );

        /**
         * @brief The consumer that minted this scope released its command
         * authority (Mission Exit, a fresh run, a mode deactivation, a PX4
         * handoff). Goals in scope end without executing further and without
         * controlled-cancel ACK waits; late goals in scope are accepted and
         * aborted. The scope is sticky until replaced by a newer release.
         * kind names the release in the log (DescribeConsumerRelease; a
         * static string).
         */
        void ReleaseConsumerScope(
            const ManeuverRequestScope & scope,
            const char * kind = "Consumer release");

        /** True when request_identity belongs to a released consumer scope. */
        bool consumerReleased(const std::string & request_identity) const;

        /** The kind of the latest consumer release, for the log. */
        const char * releasedConsumerKind() const;

        /**
         * @brief Shared pointer type.
         */
        typedef std::shared_ptr<ManeuverServer> SharedPtr;

    protected:
        /**
         * Publishes that the goal with request_identity was refused or
         * failed, and why (the operator's client shows the reason with the
         * failed result).
         */
        void publishGoalRejection(
            const std::string & request_identity,
            const std::string & code,
            const std::string & reason,
            bool admission) const;

        /**
         * @brief Notes why the running execution fails, with its stable code
         * (ManeuverReasonCode); the first note of an execution is kept and the
         * failed result carries it. A note made while a goal is admitted is
         * that goal's refusal instead (NoteGoalRejectionReason).
         */
        void noteFailure(const std::string & code, const std::string & reason) const;

        /**
         * @brief Notes the failure and publishes it on goal_rejections under
         * the current request (an accepted goal that failed: admission false).
         */
        void noteAndPublishFailure(const std::string & code, const std::string & reason) const;

        /** Notes NOT_IN_CONTROL as the running execution's failure (from hasFailed). */
        void noteNotInControl() const;

        /** The first failure noted in the running execution (empty: none). */
        ReasonNote noted_failure() const;

        /**
         * @brief The stable code and message of the result being published
         * (empty on success). Every publishResultAndFinalize sets its
         * result's reason_code and reason from it (fillResultReason).
         */
        ReasonNote resultReasonNote() const;

        template <typename ResultT>
        void fillResultReason(ResultT & result) const {
            const ReasonNote note = resultReasonNote();
            result.reason_code = note.code;
            result.reason = note.reason;
        }

        /**
         * @brief Fresh PX4-native navigation without PX4 failsafe: an operator
         * (or test driver) ended external control. Used only to classify logs
         * of maneuvers that are already running; always false while a goal is
         * being admitted (admission keeps its rejection and log levels).
         */
        bool operatorNativeControl() const;

        /** True while a goal is being admitted on this thread (handleGoal). */
        static bool goalAdmissionInProgress();

        /**
         * @brief Log that the vehicle is not in an offboard/external mode:
         * INFO under operator native control, WARN otherwise (same text).
         */
        void logNotOffboard(const char * message) const;

        /**
         * @brief Combined drone awareness handler, accessible to derived classes through the protected method.
         */
        const CombinedDroneAwarenessHandler::SharedPtr & awareness_handler() const;

        /**
         * @brief The awareness handler's vehicle_now() (simulation time under
         * use_sim_time, else steady): the clock of every vehicle and gripper
         * timeout of a maneuver.
         */
        std::chrono::steady_clock::time_point vehicle_now() const {
            return awareness_handler_ ? awareness_handler_->vehicle_now() : std::chrono::steady_clock::now();
        }

        /**
         * @brief The currently executing maneuver, accessible to derived classes through the protected method.
         */
        const iii_drone::utils::Atomic<iii_drone::control::maneuver::Maneuver> & current_maneuver() const;

        /**
         * @brief Node pointer getter.
         */
        rclcpp_lifecycle::LifecycleNode * node() const;

        /**
         * @brief Registered maneuvers map getter.
         * 
         * @return The registered maneuvers map.
         */
        std::map<iii_drone::control::maneuver::maneuver_type_t, std::shared_ptr<iii_drone::control::maneuver::ManeuverServer>> registered_maneuvers() const;

        /**
         * @brief Maneuver result type enum.
         */
        enum maneuver_result_type_t {
            MANEUVER_RESULT_TYPE_SUCCEED,
            MANEUVER_RESULT_TYPE_CANCEL,
            MANEUVER_RESULT_TYPE_ABORT
        };

        /**
         * @brief The in-transit following-error guard
         * (docs/maneuver-action-lifecycle-contract.md, "Transit Following
         * Error"). A server that streams a reference the vehicle is expected
         * to follow closely enables it with the Configuration view that holds
         * /control/maneuver_controller/transit_following_error_limit_m and
         * _duration_s; both are read at every evaluation.
         */
        void EnableTransitFollowingErrorGuard(
            iii_drone::configuration::Configuration::SharedPtr configuration);

        /** What the current reference is, for the guard: a name and the nominal target. */
        struct TransitFollowingErrorPhase {
            std::string name;
            std::optional<iii_drone::types::point_t> target;
        };

        /**
         * @brief The phase of the current reference when the vehicle is
         * expected to follow it closely, else empty (the guard does not
         * watch: a terminal hold, a stop, a planning hold, a failed or
         * stopping object session). Called on the reference thread after
         * computeReference has returned. Default: never watched.
         */
        virtual std::optional<TransitFollowingErrorPhase> transitFollowingErrorPhase() const {
            return std::nullopt;
        }

        /**
         * @brief Ends the maneuver after the guard tripped. Default: the
         * action fails at the next evaluation (TRANSIT_FOLLOWING_ERROR) and
         * the client holds the measured position. An object maneuver fails
         * its tracking session instead, whose bounded stop and failure hold
         * end the action.
         */
        virtual void onTransitFollowingErrorTrip(const std::string & reason);
        /** What onTransitFollowingErrorTrip does, for the ERROR line. */
        virtual std::string transitFollowingErrorAction() const;

        /**
         * @brief Compares one reference with the measured state (the
         * reference callback does this after computeReference). Not watched
         * outside an execution, without the guard, in an excluded phase,
         * while the stream is paused or the vehicle is not flying free
         * (not in flight, on a cable, not armed or not offboard).
         */
        void observeTransitFollowingError(const State & state, const Reference & reference);

        /**
         * @brief True while the guard is enabled and the vehicle is farther
         * than its limit from the final reference: a terminal hold must not
         * start then (its 0.4 m correction cannot reach the vehicle, and its
         * committed rest would keep pulling it); the transit guard keeps
         * watching and fails the maneuver if the vehicle does not close in.
         */
        bool transitFollowingErrorDefersTerminalStart(
            const State & state, const Reference & final_reference);

        /** The guard's failure of the current execution, if it tripped (default trip path). */
        std::optional<std::string> transitFollowingErrorFailure() const;

        /** The guard watches from here (asyncExecute, after startExecution) until End. */
        void beginTransitFollowingErrorWatch();
        void endTransitFollowingErrorWatch();
        /** A rebase restarts the comparison (the reference restarts at the stopped state). */
        void resetTransitFollowingErrorWatch();

        /**
         * @brief Function to get the maneuver type of the specific maneuver server.
         * Must be implemented specific to the maneuver type.
         * 
         * @return maneuver_type_t The maneuver type
         */
        virtual maneuver_type_t maneuver_type() const = 0;

        /**
         * @brief Function which is called when starting execution of a maneuver.
         * 
         * @param maneuver The maneuver to start executing
         * 
         * @return void
         */
        virtual void startExecution(Maneuver & maneuver) = 0;

        /**
         * @brief Can cancel virtual condition function. Must be implemented specific to the maneuver type.
         * Should return true if the maneuver can currently be canceled, and false otherwise.
         * 
         * @return bool True if the maneuver can be canceled, false otherwise
         */
        virtual bool canCancel() = 0;

        /**
         * Enables bounded, control-owning cancellation for flight maneuvers.
         * The default keeps the legacy immediate-cancel behavior.
         */
        virtual std::optional<ControlledCancellationConfig> controlledCancellationConfig() const;

        /**
         * @brief Compute reference callback. Must be implemented specific to the maneuver type.
         * This function takes the current state of the drone and computes the next reference.
         */
        virtual Reference computeReference(const State &) = 0;

        /**
         * Reference published under the new execution identity while
         * startExecution performs any synchronous initialization.
         */
        virtual Reference initializationReference(const State & state) const;

        /** Exact scheduler-prepared callback owner for this action execution. */
        ReferenceCallbackBinding currentReferenceBinding() const;

        std::optional<Reference> terminalStartReferenceFor(
            const std::string & request_identity
        ) const;
        std::optional<Reference> consumeTerminalStartReference(
            const std::string & request_identity
        );

        /**
         * Replan the remaining maneuver from a stopped state. Implementations
         * must guarantee that their first computed sample is continuous with
         * stopped_state. The safe default refuses transparent recovery.
         */
        virtual bool rebaseExecution(const State & stopped_state, std::string & reason);

        /**
         * Select recovery policy after a reference-loss stop. The default attempts
         * transparent rebase; safety-sensitive maneuvers may abort for BT recovery.
         */
        virtual ReferenceStreamRecoveryDisposition referenceLossRecoveryDisposition(
            const State & stopped_state,
            std::string & reason
        );

        iii_drone::utils::Atomic<bool> abort_after_reference_loss_ = false;

        mutable std::mutex reason_note_mutex_;
        // The first failure noted in the running execution.
        mutable ReasonNote failure_note_;
        // The consumer's fault that ended a reference-loss abort.
        ReasonNote reference_fault_note_;
        // The code and message of the result being published.
        ReasonNote result_reason_note_;
        void resetReasonNotes();
        void setResultReasonNote(const ReasonNote & note);

        /**
         * @brief Has succeeded callback, must return whether the maneuver has successfully completed.
         */
        virtual bool hasSucceeded(Maneuver &) = 0;

        /**
         * @brief Has failed callback, returns whether the maneuver has failed.
         */
        virtual bool hasFailed(Maneuver &) = 0;

        /**
         * @brief Returns the feedback. This function can be overwritten if feedback is desired.
         */
        virtual std::shared_ptr<void> getFeedback(Maneuver & maneuver);

        /**
         * @brief This function should publish the result and finalize the maneuver according to the result type.
         * This must be implemented specific to the maneuver type. Finalization needs to be done on the maneuver's goal handle.
         * This function is responsible for clearing or setting the target adapter with the combined drone awareness handler.
         */
        virtual void publishResultAndFinalize(
            Maneuver & maneuver,
            maneuver_result_type_t maneuver_result_type
        ) = 0;

        /**
         * @brief Must register the reference callback function of another maneuver server upon the completion of the current maneuver.
         * Must be implemented specific to the maneuver type. Is called after successful completion of the maneuver.
         * Should use the registerCallback() function.
         * 
         * @param maneuver The maneuver which has completed
         * 
         * @return void
         */
        virtual void registerReferenceCallbackOnSuccess(const Maneuver & maneuver) = 0;

        /**
         * @brief Registers a callback function for the reference. The callback function should be registered with the reference callback token.
         * 
         * @param callback The callback function
         * 
         * @return void
         */
        void registerCallback(
            const ReferenceCallback & callback,
            const std::string & reference_provider_name = ""
        );

        /**
         * @brief Creates the underlying action server.
         * 
         * @tparam ActionT Action type
         * 
         * @return void
         */
        template <typename ActionT>
        void createServer();

        /**
         * @brief Node getter.
         */
        const rclcpp_lifecycle::LifecycleNode & node_handle() const;

        /** Returns the controlled stop endpoint while a cancellation is active. */
        std::optional<Reference> controlledCancellationFinalReference() const;
        /** True only after the commanded generic stop has reached its rest endpoint. */
        bool controlledCancellationProfileComplete() const;
        /** Maneuver-specific measured proof after the commanded stop. */
        virtual bool controlledCancellationComplete(const ControlledCancellationConfig & config);
        virtual bool controlledCancellationFailure() const { return false; }
        virtual bool validateControlledCancellationStop(
            const Reference &, const KinematicStopTrajectory &, std::string &) { return true; }
        void PrimeOwnedManagedReference(const Reference & reference);

        static ControlledCancellationConfig controlledCancellationConfigFrom(
            const iii_drone::configuration::Configuration::SharedPtr & configuration
        );

    private:
        /**
         * @brief Node pointer
         */
        rclcpp_lifecycle::LifecycleNode * node_;

        /**
         * @brief Combined drone awareness handler, accessible to derived classes through the protected method.
         */
        CombinedDroneAwarenessHandler::SharedPtr awareness_handler_;

        /**
         * @brief The currently executing maneuver, accessible to derived classes through the protected method.
         */
        iii_drone::utils::Atomic<iii_drone::control::maneuver::Maneuver> current_maneuver_;

        /**
         * @brief Mutex for restricting execution to one goal at a time.
         */
        std::mutex mutex_;

        mutable std::mutex released_consumer_mutex_;
        std::optional<ManeuverRequestScope> released_consumer_scope_;
        const char * released_consumer_kind_ = "Consumer release";

        /** Marks goal admission on this thread (see operatorNativeControl()). */
        class GoalAdmissionScope {
        public:
            GoalAdmissionScope();
            ~GoalAdmissionScope();
        private:
            bool previous_;
        };

        /**
         * @brief Action name
         */
        std::string action_name_;

        /**
         * @brief Function pointer for registering a maneuver.
         * 
         * @param maneuver The maneuver to register
         * @param executing_instantly Output, whether the maneuver can be executed instantly
         * 
         * @return bool True if the maneuver was queued successfully, false otherwise
         */
        std::function<bool(Maneuver, bool &)> register_maneuver_;

        /** Refused goals and their reasons, on kGoalRejectionTopic. */
        rclcpp::Publisher<iii_drone_interfaces::msg::ManeuverGoalRejection>::SharedPtr goal_rejection_publisher_;

        /**
         * @brief Function pointer for updating an already registered maneuver (with goal handle).
         * 
         * @param maneuver The new maneuver.
         * 
         * @return bool True if the maneuver was updated successfully, false otherwise
         */
        std::function<bool(Maneuver)> update_maneuver_;

        /**
         * @brief Function pointer for canceling a maneuver which has already been registered.
         * 
         * @param maneuver The maneuver to cancel. Terminate() must have been called on the maneuver before canceling.
         * 
         * @return bool True if the maneuver was canceled successfully, false otherwise
         */
        std::function<bool(Maneuver)> cancel_maneuver_;

        /**
         * @brief Function pointer for verifying that the maneuver is in the queue, pending execution.
         * 
         * @param maneuver The maneuver to verify.
         * 
         * @return bool True if the maneuver is in the queue, false otherwise
         */
        std::function<bool(Maneuver)> verify_maneuver_in_queue_;

        /**
         * @brief Function pointer for verifying that the maneuver is currently active for executiong.
         * 
         * @param maneuver The maneuver to verify.
         * 
         * @return bool True if the maneuver is currently active, false otherwise
         */
        std::function<bool(Maneuver)> verify_maneuver_active_;

        /**
         * @brief Done callback.
         */
        std::function<void(Maneuver)> done_callback_;

        /**
         * @brief Reference callback token.
         */
        ReferenceCallbackToken::SharedPtr reference_callback_token_;

        /**
         * @brief Wait for execute poll milliseconds
         */
        const unsigned int wait_for_execute_poll_ms_;

        /**
         * @brief Evaluate done poll milliseconds
         */
        const unsigned int evaluate_done_poll_ms_;

        /**
         * @brief Whether the server is running, atomic.
         */
        iii_drone::utils::Atomic<bool> running_;

        /**
         * @brief Rejection text while the maneuver is unavailable, empty otherwise.
         */
        iii_drone::utils::Atomic<std::string> unavailable_reason_;

        // Detached execution workers. Stop() waits for them before tearing
        // down the scheduler callbacks and token they use, and each worker
        // co-owns the server so unregistering cannot free it under them.
        std::mutex workers_mutex_;
        std::condition_variable workers_cv_;
        int active_workers_ = 0;

        void waitForExecutionWorkers();

        // Ends the action-server callbacks (they capture `this`) before the
        // server is destroyed.
        iii_drone::utils::CallbackLifetime callback_lifetime_;

        iii_drone::utils::Atomic<bool> reference_stream_paused_ = false;
        struct StartupRejection {
            std::string request_identity;
            uint64_t execution_id = 0;
        };
        iii_drone::utils::Atomic<StartupRejection> startup_rejection_;

        /**
         * @brief Action server shared void pointer
         */
        std::shared_ptr<void> server_;

        iii_drone::configuration::Configuration::SharedPtr following_error_configuration_;
        mutable std::mutex following_error_mutex_;
        TransitFollowingErrorGuard following_error_guard_;
        bool following_error_watching_ = false;
        bool following_error_terminal_wait_logged_ = false;
        rclcpp::Time following_error_watch_start_;
        std::optional<std::string> following_error_failure_;
        TransitFollowingErrorLimits transitFollowingErrorLimits() const;
        bool transitFollowingErrorApplies() const;
        Reference computeManagedReference(const State & state);
        void resetControlledCancellation();
        bool startControlledCancellation(const ControlledCancellationConfig & config);

        mutable std::mutex controlled_cancellation_mutex_;
        std::optional<Reference> latest_managed_reference_;
        std::optional<KinematicStopTrajectory> controlled_stop_trajectory_;
        // ROS time (stream_clock.hpp): the stop trajectory is flown and
        // settled in the vehicle's time, sim time under use_sim_time.
        StreamClock::time_point controlled_stop_start_time_;
        std::optional<StreamClock::time_point>
            controlled_stop_below_threshold_since_;
        StreamClock::time_point streamNow() const { return StreamClock::from(node_->now()); }
        mutable std::mutex terminal_start_mutex_;
        std::string terminal_start_request_identity_;
        std::optional<Reference> terminal_start_reference_;

        /**
         * @brief Handle goal callback.
         * 
         * @param uuid Goal UUID
         * @param goal Goal
         * @return rclcpp_action::GoalResponse Goal response
         */
        template <typename ActionT>
        rclcpp_action::GoalResponse handleGoal(
            const rclcpp_action::GoalUUID & uuid,
            std::shared_ptr<const typename ActionT::Goal> goal
        );

        /**
         * @brief Handle cancel callback.
         * 
         * @param goal_handle Goal handle
         * 
         * @return rclcpp_action::CancelResponse Cancel response
         */
        template <typename ActionT>
        rclcpp_action::CancelResponse handleCancel(
            const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle
        );

        /**
         * @brief Handle accepted callback.
         * 
         * @param goal_handle Goal handle
         */
        template <typename ActionT>
        void handleAccepted(
            const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle
        );

        /**
         * @brief Execute.
         */
        template <typename ActionT>
        void asyncExecute(
            const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle
        );

        /**
         * @brief The registered maneuver server map. Is used to register the reference callback of another maneuver server
         * upon the completion of the current maneuver, which is specific to the inheriting maneuver type.
        */
        std::map<iii_drone::control::maneuver::maneuver_type_t, iii_drone::control::maneuver::ManeuverServer::SharedPtr> registered_maneuvers_;

    };

} // namespace maneuver
} // namespace control
} // namespace iii_drone
