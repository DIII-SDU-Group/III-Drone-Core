#pragma once
#include <deque>
#include <utility>

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <memory>
#include <mutex>
#include <shared_mutex>
#include <chrono>
#include <functional>
#include <optional>
#include <string>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <tf2_ros/buffer.h>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/msg/reference.hpp>
#include <iii_drone_interfaces/msg/maneuver_reference_stream.hpp>
#include <iii_drone_interfaces/msg/maneuver_reference_ack.hpp>
#include <iii_drone_interfaces/msg/maneuver.hpp>
#include <iii_drone_interfaces/msg/maneuver_queue.hpp>
#include <iii_drone_interfaces/msg/string_stamped.hpp>

#include <iii_drone_interfaces/srv/get_reference.hpp>
#include <iii_drone_interfaces/srv/pause_reference_stream.hpp>
#include <iii_drone_interfaces/srv/rebase_reference_stream.hpp>
#include <iii_drone_interfaces/srv/commit_reference_stream.hpp>
#include <iii_drone_interfaces/srv/terminal_hold_transfer.hpp>
#include <iii_drone_interfaces/srv/clear_maneuver_queue.hpp>
#include <iii_drone_interfaces/srv/release_consumer_control.hpp>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/atomic.hpp>
#include <iii_drone_core/utils/history.hpp>
#include <iii_drone_core/utils/token.hpp>

#include <iii_drone_core/adapters/px4/vehicle_status_adapter.hpp>
#include <iii_drone_core/adapters/px4/vehicle_odometry_adapter.hpp>
#include <iii_drone_core/adapters/powerline_adapter.hpp>
#include <iii_drone_core/adapters/single_line_adapter.hpp>
#include <iii_drone_core/adapters/gripper_status_adapter.hpp>
#include <iii_drone_core/adapters/reference_adapter.hpp>
#include <iii_drone_core/adapters/maneuver_adapter.hpp>
#include <iii_drone_core/adapters/combined_drone_awareness_adapter.hpp>

#include <iii_drone_core/control/state.hpp>
#include <iii_drone_core/control/reference.hpp>
#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>

#include <iii_drone_core/control/maneuver/maneuver_types.hpp>
#include <iii_drone_core/control/maneuver/maneuver.hpp>
#include <iii_drone_core/control/maneuver/stream_clock.hpp>
#include <iii_drone_core/control/maneuver/maneuver_queue.hpp>
#include <iii_drone_core/control/maneuver/reference_callback_token.hpp>

#include <iii_drone_core/control/maneuver/maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/hover_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/hover_by_object_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/hover_on_cable_maneuver_server.hpp>
#include <iii_drone_core/utils/callback_lifetime.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {

namespace control {

namespace maneuver {

    namespace detail {

        /**
         * @brief Whether the consumer's acknowledgement of the reference
         * stream is too old for a pending HoverByObject to adopt the tracked
         * object session. The deadline is the stream's acknowledgement
         * deadline (reference_stream_timeout_ms); the consumer acknowledges
         * once per setpoint update (every /control/dt, 0.2 s).
         */
        /**
         * @brief Whether a maneuver of this type starts from a terminal hold's
         * finite rest command (the predecessor's stopped reference).
         * The cable-aware fly-to was missing: custom operations that flew a
         * fly-to-position and then a cable-aware fly-to-position failed the
         * hand-off with "terminal successor cannot accept a finite start
         * command" (SIM, 2026-11-25, item 51).
         */
        inline bool AcceptsTerminalSeed(maneuver_type_t type) {
            return type == MANEUVER_TYPE_FLY_TO_POSITION ||
                type == MANEUVER_TYPE_CABLE_AWARE_FLY_TO_POSITION ||
                type == MANEUVER_TYPE_FOLLOW_WAYPOINT_PATH ||
                type == MANEUVER_TYPE_FLY_TO_OBJECT ||
                type == MANEUVER_TYPE_HOVER;
        }

        /**
         * @brief Whether an APPLIED acknowledgement of a successor's stream
         * retires a predecessor's terminal hold. Not for a Hover:
         * HoverManeuverServer::startExecution adopts the hold itself, and the
         * consumer can apply the Hover's seed sample before the server starts
         * (run 48, 2026-11-26: 67 ms earlier). Clearing the hold then made the
         * Hover a plain one that succeeded at once (item 55).
         */
        inline bool AppliedAckRetiresForeignTerminalHold(maneuver_type_t acknowledged_type) {
            return acknowledged_type != MANEUVER_TYPE_HOVER;
        }

        /**
         * @brief The producer's last stream and the reference callback it
         * would publish next.
         */
        struct ReferenceStreamResumeEvidence {
            bool stream_valid = false;
            bool stream_paused = false;
            bool stream_prepared = false;
            bool stream_committed_waiting_for_applied = false;
            std::string stream_id;
            std::string stream_provider;
            std::string stream_request_identity;
            uint64_t stream_execution_id = 0;
            bool ack_seen = false;
            uint64_t last_ack_sequence = 0;
            bool last_ack_applied = false;
            std::string provider;
            std::string request_identity;
            uint64_t execution_id = 0;
        };

        /**
         * @brief Whether a dropped stream must resume under its own stream id
         * instead of a new generation. The consumer adopts a new generation
         * only for a new goal; once it applied a sample of this exact request
         * and execution it rejects any other stream id (WrongGeneration).
         * A completion the scheduler has not yet processed can leave the
         * callback briefly unregistered for one publish tick; the next tick
         * then recreated the same execution's stream as a new generation and
         * reference delivery expired (run 48, 2026-11-26, item 55).
         */
        inline bool ResumesConsumerAppliedStream(const ReferenceStreamResumeEvidence & e) {
            return !e.stream_valid && !e.stream_paused && !e.stream_prepared &&
                !e.stream_committed_waiting_for_applied &&
                !e.stream_id.empty() &&
                e.ack_seen && e.last_ack_sequence != 0 && e.last_ack_applied &&
                e.execution_id != 0 && e.stream_execution_id == e.execution_id &&
                e.stream_provider == e.provider &&
                !e.request_identity.empty() &&
                e.stream_request_identity == e.request_identity;
        }

        inline bool ObjectHandoffAcknowledgementExpired(
            StreamClock::duration age,
            bool clock_went_backwards,
            std::chrono::milliseconds deadline
        ) {
            return age >= deadline || clock_went_backwards;
        }

        /**
         * @brief Applied-acknowledgement deadline of a retained terminal hold.
         * The hold bridges a mode handoff: its consumer stops acknowledging
         * when the predecessor completes and resumes when the successor adopts
         * it, across two PX4 round trips (the completion report and the mode
         * switch) that the HIL link may each lose and retry. One stream
         * deadline did not cover that (HIL soak run 23: a lost completion and
         * a retried mode switch made the gap 1.54 s against 1.5 s; the hold
         * failed 4 ms before Reach Cable adopted it). PX4 holds the last
         * setpoint meanwhile. Live streams keep the stream deadline.
         */
        inline constexpr int kTerminalHoldAckTimeoutFactor = 3;

        inline std::chrono::milliseconds TerminalHoldAckTimeout(std::chrono::milliseconds stream_timeout) {
            return kTerminalHoldAckTimeoutFactor * stream_timeout;
        }

        /**
         * @brief The binding a terminal successor was started with: the
         * retained hold's applied rest under the successor's request.
         */
        struct SeededSuccessorExecution {
            std::string request_identity;
            uint64_t execution_id = 0;
            uint64_t revision = 0;
        };

        /** @brief Inputs of UnexecutedSuccessorOwnsRetainedHold(). */
        struct UnexecutedSuccessor {
            SeededSuccessorExecution seeded;
            std::string request_identity;
            bool started = false;
            bool terminated = false;
            bool succeeded = false;
            std::string binding_request_identity;
            uint64_t binding_execution_id = 0;
            uint64_t binding_revision = 0;
            uint64_t current_execution_id = 0;
            bool master_has_token = false;
            bool hold_tracking = false;
            std::string hold_owner;
        };

        /**
         * @brief Whether a terminal successor that ended before its server
         * took over must own the retained hold it was started from.
         *
         * The scheduler starts a successor by binding the hold's applied rest
         * under the successor's request before the successor's server
         * executes. A goal cancelled or aborted in that window has only ever
         * streamed that rest, so its stream is the hold, and the halt that
         * ended it must be able to retain the hold as the successor's. HIL
         * soak run 26: a recharge decision cancelled Inspection Demo's
         * waypoint path 80 ms after it was started from the yaw alignment's
         * hold; the hold stayed with the yaw alignment, the halt's retention
         * was rejected and the mission failed. The unchanged seed binding
         * (execution and revision) proves the server never took over.
         */
        inline bool UnexecutedSuccessorOwnsRetainedHold(const UnexecutedSuccessor & state) {
            return !state.seeded.request_identity.empty() &&
                state.request_identity == state.seeded.request_identity &&
                state.started && state.terminated && !state.succeeded &&
                state.binding_request_identity == state.seeded.request_identity &&
                state.binding_execution_id == state.seeded.execution_id &&
                state.binding_revision == state.seeded.revision &&
                state.binding_execution_id == state.current_execution_id &&
                state.master_has_token && state.hold_tracking &&
                !state.hold_owner.empty() && state.hold_owner != state.request_identity;
        }

    } // namespace detail


    /**
     * @brief Class that schedules execution of drone maneuvers.
     * Maneuver server are registered using the dedicated functions. 
     * Each registered maneuver is associated with a type and a maneuver server.
     * The server exposes an action that can be used to execute the maneuver.
     * This class is responsible for scheduling the execution of the registered maneuvers,
     * including checking whether a maneuver can be executed immediately or later.
     * Maneuvers are queued for later execution. When a maneuver is finished,
     * the next maneuver is started using the maneuver server API.
     * The class exposes a service with which a client can fetch the next reference,
     * which underlyingly is fetched from the executing maneuver server.
     */
    class ManeuverScheduler {
    public:
        /**
         * @brief Constructor
         * 
         * @param node Simple pointer to the containing node.
         * @param combined_drone_awareness_handler Shared pointer to the combined drone awareness handler for retrieving drone awareness.
         * @param parameters Shared pointer to the maneuver scheduler configuration view.
         * @param maneuver_execution_callback_group Shared pointer to the callback group for parallel maneuver execution.
         */
        ManeuverScheduler(
            rclcpp_lifecycle::LifecycleNode *node,
            const iii_drone::control::CombinedDroneAwarenessHandler::SharedPtr combined_drone_awareness_handler,
            const iii_drone::configuration::Configuration::SharedPtr parameters,
            rclcpp::CallbackGroup::SharedPtr maneuver_execution_callback_group
        );

        /**
         * @brief Destructor
         */
        ~ManeuverScheduler();

        /**
         * @brief Starts the maneuver scheduler.
         */
        void Start();

        /**
         * @brief Stops the maneuver scheduler.
         */
        void Stop();

        /**
         * @brief Registers a maneuver type with a maneuver server.
         * 
         * @param maneuver_type The maneuver type.
         * @param server The maneuver server shared pointer.
         */
        void RegisterManeuverServer(
            iii_drone::control::maneuver::maneuver_type_t maneuver_type,
            ManeuverServer::SharedPtr maneuver_server
        );

        /**
         * @brief Unregisters a maneuver type. Removes the maneuver server associated with the maneuver type.
         * 
         * @param maneuver_type The maneuver type.
         */
        void UnregisterManeuverServer(iii_drone::control::maneuver::maneuver_type_t maneuver_type);

        /**
         * @brief Returns the expected combined drone awareness upon completion or failure of given maneuver type, considering the full maneuver queue.
         * 
         * @param maneuver The maneuver.
         * @param awareness_after The combined drone awareness after the maneuver.
         * 
         * @return true if all maneuvers in the queue could execute successfully, and the maneuver could execute succesfully after them.
         */
        bool ProjectExpectedAwarenessFull(
            const iii_drone::control::maneuver::Maneuver & maneuver,
            iii_drone::adapters::CombinedDroneAwarenessAdapter & awareness_after
        ) const;

        /**
         * @brief Returns the expected combined drone awareness upon completion or failure of given maneuver type, given a current combined drone awareness.
         * 
         * @param maneuver The maneuver to be executed at the end of the current queue.
         * @param awareness_before The inital combined drone awareness.
         * @param awareness_after The combined drone awareness after the maneuver.
         * 
         * @return Whether the maneuver could execute succesfully.
         */
        bool ProjectExpectedAwarenessSingle(
            const iii_drone::control::maneuver::Maneuver & maneuver, 
            const iii_drone::adapters::CombinedDroneAwarenessAdapter & awareness_before,
            iii_drone::adapters::CombinedDroneAwarenessAdapter & awareness_after
        ) const;

        /**
         * @brief Returns whether a given maneuver can immediately execute
         * 
         * @param maneuver The maneuver.
         * 
         * @return true if the maneuver can immediately execute.
         */
        bool CanExecute(const iii_drone::control::maneuver::Maneuver & maneuver) const;

        /**
         * @brief Returns whether a given maneuver can execute later.
         * 
         * @param maneuver The maneuver.
         * 
         * @return true if the maneuver can execute later.
         */
        bool CanSchedule(const iii_drone::control::maneuver::Maneuver & maneuver) const;

        /**
         * @brief Registers a maneuver with the maneuver scheduler. To be called from a maneuver server.
         * If the maneuver execution timer is not running, it is started.
         * After call to this function, the maneuver must be updated with the correct goal handle
         * using the UpdateManeuver() method before it is selected for execution.
         * This must happen before the timeout, otherwise the maneuver is aborted.
         * 
         * @param maneuver The maneuver.
         * @param will_execute_immediately Whether the maneuver will execute immediately, output.
         * 
         * @return true if the maneuver was successfully registered, false if the maneuver is rejected by the scheduler.
         */
        bool RegisterManeuver(
            iii_drone::control::maneuver::Maneuver maneuver,
            bool & will_execute_immediately
        );

        /**
         * @brief Updates a maneuver entry which has been registered with the correct goal handle after the maneuver has been selected for execution.
         * 
         * @param maneuver The maneuver.
         * 
         * @return true if the maneuver was successfully updated, false if the maneuver is not in the queue or has timed out.
         */
        bool UpdateManeuver(iii_drone::control::maneuver::Maneuver maneuver);

        /**
         * @brief Cancels a maneuver entry which has been registered before execution starts.
         * 
         * @param maneuver The maneuver. Must have been terminated using the Terminate() method.
         * 
         * @return true if the maneuver was successfully canceled, false if the maneuver is not in the queue.
         */
        bool CancelManeuver(iii_drone::control::maneuver::Maneuver maneuver);

        /**
         * @brief Get copy of the currently executing maneuver.
         * The currently executing maneuver is of type MANEUVER_TYPE_NONE if no maneuver is being executed.
         * 
         * @return The current maneuver.
         */
        iii_drone::control::maneuver::Maneuver current_maneuver() const;

        /**
         * @brief Get whether a maneuver is being executed or pending.
         * 
         * @return true if a maneuver is being executed or pending.
         */
        bool maneuverIsExecutingOrPending() const;

        /**
         * @brief Clears queued maneuvers without cancelling the current maneuver.
         *
         * @return Number of queued maneuvers that were cleared.
         */
        uint32_t ClearManeuverQueue(const std::string & request_identity = "");

        /**
         * @brief Shared pointer type.
         */
        typedef std::shared_ptr<ManeuverScheduler> SharedPtr;

        /**
         * @brief Unique pointer type.
         */
        typedef std::unique_ptr<ManeuverScheduler> UniquePtr;

    private:
        void publishManeuverStatus();

        /**
         * @brief Is started flag.
         */
        iii_drone::utils::Atomic<bool> is_started_ = false;

        /**
         * @brief Evaluates whether a maneuver can be executed given an awareness.
         * 
         * @param maneuver The maneuver.
         * @param awareness The combined drone awareness.
         * 
         * @return true if the maneuver can be executed.
         */
        bool maneuverCanExecute(
            const iii_drone::control::maneuver::Maneuver & maneuver, 
            const iii_drone::adapters::CombinedDroneAwarenessAdapter & awareness
        ) const;

        /**
         * @brief OnManeuverCompleted callback. Called every time a maneuver is completed.
         * 
         * @param maneuver The maneuver. This maneuver must have been terminated using the Termiante() method.
         */
        void onManeuverCompleted(iii_drone::control::maneuver::Maneuver maneuver);

        /**
         * @brief Callback function for when the token is yielded from a maneuver server.
         * Registers the hovering reference callback function if the maneuver failed.
         * 
         * @return void
         */
        void onReferenceCallbackTokenReacquired();

        /**
         * @brief Get passthrough reference.
         * 
         * @param state The state.
         * 
         * @return The reference.
         */
        Reference getPassthroughReference(const State & state) const;

        /**
         * @brief Reference to the node for creating of ROS2 objects.
         */
        rclcpp_lifecycle::LifecycleNode *node_;
        StreamClock::time_point streamNow() const { return StreamClock::from(node_->now()); }

        /**
         * @brief Shared pointer to the combined drone awareness handler for retrieving drone awareness.
         */
        iii_drone::control::CombinedDroneAwarenessHandler::SharedPtr combined_drone_awareness_handler_;

        /**
         * @brief The maneuver scheduler parameters.
         */
        iii_drone::configuration::Configuration::SharedPtr configuration_;

        /**
         * @brief The maneuver execution callback group.
         */
        rclcpp::CallbackGroup::SharedPtr maneuver_execution_callback_group_;

        /**
         * @brief Dedicated serialized callback group for reference requests.
         */
        rclcpp::CallbackGroup::SharedPtr get_reference_callback_group_;

        /**
         * @brief The maneuver queue.
         */
        iii_drone::control::maneuver::ManeuverQueue::UniquePtr maneuver_queue_;

        /**
         * @brief The current maneuver.
         */
        iii_drone::utils::Atomic<iii_drone::control::maneuver::Maneuver> current_maneuver_;

        /**
         * @brief The last change of the current maneuver (what, when, to what),
         * reported when a pending goal finds itself neither queued nor current.
         */
        iii_drone::utils::Atomic<std::string> current_maneuver_last_change_;

        /**
         * @brief Records a change of the current maneuver.
         */
        void noteCurrentManeuverChange(const std::string & why);

        /**
         * @brief Maneuver mutex.
         */
        mutable std::shared_mutex maneuver_mutex_;

        /**
         * @brief Main timer for maneuver execution.
         */
        rclcpp::TimerBase::SharedPtr maneuver_execution_timer_;

        /**
         * @brief The reference callback struct.
         */
        ReferenceCallbackStruct::SharedPtr reference_callback_struct_;

        /**
         * @brief The master token for the reference callback function access.
         */
        ReferenceCallbackToken reference_callback_token_;

        /**
         * @brief Reference callback provider publisher.
         */
        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::StringStamped>::SharedPtr reference_callback_provider_publisher_;

        /**
         * @brief The counter for the number of iterations without a maneuver before the scheduler goes from hovering to idle.
         */
        iii_drone::utils::Atomic<int> no_maneuver_idle_cnt_ = -1;

        /**
         * @brief Flag indicating that a maneuver server get reference callback is still registered
         * even though the maneuver has terminated, as can be the case for hover maneuvers that are not sustained.
         */
        iii_drone::utils::Atomic<bool> maneuver_server_get_reference_callback_still_registered_ = false;

        /**
         * @brief Callback for when hovering fails (hover by object or hover on cable).
         * 
         * @return void
         */
        void onHoveringFail();

        /**
         * @brief ROS2 reference publisher.
         */
        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::Reference>::SharedPtr reference_publisher_;

        rclcpp::Publisher<iii_drone_interfaces::msg::ManeuverReferenceStream>::SharedPtr
            reference_stream_publisher_;
        // Ends the ROS callbacks that capture `this` before destruction.
        iii_drone::utils::CallbackLifetime callback_lifetime_;

        rclcpp::Subscription<iii_drone_interfaces::msg::ManeuverReferenceAck>::SharedPtr
            reference_ack_subscription_;
        rclcpp::Service<iii_drone_interfaces::srv::PauseReferenceStream>::SharedPtr
            pause_reference_stream_service_;
        rclcpp::Service<iii_drone_interfaces::srv::RebaseReferenceStream>::SharedPtr
            rebase_reference_stream_service_;
        rclcpp::Service<iii_drone_interfaces::srv::CommitReferenceStream>::SharedPtr
            commit_reference_stream_service_;
        rclcpp::Service<iii_drone_interfaces::srv::TerminalHoldTransfer>::SharedPtr
            terminal_hold_transfer_service_;
        rclcpp::Service<iii_drone_interfaces::srv::ReleaseConsumerControl>::SharedPtr
            release_consumer_control_service_;
        // Released consumer scope (Mission Exit, a fresh run, a mode
        // deactivation, a PX4 handoff); guarded by reference_stream_mutex_.
        // Sticky so an owner retained after an in-scope goal ends is retired on
        // the next tick. released_consumer_kind_ names that release in the
        // retirement log (DescribeConsumerRelease; a static string).
        std::optional<ManeuverRequestScope> released_consumer_scope_;
        const char * released_consumer_kind_ = "Consumer release";

        struct ReferenceStreamState {
            std::string stream_id;
            std::string provider;
            std::string request_identity;
            uint64_t execution_id = 0;
            uint64_t generation = 0;
            uint64_t sequence = 0;
            uint64_t last_ack_sequence = 0;
            uint8_t last_consumer_status = 0;
            bool valid = false;
            bool paused = false;
            bool prepared = false;
            bool committed_waiting_for_applied = false;
            bool abort_waiting_for_consumer_ready = false;
            // The consumer's latest fault (ManeuverReasonCode CONTINUITY_REJECT
            // or REFERENCE_LOSS) and its detail: an abort carries them.
            std::string fault_code;
            std::string fault_detail;
            bool ack_seen = false;
            std::string claimed_consumer_identity;
            bool claim_ack_pending = false;
            uint64_t claim_source_ack_sequence = 0;
            StreamClock::time_point claim_deadline;  // the claimer's first ACK
            std::string offer_consumer_identity;
            uint64_t offer_ack_sequence = 0;
            uint64_t offer_execution_id = 0;
            std::chrono::steady_clock::time_point offer_deadline;
            Reference last_ack_reference;
            bool last_ack_reference_valid = false;
            std::deque<std::pair<uint64_t, Reference>> recent_references;
            std::deque<uint64_t> object_tracking_sequences;
            uint64_t object_stop_requested_sequence = 0;
            Reference prepared_reference;
            Reference latest_reference;
            // ROS time (stream_clock.hpp): ACK ages judge the consumer's
            // sim-time-driven acknowledgement stream.
            StreamClock::time_point generation_started;
            StreamClock::time_point last_ack;
        };
        ReferenceStreamState reference_stream_state_;
        struct RetainedNativeHoldEpoch {
            std::string request_identity;
            uint64_t execution_id = 0;
            std::string stream_id;
            uint64_t status_source_epoch = 0;
            uint64_t external_status_timestamp_us = 0;
            uint64_t external_nav_transition_us = 0;
            uint64_t minimum_external_transition_us = 0;
            std::chrono::steady_clock::time_point owner_started;
            std::string claimed_consumer_identity;
            bool claimed_applied = true;
            bool completed = false;
            bool succeeded = false;
            // Completed non-sustained hover callback kept by the idle count.
            bool idle_callback = false;
        };
        RetainedNativeHoldEpoch retained_native_hold_epoch_;
        std::mutex reference_stream_mutex_;
        // Empty in production; lets the transaction regression place token
        // completion immediately after eligibility is read deterministically.
        std::function<void()> terminal_hold_transfer_after_validity_hook_;
        std::string terminal_quiesce_request_identity_;
        /** The stream whose lost terminal-hold acknowledgement was already reported. */
        std::string terminal_ack_loss_reported_stream_id_;
        StreamClock::time_point terminal_quiesce_started_;
        // Seed binding of the last terminal successor (reference_stream_mutex_).
        std::optional<detail::SeededSuccessorExecution> seeded_successor_execution_;

        bool pauseReferenceStreamIfRequired();
        void publishReferenceStream();
        void beginReferenceExecution(
            const std::string & provider,
            const std::string & request_identity,
            std::optional<Reference> initial_command = std::nullopt
        );
        void beginReferenceExecution(const std::string & provider);
        /** Starts a terminal successor from the retained hold's applied rest. */
        void beginSeededSuccessorExecution(
            const std::string & provider,
            const std::string & request_identity,
            const Reference & seed
        );
        /**
         * Gives the retained hold to a terminal successor that ended before
         * its server took over (reference_stream_mutex_ held).
         */
        bool installUnexecutedSuccessorHoldLocked();
        void acknowledgeReferenceStream(
            const iii_drone_interfaces::msg::ManeuverReferenceAck::SharedPtr message
        );
        void terminalHoldTransfer(
            const std::shared_ptr<iii_drone_interfaces::srv::TerminalHoldTransfer::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::TerminalHoldTransfer::Response> response
        );
        std::shared_ptr<TerminalTrackingHold> retainedTerminalHold() const;
        bool retireCompletedTerminalHoldAfterNativeHold();
        /** Consumer release: retire the retained owner of a released consumer scope. */
        bool retireReleasedConsumerOwner();
        /**
         * Retire the retained owner of one consumer scope (reference_stream_mutex_
         * held); label names the cause in the log (the release kind, "Fresh start").
         */
        bool retireConsumerOwnerInScopeLocked(
            const std::shared_ptr<HoverManeuverServer> & hover,
            const ManeuverRequestScope & scope,
            const char * label);
        /**
         * A pending request of another consumer than the one that applies the
         * retained terminal hold never continues that hold: the hold's consumer
         * no longer flies (only one PX4 mode is active), so nothing acknowledges
         * the hold and a successor hand-off from it can only fail. Retires the
         * hold and its callback so the request starts fresh from the measured
         * state. A consumer that claimed (or was offered) the hold continues it,
         * and a hold still acknowledged within the stream deadline is left to
         * the ordinary hand-off.
         */
        bool retireForeignConsumerTerminalHold(const std::string & successor_request_identity);
        /** Clears an exact retained owner binding and its stream (reference_stream_mutex_ held). */
        void clearRetainedOwnerLocked(
            const char * provider_label, uint64_t execution_id,
            const std::string & request_identity);
        void releaseConsumerControl(
            const std::shared_ptr<iii_drone_interfaces::srv::ReleaseConsumerControl::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::ReleaseConsumerControl::Response> response
        );
        bool blendedReferenceApplied(const std::string & request_identity);
        bool firstObjectReferenceApplied(const std::string & request_identity);
        bool firstTerminalHoverReferenceApplied(const std::string & request_identity);
        bool firstManeuverReferenceApplied(
            maneuver_type_t maneuver_type, const std::string & request_identity);
        bool appliedFiniteRestReference(
            const std::string & request_identity, const Reference & command);
        void pauseReferenceStream(
            const std::shared_ptr<iii_drone_interfaces::srv::PauseReferenceStream::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::PauseReferenceStream::Response> response
        );
        void rebaseReferenceStream(
            const std::shared_ptr<iii_drone_interfaces::srv::RebaseReferenceStream::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::RebaseReferenceStream::Response> response
        );
        void commitReferenceStream(
            const std::shared_ptr<iii_drone_interfaces::srv::CommitReferenceStream::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::CommitReferenceStream::Response> response
        );
        ManeuverServer::SharedPtr activeManeuverServer() const;
        bool currentReferenceValid(const ReferenceCallbackBinding & binding) const;
        std::string nextReferenceStreamId(const std::string & provider);

        /**
         * @brief Get reference service.
         */
        rclcpp::Service<iii_drone_interfaces::srv::GetReference>::SharedPtr get_reference_service_;

        /**
         * @brief Clear maneuver queue service.
         */
        rclcpp::Service<iii_drone_interfaces::srv::ClearManeuverQueue>::SharedPtr clear_maneuver_queue_service_;

        /**
         * @brief Get reference service callback.
         * 
         * @param request The request.
         * @param response The response.
         * 
         * @return void
         */
        void getReferenceServiceCallback(
            const std::shared_ptr<iii_drone_interfaces::srv::GetReference::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::GetReference::Response> response
        );

        /**
         * @brief Clear maneuver queue service callback.
         *
         * @param request The request.
         * @param response The response.
         *
         * @return void
         */
        void clearManeuverQueueServiceCallback(
            const std::shared_ptr<iii_drone_interfaces::srv::ClearManeuverQueue::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::ClearManeuverQueue::Response> response
        );

        /**
         * @brief The maneuver execution timer callback.
         */
        void maneuverExecutionTimerCallback();

        /**
         * @brief Progresses the scheduler. If a maneuver is executing, evaluates whether it has terminated.
         * If a maneuver maneuver has terminated successfully, the next maneuver is started.
         * If a maneuver has terminated unsuccessfully, all maneuvers are canceled by clearing the maneuver queue.
         * When a maneuver stops executing, one of the hover maneuver server callbacks are registered through
         * the onFinishedManeuver callback. Whenever no maneuver is executing, a counter counts down.
         * When the counter reaches 0 without a maneuver scheduled for execution,
         * the timer for running the maneuver execution loop is stopped.
         * 
         * @return void
         */
        void progressScheduler();

        /**
         * @brief Fetches the next reference and publishes it. Will fetch the reference using
         * the registered callback, either associated with a maneuver server during active execution
         * or one of the hover server callbacks. When the maneuver execution timer is stopped,
         * no more references will be published until a new maneuver is scheduled and
         * the timer is restarted.
         * 
         * @return reference msg
         */
        std::optional<iii_drone_interfaces::msg::Reference> fetchNextReferenceAndPublish(
            const ReferenceCallbackBinding & binding
        );

        /**
         * @brief Cancels all pending maneuvers.
         * 
         * @return void
         */
        void cancelAllPendingManeuvers();

        /**
         * @brief The registered maneuvers. Map of maneuver type to maneuver server base class.
         */
        std::map<iii_drone::control::maneuver::maneuver_type_t, iii_drone::control::maneuver::ManeuverServer::SharedPtr> registered_maneuvers_;

        /**
         * @brief Current maneuver publisher.
         */
        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::Maneuver>::SharedPtr current_maneuver_publisher_;

        /**
         * @brief Maneuver queue publisher.
         */
        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::ManeuverQueue>::SharedPtr maneuver_queue_publisher_;
        // Status observers (GC, rosbag) need changes and a heartbeat, not the
        // same two messages ten times a second.
        std::optional<iii_drone_interfaces::msg::Maneuver> published_maneuver_;
        std::optional<iii_drone_interfaces::msg::ManeuverQueue> published_maneuver_queue_;
        std::chrono::steady_clock::time_point maneuver_status_published_at_{};

        /**
         * @brief Maneuver publish timer.
         */
        rclcpp::TimerBase::SharedPtr maneuver_publish_timer_;

        iii_drone::utils::Atomic<uint64_t> current_reference_execution_id_ = 0;


    };

} // namespace maneuver
} // namespace control
} // namespace iii_drone
