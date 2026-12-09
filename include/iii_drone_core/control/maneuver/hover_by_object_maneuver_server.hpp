#pragma once

#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <utility>
#include <string>

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_configuration/configuration.hpp>

#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/atomic.hpp>

#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>

#include <iii_drone_core/control/maneuver/maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/maneuver.hpp>
#include <iii_drone_core/control/maneuver/maneuver_types.hpp>
#include <iii_drone_core/control/maneuver/object_tracking_session.hpp>
#include <iii_drone_core/control/maneuver/object_yaw_guard.hpp>
#include <iii_drone_core/control/maneuver/terminal_tracking_hold.hpp>

#include <iii_drone_core/adapters/target_adapter.hpp>
#include <iii_drone_core/adapters/combined_drone_awareness_adapter.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/action/hover_by_object.hpp>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    /**
     * @brief HoverByObject maneuver server class. When the hover by object action is called,
     * and the target is valid (object is visible and the drone is within the maximum euclidean distance to the object),
     * the drone will start hovering by the object. Hovering will continue for the given duration.
     * Exposes external methods for getting the reference
     * and updating the hover reference parameters. Other maneuver servers will
     * use this server to generate references before a new maneuver is scheduled.
     * Will fail if the target is not visible or the drone has drifted too far away from the target relative pose.
     */
    class HoverByObjectManeuverServer : public ManeuverServer {
        using HoverByObject = iii_drone_interfaces::action::HoverByObject;
    public:
        /**
         * @brief Constructor.
         * 
         * @param node Node pointer
         * @param combined_drone_awareness_handler Combined drone awareness handler pointer
         * @param action_name Action name
         * @param wait_for_execute_poll_ms Wait for execute poll milliseconds
         * @param evaluate_done_poll_ms Evaluate done poll milliseconds
         * @param use_nans Whether to use NaNs for velocity and acceleration, otherwise uses zeros
         * @param configuration Read at use: hover_by_object_max_euc_dist (the
         * maximum euclidean distance to the object before the fail callback is
         * called) and minimum_target_altitude (the tracked hover's floor above
         * the ground estimate).
         */
        HoverByObjectManeuverServer(
            rclcpp_lifecycle::LifecycleNode * node,
            CombinedDroneAwarenessHandler::SharedPtr combined_drone_awareness_handler,
            const std::string & action_name,
            unsigned int wait_for_execute_poll_ms,
            unsigned int evaluate_done_poll_ms,
            bool use_nans,
            iii_drone::configuration::Configuration::SharedPtr configuration
        );

        /**
         * @brief Whether the maneuver can be executed, will return false if the target is not visible or the drone has drifted too far away from the target relative pose.
         * 
         * @param maneuver The maneuver.
         * @param drone_awareness The drone awareness.
         * 
         * @return bool Whether the maneuver can be executed.
         */
        bool CanExecuteManeuver(
            const Maneuver & maneuver,
            const iii_drone::adapters::CombinedDroneAwarenessAdapter & drone_awareness
        ) const override;

        /**
         * @brief The expected awareness after execution. The drone will be armed and offboard.
         * 
         * @param maneuver The maneuver.
         * 
         * @return iii_drone::adapters::CombinedDroneAwarenessAdapter The expected awareness after execution.
         */
        iii_drone::adapters::CombinedDroneAwarenessAdapter ExpectedAwarenessAfterExecution(const Maneuver & maneuver) override;

        /**
         * @brief Register a callback for when the target is not visible or the drone has drifted too far away from the target relative pose.
         * 
         * @param on_fail_callback The on fail callback.
         */
        void RegisterOnFailCallback(std::function<void()> on_fail_callback);

        /**
         * @brief Updates the hover reference.
         * 
         * @param target_adapter The hover object target adapter.
         * 
         * @return bool Whether the update was successful.
         */
        bool Update(const iii_drone::adapters::TargetAdapter &target_adapter);

        /** Continue a successful object approach under its exact source owner. */
        bool UpdateTracked(
            const iii_drone::adapters::TargetAdapter & target_adapter,
            std::shared_ptr<ObjectTrackingSession> session,
            std::string source_request_identity,
            uint64_t source_execution_id);

        bool CanAdoptTrackedSession(const Maneuver & successor,
            const ReferenceCallbackBinding & predecessor) const;
        bool HasMatchingTrackedSession(const Maneuver & successor) const;
        // Preliminary identity check while an entered callback may hold the
        // session mutex in its planner. Full ownership/health is checked after
        // the callback lease drains.
        bool HasTrackedSourceIdentity(const ReferenceCallbackBinding & source) const;
        bool RetainsTrackedSource(const ReferenceCallbackBinding & source) const;
        bool TrackedSourceFailed(const ReferenceCallbackBinding & source) const;
        std::optional<Reference> TrackedFailureRest(
            const ReferenceCallbackBinding & source) const;
        bool TrackedSourceUnrecoverable(const ReferenceCallbackBinding & source) const;
        bool HasTrackedSession() const;
        bool RequestTrackedTransitionStop(const ReferenceCallbackBinding & source);
        bool TrackedTransitionStopping(const ReferenceCallbackBinding & source) const;
        std::optional<Reference> TrackedTransitionRest(
            const ReferenceCallbackBinding & source) const;
        void RetireTrackedSource(const ReferenceCallbackBinding & source);
        /**
         * Drop the tracked session whatever its owner: a successor that does
         * not hand off from it (CableTakeoff after an object hover whose
         * landing was aborted) replaced its source.
         */
        void RetireTrackedSession();
        void RegisterFirstReferenceAppliedCallback(
            std::function<bool(const std::string &)> callback);
        void RegisterAppliedRestReferenceCallback(
            std::function<bool(const std::string &, const Reference &)> callback);

        /**
         * @brief The configuration view with the object yaw limits
         * (ObjectYawGuard::LimitsFrom), read at each engagement.
         */
        void SetYawGuardConfiguration(iii_drone::configuration::Configuration::SharedPtr configuration);

        /**
         * @brief Continue the heading an object approach froze, and its
         * correction, instead of freezing a new one.
         */
        void SeedObjectYaw(double frozen_yaw, double correction_rad);

        /**
         * @brief Gets the hover reference. The current state is not used.
         * Will call the on fail callback if the target is not visible or the drone has drifted too far away from the target relative pose.
         * 
         * @param state The current state, is not used.
         * 
         * @return The hover reference.
         */
        iii_drone::control::Reference GetReference(const iii_drone::control::State &state);

    private:
        /**
         * @brief Returns the maneuver type (MANEUVER_TYPE_HOVER_BY_OBJECT).
         * 
         * @return maneuver_type_t The maneuver type.
         */
        maneuver_type_t maneuver_type() const override;

        /**
         * @brief Starts the execution of the maneuver. Derives the TargetAdapter from the maneuver object parameters
         * and sets the has_target flag to true.
         * 
         * @param maneuver The maneuver.
         * 
         * @return void
         */
        void startExecution(Maneuver & maneuver) override;

        /**
         * @brief Returns true as the maneuver can be canceled.
         * 
         * @return bool True.
         */
        bool canCancel() override;
        std::optional<ControlledCancellationConfig> controlledCancellationConfig() const override;
        bool controlledCancellationComplete(const ControlledCancellationConfig & config) override;
        bool controlledCancellationFailure() const override;
        bool validateControlledCancellationStop(
            const Reference & initial, const KinematicStopTrajectory & candidate,
            std::string & reason) override;

        /**
         * @brief Computes the hover by object reference for the maneuver server.
         * 
         * @param state The current state.
         * 
         * @return iii_drone::control::Reference The hover reference.
         */
        iii_drone::control::Reference computeReference(const iii_drone::control::State & state) override;
        iii_drone::control::Reference initializationReference(const iii_drone::control::State & state) const override;

        /**
         * @brief Returns true if the maneuver has succeeded. Has succeeded if the target is visible and the drone is within the maximum euclidean distance to the object.
         * 
         * @param maneuver The maneuver.
         * 
         * @return bool True if the maneuver has succeeded.
         */
        bool hasSucceeded(Maneuver & maneuver) override;

        /**
         * @brief Returns true if the maneuver has failed. Has failed if the target is not visible or the drone has drifted too far away from the target relative pose.
         * 
         * @param maneuver The maneuver.
         * 
         * @return bool True if the maneuver has failed.
         */
        bool hasFailed(Maneuver & maneuver) override;

        /**
         * @brief Publishes the result and finalizes the maneuver according to the maneuver result type.
         * 
         * @param maneuver The maneuver.
         * @param maneuver_result_type The maneuver result type.
         * 
         * @return void
         */
        void publishResultAndFinalize(
            Maneuver & maneuver,
            maneuver_result_type_t maneuver_result_type
        ) override;

        /**
         * @brief Registers the hover by object reference callback on success.
         * 
         * @param maneuver The maneuver.
         * 
         * @return void
         */
        void registerReferenceCallbackOnSuccess(const Maneuver & maneuver) override;

        /**
         * @brief The hover reference target adapter.
         */
        iii_drone::utils::Atomic<iii_drone::adapters::TargetAdapter> target_adapter_;

        /**
         * @brief Has target flag.
         */
        iii_drone::utils::Atomic<bool> has_target_;

        /**
         * @brief The callback for when the target is not visible or the drone has drifted too far away from the target relative pose.
         */
        std::function<void()> on_fail_callback_;

        /**
         * @brief Has on fail callback flag.
         */
        iii_drone::utils::Atomic<bool> has_on_fail_callback_;

        /**
         * @brief Whether to use NaNs for velocity and acceleration, otherwise uses zeros.
         */
        bool use_nans_;

        /**
         * @brief hover_by_object_max_euc_dist and minimum_target_altitude, read at use.
         */
        iii_drone::configuration::Configuration::SharedPtr configuration_;

        double maxEucDist() const;

       /**
         * @brief Validates that the target transform and the drone state are within the maximum euclidean distance.
         * 
         * @param target_transform The target transform.
         * @param state The drone state.
         * 
         * @return bool Whether the target transform and the drone state are within the maximum euclidean distance.
         */
        bool validateTargetTransform(
            const iii_drone::types::transform_matrix_t &target_transform, 
            const iii_drone::control::State &state
        ) const;

        /**
         * @brief Validates the drone awareness.
         * 
         * @param drone_awareness The drone awareness.
         * @param target_adapter The target adapter, defaults to check internally stored target_adapter_.
         * 
         * @return bool Whether the awareness is valid.
         */
        bool validateAwareness(
            iii_drone::adapters::CombinedDroneAwarenessAdapter drone_awareness,
            const iii_drone::adapters::TargetAdapter &target_adapter = iii_drone::adapters::TargetAdapter()
        ) const;

        /**
         * @brief The hover duration.
         */
        iii_drone::utils::Atomic<float> hover_duration_s_;

        /**
         * @brief Whether to sustain the action.
         */
        iii_drone::utils::Atomic<bool> sustain_action_;

        /**
         * @brief The start time of the hover maneuver.
         */
        iii_drone::utils::Atomic<rclcpp::Time> hover_start_time_;

        mutable std::mutex object_tracking_mutex_;

        /**
         * @brief Freezes the heading when the hover starts and bounds the
         * corrections the perceived cable axis may make.
         */
        ObjectYawGuard yaw_guard_;
        std::optional<std::pair<double, double>> yaw_seed_;
        iii_drone::configuration::Configuration::SharedPtr yaw_guard_configuration_;
        mutable std::mutex yaw_guard_mutex_;

        /**
         * @brief Forgets the frozen heading and any seed.
         */
        void resetYawGuard();

        /**
         * @brief The bounded yaw command for a perceived cable-axis yaw.
         */
        double boundedYaw(const iii_drone::control::State & state, double perceived_yaw);
        std::shared_ptr<ObjectTrackingSession> object_tracking_session_;
        std::shared_ptr<TerminalTrackingHold> object_failure_hold_;
        std::string object_owner_request_identity_;
        uint64_t object_owner_execution_id_ = 0;
        std::function<bool(const std::string &)> first_reference_applied_;
        std::function<bool(const std::string &, const Reference &)> applied_rest_reference_;

    };

} // namespace maneuver
} // namespace control
} // namespace iii_drone
