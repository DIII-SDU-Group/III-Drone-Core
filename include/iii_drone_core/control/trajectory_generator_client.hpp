#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <memory>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/msg/state.hpp>
#include <iii_drone_interfaces/msg/reference.hpp>
#include <iii_drone_interfaces/msg/reference_trajectory.hpp>
              
#include <iii_drone_interfaces/srv/compute_reference_trajectory.hpp>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/atomic.hpp>
#include <iii_drone_core/utils/history.hpp>

#include <iii_drone_core/adapters/state_adapter.hpp>
#include <iii_drone_core/adapters/reference_adapter.hpp>
#include <iii_drone_core/adapters/reference_trajectory_adapter.hpp>

#include <iii_drone_core/control/trajectory_mode.hpp>
#include <iii_drone_core/control/state.hpp>
#include <iii_drone_core/control/reference.hpp>
#include <iii_drone_core/control/reference_trajectory.hpp>
#include <iii_drone_core/utils/callback_lifetime.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {

    /**
     * @brief Trajectory generator client class. 
     * Exposes API to generate reference trajectories by invoking the trajectory generator service.
    */
    class TrajectoryGeneratorClient {
    public:
        /**
         * @brief Constructor.
         * 
         * @param node Node pointer
         * @param parameters Trajectory generator client configuration view
         * @param callback_group Callback group
         */
        TrajectoryGeneratorClient(
            rclcpp_lifecycle::LifecycleNode * node,
            iii_drone::configuration::Configuration::SharedPtr parameters,
            rclcpp::CallbackGroup::SharedPtr callback_group
        );

        /**
         * @brief Destructor.
         */
        ~TrajectoryGeneratorClient();

        /**
         * @brief Resets the client with the current state.
         * 
         * @param state Current state
         */
        void Reset(const iii_drone::control::State & state = iii_drone::control::State());

        /**
         * @brief Cancels the trajectory generation if it is active.
         */
        void Cancel();

        /**
         * @brief Computes a reference according to the settings.
         * 
         * @param state Current state
         * @param reference Reference
         * @param set_reference Updates the generator's target reference if true
         * @param reset Starts a new trajectory if true
         * @param trajectory_mode The trajectory mode
         * 
         * @return reference
         * 
         * @throws std::runtime_error if the trajectory generator is busy
         */
        iii_drone::control::Reference ComputeReference(
            const iii_drone::control::State & state,
            const iii_drone::control::Reference & reference,
            bool set_reference,
            bool reset,
            trajectory_mode_t trajectory_mode
        );

        /**
         * @brief Computes an interpolation reference from a full start reference.
         *
         * This is used for blended FTP transitions where acceleration continuity
         * matters. It is only valid for interpolation-based trajectories.
         */
        iii_drone::control::Reference ComputeReference(
            const iii_drone::control::Reference & start_reference,
            const iii_drone::control::Reference & reference,
            bool set_reference,
            bool reset,
            trajectory_mode_t trajectory_mode
        );

        /**
         * @brief Starts generating a trajectory.
         * 
         * @param state Current state
         * @param reference Reference
         * @param set_reference Updates the generator's target reference if true
         * @param reset Starts a new trajectory if true
         * @param trajectory_mode The trajectory mode
         * 
         * @throws std::runtime_error if the trajectory generator is busy
         */
        void ComputeReferenceTrajectoryAsync(
            const iii_drone::control::State & state,
            const iii_drone::control::Reference & reference,
            bool set_reference,
            bool reset,
            trajectory_mode_t trajectory_mode,
            std::optional<double> altitude_floor_m = std::nullopt
        );

        void ComputeReferenceTrajectoryAsync(
            const iii_drone::control::Reference & start_reference,
            const iii_drone::control::Reference & reference,
            bool set_reference,
            bool reset,
            trajectory_mode_t trajectory_mode
        );

        /**
         * @brief Generates a trajectory and blocks until it is done.
         * 
         * @param state Current state
         * @param reference Reference
         * @param set_reference Updates the generator's target reference if true
         * @param reset Starts a new trajectory if true
         * @param trajectory_mode The trajectory mode
         * @param poll_period_ms Poll period in milliseconds
         * 
         * @return true if a fresh trajectory was received before timeout.
         *
         * @throws std::runtime_error if the trajectory generator is busy or the
         * service reports a computation failure
         */
        bool ComputeReferenceTrajectoryBlocking(
            const iii_drone::control::State & state,
            const iii_drone::control::Reference & reference,
            bool set_reference,
            bool reset,
            trajectory_mode_t trajectory_mode,
            unsigned int poll_period_ms
        );

        bool ComputeReferenceTrajectoryBlocking(
            const iii_drone::control::Reference & start_reference,
            const iii_drone::control::Reference & reference,
            bool set_reference,
            bool reset,
            trajectory_mode_t trajectory_mode,
            unsigned int poll_period_ms
        );

        /**
         * @brief Returns the reference trajectory.
         * 
         * @return reference trajectory
         * 
         * @throws std::runtime_error if no reference trajectory has been generated
         */
        iii_drone::control::ReferenceTrajectory GetReferenceTrajectory() const;

        /**
         * @brief Returns true if the trajectory generator is busy.
         * 
         * @return true if the trajectory generator is busy
         */
        bool busy() const;

        /**
         * @brief Returns true if the trajectory generator is done.
         * 
         * @return true if the trajectory generator is done
         */
        bool done() const;

        /**
         * @brief Returns whether the last completed trajectory request succeeded.
         */
        bool lastRequestSucceeded() const;

        /**
         * @brief Returns the error message from the last completed trajectory request.
         */
        std::string lastErrorMessage() const;

        /**
         * @brief The stable code of the last failed request (ManeuverReasonCode
         * PLANNING_TIME_LIMIT, PLANNER_NO_PATH, PLANNER_FAILED; empty on success).
         */
        std::string lastErrorCode() const;

        /**
         * @brief The plan summary of the last completed request that planned
         * (cable-aware planning), empty after a reset until one completes.
         */
        std::string lastPlanSummary() const;

        /**
         * @brief Shared pointer type.
         */
        typedef std::shared_ptr<TrajectoryGeneratorClient> SharedPtr;

    private:
        /**
         * @brief Node pointer
         */
        rclcpp_lifecycle::LifecycleNode * node_;

        /**
         * @brief Trajectory generator client parameters
         */
        iii_drone::configuration::Configuration::SharedPtr configuration_;

        /**
         * @brief Service client
         */
        rclcpp::Client<iii_drone_interfaces::srv::ComputeReferenceTrajectory>::SharedPtr client_;

        // Ends pending response callbacks (they capture `this`) on destruction.
        iii_drone::utils::CallbackLifetime callback_lifetime_;

        /**
         * @brief Client callback group
         */
        rclcpp::CallbackGroup::SharedPtr callback_group_;

        /**
         * @brief Reference trajectory adapter history
         */
        iii_drone::utils::History<iii_drone::adapters::ReferenceTrajectoryAdapter>::SharedPtr reference_trajectory_adapter_history_;

        /**
         * @brief Serializes trajectory-generation reset, response publication,
         * and history-pointer access across the maneuver and client callback
         * groups.
         */
        mutable std::mutex trajectory_state_mutex_;

        /**
         * @brief Monotonically increasing request generation. Responses from a
         * reset or superseded request are ignored rather than being written into
         * the successor maneuver's trajectory history.
         */
        std::uint64_t trajectory_request_generation_ = 0;

        /**
         * @brief Busy flag
         */
        iii_drone::utils::Atomic<bool> busy_;

        /**
         * @brief Done flag
         */
        iii_drone::utils::Atomic<bool> done_;

        iii_drone::utils::Atomic<bool> last_request_success_{true};
        iii_drone::utils::Atomic<std::string> last_error_message_;
        iii_drone::utils::Atomic<std::string> last_error_code_;
        iii_drone::utils::Atomic<std::string> last_plan_summary_;

        /**
         * @brief Service future
         */
        rclcpp::Client<iii_drone_interfaces::srv::ComputeReferenceTrajectory>::SharedFuture future_;

        /**
         * @brief Service result callback.
         * 
         * @param future Future
         */
        void serviceResultCallback(
            const rclcpp::Client<iii_drone_interfaces::srv::ComputeReferenceTrajectory>::SharedFuture future,
            std::uint64_t request_generation
        );

    };

} // namespace control
} // namespace iii_drone
