#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <mutex>
#include <thread>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/msg/state.hpp>
#include <iii_drone_interfaces/msg/reference.hpp>
#include <iii_drone_interfaces/msg/reference_trajectory.hpp>
#include <iii_drone_interfaces/msg/trajectory_compute_time.hpp>
              
#include <iii_drone_interfaces/srv/compute_reference_trajectory.hpp>
#include <iii_drone_interfaces/srv/get_powerline_overview.hpp>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configurator.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/control/trajectory_mode.hpp>
#include <iii_drone_core/control/trajectory_interpolator.hpp>
#include <iii_drone_core/control/cable_aware_trajectory_planner.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>
#include <iii_drone_core/adapters/state_adapter.hpp>
#include <iii_drone_core/adapters/reference_adapter.hpp>
#include <iii_drone_core/adapters/reference_trajectory_adapter.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace trajectory_generator_node {

    class TrajectoryGeneratorNode : public rclcpp_lifecycle::LifecycleNode {

    public:

        /**
         * @brief Constructor.
         * 
         * @param node_name The name of the node.
         * @param node_namespace The namespace of the node.
         * @param options The options for the node.
         */
        TrajectoryGeneratorNode(
            const std::string node_name="trajectory_generator",
            const std::string node_namespace="/control/trajectory_generator",
            const rclcpp::NodeOptions & options = rclcpp::NodeOptions()
        );

        /**
         * @brief Destructor.
         */
        ~TrajectoryGeneratorNode();

        /**
         * @brief Callback for configure transition.
         * 
         * @param state The lifecycle state
         * 
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback for cleanup transition.
         * 
         * @param state The lifecycle state
         * 
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_cleanup(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback for activate transition.
         * 
         * @param state The lifecycle state
         * 
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback for deactivate transition.
         * 
         * @param state The lifecycle state
         * 
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback for shutdown transition.
         * 
         * @param state The lifecycle state
         * 
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_shutdown(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback for error transition.
         * 
         * @param state The lifecycle state
         * 
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_error(
            const rclcpp_lifecycle::State & state
        );

    private:
		/**
		 * @brief The configurator
		 */
		iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>::SharedPtr configurator_;

        TrajectoryInterpolator::SharedPtr trajectory_interpolator_;

        CableAwareTrajectoryPlanner::SharedPtr cable_aware_trajectory_planner_;

		/**
		 * @brief The compute reference trajectory service
         */
		rclcpp::Service<iii_drone_interfaces::srv::ComputeReferenceTrajectory>::SharedPtr compute_reference_trajectory_service_;

        /**
         * @brief Trajectory path publisher.
         */
        rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr trajectory_path_publisher_;

        /**
         * @brief Target pose publisher.
         */
        rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_publisher_;

		/**
		 * @brief The compute reference trajectory service callback
		 * 
		 * @param request The request
		 * @param response The response
		 * 
		 * @return void
		 */
		void computeReferenceTrajectoryCallback(
			const std::shared_ptr<iii_drone_interfaces::srv::ComputeReferenceTrajectory::Request> request,
			std::shared_ptr<iii_drone_interfaces::srv::ComputeReferenceTrajectory::Response> response
		);

        void publishTrajectoryPath(const iii_drone::adapters::ReferenceTrajectoryAdapter & reference_trajectory_adapter);
        void publishTargetPose(const iii_drone::adapters::ReferenceAdapter & reference_adapter);
        iii_drone::adapters::PowerlineAdapter getStoredPowerlineOverview(
            const rclcpp::Client<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedPtr & client);

        // Guards the planners and the overview client against a deactivation
        // that runs while a request (reentrant group) reads them: requests
        // copy them under it, on_deactivate takes them out under it.
        std::mutex active_members_mutex_;

        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::TrajectoryComputeTime>::SharedPtr trajectory_compute_time_publisher_;

        rclcpp::CallbackGroup::SharedPtr powerline_overview_client_cb_group_;
        rclcpp::Client<iii_drone_interfaces::srv::GetPowerlineOverview>::SharedPtr get_powerline_overview_client_;

        // The service runs in a reentrant group: a cable-aware plan (up to
        // its planning time limit) never holds up an interpolation request
        // of another maneuver. Each planner serves one request at a time.
        rclcpp::CallbackGroup::SharedPtr compute_reference_trajectory_cb_group_;
        std::mutex cable_aware_planner_mutex_;
        std::mutex trajectory_interpolator_mutex_;

    };

} // namespace trajectory_generator_node
} // namespace control
} // namespace iii_drone

/*****************************************************************************/
// Main
/*****************************************************************************/

int main(int argc, char * argv[]);
