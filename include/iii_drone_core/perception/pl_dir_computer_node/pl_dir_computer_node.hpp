#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <string>
#include <iostream>
#include <chrono>
#include <mutex>

#include <iii_drone_core/utils/sustained_condition.hpp>
#include <fstream>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>

#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <std_msgs/msg/float32.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/msg/powerline.hpp>
#include <iii_drone_interfaces/msg/powerline_overview_status.hpp>
#include <iii_drone_interfaces/msg/pylon_overview_status.hpp>
#include <iii_drone_interfaces/msg/string_stamped.hpp>

#include <iii_drone_interfaces/srv/system_command.hpp>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configurator.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/math.hpp>
#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/atomic.hpp>

#include <iii_drone_core/perception/powerline_direction.hpp>
#include <iii_drone_core/perception/corridor_axis.hpp>
#include <iii_drone_core/perception/camera_direction_evidence.hpp>

#include <optional>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace perception {
namespace pl_dir_computer_node {

    /**
     * @brief Node for kalman filtering the powerline direction based on hough transform output.
    */
    class PowerlineDirectionComputerNode : public rclcpp_lifecycle::LifecycleNode {
    public:
    explicit
        /**
         * @brief Construct a new Powerline Direction Computer Node object
         * 
         * @param node_name Name of the node
         * @param node_namespace Namespace of the node
         * @param options Node options
         */
        PowerlineDirectionComputerNode(
            const std::string & node_name="pl_dir_computer", 
            const std::string & node_namespace="/perception/pl_dir_computer",
            const rclcpp::NodeOptions & options = rclcpp::NodeOptions()
        );

        /**
         * @brief Destructor
         */
        ~PowerlineDirectionComputerNode();

        // Lifecycle callbacks

        /**
         * @brief Callback function for the configure transition
         * 
         * @param state The lifecycle state
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback function for the cleanup transition
         * 
         * @param state The lifecycle state
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_cleanup(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback function for the activate transition
         * 
         * @param state The lifecycle state
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback function for the deactivate transition
         * 
         * @param state The lifecycle state
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback function for the shutdown transition
         * 
         * @param state The lifecycle state
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_shutdown(
            const rclcpp_lifecycle::State & state
        );

        /**
         * @brief Callback function for error handling
         * 
         * @param state The lifecycle state
         * @return CallbackReturn The return value
         */
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_error(
            const rclcpp_lifecycle::State & state
        );

    private:
        // A missing world->drone transform that lasts (logged once, and its return).
        iii_drone::utils::SustainedCondition tf_missing_{std::chrono::seconds(2)};

        /**
         * @brief Configurator object
         */
        iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>::SharedPtr configurator_;

        /**
         * @brief Command service
         */
        rclcpp::Service<iii_drone_interfaces::srv::SystemCommand>::SharedPtr command_srv_;

        /**
         * @brief Command service callback
         * 
         * @param request The request
         * @param response The response
         */
        void commandCallback(
            const std::shared_ptr<iii_drone_interfaces::srv::SystemCommand::Request> request,
            std::shared_ptr<iii_drone_interfaces::srv::SystemCommand::Response> response
        );

        /**
         * @brief Running flag.
         * 
         * @details If the node is running, this flag is set to true.
         */
        utils::Atomic<bool> running_;

        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::StringStamped>::SharedPtr status_pub_;

        rclcpp::TimerBase::SharedPtr status_timer_;

        /**
         * @brief Powerline direction object
         */
        PowerlineDirection::SharedPtr pl_direction_;

        /**
         * @brief Subscription object to powerline yaw angle
         */
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr pl_angle_sub_;

        /**
         * @brief Subscription object to powerline topic
         */
        rclcpp::Subscription<iii_drone_interfaces::msg::Powerline>::SharedPtr pl_sub_;

        /**
         * @brief The stored overviews, the source of the corridor axis the
         * camera and fused directions are validated against.
         */
        rclcpp::Subscription<iii_drone_interfaces::msg::PowerlineOverviewStatus>::SharedPtr powerline_overview_sub_;
        rclcpp::Subscription<iii_drone_interfaces::msg::PylonOverviewStatus>::SharedPtr pylon_overview_sub_;
        std::mutex overview_mutex_;
        std::optional<iii_drone_interfaces::msg::PowerlineOverviewStatus> powerline_overview_;
        std::optional<iii_drone_interfaces::msg::PylonOverviewStatus> pylon_overview_;

        /**
         * @brief Recomputes the corridor axis from the latest overviews and
         * hands it to the direction estimate.
         */
        void updateCorridorAxis();

        /**
         * @brief Handles one camera line angle: validates and fuses it.
         */
        void onCameraLineAngle(float pl_yaw);

        /**
         * @brief Camera measurements rejected off the corridor since the last
         * report.
         */
        unsigned int rejected_since_report_ = 0;
        unsigned int accepted_since_report_ = 0;

        /**
         * @brief Whether the camera gives a usable direction now, published
         * on camera_direction_status ("available" or "unavailable: <why>").
         */
        CameraDirectionEvidence camera_evidence_;
        std::mutex camera_evidence_mutex_;
        std::optional<bool> camera_direction_available_;
        rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::StringStamped>::SharedPtr camera_direction_status_pub_;
        void publishCameraDirectionStatus();

        /**
         * @brief Estimated powerline direction pose publisher
         */
        rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr pl_direction_pose_pub_;

        /**
         * @brief Estimated powerline direction quaternion publisher.
         */
        rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::QuaternionStamped>::SharedPtr pl_direction_quat_pub_;

        // Declared before the listener so it is destroyed after it: the
        // listener's spin thread writes into the buffer until it is joined.
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> transform_listener_{nullptr};
        rclcpp::TimerBase::SharedPtr drone_tf_timer_{nullptr};

        // The 40 Hz attitude timer and the TF listener (all of /tf at
        // 100 Hz) only run between START and STOP; stopped, the node did
        // nothing with them.
        void setRunning(bool running);

        /**
         * @brief Callback function for the odometry timer
         * 
         * @return void
         */
        void odometryCallback();

        /**
         * @brief Publishes the estimated powerline direction
         * 
         * @return void
         */
        void publishPowerlineDirection();

    };

} // namespace pl_dir_computer_node
} // namespace perception
} // namespace iii_drone

/*****************************************************************************/
// Main
/*****************************************************************************/

int main(int argc, char *argv[]);
