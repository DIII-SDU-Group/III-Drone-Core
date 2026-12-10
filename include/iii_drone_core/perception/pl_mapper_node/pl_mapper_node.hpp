#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <string>
#include <iostream>
#include <chrono>
#include <thread>
#include <vector>
#include <mutex>
#include <shared_mutex>
#include <memory>
#include <atomic>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/callback_group.hpp>

#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/msg/powerline.hpp>
#include <iii_drone_interfaces/msg/pl_mapper_command.hpp>
#include <iii_drone_interfaces/msg/string_stamped.hpp>

#include <iii_drone_interfaces/srv/pl_mapper_command.hpp>
#include <iii_drone_interfaces/srv/system_command.hpp>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configurator.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/math.hpp>
#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/atomic.hpp>
#include <iii_drone_core/utils/sustained_condition.hpp>

#include <iii_drone_core/perception/powerline.hpp>
#include <iii_drone_core/perception/body_exclusion_filter.hpp>
#include <iii_drone_core/perception/powerline_estimate.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>
#include <iii_drone_core/adapters/single_line_adapter.hpp>
#include <iii_drone_core/adapters/projection_plane_adapter.hpp>
#include <iii_drone_core/adapters/point_cloud_adapter.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace perception {
namespace pl_mapper_node {

/**
 * @brief Class for computing position of powerlines from mmWave data fused with powerline direction and odometry,
 * using Kalman filtering.
*/
class PowerlineMapperNode : public rclcpp_lifecycle::LifecycleNode {
public:
explicit
    /**
     * @brief Constructor
     * 
     * @param node_name Name of the node, default is "pl_mapper"
     * @param node_namespace Namespace of the node, default is "/perception/pl_mapper"
     * @param options Node options, default is rclcpp::NodeOptions()
    */
    PowerlineMapperNode(
        const std::string & node_name="pl_mapper", 
        const std::string & node_namespace="/perception/pl_mapper",
        const rclcpp::NodeOptions & options = rclcpp::NodeOptions()
    );

    /**
     * @brief Destructor
     */
    ~PowerlineMapperNode();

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
     * @brief Callback function for the error transition
     * 
     * @param state The lifecycle state
     * @return CallbackReturn The return value
     */
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_error(
        const rclcpp_lifecycle::State & state
    );

private:
    /**
     * @brief Configurator for the node
    */
    iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>::SharedPtr configurator_;

    /**
     * @brief Subscriber for powerline direction
    */
    rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr pl_direction_sub_;

    /**
     * @brief Subscriber for mmwave point cloud data
    */
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr mmwave_sub_;

    /**
     * @brief Publisher for powerline message
    */
    rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::Powerline>::SharedPtr powerline_pub_;

    /**
     * @brief Publisher for estimated powerline points
    */
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_est_pub_;

    /**
     * @brief Publisher for transformed mmwave points
    */
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr transformed_points_pub_;

    /**
     * @brief Publisher for mmwave points projected onto plane
    */
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr projected_points_pub_;

    /**
     * @brief PL-mapper state type.
     */
    enum pl_mapper_state_t {
        pl_mapper_state_idle,
        pl_mapper_state_running,
        pl_mapper_state_paused,
        pl_mapper_state_frozen
    };

    /**
     * @brief Current state of the PL-mapper.
     */
    iii_drone::utils::Atomic<pl_mapper_state_t> pl_mapper_state_;

    rclcpp_lifecycle::LifecyclePublisher<iii_drone_interfaces::msg::StringStamped>::SharedPtr state_pub_;

    rclcpp::TimerBase::SharedPtr state_pub_timer_;

    /**
     * @brief PL-mapper command service.
     */
    rclcpp::Service<iii_drone_interfaces::srv::PLMapperCommand>::SharedPtr pl_mapper_command_srv_;

    /**
     * @brief Hough Transformer system command client.
     */
    rclcpp::Client<iii_drone_interfaces::srv::SystemCommand>::SharedPtr hough_transformer_command_client_;

    /**
     * @brief PL Dir Computer system command client.
     */
    rclcpp::Client<iii_drone_interfaces::srv::SystemCommand>::SharedPtr pl_dir_computer_command_client_;

    /**
     * @brief System command clients callback group
     */
    rclcpp::CallbackGroup::SharedPtr system_command_clients_callback_group_;

    /**
     * @brief PL-mapper command service callback.
     * 
     * @param request Request message
     * @param response Response message
     * 
     * @return void
     */
    void plMapperCommandCallback(
        const std::shared_ptr<iii_drone_interfaces::srv::PLMapperCommand::Request> request,
        std::shared_ptr<iii_drone_interfaces::srv::PLMapperCommand::Response> response
    );

    // Declared before the listener so it is destroyed after it: the
    // listener's spin thread writes into the buffer until it is joined.
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> transform_listener_{nullptr};

    /**
     * @brief Timer for predicting the powerline position estimates
    */
    rclcpp::TimerBase::SharedPtr pl_predict_timer_{nullptr};

    /**
     * @brief The powerline object holding the tracked powerlines
    */
    Powerline::SharedPtr powerline_;

    /**
     * @brief The static radar mount: maps points from the mmWave frame into
     * the drone frame (looked up once at activation, applied with tf2's own
     * transform math so it equals a per-point TF transform).
    */
    tf2::Transform drone_from_mmwave_;

    /**
     * @brief Direction of detected powerline
    */
    iii_drone::types::quaternion_t pl_direction_;

    /**
     * @brief True only after a measured powerline direction has arrived.
     *
     * Radar points received before this gate opens are deliberately ignored;
     * projecting them with a default quaternion permanently corrupts the
     * overview geometry.
     */
    bool pl_direction_ready_{false};

    /**
     * @brief The state timer's check for a stopped radar stream (logging only).
     */
    void checkMmWaveStall();

    /**
     * @brief Callback for running predict step of Kalman filter when in running state,
     * or updating from inter line positions when in paused with fixed line state.
     * 
     * @return void
    */
    void predictCallback();

    /**
     * @brief Callback for mmwave data topic
     * 
     * @param msg Message containing the mmwave point cloud data
     * 
     * @return void
    */
    void mmWaveCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    /**
     * @brief Callback for powerline direction topic
     * 
     * @param msg Message containing the powerline direction
     * 
     * @return void
    */
    void plDirectionCallback(const geometry_msgs::msg::QuaternionStamped::SharedPtr msg);

    /**
     * @brief Publishes the powerline message
     * 
     * @param powerline Powerline object
     * 
     * @return void
    */
    // The Powerline message's estimate for the lines a state publishes
    // (PowerlineEstimate).
    uint8_t EstimateForState(pl_mapper_state_t state) const;
    static MapperState ToMapperState(pl_mapper_state_t state);

    void publishPowerline(const Powerline & powerline, uint8_t estimate) const;

    // Radar returns from the aircraft itself, dropped before the mapper:
    // /perception/pl_mapper/body_exclusion_boxes, parsed when it changes.
    BodyExclusionFilter body_filter_;
    std::vector<double> body_filter_source_;
    const BodyExclusionFilter & currentBodyFilter();

    // Stamp of the last radar scan fused into the lines (0: none since reset).
    std::atomic<int64_t> last_measurement_ns_{0};

    // Logging (edge-triggered): a missing world->drone transform that lasts,
    // a radar stream that stops while RUNNING (checked by the state timer),
    // and the wait for the first powerline direction.
    iii_drone::utils::SustainedCondition tf_missing_{std::chrono::seconds(2)};
    std::atomic<int64_t> last_mmwave_receipt_steady_ns_{0};
    int64_t mmwave_running_since_steady_ns_{0};
    bool mmwave_was_running_{false};
    bool mmwave_stall_reported_{false};
    std::atomic<bool> waiting_for_direction_reported_{false};

    /**
     * @brief Publishes point cloud data on a given publisher
     * 
     * @param points Vector of points to publish
     * @param pub Publisher to publish on
     * 
     * @return void
    */
    void publishPoints(
        std::vector<iii_drone::types::point_t> points, 
        rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub
    ) const;

};

} // namespace pl_mapper_node
} // namespace perception
} // namespace iii_drone

/*****************************************************************************/
// Main
/*****************************************************************************/

int main(int argc, char *argv[]);
