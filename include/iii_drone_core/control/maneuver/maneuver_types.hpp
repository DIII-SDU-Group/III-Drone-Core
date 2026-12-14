#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/math.hpp>

#include <iii_drone_core/adapters/target_adapter.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/action/fly_to_position.hpp>
#include <iii_drone_interfaces/action/follow_waypoint_path.hpp>
#include <iii_drone_interfaces/action/cable_aware_fly_to_position.hpp>
#include <iii_drone_interfaces/action/fly_to_object.hpp>
#include <iii_drone_interfaces/action/cable_landing.hpp>
#include <iii_drone_interfaces/action/cable_takeoff.hpp>
#include <iii_drone_interfaces/action/hover.hpp>
#include <iii_drone_interfaces/action/hover_by_object.hpp>
#include <iii_drone_interfaces/action/hover_on_cable.hpp>

#include <iii_drone_interfaces/msg/target.hpp>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

/*****************************************************************************/
// Defines
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    /**
	 * @brief Maneuver type enum.
	 */
    typedef enum {
		MANEUVER_TYPE_NONE = -1,
        MANEUVER_TYPE_FLY_TO_POSITION = 0,
        MANEUVER_TYPE_FLY_TO_OBJECT = 1,
        MANEUVER_TYPE_CABLE_LANDING = 2,
        MANEUVER_TYPE_CABLE_TAKEOFF = 3,
		MANEUVER_TYPE_HOVER = 4,
		MANEUVER_TYPE_HOVER_BY_OBJECT = 5,
		MANEUVER_TYPE_HOVER_ON_CABLE = 6,
		MANEUVER_TYPE_CABLE_AWARE_FLY_TO_POSITION = 7,
		MANEUVER_TYPE_FOLLOW_WAYPOINT_PATH = 8
    } maneuver_type_t;

	/**
	 * @brief FlyToPosition maneuver parameters
	 */
	struct fly_to_position_maneuver_params_t {
		std::string frame_id;
		iii_drone::types::point_t target_position;
			float target_yaw;
			bool blend_to_next;
			bool ignore_altitude;
			float completion_position_tolerance_m;

		fly_to_position_maneuver_params_t();
		fly_to_position_maneuver_params_t(
			const std::string frame_id,
				const iii_drone::types::point_t target_position,
				const float target_yaw,
				const bool blend_to_next = false,
				const bool ignore_altitude = false,
				const float completion_position_tolerance_m = 0.0F
			);
		fly_to_position_maneuver_params_t(std::shared_ptr<void> params);

		iii_drone::types::point_t transform_target_position(
			const std::string target_frame_id,
			tf2_ros::Buffer::SharedPtr tf_buffer
		) const;

		double transform_target_yaw(
			const std::string target_frame_id,
			tf2_ros::Buffer::SharedPtr tf_buffer
		) const;

	};

	struct follow_waypoint_path_maneuver_params_t {
		std::string frame_id;
		std::vector<iii_drone_interfaces::msg::Waypoint> waypoints;
		bool repeat = false;
		uint32_t repeat_from_index = 0;
		// A non-repeating path ends at final_yaw (frame_id) when set.
		bool use_final_yaw = false;
		float final_yaw = 0.0F;
		// The mission's final maneuver: completes within
		// mission_end_arrival_distance_m and below
		// mission_end_arrival_max_speed_m_s (PX4 Hold takes over) instead
		// of the precise arrival and settle.
		bool mission_end_arrival = false;

		follow_waypoint_path_maneuver_params_t() = default;
		follow_waypoint_path_maneuver_params_t(std::shared_ptr<void> params);
	};

	/**
	 * @brief CableLanding maneuver parameters
	 */
	struct cable_landing_maneuver_params_t {
		int target_cable_id;

		cable_landing_maneuver_params_t();
		cable_landing_maneuver_params_t(int target_cable_id);
		cable_landing_maneuver_params_t(std::shared_ptr<void> params);
	};

	/**
	 * @brief CableTakeoff maneuver parameters
	 */
	struct cable_takeoff_maneuver_params_t {
		int target_cable_id;
		float target_cable_distance;
		// Optional: the route flown after the take-off, pre-planned from
		// the frozen target (FollowWaypointPathManeuverServer::PrePlan).
		std::string return_route_frame_id;
		std::vector<iii_drone_interfaces::msg::Waypoint> return_route_waypoints;

		cable_takeoff_maneuver_params_t();
		cable_takeoff_maneuver_params_t(
			int target_cable_id,
			float target_cable_distance
		);
		cable_takeoff_maneuver_params_t(std::shared_ptr<void> params);

		iii_drone::types::transform_matrix_t get_target_transform() const;
	};

	/**
	 * @brief FlyToObject maneuver parameters
	 */
	struct fly_to_object_maneuver_params_t {
		iii_drone::adapters::TargetAdapter target_adapter;

		fly_to_object_maneuver_params_t();
		fly_to_object_maneuver_params_t(iii_drone::adapters::TargetAdapter target_adapter);
		fly_to_object_maneuver_params_t(std::shared_ptr<void> params);
	};

	/**
	 * @brief Hover maneuver parameters
	 */
	struct hover_maneuver_params_t {
		double duration_s;
		double sustain_duration_s;
		bool sustain_action;

		hover_maneuver_params_t();
		hover_maneuver_params_t(
			double duration_s,
			double sustain_duration_s,
			bool sustain_action
		);
		hover_maneuver_params_t(std::shared_ptr<void> params);
	};

	/**
	 * @brief HoverByObject maneuver parameters
	 */
	struct hover_by_object_maneuver_params_t {
		iii_drone::adapters::TargetAdapter target_adapter;
		double duration_s;
		bool sustain_action;

		hover_by_object_maneuver_params_t();
		hover_by_object_maneuver_params_t(
			iii_drone::adapters::TargetAdapter target_adapter,
			double duration_s,
			bool sustain_action
		);
		hover_by_object_maneuver_params_t(std::shared_ptr<void> params);
	};

	/**
	 * @brief HoverOnCable maneuver parameters
	 */
	struct hover_on_cable_maneuver_params_t {
		int target_cable_id;
		double target_z_velocity;
		double target_yaw_rate;
		double duration_s;
		bool sustain_action;
		double push_upwards_acceleration;

		hover_on_cable_maneuver_params_t();
		hover_on_cable_maneuver_params_t(
			int target_cable_id,
			double target_z_velocity, 
			double target_yaw_rate,
			double duration_s,
			bool sustain_action,
			double push_upwards_acceleration = 0.0
		);
		hover_on_cable_maneuver_params_t(std::shared_ptr<void> params);
	};


} // namespace maneuver
} // namespace control
} // namespace iii_drone
