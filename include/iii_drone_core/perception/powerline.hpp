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
#include <mutex>
#include <shared_mutex>
#include <vector>
#include <math.h>
#include <limits>

/*****************************************************************************/
// Eigen:

#include <eigen3/Eigen/Core>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/math.hpp>
#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/timestamp.hpp>
#include <iii_drone_core/utils/atomic.hpp>
#include <iii_drone_core/utils/history.hpp>

#include <iii_drone_core/perception/single_line.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>
#include <iii_drone_core/adapters/single_line_adapter.hpp>
#include <iii_drone_core/adapters/point_cloud_adapter.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/msg/powerline.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace perception {

    /**
     * @brief Class for estimation of the powerline cable poses.
     * Attention: Requires the tf_buffer to be set after construction.
     */
    class Powerline {
    public:
        /**
         * @brief Constructor.
         * 
         * @param powerline_parameters Pointer to the powerline parameters.
         * @param tf_buffer Pointer to the tf buffer.
        */
        Powerline(
            iii_drone::configuration::Configuration::SharedPtr powerline_parameters,
            std::shared_ptr<tf2_ros::Buffer> tf_buffer
        );

        /**
         * @brief Converts to a PowerlineAdapter.
         * 
         * @param only_visible Whether to only return the visible lines, default false.
         * 
         * @return The PowerlineAdapter.
         */
        const iii_drone::adapters::PowerlineAdapter ToAdapter(bool only_visible = false) const;

        /**
         * @brief Converts to a PointCloudAdapter.
         * 
         * @param only_visible Whether to only return the visible lines, default false.
         * 
         * @return The PointCloudAdapter.
         */
        const iii_drone::adapters::PointCloudAdapter ToPointCloudAdapter(bool only_visible = false) const;

        /**
         * @brief Returns the lines that are currently in the sensor FOV.
         * 
         * @return The lines that are currently in the sensor FOV.
        */
        const std::vector<SingleLine> GetVisibleLines() const;

        /**
         * @brief Returns the number of tracked lines.
         * 
         * @return The number of tracked lines.
        */
        int GetLinesCount() const;

        /**
         * @brief Updates from a point. If match is found, runs the Kalman Filter update step for the matching line,
         *       otherwise creates a new line. Returns the projected point.
         * 
         * @param point The point to update from.
         * 
         * @return The projected point.
        */
        iii_drone::types::point_t UpdateLine(const iii_drone::types::point_t & point);

        /**
         * @brief Updates from one sensor scan. The projected points are first grouped
         * (single linkage, /perception/pl_mapper/point_cluster_radius) and each group
         * yields one measurement, its centroid: points close to each other in one scan
         * belong to the same cable. Each tracked line can consume at most one
         * measurement from the scan; an unmatched measurement registers a new line
         * unless it lies within /perception/pl_mapper/new_line_exclusion_radius of an
         * existing line, in which case it is dropped. A radius of 0 disables each step.
         *
         * @param points Points to update from.
         *
         * @return The projected points corresponding to the input points.
        */
        std::vector<iii_drone::types::point_t> UpdateLines(const std::vector<iii_drone::types::point_t> & points);

        /**
         * @brief Updates the powerline direction and updates the projection plane.
         * 
         * @param pl_direction The powerline direction.
        */
        void UpdateDirection(const iii_drone::types::quaternion_t & pl_direction);

        /**
         * @brief Updates the powerline from odometry.
         * 
         * @param drone_pose The drone pose.
         * @param only_orientation Whether to only update the orientation.
        */
        void UpdateOdometry(
            const iii_drone::types::pose_t & drone_pose,
            bool only_orientation = false
        );

        /**
         * @brief Updates the lines not in FOV from the computed inter line positions.
         * Call ComputeInterLinePositions() before calling this function to have a recent estimate.
         */
        void UpdateNonFOVLines();

        /**
         * @brief Cleans up the lines that are not in the sensor FOV.
        */
        void CleanupLines();

        /**
         * @brief Computes the inter line positions.
        */
        void ComputeInterLinePositions();

        /**
         * @brief Updates the time stamp.
         */
        void UpdateStamp();

        /**
         * @brief Whether a line with the given ID is registered.
         * 
         * @param line_id The ID of the line.
         * 
         * @return Whether a line with the given ID is registered.
         */
        bool HasLine(int line_id) const;

        /**
         * @brief Resets the powerline object.
        */
        void Reset();

        /**
         * @brief Stamp getter
         */
        const rclcpp::Time stamp() const;

        /**
         * @brief Returns the powerline quaternion direction.
         * 
         * @return The powerline quaternion direction.
        */
        const iii_drone::types::quaternion_t powerline_direction() const;

        /**
         * @brief Returns the powerline projection plane.
         * 
         * @return The powerline projection plane.
        */
        const iii_drone::types::plane_t projection_plane() const;

        /**
         * @brief Returns the drone quaternion orientation.
         * 
         * @return The drone quaternion orientation.
        */
        const iii_drone::types::pose_t drone_pose() const;

        /**
         * @brief Shared pointer type.
         */
        typedef std::shared_ptr<Powerline> SharedPtr;

    private:
        /**
         * @brief Time stamp for latest change.
        */
        iii_drone::utils::Timestamp stamp_;

        /**
         * @brief The powerline parameters.
        */
        iii_drone::configuration::Configuration::SharedPtr configuration_;

        /**
         * @brief The tf buffer.
        */
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

        /**
         * @brief The inter line positions struct type.
         * 
         * @param line_id_1 The id of the first line.
         * @param line_id_2 The id of the second line.
         * @param inter_line_position_window The window of inter line positions.
        */
        struct inter_line_positions_t {

            int line_id_1;
            int line_id_2;
            std::vector<iii_drone::types::vector_t> inter_line_position_window;

        };

        /**
         * @brief The currently tracked lines.
        */
        std::vector<SingleLine> lines_;

        /**
         * @brief The inter line positions.
        */
        std::vector<inter_line_positions_t> inter_line_positions_;

        /**
         * @brief Mutex for protection of lines and inter line positions.
        */
        mutable std::shared_mutex lines_mutex_;

        /**
         * @brief The powerline direction quaternion history.
        */
        iii_drone::utils::History<iii_drone::types::quaternion_t> pl_dir_history_;

        /**
         * @brief The drone pose history.
        */
        iii_drone::utils::History<iii_drone::types::pose_t> drone_pose_history_;

        /**
         * @brief The powerline projection plane.
        */
        iii_drone::utils::Atomic<iii_drone::types::plane_t> projection_plane_;

        /**
         * @brief The counter for unique line ids.
        */
        iii_drone::utils::Atomic<int> id_cnt_ = 0;

        /**
         * @brief Updates the projection plane.
        */
        void updateProjectionPlane();

        /**
         * @brief Finds the matching line for a point.
         * 
         * @param point The point to find the matching line for.
         * 
         * @return The id of the matching line.
        */
        int findMatchingLine(const iii_drone::types::point_t & point) const;

        /**
         * @brief Registers a new line. Caller must hold lines_mutex_ exclusively.
         *
         * @param point The point to register.
         */
        void registerNewLineLocked(const iii_drone::types::point_t & point);

        /**
         * @brief Whether a line lies closer than /perception/pl_mapper/new_line_exclusion_radius
         * to the point, in which case the point must not register a new line.
         * Caller must hold lines_mutex_.
         *
         * @param point The projected point.
         *
         * @return Whether a new line from the point is excluded.
         */
        bool newLineExcludedLocked(const iii_drone::types::point_t & point) const;

        /**
         * @brief Groups the points of one scan by single linkage: points closer than
         * the radius to each other, directly or through a chain of points, form one group.
         * Returns each group's centroid, ordered by the group's first point.
         * A radius of 0 returns the points unchanged.
         *
         * @param points The projected points of one scan.
         * @param radius The linkage radius.
         *
         * @return The centroids of the groups.
         */
        static std::vector<iii_drone::types::point_t> clusterPoints(
            const std::vector<iii_drone::types::point_t> & points,
            double radius
        );

        /**
         * @brief Projects a point onto the powerline projection plane.
         * 
         * @param point The point to project.
         * 
         * @return The projected point.
        */
        const iii_drone::types::point_t projectPoint(const iii_drone::types::point_t & point) const;

        /**
         * @brief Runs the Kalman Filter predict step for all lines.
         * 
         * @param only_orientation Whether to only predict the orientation.
        */
        void predictLines(bool only_orientation = false);

    };

} // namespace perception
} // namespace iii_drone
