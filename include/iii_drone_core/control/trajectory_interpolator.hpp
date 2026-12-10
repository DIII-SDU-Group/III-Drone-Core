#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/math.hpp>

#include <iii_drone_core/control/state.hpp>
#include <iii_drone_core/control/reference.hpp>
#include <iii_drone_core/control/reference_trajectory.hpp>
#include <iii_drone_core/control/flight_speed_limits.hpp>

#include <iii_drone_core/adapters/state_adapter.hpp>
#include <iii_drone_core/adapters/reference_adapter.hpp>
#include <iii_drone_core/adapters/reference_trajectory_adapter.hpp>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>


/*****************************************************************************/
// Std:

#include <vector>
#include <memory>
#include <functional>

/*****************************************************************************/
// Eigen:

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/QR>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {

    class TrajectoryInterpolator {
    public:
        TrajectoryInterpolator(
            iii_drone::configuration::Configuration::SharedPtr params,
            rclcpp_lifecycle::LifecycleNode * node,
            std::function<rclcpp::Time()> clock_now = {}
        );

        ~TrajectoryInterpolator();

        ReferenceTrajectory ComputeReferenceTrajectory(
            const State &start_state,
            const Reference &end_reference,
            bool set_reference,
            bool reset
        );

        ReferenceTrajectory ComputeReferenceTrajectory(
            const Reference &start_reference,
            const Reference &end_reference,
            bool set_reference,
            bool reset,
            bool bounded_interpolation = false
        );

        /** Bounded full-P/V/A interpolation for an object-tracking command. */
        ReferenceTrajectory ComputeBoundedPositionalTrajectory(
            const Reference &start_reference,
            const Reference &end_reference,
            bool set_reference,
            bool reset
        );

        typedef std::shared_ptr<TrajectoryInterpolator> SharedPtr;

    private:
        iii_drone::configuration::Configuration::SharedPtr configuration_;
        // The process's runtime profile, for its PX4 speed caps.
        std::string runtime_profile_;
        rclcpp_lifecycle::LifecycleNode * node_;
        std::function<rclcpp::Time()> clock_now_;

        Reference reference_;
        ReferenceTrajectory reference_trajectory_;

        State state_;

        bool first_ = true;
        bool bounded_interpolation_ = false;

        rclcpp::Time start_time_;
        rclcpp::Time end_time_;

        Eigen::Matrix<double, 6, 3> q;
        Eigen::Matrix<double, 6, 1> q_yaw;

        struct BoundedDerivativeSample {
            iii_drone::types::vector_t velocity;
            iii_drone::types::vector_t acceleration;
            iii_drone::types::vector_t jerk;
            double yaw_rate;
            double yaw_acceleration;
            double yaw_jerk;
        };

        BoundedDerivativeSample boundedDerivativeSample(double t) const;

        double computeInterpolation(
            const Reference &start_reference,
            const Reference &end_reference,
            bool bounded_interpolation = false
        );

        iii_drone::types::point_t positionFunction(double t);
        iii_drone::types::vector_t velocityFunction(double t);
        iii_drone::types::vector_t accelerationFunction(double t);
        iii_drone::types::vector_t jerkFunction(double t);

        double yawFunction(double t);
        double yawRateFunction(double t);
        double yawAccelerationFunction(double t);
        double yawJerkFunction(double t);

        Reference referenceFunction(double t);

        ReferenceTrajectory referenceTrajectoryFunction(double t);
    
    };

} // namespace control
} // namespace iii_drone
