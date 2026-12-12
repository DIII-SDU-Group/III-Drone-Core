#pragma once

#include <string>

#include <iii_drone_core/control/flight_speed_limits.hpp>

#include <memory>
#include <vector>

#include <eigen3/Eigen/Core>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <iii_drone_configuration/configuration.hpp>

#include <iii_drone_core/adapters/powerline_adapter.hpp>
#include <iii_drone_core/control/reference.hpp>
#include <iii_drone_core/control/reference_trajectory.hpp>
#include <iii_drone_core/control/state.hpp>

namespace iii_drone {
namespace control {

    class CableAwareTrajectoryPlanner {
    public:
        CableAwareTrajectoryPlanner(
            iii_drone::configuration::Configuration::SharedPtr configuration,
            rclcpp_lifecycle::LifecycleNode * node
        );

        ReferenceTrajectory ComputeReferenceTrajectory(
            const State & start_state,
            const Reference & goal_reference,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            bool reset
        );

        typedef std::shared_ptr<CableAwareTrajectoryPlanner> SharedPtr;

    private:
        iii_drone::configuration::Configuration::SharedPtr configuration_;
        // The process's runtime profile, for its PX4 speed caps.
        std::string runtime_profile_;
        rclcpp_lifecycle::LifecycleNode * node_;

        ReferenceTrajectory active_trajectory_;
        Reference goal_reference_;
        rclcpp::Time start_time_;
        double duration_s_{0.0};
        bool has_active_trajectory_{false};
        bool active_trajectory_stream_started_{false};
        // What the last plan was, for a clearance failure's message.
        mutable std::string path_description_{"no path"};
        std::string trajectory_kind_{"no"};

        // Planning keeps cable_clearance::kPlanningMarginM beyond the
        // clearance (a terminal inside that margin may be approached as close
        // as it lies); validation of the streamed trajectory accepts
        // cable_clearance::kValidationToleranceM below it. Both measure the
        // exact closest approach of each straight piece.
        enum class ClearanceRule { planning, validation };

        struct LineClearance {
            bool ok = true;
            double distance_m = 0.0;
            double required_m = 0.0;
            Eigen::Vector3d point = Eigen::Vector3d::Zero();
        };

        std::vector<iii_drone::types::point_t> planAStarPath(
            const iii_drone::types::point_t & start,
            const iii_drone::types::point_t & goal,
            const iii_drone::adapters::PowerlineAdapter & powerline
        ) const;

        ReferenceTrajectory smoothPathLeastSquares(
            const std::vector<iii_drone::types::point_t> & waypoints,
            const State & start_state,
            const Reference & goal_reference
        );

        ReferenceTrajectory buildPiecewiseLinearTrajectory(
            const std::vector<iii_drone::types::point_t> & waypoints,
            const State & start_state,
            const Reference & goal_reference
        );

        bool trajectoryMeetsBoundaryContract(
            const ReferenceTrajectory & trajectory,
            const State & start_state,
            const Reference & goal_reference
        ) const;

        bool trajectoryIsSafe(
            const ReferenceTrajectory & trajectory,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::types::point_t & start,
            const iii_drone::types::point_t & goal,
            bool start_requires_terminal_exception,
            bool goal_requires_terminal_exception
        ) const;

        // Where a trajectory first breaks the clearance (empty when it does
        // not): the reference, the point, the line and their distance.
        std::string describeFirstUnsafeReference(
            const ReferenceTrajectory & trajectory,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::types::point_t & start,
            const iii_drone::types::point_t & goal,
            bool start_requires_terminal_exception,
            bool goal_requires_terminal_exception
        ) const;

        LineClearance checkSegmentAgainstLine(
            const iii_drone::types::point_t & a,
            const iii_drone::types::point_t & b,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::adapters::SingleLineAdapter & line,
            const iii_drone::types::point_t & start,
            const iii_drone::types::point_t & goal,
            bool start_requires_terminal_exception,
            bool goal_requires_terminal_exception,
            ClearanceRule rule
        ) const;

        bool segmentKeepsClearance(
            const iii_drone::types::point_t & a,
            const iii_drone::types::point_t & b,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::types::point_t & start,
            const iii_drone::types::point_t & goal,
            bool start_requires_terminal_exception,
            bool goal_requires_terminal_exception,
            ClearanceRule rule
        ) const;

        // Whether the part of segment a-b closer than required_m to a
        // conductor is an allowed escape from a terminal inside the
        // clearance: no deeper than the terminal (less 0.05 m) and within
        // 2 x clearance + one grid cell of it along the conductor.
        bool segmentAllowedByTerminalException(
            const Eigen::Vector3d & a,
            const Eigen::Vector3d & b,
            double closest_distance_m,
            const Eigen::Vector3d & terminal,
            const Eigen::Vector3d & line_point,
            const Eigen::Vector3d & direction,
            double required_m,
            double tolerance_m
        ) const;

        bool segmentIsSafe(
            const iii_drone::types::point_t & a,
            const iii_drone::types::point_t & b,
            const iii_drone::adapters::PowerlineAdapter & powerline
        ) const;

        bool segmentIsSafeForPlanning(
            const iii_drone::types::point_t & a,
            const iii_drone::types::point_t & b,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::types::point_t & start,
            const iii_drone::types::point_t & goal,
            bool start_requires_terminal_exception,
            bool goal_requires_terminal_exception
        ) const;

        bool pointIsSafe(
            const iii_drone::types::point_t & point,
            const iii_drone::adapters::PowerlineAdapter & powerline
        ) const;

        bool pointIsSafeForPlanning(
            const iii_drone::types::point_t & point,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::types::point_t & start,
            const iii_drone::types::point_t & goal,
            bool start_requires_terminal_exception,
            bool goal_requires_terminal_exception
        ) const;

        bool pointIsAllowedByTerminalException(
            const iii_drone::types::point_t & point,
            const iii_drone::types::point_t & terminal,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::adapters::SingleLineAdapter & line
        ) const;

        // The conductor's unit horizontal direction, in double precision.
        Eigen::Vector3d lineDirection(
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::adapters::SingleLineAdapter & line
        ) const;

        double clearance() const;

        double distanceToCable(
            const iii_drone::types::point_t & point,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            const iii_drone::adapters::SingleLineAdapter & line
        ) const;

        ReferenceTrajectory sampleActiveTrajectory(double elapsed_s) const;
    };

} // namespace control
} // namespace iii_drone
