#pragma once

#include <chrono>
#include <functional>
#include <limits>
#include <string>

#include <iii_drone_core/control/flight_speed_limits.hpp>

#include <memory>
#include <optional>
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

    /**
     * What one cable-aware plan did, for the flight record: the path the
     * search found, the size of the search and its grid, the trajectory it
     * streams and the time it took. Filled by every planning call
     * (ComputeReferenceTrajectory with a new goal or reset), also when the
     * plan fails.
     */
    struct CableAwarePlanSummary {
        bool planned = false;
        bool succeeded = false;
        // "direct", "A*" or "detour".
        std::string path_kind = "none";
        // The path in words (e.g. "34-waypoint A* path (1874 expansions)").
        std::string path_description = "no path";
        int expansions = 0;
        int max_expansions = 0;
        // The A* grid: cells per axis and the resolution; zero when the plan
        // did not search (a direct path).
        int grid_x = 0;
        int grid_y = 0;
        int grid_z = 0;
        double grid_resolution_m = 0.0;
        // Grid cells whose clearance the search checked.
        int cells_checked = 0;
        std::size_t waypoints = 0;
        double path_length_m = 0.0;
        // "piecewise-linear" or "LLS-smoothed".
        std::string trajectory_kind = "none";
        std::size_t references = 0;
        double trajectory_duration_s = 0.0;
        double clearance_m = 0.0;
        // Wall-clock and thread CPU time of the planning call.
        double wall_s = 0.0;
        double cpu_s = 0.0;
        // The planning time limit in force (0: none).
        double time_limit_s = 0.0;
        // The lowest altitude (world z) the path may reach (NaN: no search).
        double floor_z_m = std::numeric_limits<double>::quiet_NaN();

        // One line for the log: path, search, grid, length, trajectory, time.
        std::string Describe() const;
    };

    class CableAwareTrajectoryPlanner {
    public:
        CableAwareTrajectoryPlanner(
            iii_drone::configuration::Configuration::SharedPtr configuration,
            rclcpp_lifecycle::LifecycleNode * node
        );

        // altitude_floor_m: the lowest altitude (world z) the path may
        // reach, usually the ground estimate plus the minimum target
        // altitude; the path never descends below the lower of its start
        // and target and this floor. Without one, the lower terminal is the
        // floor.
        ReferenceTrajectory ComputeReferenceTrajectory(
            const State & start_state,
            const Reference & goal_reference,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            bool reset,
            std::optional<double> altitude_floor_m = std::nullopt
        );

        // Whether ComputeReferenceTrajectory with this goal and reset flag
        // plans (and so needs the stored powerline overview), or only
        // samples the active trajectory.
        bool NeedsPlan(const Reference & goal_reference, bool reset) const;

        // The clock the planning time limit is measured with (steady_clock
        // by default). Tests inject one to make the limit deterministic.
        using PlanningClock = std::function<std::chrono::steady_clock::time_point()>;
        void SetPlanningClock(PlanningClock clock) { planning_clock_ = std::move(clock); }

        // The last planning call's summary.
        const CableAwarePlanSummary & LastPlanSummary() const { return summary_; }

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
        mutable CableAwarePlanSummary summary_;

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
            const iii_drone::adapters::PowerlineAdapter & powerline,
            std::optional<double> altitude_floor_m = std::nullopt
        ) const;

        // The conductors are infinite parallel lines, so the clearance is the
        // same in every cross-section of the corridor: a shortest path is a
        // shortest path in the cross-section (cross-corridor and height),
        // lifted with its along-corridor travel spread over its length. The
        // cross-section search does not grow with the along-corridor
        // distance; its 3D path is validated by the exact checks. Empty when
        // it finds no path or its path does not validate (the 3D search runs).
        std::optional<std::vector<iii_drone::types::point_t>> planSectionPath(
            const iii_drone::types::point_t & start,
            const iii_drone::types::point_t & goal,
            const iii_drone::adapters::PowerlineAdapter & powerline,
            double floor_z,
            double margin,
            int max_expansions,
            bool start_requires_terminal_exception
        ) const;
        // Tests compare it with the 3D search.
        bool section_search_enabled_ = true;
        PlanningClock planning_clock_;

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
