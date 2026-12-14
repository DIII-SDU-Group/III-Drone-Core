#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <iterator>
#include <regex>
#include <vector>

#include <eigen3/Eigen/Core>

#define private public
#include <iii_drone_core/control/cable_aware_trajectory_planner.hpp>
#undef private

#include <iii_drone_core/control/cable_clearance.hpp>
#include <iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp>
#include <iii_drone_core/utils/math.hpp>
#include <iii_drone_core/utils/types.hpp>

#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "../ros_test_isolation.hpp"

namespace {

iii_drone::adapters::PowerlineAdapter MakePowerlineWithDirection(
  const iii_drone::types::vector_t & direction)
{
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
  const auto identity = iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0.0F, 0.0F, 0.0F));
  const iii_drone::adapters::SingleLineAdapter line(
    stamp,
    "world",
    1,
    iii_drone::types::point_t(0.0F, 0.0F, 0.0F),
    iii_drone::types::point_t(0.0F, 0.0F, 0.0F),
    identity,
    true);
  return iii_drone::adapters::PowerlineAdapter(
    stamp,
    {line},
    iii_drone::types::createPlane(iii_drone::types::point_t(0.0F, 0.0F, 0.0F), direction));
}

iii_drone::adapters::PowerlineAdapter MakeSingleConductorPowerline(
  const iii_drone::types::point_t & position,
  const iii_drone::types::vector_t & direction)
{
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
  const auto identity = iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0.0F, 0.0F, 0.0F));
  const iii_drone::adapters::SingleLineAdapter line(
    stamp,
    "world",
    1,
    position,
    position,
    identity,
    true);
  return iii_drone::adapters::PowerlineAdapter(
    stamp,
    {line},
    iii_drone::types::createPlane(position, direction));
}

}  // namespace

TEST(CableAwareTrajectoryPlannerTest, ProjectionPlaneNormalIsCableDirection)
{
  iii_drone::control::CableAwareTrajectoryPlanner planner(nullptr, nullptr);
  const auto powerline = MakePowerlineWithDirection(iii_drone::types::vector_t(1.0F, 0.0F, 0.0F));
  const auto & line = powerline.single_line_adapters().front();

  EXPECT_NEAR(
    planner.distanceToCable(iii_drone::types::point_t(10.0F, 1.0F, 0.0F), powerline, line),
    1.0,
    1e-5);
  EXPECT_NEAR(
    planner.distanceToCable(iii_drone::types::point_t(0.0F, 1.0F, 0.0F), powerline, line),
    1.0,
    1e-5);
  EXPECT_NEAR(
    planner.distanceToCable(iii_drone::types::point_t(10.0F, 0.0F, 2.0F), powerline, line),
    2.0,
    1e-5);
}

TEST(CableAwareTrajectoryPlannerTest, VerticalCrossingPrefersLocalAStarDetour)
{
  iii_drone::control::CableAwareTrajectoryPlanner planner(nullptr, nullptr);
  const auto powerline = MakeSingleConductorPowerline(
    iii_drone::types::point_t(0.0F, 0.0F, 5.0F),
    iii_drone::types::vector_t(1.0F, 0.0F, 0.0F));

  const iii_drone::types::point_t start(0.0F, 0.0F, 0.0F);
  const iii_drone::types::point_t goal(0.0F, 0.0F, 10.0F);
  const auto path = planner.planAStarPath(start, goal, powerline);

  ASSERT_GE(path.size(), 3u);
  EXPECT_EQ(path.front(), start);
  EXPECT_EQ(path.back(), goal);

  double max_lateral_distance = 0.0;
  for (const auto & point : path) {
    max_lateral_distance = std::max(max_lateral_distance, std::abs(static_cast<double>(point.y())));
    EXPECT_TRUE(planner.pointIsSafeForPlanning(point, powerline, start, goal, false, false));
  }

  EXPECT_LT(max_lateral_distance, 2.0)
    << "The cable-aware planner should use a local A* detour, not the outside-corridor fallback.";

  const rclcpp::Time stamp(100, 0, RCL_ROS_TIME);
  const iii_drone::control::State start_state(
    start,
    iii_drone::types::vector_t::Zero(),
    0.0,
    iii_drone::types::vector_t::Zero(),
    stamp);
  const iii_drone::control::Reference goal_reference(goal, 0.0);
  const auto trajectory = planner.buildPiecewiseLinearTrajectory(path, start_state, goal_reference);
  EXPECT_TRUE(planner.trajectoryIsSafe(
    trajectory, powerline, start, goal, false, false))
    << "Piecewise fallback must preserve every validated A* edge without cutting corners.";
}

TEST(CableAwareTrajectoryPlannerTest, PlannerFallsBackWhenSmoothingMissesTerminalContract)
{
  iii_drone::control::CableAwareTrajectoryPlanner planner(nullptr, nullptr);
  const rclcpp::Time stamp(100, 0, RCL_ROS_TIME);
  const iii_drone::types::point_t start(-1.03F, -1.35F, 0.82F);
  const iii_drone::types::point_t goal(-2.60F, -11.72F, 11.13F);
  const iii_drone::control::State start_state(
    start,
    iii_drone::types::vector_t(0.12F, -0.08F, 0.03F),
    -1.0,
    iii_drone::types::vector_t::Zero(),
    stamp);
  const iii_drone::control::Reference goal_reference(goal, -1.81);
  const std::vector<iii_drone::types::point_t> waypoints{
    start,
    iii_drone::types::point_t(-1.0F, -6.7F, 6.1F),
    iii_drone::types::point_t(-2.5F, -11.6F, 11.0F),
    goal,
  };

  const auto smoothed = planner.smoothPathLeastSquares(waypoints, start_state, goal_reference);
  ASSERT_FALSE(planner.trajectoryMeetsBoundaryContract(smoothed, start_state, goal_reference));

  const auto trajectory = planner.buildPiecewiseLinearTrajectory(waypoints, start_state, goal_reference);
  ASSERT_TRUE(planner.trajectoryMeetsBoundaryContract(trajectory, start_state, goal_reference));
  ASSERT_FALSE(trajectory.references().empty());
  const auto & first = trajectory.references().front();
  const auto & last = trajectory.references().back();

  EXPECT_LT((first.position() - start).norm(), 1.0e-6);
  EXPECT_LT((first.velocity() - start_state.velocity()).norm(), 1.0e-6);
  EXPECT_LT(first.acceleration().norm(), 1.0e-6);
  EXPECT_LT((last.position() - goal).norm(), 1.0e-6);
  EXPECT_LT(last.velocity().norm(), 1.0e-6);
  EXPECT_LT(last.acceleration().norm(), 1.0e-6);
}

TEST(CableAwareTrajectoryPlannerTest, SamplingAtFractionalDurationReturnsExactTerminalReference)
{
  iii_drone::control::CableAwareTrajectoryPlanner planner(nullptr, nullptr);
  const rclcpp::Time stamp(100, 0, RCL_ROS_TIME);
  const iii_drone::types::point_t start(0.0F, 0.0F, 0.0F);
  const iii_drone::types::point_t goal(1.02F, 0.0F, 0.0F);
  const iii_drone::control::State start_state(
    start,
    iii_drone::types::vector_t::Zero(),
    0.0,
    iii_drone::types::vector_t::Zero(),
    stamp);
  const iii_drone::control::Reference goal_reference(goal, 0.0);

  planner.active_trajectory_ = planner.buildPiecewiseLinearTrajectory(
    {start, goal}, start_state, goal_reference);
  // Rate-limited start and stop make the duration longer than 1.02 m / 0.5 m/s.
  ASSERT_GT(planner.duration_s_, 1.02 / 0.5);

  const auto sampled = planner.sampleActiveTrajectory(planner.duration_s_);
  ASSERT_FALSE(sampled.references().empty());
  for (const auto & reference : sampled.references()) {
    EXPECT_LT((reference.position() - goal).norm(), 1.0e-6);
    EXPECT_LT(reference.velocity().norm(), 1.0e-6);
    EXPECT_LT(reference.acceleration().norm(), 1.0e-6);
  }
}

TEST(CableAwareTrajectoryPlannerTest, PiecewiseFallbackPassesConsumerContinuityFromMeasuredStart)
{
  // SIM ingress: the start violates clearance, LLS smoothing is rejected and
  // the piecewise-linear A* fallback is streamed after a Reference(state)
  // hold whose measured velocity points slightly against the path.
  iii_drone::control::CableAwareTrajectoryPlanner planner(nullptr, nullptr);
  const rclcpp::Time stamp(100, 0, RCL_ROS_TIME);
  const iii_drone::types::point_t start(0.0F, 0.0F, 1.0F);
  const iii_drone::types::point_t goal(3.0F, 3.0F, 1.0F);
  const iii_drone::control::State start_state(
    start,
    iii_drone::types::vector_t(-0.08F, 0.03F, 0.0F),
    0.0,
    iii_drone::types::vector_t::Zero(),
    stamp);
  const iii_drone::control::Reference goal_reference(goal, 0.5);
  const std::vector<iii_drone::types::point_t> waypoints{
    start,
    iii_drone::types::point_t(1.0F, 0.0F, 1.0F),
    iii_drone::types::point_t(3.0F, 0.0F, 1.0F),
    goal,
  };
  const auto trajectory = planner.buildPiecewiseLinearTrajectory(waypoints, start_state, goal_reference);
  ASSERT_TRUE(planner.trajectoryMeetsBoundaryContract(trajectory, start_state, goal_reference));

  // Each trajectory sample is 0.2 s apart, the 5 Hz consumer cadence.
  iii_drone::control::maneuver::ManeuverReferenceSafetyGuard guard(
    iii_drone::control::maneuver::ManeuverReferenceSafetyConfig{});
  auto received = iii_drone::control::maneuver::StreamClock::time_point{} + std::chrono::seconds(10);
  ASSERT_EQ(guard.observeReference(iii_drone::control::Reference(start_state), received).decision,
    iii_drone::control::maneuver::ManeuverReferenceSafetyDecision::ACCEPT);
  const auto & references = trajectory.references();
  for (std::size_t i = 1; i < references.size(); ++i) {
    received += std::chrono::milliseconds(200);
    const auto evaluation = guard.observeReference(references[i], received);
    ASSERT_EQ(evaluation.decision,
      iii_drone::control::maneuver::ManeuverReferenceSafetyDecision::ACCEPT)
      << "sample " << i << ": " << evaluation.reason
      << " velocity " << evaluation.velocity_error_m_s << "/" << evaluation.velocity_limit_m_s
      << " position " << evaluation.position_error_m << "/" << evaluation.position_limit_m;
  }
  for (std::size_t i = 1; i < references.size(); ++i) {
    EXPECT_LE(references[i].velocity().norm(), 0.5 + 1.0e-6);
  }
}

// SIM 2026-12-04 with the real set's 2.5 m clearance: a cable-aware fly-to
// from 2.17 m below a conductor (where a cable take-off or HoverByObject
// leaves the aircraft) to 3.0 m outward failed: "generated trajectory
// violates cable clearance". Geometry: the three perceived lines.
TEST(CableAwareTrajectoryPlannerTest, EscapeFromInsideTheClearanceReachesASafeGoal)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) {
    iii_drone_test::IsolatedInit();
  }
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_escape_test");
    auto config = std::make_shared<iii_drone::configuration::Configuration>(
      "cable-aware-escape-test",
      std::vector<iii_drone::configuration::configuration_entry_t>{
        {"/control/trajectory_generator/cable_aware_clearance_m", rclcpp::ParameterType::PARAMETER_DOUBLE},
        {"/control/trajectory_generator/cable_aware_grid_resolution_m", rclcpp::ParameterType::PARAMETER_DOUBLE},
        {"/control/trajectory_generator/cable_aware_grid_margin_m", rclcpp::ParameterType::PARAMETER_DOUBLE},
      },
      [](const std::string & name) {
        if (name.find("clearance") != std::string::npos) return rclcpp::Parameter(name, 2.5);
        if (name.find("resolution") != std::string::npos) return rclcpp::Parameter(name, 0.5);
        return rclcpp::Parameter(name, 3.0);
      });
    iii_drone::control::CableAwareTrajectoryPlanner planner(config, node.get());

    const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
    const auto identity = iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0.0F, 0.0F, 0.0F));
    const iii_drone::types::vector_t direction(0.0F, 1.0F, 0.0F);
    std::vector<iii_drone::adapters::SingleLineAdapter> lines;
    const std::vector<std::pair<int, iii_drone::types::point_t>> positions{
      {3, iii_drone::types::point_t(0.0F, 0.0F, 2.169F)},
      {1, iii_drone::types::point_t(1.523F, 0.0F, 7.076F)},
      {2, iii_drone::types::point_t(3.132F, 0.0F, 4.068F)},
      // The stored overview's fourth conductor, out of the camera's view.
      {4, iii_drone::types::point_t(3.15F, 0.0F, 0.30F)},
    };
    for (const auto & [id, position] : positions) {
      lines.emplace_back(stamp, "world", id, position, position, identity, true);
    }
    const iii_drone::adapters::PowerlineAdapter powerline(
      stamp, lines, iii_drone::types::createPlane(positions.front().second, direction));

    const iii_drone::types::point_t start(0.0F, 0.0F, 0.0F);
    const iii_drone::types::point_t goal(-3.026F, 0.0F, 2.169F);
    ASSERT_FALSE(planner.pointIsSafe(start, powerline));
    ASSERT_TRUE(planner.pointIsSafe(goal, powerline));
    const iii_drone::control::State start_state(
      start, iii_drone::types::vector_t::Zero(), 0.0, iii_drone::types::vector_t::Zero(),
      rclcpp::Time(100, 0, RCL_ROS_TIME));
    const iii_drone::control::Reference goal_reference(goal, 0.0);

    EXPECT_NO_THROW(planner.ComputeReferenceTrajectory(start_state, goal_reference, powerline, true));

    // Still settling after a take-off: the measured velocity seeds the
    // trajectory, whatever its direction.
    for (const auto & velocity : std::vector<iii_drone::types::vector_t>{
           {0.0F, 0.0F, 0.5F}, {0.0F, 0.0F, -0.5F}, {0.5F, 0.0F, 0.0F}, {-0.5F, 0.0F, 0.0F},
           {0.0F, 0.5F, 0.0F}, {0.3F, 0.3F, 0.3F}, {0.0F, 0.0F, 1.0F}, {1.0F, 0.0F, 0.5F}}) {
      const iii_drone::control::State moving_start(
        start, velocity, 0.0, iii_drone::types::vector_t::Zero(), rclcpp::Time(100, 0, RCL_ROS_TIME));
      try {
        planner.ComputeReferenceTrajectory(moving_start, goal_reference, powerline, true);
      } catch (const std::exception & error) {
        ADD_FAILURE() << "start velocity [" << velocity.transpose() << "]: " << error.what();
      }
    }

    // An escape may not go deeper than it started.
    const auto & line_3 = powerline.single_line_adapters().front();
    EXPECT_TRUE(planner.pointIsAllowedByTerminalException(
      iii_drone::types::point_t(-2.46F, 0.0F, 1.76F), start, powerline, line_3));
    EXPECT_FALSE(planner.pointIsAllowedByTerminalException(
      iii_drone::types::point_t(0.0F, 0.0F, 0.5F), start, powerline, line_3));
    EXPECT_FALSE(planner.pointIsSafeForPlanning(
      iii_drone::types::point_t(0.0F, 0.0F, 0.5F), powerline, start, goal, true, false));
  }
  if (initialized_here) {
    rclcpp::shutdown();
  }
}

TEST(CableAwareTrajectoryPlannerTest, AClearanceFailureNamesTheFirstUnsafeReference)
{
  iii_drone::control::CableAwareTrajectoryPlanner planner(nullptr, nullptr);
  const auto powerline = MakeSingleConductorPowerline(
    iii_drone::types::point_t(0.0F, 0.0F, 5.0F),
    iii_drone::types::vector_t(1.0F, 0.0F, 0.0F));
  const iii_drone::control::ReferenceTrajectory trajectory({
    iii_drone::control::Reference(iii_drone::types::point_t(0.0F, 0.0F, 0.0F), 0.0),
    iii_drone::control::Reference(iii_drone::types::point_t(0.0F, 0.0F, 4.5F), 0.0),
  });
  const auto description = planner.describeFirstUnsafeReference(
    trajectory, powerline,
    iii_drone::types::point_t(0.0F, 0.0F, 0.0F), iii_drone::types::point_t(0.0F, 0.0F, 4.5F),
    false, false);
  EXPECT_NE(description.find("from line 1"), std::string::npos) << description;
  EXPECT_NE(description.find("clearance 1.000 m"), std::string::npos) << description;
  // Enough digits to see a millimetre shortfall, and where the line runs.
  EXPECT_NE(description.find("is 0.50000 m from line 1 (required 0.99990 m"), std::string::npos)
    << description;
  EXPECT_NE(description.find("line 1 passes [0.0000, 0.0000, 5.0000] along [1.0000, 0.0000, 0]"),
    std::string::npos) << description;

  const iii_drone::control::ReferenceTrajectory safe({
    iii_drone::control::Reference(iii_drone::types::point_t(0.0F, 0.0F, 0.0F), 0.0),
    iii_drone::control::Reference(iii_drone::types::point_t(0.0F, 3.0F, 0.0F), 0.0),
  });
  EXPECT_EQ(planner.describeFirstUnsafeReference(
    safe, powerline,
    iii_drone::types::point_t(0.0F, 0.0F, 0.0F), iii_drone::types::point_t(0.0F, 3.0F, 0.0F),
    false, false), "no unsafe reference found");
}

// W7 2026-12-10: the deploy workflow's over-the-top staging goal lay 2.0 m
// above the top conductor, and its grid cell 0.12 m lower, inside the
// clearance. A* reaches the goal only through that cell, so every search
// exhausted its whole grid (10-11 s, "A* failed after 6303 expansions")
// before the deterministic detour. Such a goal now goes to the detour at once.
TEST(CableAwareTrajectoryPlannerTest, AGoalWhoseCellIsInsideTheClearanceGoesToTheDetourAtOnce)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_goal_cell_test");
    auto config = std::make_shared<iii_drone::configuration::Configuration>(
      "cable-aware-goal-cell-test",
      std::vector<iii_drone::configuration::configuration_entry_t>{
        {"/control/trajectory_generator/cable_aware_clearance_m", rclcpp::ParameterType::PARAMETER_DOUBLE},
        {"/control/trajectory_generator/cable_aware_grid_resolution_m", rclcpp::ParameterType::PARAMETER_DOUBLE},
        {"/control/trajectory_generator/cable_aware_grid_margin_m", rclcpp::ParameterType::PARAMETER_DOUBLE},
      },
      [](const std::string & name) {
        if (name.find("clearance") != std::string::npos) return rclcpp::Parameter(name, 2.0);
        if (name.find("resolution") != std::string::npos) return rclcpp::Parameter(name, 0.5);
        return rclcpp::Parameter(name, 3.0);
      });
    iii_drone::control::CableAwareTrajectoryPlanner planner(config, node.get());
    const auto powerline = MakeSingleConductorPowerline(
      iii_drone::types::point_t(0.0F, 0.0F, 5.1F), iii_drone::types::vector_t(1.0F, 0.0F, 0.0F));
    const iii_drone::types::point_t start(0.0F, -6.0F, 0.0F);
    // 2.1 m above the conductor; the grid (from z -3.0 in 0.5 m steps) puts
    // its cell at 7.0 m, 1.9 m above it.
    const iii_drone::types::point_t goal(0.0F, 0.0F, 7.2F);
    ASSERT_TRUE(planner.pointIsSafe(goal, powerline));
    ASSERT_FALSE(planner.pointIsSafe(iii_drone::types::point_t(0.0F, 0.0F, 7.0F), powerline));
    ASSERT_FALSE(planner.segmentIsSafe(start, goal, powerline));

    const auto started = std::chrono::steady_clock::now();
    std::vector<iii_drone::types::point_t> path;
    ASSERT_NO_THROW(path = planner.planAStarPath(start, goal, powerline));
    const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    // The detour, at once: a full search of this grid takes seconds.
    EXPECT_LE(path.size(), 6U);
    EXPECT_LT(elapsed_s, 1.0);
    ASSERT_GE(path.size(), 2U);
    EXPECT_TRUE(path.front().isApprox(start));
    EXPECT_TRUE(path.back().isApprox(goal));
    for (std::size_t i = 1; i < path.size(); ++i) {
      EXPECT_TRUE(planner.segmentIsSafe(path[i - 1], path[i], powerline)) << "segment " << i;
    }
  }
  if (initialized_here) rclcpp::shutdown();
}

namespace {

// The planner's parameters in the SIM and HIL parameter set (2026-12-12).
std::shared_ptr<iii_drone::configuration::Configuration> MakeStagingPlannerConfiguration(
  double clearance_m = 2.0, int max_astar_expansions = 50000)
{
  const std::vector<std::pair<std::string, double>> values{
    {"/control/trajectory_generator/cable_aware_clearance_m", clearance_m},
    {"/control/trajectory_generator/cable_aware_grid_resolution_m", 0.5},
    {"/control/trajectory_generator/cable_aware_grid_margin_m", 3.0},
    {"/control/trajectory_interpolator/interpolation_avg_velocity_m_s", 0.45},
    {"/control/trajectory_interpolator/interpolation_max_velocity_m_s", 0.45},
    {"/control/trajectory_interpolator/interpolation_max_up_velocity_m_s", 1.0},
    {"/control/trajectory_interpolator/interpolation_max_down_velocity_m_s", 0.8},
    {"/control/trajectory_interpolator/interpolation_max_acceleration_m_s2", 0.5},
    {"/control/dt", 0.2},
  };
  std::vector<iii_drone::configuration::configuration_entry_t> entries;
  for (const auto & [name, value] : values) {
    (void) value;
    entries.push_back({name, rclcpp::ParameterType::PARAMETER_DOUBLE});
  }
  const std::string expansions = "/control/trajectory_generator/cable_aware_max_astar_expansions";
  entries.push_back({expansions, rclcpp::ParameterType::PARAMETER_INTEGER});
  return std::make_shared<iii_drone::configuration::Configuration>(
    "cable-aware-staging-test", entries,
    [values, expansions, max_astar_expansions](const std::string & name) {
      if (name == expansions) return rclcpp::Parameter(name, max_astar_expansions);
      for (const auto & [key, value] : values) {
        if (key == name) return rclcpp::Parameter(name, value);
      }
      return rclcpp::Parameter(name, 0.0);
    });
}

// An independent check of a trajectory against the clearance: the exact
// closest approach of every straight piece between consecutive references
// to every conductor line (double precision, no sampling). A conductor the
// start lies inside the clearance of may be approached no closer than the
// start less the planner's 0.05 m escape allowance.
struct IndependentClearance {
  double worst_shortfall_m = 0.0;
  std::string where;
};

IndependentClearance IndependentlyMeasure(
  const iii_drone::control::ReferenceTrajectory & trajectory,
  const iii_drone::adapters::PowerlineAdapter & powerline,
  double clearance_m)
{
  Eigen::Vector3d direction = powerline.projection_plane().normal.cast<double>();
  direction.z() = 0.0;
  direction.normalize();
  const auto perpendicular = [&](const Eigen::Vector3d & v) {
    return Eigen::Vector3d(v - v.dot(direction) * direction);
  };
  const auto & references = trajectory.references();
  const Eigen::Vector3d start = references.front().position().cast<double>();
  IndependentClearance result;
  for (const auto & line : powerline.single_line_adapters()) {
    const Eigen::Vector3d p = line.position().cast<double>();
    const double start_distance = perpendicular(start - p).norm();
    const double required = start_distance < clearance_m
      ? std::min(clearance_m, start_distance - 0.05) : clearance_m;
    for (std::size_t i = 1; i < references.size(); ++i) {
      const Eigen::Vector3d a = references[i - 1].position().cast<double>();
      const Eigen::Vector3d b = references[i].position().cast<double>();
      const Eigen::Vector3d u = perpendicular(b - a);
      const Eigen::Vector3d w = perpendicular(a - p);
      const double uu = u.dot(u);
      const double s = uu > 1.0e-18 ? std::clamp(-u.dot(w) / uu, 0.0, 1.0) : 0.0;
      const double distance = (w + s * u).norm();
      if (required - distance > result.worst_shortfall_m) {
        result.worst_shortfall_m = required - distance;
        result.where = "segment " + std::to_string(i - 1) + "-" + std::to_string(i) +
          " is " + std::to_string(distance) + " m from line " + std::to_string(line.id()) +
          " (required " + std::to_string(required) + " m)";
      }
    }
  }
  return result;
}

// The stored overview of the SIM flight 2026-12-12_12-43-20Z (int2),
// recorded on /mission/powerline_overview_provider/stored_powerline_points
// and stored_powerline_pose: four conductors along yaw 1.3344 rad. Line 3
// is the one the failure named (2.55 m from the start).
iii_drone::adapters::PowerlineAdapter MakeRecordedSimOverview()
{
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
  const auto identity = iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0.0F, 0.0F, 0.0F));
  const std::vector<std::pair<int, iii_drone::types::point_t>> positions{
    {1, iii_drone::types::point_t(-0.038484811782836914F, -1.6553815603256226F, 9.152530670166016F)},
    {2, iii_drone::types::point_t(-1.609837532043457F, -1.2768751382827759F, 6.154105186462402F)},
    {3, iii_drone::types::point_t(1.454100251197815F, -2.0148942470550537F, 4.247544288635254F)},
    {4, iii_drone::types::point_t(-1.608066439628601F, -1.2772961854934692F, 2.3626317977905273F)},
  };
  std::vector<iii_drone::adapters::SingleLineAdapter> lines;
  for (const auto & [id, position] : positions) {
    lines.emplace_back(stamp, "world", id, position, position, identity, true);
  }
  const double yaw = 1.3344137604378503;
  return iii_drone::adapters::PowerlineAdapter(
    stamp, lines,
    iii_drone::types::createPlane(
      iii_drone::types::point_t(-0.9565141201019287F, -1.434240698814392F, 0.6065301895141602F),
      iii_drone::types::vector_t(
        static_cast<float>(std::cos(yaw)), static_cast<float>(std::sin(yaw)), 0.0F)));
}

}  // namespace

// SIM int2 2026-12-12_12-43-20Z (N78): the cable-aware staging fly-to
// (custom_operation.cable_aware_fly_to_position, the deploy workflow's) from
// the inspection take-off point to the staging target failed at once:
// "generated trajectory violates cable clearance: reference 21 of 77 at
// [1.32, -1.15, 2.28] is 2.00 m from line 3 (clearance 2.00 m)". The
// planner checked its A* edges at samples 0.25 m apart; between two samples
// an edge passed a hair closer to line 3 than the clearance, and the
// trajectory's references, at other places along that edge, found it.
TEST(CableAwareTrajectoryPlannerTest, RecordedSimStagingFromTheTakeOffPointPlansWithinItsOwnClearance)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_recorded_staging_test");
    iii_drone::control::CableAwareTrajectoryPlanner planner(MakeStagingPlannerConfiguration(), node.get());
    const auto powerline = MakeRecordedSimOverview();
    // The vehicle's position and velocity when the plan was requested (the
    // hold reference on /control/maneuver_controller/reference, 12:44:16.31Z)
    // and the dispatched target (custom_operation log).
    const iii_drone::control::State start_state(
      iii_drone::types::point_t(0.04657730832695961F, 0.011362613178789616F, 2.484280586242676F),
      iii_drone::types::vector_t(0.006242527160793543F, -0.0061272080056369305F, 0.001519756973721087F),
      -1.5711642503738403,
      iii_drone::types::vector_t::Zero(),
      rclcpp::Time(100, 0, RCL_ROS_TIME));
    const iii_drone::control::Reference goal_reference(
      iii_drone::types::point_t(4.875321622013821F, -4.387724253834537F, 1.6959560140367096F),
      -0.45517035433843755);

    iii_drone::control::ReferenceTrajectory trajectory;
    try {
      trajectory = planner.ComputeReferenceTrajectory(start_state, goal_reference, powerline, true);
    } catch (const std::exception & error) {
      FAIL() << error.what();
    }
    const auto measured = IndependentlyMeasure(planner.active_trajectory_, powerline, 2.0);
    EXPECT_LE(measured.worst_shortfall_m, 1.0e-6) << measured.where;
  }
  if (initialized_here) rclcpp::shutdown();
}

namespace {

iii_drone::adapters::PowerlineAdapter MakeConductors(
  const std::vector<iii_drone::types::point_t> & positions, double yaw)
{
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
  const auto identity = iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0.0F, 0.0F, 0.0F));
  std::vector<iii_drone::adapters::SingleLineAdapter> lines;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    lines.emplace_back(stamp, "world", static_cast<int>(i + 1), positions[i], positions[i], identity, true);
  }
  return iii_drone::adapters::PowerlineAdapter(
    stamp, lines,
    iii_drone::types::createPlane(
      positions.front(),
      iii_drone::types::vector_t(static_cast<float>(std::cos(yaw)), static_cast<float>(std::sin(yaw)), 0.0F)));
}

// Plans from start to goal and checks the outcome: a plan the planner
// returns keeps the clearance by an independent exact measurement, and a
// plan never fails its own validation.
void ExpectPlanKeepsItsOwnClearance(
  iii_drone::control::CableAwareTrajectoryPlanner & planner,
  const iii_drone::adapters::PowerlineAdapter & powerline,
  const iii_drone::types::point_t & start,
  const iii_drone::types::point_t & goal,
  double clearance_m,
  const std::string & label,
  int & planned)
{
  const iii_drone::control::State start_state(
    start, iii_drone::types::vector_t::Zero(), 0.0, iii_drone::types::vector_t::Zero(),
    rclcpp::Time(100, 0, RCL_ROS_TIME));
  const iii_drone::control::Reference goal_reference(goal, 0.3);
  try {
    planner.ComputeReferenceTrajectory(start_state, goal_reference, powerline, true);
  } catch (const std::exception & error) {
    const std::string what = error.what();
    // Every refusal carries its stable code: no path is PLANNER_NO_PATH.
    const auto * coded = dynamic_cast<const iii_drone::control::maneuver::CodedFailure *>(&error);
    EXPECT_NE(coded, nullptr) << label << ": " << what;
    if (coded && what.find("A* failed to find a cable-safe path") != std::string::npos) {
      EXPECT_EQ(coded->code(), iii_drone::control::maneuver::ReasonCode::PLANNER_NO_PATH) << label << ": " << what;
    }
    // Refusing an impossible request is fine; refusing its own plan is not.
    EXPECT_EQ(what.find("generated trajectory violates cable clearance"), std::string::npos)
      << label << ": " << what;
    EXPECT_EQ(what.find("exact"), std::string::npos) << label << ": " << what;
    return;
  }
  ++planned;
  const auto measured = IndependentlyMeasure(planner.active_trajectory_, powerline, clearance_m);
  EXPECT_LE(measured.worst_shortfall_m, iii_drone::control::cable_clearance::kValidationToleranceM)
    << label << ": " << measured.where;
}

}  // namespace

// Randomised paths that must pass conductors at the clearance: a start and
// a goal on either side of one to four conductors, so the plan hugs the
// clearance boundary. Before the exact edge measurement, one of 120 such
// plans of this seed (case 90) failed its own validation by millimetres;
// the 40 here keep the test short, the recorded geometry above is the
// deterministic regression.
TEST(CableAwareTrajectoryPlannerTest, RandomisedDetoursAroundConductorsAlwaysPassTheirOwnValidation)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_randomised_test");
    std::mt19937 random(20261212);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    int planned = 0;
    constexpr int kCases = 40;  // about 0.8 s each
    for (int c = 0; c < kCases; ++c) {
      const double clearance_m = c % 3 == 0 ? 2.5 : 2.0;
      iii_drone::control::CableAwareTrajectoryPlanner planner(
        MakeStagingPlannerConfiguration(clearance_m, 10000), node.get());
      const double yaw = 2.0 * M_PI * unit(random);
      const Eigen::Vector3d along(std::cos(yaw), std::sin(yaw), 0.0);
      const Eigen::Vector3d across(-std::sin(yaw), std::cos(yaw), 0.0);
      const int count = 1 + static_cast<int>(unit(random) * 4.0);
      std::vector<iii_drone::types::point_t> conductors;
      for (int k = 0; k < count; ++k) {
        const Eigen::Vector3d p = across * (-2.0 + 4.0 * unit(random)) +
          Eigen::Vector3d(0.0, 0.0, 3.0 + 6.0 * unit(random)) + along * (unit(random) - 0.5);
        conductors.emplace_back(p.cast<float>());
      }
      const auto powerline = MakeConductors(conductors, yaw);
      const double side = unit(random) < 0.5 ? -1.0 : 1.0;
      const Eigen::Vector3d start = across * (side * (6.0 + 3.0 * unit(random))) +
        along * (4.0 * unit(random) - 2.0) + Eigen::Vector3d(0.0, 0.0, 1.0 + 8.0 * unit(random));
      const Eigen::Vector3d goal = across * (-side * (6.0 + 3.0 * unit(random))) +
        along * (4.0 * unit(random) - 2.0) + Eigen::Vector3d(0.0, 0.0, 1.0 + 8.0 * unit(random));
      ExpectPlanKeepsItsOwnClearance(
        planner, powerline, start.cast<float>(), goal.cast<float>(), clearance_m,
        "case " + std::to_string(c), planned);
    }
    // Most cases have a path; the check is about the ones that do.
    EXPECT_GT(planned, kCases / 2);
  }
  if (initialized_here) rclcpp::shutdown();
}

// Paths that start or end exactly at the clearance: a target (or start) on
// the clearance itself, in single precision. The plan may come as close as
// such a terminal, never closer, and still passes its own validation.
TEST(CableAwareTrajectoryPlannerTest, TerminalsExactlyOnTheClearancePlanAndValidate)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_boundary_test");
    std::mt19937 random(424242);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    int planned = 0;
    int boundary_goals = 0;
    for (int c = 0; c < 80; ++c) {
      const double clearance_m = 2.0;
      iii_drone::control::CableAwareTrajectoryPlanner planner(
        MakeStagingPlannerConfiguration(clearance_m), node.get());
      const double yaw = 2.0 * M_PI * unit(random);
      const Eigen::Vector3d along(std::cos(yaw), std::sin(yaw), 0.0);
      const Eigen::Vector3d across(-std::sin(yaw), std::cos(yaw), 0.0);
      const Eigen::Vector3d conductor = Eigen::Vector3d(10.0 * unit(random) - 5.0, 10.0 * unit(random) - 5.0, 6.0);
      const auto powerline = MakeConductors({conductor.cast<float>()}, yaw);
      // A point exactly the clearance from the conductor, at a random angle
      // around it; and one well outside.
      const double angle = 2.0 * M_PI * unit(random);
      const Eigen::Vector3d on_boundary = conductor + along * (6.0 * unit(random) - 3.0) +
        clearance_m * (std::cos(angle) * across + std::sin(angle) * Eigen::Vector3d::UnitZ());
      const Eigen::Vector3d outside = conductor + along * (6.0 * unit(random) - 3.0) +
        (clearance_m + 3.0 + 4.0 * unit(random)) *
          (std::cos(angle + 1.0) * across + std::sin(angle + 1.0) * Eigen::Vector3d::UnitZ());
      const iii_drone::types::point_t boundary = on_boundary.cast<float>();
      if (!planner.pointIsSafe(boundary, powerline)) {
        continue;  // rounded inside: a target the planner refuses
      }
      ++boundary_goals;
      ExpectPlanKeepsItsOwnClearance(planner, powerline, outside.cast<float>(), boundary,
        clearance_m, "goal case " + std::to_string(c), planned);
      ExpectPlanKeepsItsOwnClearance(planner, powerline, boundary, outside.cast<float>(),
        clearance_m, "start case " + std::to_string(c), planned);
    }
    EXPECT_GT(boundary_goals, 20);
    // A terminal on the clearance is plannable (the detours reach it).
    EXPECT_GE(planned, (2 * boundary_goals * 9) / 10);
  }
  if (initialized_here) rclcpp::shutdown();
}

// W7 env3 2026-12-12 (N76): from the SIM's take-off point, inside the
// clearance of the lowest conductor, every staging failed 0.2 s in with "A*
// failed to find a cable-safe path", in one environment only. The search
// started from the start's grid-cell point, which (up to 0.43 m from the
// start, wherever the grid fell) can lie deeper inside the clearance than an
// escape allows; then the search ended at its first expansion, and every
// deterministic detour passed under another conductor. The search now
// starts from the exact start. Starts all around the recorded take-off point
// (the grid falls differently for each) plan.
TEST(CableAwareTrajectoryPlannerTest, EscapesFromAnywhereAroundTheTakeOffPointPlan)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_takeoff_escape_test");
    const auto powerline = MakeRecordedSimOverview();
    const iii_drone::control::Reference goal_reference(
      iii_drone::types::point_t(4.875321622013821F, -4.387724253834537F, 1.6959560140367096F),
      -0.45517035433843755);
    int inside = 0;
    int planned = 0;
    for (int ix = -2; ix <= 2; ++ix) {
      for (int iy = -2; iy <= 2; ++iy) {
        for (int iz = -1; iz <= 1; ++iz) {
          iii_drone::control::CableAwareTrajectoryPlanner planner(MakeStagingPlannerConfiguration(), node.get());
          const iii_drone::types::point_t start(
            0.0466F + 0.13F * static_cast<float>(ix), 0.0114F + 0.13F * static_cast<float>(iy),
            2.4843F + 0.17F * static_cast<float>(iz));
          if (planner.pointIsSafe(start, powerline)) continue;
          ++inside;
          ExpectPlanKeepsItsOwnClearance(
            planner, powerline, start, goal_reference.position(), 2.0,
            "start [" + std::to_string(start.x()) + ", " + std::to_string(start.y()) + ", " +
              std::to_string(start.z()) + "]", planned);
        }
      }
    }
    EXPECT_GT(inside, 50);
    EXPECT_EQ(planned, inside) << "a start inside the clearance gets a bounded exit path";
  }
  if (initialized_here) rclcpp::shutdown();
}

namespace {

// N79's SIM series (int2 2026-12-12, series 1 _14-42-34Z and series 2
// _14-59-38Z): the stored overviews, recorded on the series' overview step.
iii_drone::adapters::PowerlineAdapter MakeSeriesOverview(int series)
{
  const std::vector<iii_drone::types::point_t> positions = series == 1
    ? std::vector<iii_drone::types::point_t>{
        {-0.04966213053742063F, -1.658194151354921F, 9.226853370666504F},
        {-1.621014831031082F, -1.2796877388447785F, 6.228427886962891F},
        {1.4429229554728062F, -2.0177068292198377F, 4.321866989135742F},
        {-1.6192437396385935F, -1.2801087859417932F, 2.4369544982910156F}}
    : std::vector<iii_drone::types::point_t>{
        {-0.09352844436649849F, -1.6557047642503326F, 9.130080223083496F},
        {-1.6648811448601608F, -1.277198350847833F, 6.131654739379883F},
        {1.3990566412900651F, -2.0152174429628733F, 4.225093841552734F},
        {-1.6631100527603493F, -1.2776193979458537F, 2.340181350708008F}};
  return MakeConductors(positions, std::atan2(0.9721914529800415, 0.23418733477592468));
}

struct SeriesPair {
  const char * name;
  int series;
  iii_drone::types::point_t start;
  iii_drone::types::vector_t velocity;
  iii_drone::types::point_t goal;
  double yaw;
  // The planning time each recorded in SIM (the Debug -O0 planner, under
  // the SIM's load); 0 for the synthetic far crossings.
  double recorded_s;
};

// The slowest plans of the series (each crossing the corridor or flying over
// it) and the low crossing that went under the lowest conductor at ground
// level; the start is the vehicle's position when the plan was requested,
// the goal the dispatched target.
const std::vector<SeriesPair> & SeriesWorstCases()
{
  static const std::vector<SeriesPair> pairs{
    {"s1 to positive_side_low_beside_lowest", 1, {5.939736843109131F, 1.8228471279144287F, 7.0695343017578125F},
      {0.02936827763915062F, 0.10619151592254639F, 0.001036825473420322F}, {-4.237F, -1.037F, 2.497F}, 1.334, 3.4},
    {"s1 to_activation5_start_outside (plan 3)", 1, {7.640288352966309F, -1.1651583909988403F, 11.454511642456055F},
      {0.0023758509196341038F, -0.0005009721498936415F, -0.002575507154688239F}, {-3.079F, 1.839F, 2.517F}, -4.949, 7.249},
    {"s1 activation5_start_to_low_entry_side", 1, {-2.9649693965911865F, 1.7818305492401123F, 2.087169647216797F},
      {-0.015107451938092709F, -0.0013842397602275014F, 0.0807228535413742F}, {4.94F, -4.34F, 1.831F}, -0.443, 0.75},
    {"s1 random_1", 1, {4.022537708282471F, -1.9919581413269043F, 2.605487823486328F},
      {-0.01069263182580471F, 0.09105189889669418F, -0.00395286176353693F}, {-3.762F, 2.489F, 2.568F}, 1.334, 0.85},
    {"s1 random_3 (plan 3)", 1, {5.197030544281006F, -3.93613600730896F, 7.787054061889648F},
      {0.007601337973028421F, -0.005746310576796532F, 0.04765697196125984F}, {-5.124F, -0.337F, 4.225F}, 1.334, 7.801},
    {"s2 to_activation5_start_outside (plan 4)", 2, {8.109493255615234F, -1.0423539876937866F, 11.315807342529297F},
      {0.00156114692799747F, -0.0023763179779052734F, -0.0038151226472109556F}, {-3.121F, 1.849F, 2.42F}, -4.949, 7.4},
    {"s2 back_to_low_entry_side", 2, {-5.232587814331055F, -0.25243309140205383F, 4.200252532958984F},
      {-0.09693973511457443F, 0.05636147782206535F, 0.009054488502442837F}, {4.865F, -4.353F, 1.649F}, -0.447, 1.55},
    // 64 m across the corridor at 2.5 m (the floor sends it over the top)
    // and 64 m from above it on one side to low on the other.
    {"far low crossing", 1, {-19.621039628982544F, 25.298512428998947F, 2.5F},
      {0.0F, 0.0F, 0.0F}, {19.621039628982544F, -25.298512428998947F, 2.5F}, 0.0, 0.0},
    {"far top-to-low crossing", 1, {-28.98853302001953F, -13.589145690202713F, 11.5F},
      {0.0F, 0.0F, 0.0F}, {28.98853302001953F, 13.589145690202713F, 1.8F}, 0.0, 0.0},
  };
  return pairs;
}

}  // namespace

// N84 (2026-12-12): these crossings took 0.75 to 7.8 s to plan in SIM (the
// Debug runtime compiled the planner unoptimized) and the slow ones were
// planned again and again. Every one now plans in milliseconds, keeps its
// own clearance by an independent exact measurement, and never descends
// below the altitude floor (the SIM ground estimate 0 plus the 0.5 m
// minimum target altitude). The A* search sizes are deterministic.
TEST(CableAwareTrajectoryPlannerTest, RecordedSeriesWorstCasesPlanFastWithinTheirClearance)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_series_worst_cases_test");
    constexpr double kFloor = 0.5;
    for (const auto & pair : SeriesWorstCases()) {
      iii_drone::control::CableAwareTrajectoryPlanner planner(MakeStagingPlannerConfiguration(), node.get());
      const auto powerline = MakeSeriesOverview(pair.series);
      const iii_drone::control::State start_state(
        pair.start, pair.velocity, 0.0, iii_drone::types::vector_t::Zero(), rclcpp::Time(100, 0, RCL_ROS_TIME));
      const iii_drone::control::Reference goal_reference(pair.goal, pair.yaw);
      const auto started = std::chrono::steady_clock::now();
      try {
        planner.ComputeReferenceTrajectory(start_state, goal_reference, powerline, true, kFloor);
      } catch (const std::exception & error) {
        ADD_FAILURE() << pair.name << ": " << error.what();
        continue;
      }
      const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
      const auto & summary = planner.LastPlanSummary();
      const bool far = pair.recorded_s == 0.0;
      // About 0.015 s (recorded) and 0.12 s (far) on one workstation core;
      // the bounds leave room for a loaded test machine.
      EXPECT_LT(elapsed_s, far ? 2.0 : 0.5) << pair.name << ": " << summary.Describe();
      EXPECT_EQ(summary.path_kind, "section A*") << pair.name << ": " << summary.Describe();
      EXPECT_LE(summary.expansions, far ? 3000 : 1000) << pair.name << ": " << summary.Describe();
      EXPECT_TRUE(summary.succeeded);
      const auto measured = IndependentlyMeasure(planner.active_trajectory_, powerline, 2.0);
      EXPECT_LE(measured.worst_shortfall_m, iii_drone::control::cable_clearance::kValidationToleranceM)
        << pair.name << ": " << measured.where;
      const double floor = std::min<double>(kFloor, std::min(pair.start.z(), pair.goal.z()));
      for (const auto & reference : planner.active_trajectory_.references()) {
        ASSERT_GE(reference.position().z(), floor - 1.0e-4) << pair.name;
      }
    }
  }
  if (initialized_here) rclcpp::shutdown();
}

// N79 SIM series 1 (int2 2026-12-12_14-42-34Z): the crossing from the high
// negative side to the low positive side was planned under the lowest
// conductor (2.44 m up) down to z -0.06 m and flown to z 0.00 m, along the
// ground. The grid's bottom was 3 m below the lowest terminal or conductor.
// Now the path stays above the altitude floor, or above the lower terminal
// without one, and goes over the top instead.
TEST(CableAwareTrajectoryPlannerTest, TheAltitudeFloorKeepsALowCrossingOffTheGround)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_altitude_floor_test");
    const auto & pair = SeriesWorstCases().front();
    const auto powerline = MakeSeriesOverview(pair.series);
    const iii_drone::control::State start_state(
      pair.start, pair.velocity, 0.0, iii_drone::types::vector_t::Zero(), rclcpp::Time(100, 0, RCL_ROS_TIME));
    const iii_drone::control::Reference goal_reference(pair.goal, pair.yaw);
    for (const std::optional<double> floor : {std::optional<double>(0.5), std::optional<double>()}) {
      iii_drone::control::CableAwareTrajectoryPlanner planner(MakeStagingPlannerConfiguration(), node.get());
      ASSERT_NO_THROW(planner.ComputeReferenceTrajectory(start_state, goal_reference, powerline, true, floor));
      double lowest = std::numeric_limits<double>::infinity();
      for (const auto & reference : planner.active_trajectory_.references()) {
        lowest = std::min<double>(lowest, reference.position().z());
      }
      const double expected_floor = floor ? *floor : static_cast<double>(pair.goal.z());
      EXPECT_GE(lowest, expected_floor - 1.0e-4) << planner.LastPlanSummary().Describe();
      // The lowest conductor hangs 2.44 m up: no way under it above 0.5 m.
      EXPECT_GE(lowest, 2.0) << planner.LastPlanSummary().Describe();
      EXPECT_NEAR(planner.LastPlanSummary().floor_z_m,
        floor ? *floor : static_cast<double>(pair.goal.z()), 1.0e-5);
    }
  }
  if (initialized_here) rclcpp::shutdown();
}


namespace {

std::shared_ptr<iii_drone::configuration::Configuration> MakeLimitedPlannerConfiguration(double limit_s)
{
  auto base = MakeStagingPlannerConfiguration();
  const std::string limit_name = "/control/trajectory_generator/cable_aware_planning_time_limit_s";
  std::vector<iii_drone::configuration::configuration_entry_t> entries{
    {limit_name, rclcpp::ParameterType::PARAMETER_DOUBLE},
    {"/control/trajectory_generator/cable_aware_max_astar_expansions", rclcpp::ParameterType::PARAMETER_INTEGER}};
  for (const auto & name : {
         "/control/trajectory_generator/cable_aware_clearance_m",
         "/control/trajectory_generator/cable_aware_grid_resolution_m",
         "/control/trajectory_generator/cable_aware_grid_margin_m",
         "/control/trajectory_interpolator/interpolation_avg_velocity_m_s",
         "/control/trajectory_interpolator/interpolation_max_velocity_m_s",
         "/control/trajectory_interpolator/interpolation_max_acceleration_m_s2",
         "/control/dt"}) {
    entries.push_back({name, rclcpp::ParameterType::PARAMETER_DOUBLE});
  }
  return std::make_shared<iii_drone::configuration::Configuration>(
    "cable-aware-time-limit-test", entries, [base, limit_name, limit_s](const std::string & name) {
      if (name == limit_name) return rclcpp::Parameter(name, limit_s);
      return base->GetParameter(name);
    });
}

// A deterministic planning clock: every reading advances it by step (zero:
// frozen), and from reading jump_at on it is a second later.
struct FakePlanningClock {
  std::shared_ptr<int> readings = std::make_shared<int>(0);
  std::chrono::steady_clock::duration step{};
  int jump_at = std::numeric_limits<int>::max();

  iii_drone::control::CableAwareTrajectoryPlanner::PlanningClock clock() const {
    auto count = readings;
    const auto advance = step;
    const int jump = jump_at;
    return [count, advance, jump]() {
      const int reading = ++*count;
      auto now = std::chrono::steady_clock::time_point{} + (reading - 1) * advance;
      if (reading >= jump) now += std::chrono::seconds(1);
      return now;
    };
  }
};

}  // namespace

// The plan summary's thread CPU time ("CPU 0.002 s") is measured, not driven
// by the injected planning clock: it differs between runs (soak-p25-q,
// b7f40b3). Everything else in a failure message is deterministic under the
// fake clock, the wall time included. Replaces the one CPU figure; the count
// says whether it was there.
static std::string WithoutMeasuredCpuTime(const std::string & message, int * replaced = nullptr)
{
  static const std::regex cpu_time(R"(CPU -?[0-9]+\.[0-9]+ s)");
  if (replaced) {
    *replaced = static_cast<int>(std::distance(
      std::sregex_iterator(message.begin(), message.end(), cpu_time), std::sregex_iterator()));
  }
  return std::regex_replace(message, cpu_time, "CPU <measured> s");
}

TEST(CableAwareTrajectoryPlannerTest, TheMeasuredCpuTimeIsTheOnlyFieldTheDeterminismCheckIgnores)
{
  int replaced = 0;
  const std::string message =
    "planning exceeded its 0.002 s time limit [failed: A*, planned in 0.003 s (CPU 0.004 s, limit 0.0 s)]";
  EXPECT_EQ(WithoutMeasuredCpuTime(message, &replaced),
    "planning exceeded its 0.002 s time limit [failed: A*, planned in 0.003 s (CPU <measured> s, limit 0.0 s)]");
  EXPECT_EQ(replaced, 1);
  // A different wall time (fake-clock driven) still differs after normalising.
  EXPECT_NE(WithoutMeasuredCpuTime(message),
    WithoutMeasuredCpuTime("planning exceeded its 0.002 s time limit [failed: A*, planned in 0.004 s "
                           "(CPU 0.004 s, limit 0.0 s)]"));
}

// A plan that cannot finish within the planning time limit fails, naming the
// limit, its duration and where it was, instead of holding the vehicle for
// as long as the search takes. The clock is injected: every reading advances
// it 1 ms, so the 2 ms limit is passed at the same check on every run
// (2026-12-12: with the real clock and a 2 ms limit this raced the
// cross-section search, which plans this crossing in about 2 ms).
TEST(CableAwareTrajectoryPlannerTest, APlanBeyondItsTimeLimitFailsWithItsDuration)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_time_limit_test");
    const std::string limit_name = "/control/trajectory_generator/cable_aware_planning_time_limit_s";
    const auto & pair = SeriesWorstCases()[7];  // the far low crossing
    const auto powerline = MakeSeriesOverview(pair.series);
    const iii_drone::control::State start_state(
      pair.start, pair.velocity, 0.0, iii_drone::types::vector_t::Zero(), rclcpp::Time(100, 0, RCL_ROS_TIME));
    std::string first_failure;
    for (int run = 0; run < 3; ++run) {
      iii_drone::control::CableAwareTrajectoryPlanner planner(MakeLimitedPlannerConfiguration(0.002), node.get());
      FakePlanningClock fake;
      fake.step = std::chrono::milliseconds(1);
      planner.SetPlanningClock(fake.clock());
      try {
        planner.ComputeReferenceTrajectory(
          start_state, iii_drone::control::Reference(pair.goal, pair.yaw), powerline, true, 0.5);
        FAIL() << "a plan past its 2 ms limit succeeded: " << planner.LastPlanSummary().Describe();
      } catch (const std::exception & error) {
        const std::string what = error.what();
        EXPECT_NE(what.find("planning exceeded its 0.002 s time limit"), std::string::npos) << what;
        EXPECT_NE(what.find(limit_name), std::string::npos) << what;
        // The stable code survives the summary appended on the way out.
        const auto * coded = dynamic_cast<const iii_drone::control::maneuver::CodedFailure *>(&error);
        ASSERT_NE(coded, nullptr) << what;
        EXPECT_EQ(coded->code(), iii_drone::control::maneuver::ReasonCode::PLANNING_TIME_LIMIT);
        EXPECT_NE(what.find("after 0.002 s, during "), std::string::npos) << what;
        EXPECT_NE(what.find("failed:"), std::string::npos) << "the summary follows: " << what;
        // Deterministic but for the measured CPU time (the fake clock drives
        // the rest, the wall time and where the limit was passed included).
        int cpu_fields = 0;
        const std::string normalised = WithoutMeasuredCpuTime(what, &cpu_fields);
        EXPECT_EQ(cpu_fields, 1) << "the summary names its CPU time once: " << what;
        if (run == 0) first_failure = normalised; else EXPECT_EQ(normalised, first_failure) << "deterministic";
      }
      EXPECT_FALSE(planner.LastPlanSummary().succeeded);
      EXPECT_NEAR(planner.LastPlanSummary().wall_s, 0.003, 1.0e-9);
      EXPECT_FALSE(planner.has_active_trajectory_);
    }
  }
  if (initialized_here) rclcpp::shutdown();
}

// Every planning path checks the limit at its end: a plan whose clock passes
// the limit only after its last stage still fails, whether it went direct,
// through the cross-section search, the 3D search or a detour.
TEST(CableAwareTrajectoryPlannerTest, EveryPlanningPathFailsAPlanThatFinishedPastItsLimit)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_time_limit_paths_test");
    const auto series = MakeSeriesOverview(1);
    const auto & crossing = SeriesWorstCases()[0];
    struct Case {
      std::string name;
      iii_drone::adapters::PowerlineAdapter powerline;
      iii_drone::types::point_t start;
      iii_drone::types::point_t goal;
      bool section;
      std::string path_kind;
    };
    const std::vector<Case> cases{
      {"direct", series, {8.0F, -4.0F, 2.0F}, {9.0F, -3.0F, 2.5F}, true, "direct"},
      {"cross-section", series, crossing.start, crossing.goal, true, "section A*"},
      {"3D", series, crossing.start, crossing.goal, false, "A*"},
      // A goal whose grid cell lies inside the clearance goes to the detour.
      {"detour", MakeSingleConductorPowerline(iii_drone::types::point_t(0.0F, 0.0F, 5.1F),
        iii_drone::types::vector_t(1.0F, 0.0F, 0.0F)), {0.0F, -6.0F, 0.0F}, {0.0F, 0.0F, 7.2F}, false, "detour"},
    };
    for (const auto & item : cases) {
      const iii_drone::control::State start_state(
        item.start, iii_drone::types::vector_t::Zero(), 0.0, iii_drone::types::vector_t::Zero(),
        rclcpp::Time(100, 0, RCL_ROS_TIME));
      const iii_drone::control::Reference goal(item.goal, 0.0);
      // The plan with a frozen clock: how many readings it takes.
      iii_drone::control::CableAwareTrajectoryPlanner counted(MakeLimitedPlannerConfiguration(0.5), node.get());
      counted.section_search_enabled_ = item.section;
      FakePlanningClock frozen;
      counted.SetPlanningClock(frozen.clock());
      ASSERT_NO_THROW(counted.ComputeReferenceTrajectory(start_state, goal, item.powerline, true, -10.0))
        << item.name;
      ASSERT_EQ(counted.LastPlanSummary().path_kind, item.path_kind) << item.name;
      const int readings = *frozen.readings;
      ASSERT_GE(readings, 3) << item.name;
      // The same plan, its clock past the limit from its second-to-last
      // reading on (the end check; the last is the summary's duration).
      iii_drone::control::CableAwareTrajectoryPlanner late(MakeLimitedPlannerConfiguration(0.5), node.get());
      late.section_search_enabled_ = item.section;
      FakePlanningClock jumping;
      jumping.jump_at = readings - 1;
      late.SetPlanningClock(jumping.clock());
      try {
        late.ComputeReferenceTrajectory(start_state, goal, item.powerline, true, -10.0);
        ADD_FAILURE() << item.name << ": a plan that finished past its limit succeeded";
      } catch (const std::exception & error) {
        const std::string what = error.what();
        EXPECT_NE(what.find("planning exceeded its 0.5 s time limit"), std::string::npos) << item.name << ": " << what;
        EXPECT_NE(what.find("during the end of planning"), std::string::npos) << item.name << ": " << what;
      }
      EXPECT_FALSE(late.LastPlanSummary().succeeded) << item.name;
      EXPECT_FALSE(late.has_active_trajectory_) << item.name;
    }
  }
  if (initialized_here) rclcpp::shutdown();
}

namespace {

// The 12-08 HCA line's stored overview (flight-data/real/overviews/
// powerline_overview.yaml, captured 2026-12-08T14:12Z): four conductors
// 18.6 to 25.5 m above the capture origin, along (east, north) =
// (-0.9707, 0.2401), in local east-north-up metres from the capture origin.
iii_drone::adapters::PowerlineAdapter MakeRealHcaOverview()
{
  return MakeConductors({
      {-8.735F, -4.516F, 22.422F}, {-7.886F, -1.083F, 20.739F},
      {-8.681F, -4.299F, 18.565F}, {-8.444F, -3.338F, 25.542F}},
    std::atan2(0.2401156723499298, -0.970744252204895));
}

// A point of a corridor given by its unit along direction: cross-corridor,
// along-corridor and height.
iii_drone::types::point_t CorridorPoint(double along_x, double along_y, double cross, double along, double z)
{
  return iii_drone::types::point_t(
    static_cast<float>(cross * -along_y + along * along_x),
    static_cast<float>(cross * along_x + along * along_y),
    static_cast<float>(z));
}

std::shared_ptr<iii_drone::configuration::Configuration> MakeRealPlannerConfiguration()
{
  return MakeStagingPlannerConfiguration(2.5, 50000);
}

struct LongCrossing {
  std::string name;
  bool real;
  iii_drone::types::point_t start;
  iii_drone::types::point_t goal;
};

std::vector<LongCrossing> LongCrossings()
{
  std::vector<LongCrossing> cases;
  const double sx = 0.23418733477592468, sy = 0.9721914529800415;  // the SIM corridor
  for (const double length : {100.0, 150.0, 200.0}) {
    const std::string l = std::to_string(static_cast<int>(length));
    cases.push_back({"SIM low crossing " + l + " m", false,
      CorridorPoint(sx, sy, length / 2, 0.3 * length, 2.5), CorridorPoint(sx, sy, -length / 2, -0.3 * length, 2.5)});
    cases.push_back({"SIM top-to-low crossing " + l + " m", false,
      CorridorPoint(sx, sy, length / 2, -0.3 * length, 11.5), CorridorPoint(sx, sy, -length / 2, 0.3 * length, 1.8)});
    cases.push_back({"SIM along the corridor " + l + " m", false,
      CorridorPoint(sx, sy, 6, -length / 2, 7.0), CorridorPoint(sx, sy, -7, length / 2, 5.0)});
  }
  const double rx = -0.970744252204895, ry = 0.2401156723499298;  // the 12-08 line
  cases.push_back({"real crossing at conductor height 110 m", true,
    CorridorPoint(rx, ry, -50, 0, 22), CorridorPoint(rx, ry, 60, 0, 22)});
  cases.push_back({"real crossing at conductor height 200 m, 100 m along", true,
    CorridorPoint(rx, ry, -90, -50, 23), CorridorPoint(rx, ry, 110, 50, 23)});
  cases.push_back({"real crossing at conductor height, 300 m along", true,
    CorridorPoint(rx, ry, -20, -150, 22), CorridorPoint(rx, ry, 25, 150, 22)});
  cases.push_back({"real high-to-low diagonal 200 m", true,
    CorridorPoint(rx, ry, -80, -60, 24), CorridorPoint(rx, ry, 80, 60, 5)});
  return cases;
}

}  // namespace

// N84 scale (2026-12-12): the 3D A* grows with the box around start, goal
// and conductors. A 64 m SIM crossing used 36,500 of its 50,000 expansions;
// at 100 to 300 m, and across the real 12-08 line at conductor height, it ran
// out and the plan failed or fell back to the fixed side detours. The
// conductors are infinite parallel lines, so a shortest path is a shortest
// path in the corridor's cross-section, lifted along it: the cross-section
// search does not grow with the along-corridor distance. Every crossing plans
// in milliseconds, keeps its clearance by an independent exact measurement and
// stays above the altitude floor.
TEST(CableAwareTrajectoryPlannerTest, LongCrossingsPlanInTheCrossSectionWithinTheirClearance)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_long_crossings_test");
    int three_d_failures = 0;
    for (const auto & crossing : LongCrossings()) {
      const double clearance = crossing.real ? 2.5 : 2.0;
      const double floor = crossing.real ? 1.0 : 0.5;
      const auto powerline = crossing.real ? MakeRealHcaOverview() : MakeSeriesOverview(1);
      const iii_drone::control::State start_state(
        crossing.start, iii_drone::types::vector_t::Zero(), 0.0, iii_drone::types::vector_t::Zero(),
        rclcpp::Time(100, 0, RCL_ROS_TIME));
      const iii_drone::control::Reference goal_reference(crossing.goal, 0.0);
      iii_drone::control::CableAwareTrajectoryPlanner planner(
        crossing.real ? MakeRealPlannerConfiguration() : MakeStagingPlannerConfiguration(), node.get());
      const auto started = std::chrono::steady_clock::now();
      try {
        planner.ComputeReferenceTrajectory(start_state, goal_reference, powerline, true, floor);
      } catch (const std::exception & error) {
        ADD_FAILURE() << crossing.name << ": " << error.what();
        continue;
      }
      const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
      const auto & summary = planner.LastPlanSummary();
      // About 0.015 s on one workstation core, 0.065 s on the Pi 5 estimate.
      EXPECT_LT(elapsed_s, 1.0) << crossing.name << ": " << summary.Describe();
      EXPECT_TRUE(summary.path_kind == "section A*" || summary.path_kind == "direct")
        << crossing.name << ": " << summary.Describe();
      EXPECT_LE(summary.expansions, 10000) << crossing.name << ": " << summary.Describe();
      const auto measured = IndependentlyMeasure(planner.active_trajectory_, powerline, clearance);
      EXPECT_LE(measured.worst_shortfall_m, iii_drone::control::cable_clearance::kValidationToleranceM)
        << crossing.name << ": " << measured.where;
      const double lowest_allowed = std::min<double>(floor, std::min(crossing.start.z(), crossing.goal.z()));
      for (const auto & reference : planner.active_trajectory_.references()) {
        ASSERT_GE(reference.position().z(), lowest_allowed - 1.0e-4) << crossing.name;
      }
      // The 3D search alone, for the record: it runs out on most of these.
      iii_drone::control::CableAwareTrajectoryPlanner three_d(
        crossing.real ? MakeRealPlannerConfiguration() : MakeStagingPlannerConfiguration(), node.get());
      three_d.section_search_enabled_ = false;
      try {
        three_d.ComputeReferenceTrajectory(start_state, goal_reference, powerline, true, floor);
        if (three_d.LastPlanSummary().path_kind == "detour") ++three_d_failures;
      } catch (const std::exception &) {
        ++three_d_failures;
      }
    }
    EXPECT_GE(three_d_failures, 6) << "the 3D search was expected to run out on the long crossings";
  }
  if (initialized_here) rclcpp::shutdown();
}

// A start inside a conductor's clearance (below it, after a cable take-off)
// escapes in its own cross-section before the along-corridor travel starts,
// so the escape stays within its along-corridor allowance on a long flight.
TEST(CableAwareTrajectoryPlannerTest, ALongFlightFromInsideTheClearanceEscapesBeforeItTravels)
{
  const bool initialized_here = !rclcpp::ok();
  if (initialized_here) iii_drone_test::IsolatedInit();
  {
    auto node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("cable_aware_long_escape_test");
    const auto powerline = MakeSeriesOverview(1);
    const double sx = 0.23418733477592468, sy = 0.9721914529800415;
    // The SIM take-off point, 1.35 m below and beside conductor 4.
    const iii_drone::types::point_t start(0.034F, -0.0005F, 2.095F);
    const iii_drone::types::point_t goal = CorridorPoint(sx, sy, -12.0, 150.0, 2.0);
    iii_drone::control::CableAwareTrajectoryPlanner planner(MakeStagingPlannerConfiguration(), node.get());
    ASSERT_FALSE(planner.pointIsSafe(start, powerline));
    const iii_drone::control::State start_state(
      start, iii_drone::types::vector_t::Zero(), 0.0, iii_drone::types::vector_t::Zero(),
      rclcpp::Time(100, 0, RCL_ROS_TIME));
    ASSERT_NO_THROW(planner.ComputeReferenceTrajectory(
      start_state, iii_drone::control::Reference(goal, 0.0), powerline, true, 0.5))
      << planner.LastPlanSummary().Describe();
    EXPECT_EQ(planner.LastPlanSummary().path_kind, "section A*") << planner.LastPlanSummary().Describe();
    const auto measured = IndependentlyMeasure(planner.active_trajectory_, powerline, 2.0);
    EXPECT_LE(measured.worst_shortfall_m, iii_drone::control::cable_clearance::kValidationToleranceM)
      << measured.where;
  }
  if (initialized_here) rclcpp::shutdown();
}
