#include <gtest/gtest.h>

#include <chrono>

#define private public
#include <iii_drone_core/control/cable_aware_trajectory_planner.hpp>
#undef private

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
  EXPECT_NE(description.find("line 1"), std::string::npos) << description;
  EXPECT_NE(description.find("clearance 1.00 m"), std::string::npos) << description;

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
