#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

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
