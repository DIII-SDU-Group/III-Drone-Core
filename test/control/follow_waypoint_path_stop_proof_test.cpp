#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <chrono>
#include <limits>
#include <memory>
#include <optional>
#include <thread>

#define private public
#include <iii_drone_core/control/maneuver/follow_waypoint_path_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/hover_maneuver_server.hpp>
#include "../ros_test_isolation.hpp"
#undef private

using iii_drone::control::ControlledCancellationConfig;
using iii_drone::control::State;
using iii_drone::control::maneuver::WaypointPathTerminalStopProof;
using iii_drone::types::point_t;
using iii_drone::types::vector_t;

namespace {

State measured(double speed, double yaw_rate) {
    return State(
        point_t(1.0, 2.0, 3.0),
        vector_t(speed, 0.0, 0.0),
        0.0,
        vector_t(0.0, 0.0, yaw_rate)
    );
}

}  // namespace

namespace {

constexpr char kPathRequest[] =
    "mri1-00000000000000010000000000000001-0000000000000001";

struct PathServerFixture {
    bool initialized_here = !rclcpp::ok();
    std::unique_ptr<rclcpp_lifecycle::LifecycleNode> node;
    iii_drone::configuration::Configuration::SharedPtr config;
    iii_drone::control::CombinedDroneAwarenessHandler::SharedPtr awareness;
    std::shared_ptr<iii_drone::control::maneuver::HoverManeuverServer> hover;
    std::shared_ptr<iii_drone::control::maneuver::FollowWaypointPathManeuverServer> path;
    uint64_t sample_us = 1'000'000;

    PathServerFixture() {
        if (initialized_here) iii_drone_test::IsolatedInit();
        node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("fwp_terminal_server_test");
        config = std::make_shared<iii_drone::configuration::Configuration>(
            "fwp-terminal-server-test",
            std::vector<iii_drone::configuration::configuration_entry_t>{
                {"/control/maneuver_controller/reached_position_euclidean_distance_threshold",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/control/maneuver_controller/reached_yaw_error_threshold",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/control/maneuver_controller/controlled_cancel_max_jerk_m_s3",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/control/maneuver_controller/controlled_cancel_settle_time_s",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/control/maneuver_controller/fly_to_position_blend_radius",
                    rclcpp::ParameterType::PARAMETER_DOUBLE},
                {"/tf/world_frame_id", rclcpp::ParameterType::PARAMETER_STRING},
            },
            [](const std::string & name) {
                if (name == "/tf/world_frame_id")
                    return rclcpp::Parameter(name, std::string("world"));
                if (name.find("blend_radius") != std::string::npos)
                    return rclcpp::Parameter(name, 1.0);
                if (name.find("reached_position") != std::string::npos)
                    return rclcpp::Parameter(name, 0.1);
                if (name.find("settle_time") != std::string::npos)
                    return rclcpp::Parameter(name, 0.2);
                if (name.find("max_deceleration") != std::string::npos ||
                    name.find("max_yaw_deceleration") != std::string::npos)
                    return rclcpp::Parameter(name, 0.5);
                if (name.find("max_jerk") != std::string::npos)
                    return rclcpp::Parameter(name, 1.0);
                return rclcpp::Parameter(name, 0.08);
            });
        awareness = std::make_shared<iii_drone::control::CombinedDroneAwarenessHandler>(
            config, std::make_shared<tf2_ros::Buffer>(node->get_clock()), node.get());
        awareness->vehicle_status_adapter_history_ = std::make_shared<
            iii_drone::utils::History<iii_drone::adapters::px4::VehicleStatusAdapter>>(1);
        awareness->vehicle_odometry_adapter_history_ = std::make_shared<
            iii_drone::utils::History<iii_drone::adapters::px4::VehicleOdometryAdapter>>(1);
        awareness->vehicle_status_adapter_history_->Store(
            iii_drone::adapters::px4::VehicleStatusAdapter(px4_msgs::msg::VehicleStatus{}));
        px4_msgs::msg::VehicleOdometry odometry;
        odometry.pose_frame = iii_drone::adapters::px4::POSE_FRAME_LOCAL_NED;
        odometry.velocity_frame = iii_drone::adapters::px4::VELOCITY_FRAME_LOCAL_NED;
        odometry.q[0] = 1.0F;
        awareness->vehicle_odometry_adapter_history_->Store(
            iii_drone::adapters::px4::VehicleOdometryAdapter(odometry));
        hover = std::make_shared<iii_drone::control::maneuver::HoverManeuverServer>(
            node.get(), awareness, "hover", 1, 1, false);
        path = std::make_shared<iii_drone::control::maneuver::FollowWaypointPathManeuverServer>(
            node.get(), awareness, "follow_waypoint_path", 1, 1, config);
        path->registered_maneuvers_[iii_drone::control::maneuver::MANEUVER_TYPE_HOVER] = hover;
        iii_drone::control::maneuver::Maneuver maneuver(
            iii_drone::control::maneuver::MANEUVER_TYPE_FOLLOW_WAYPOINT_PATH, {});
        maneuver.request_identity_ = kPathRequest;
        auto params = std::make_shared<iii_drone::control::maneuver::follow_waypoint_path_maneuver_params_t>();
        maneuver.maneuver_params_ = params;
        path->current_maneuver_.Store(maneuver);
    }

    ~PathServerFixture() {
        path.reset();
        hover.reset();
        awareness.reset();
        node.reset();
        if (initialized_here) rclcpp::shutdown();
    }

    // The vehicle state hasSucceeded reads (GetState), with a body yaw rate.
    void vehicle(double yaw_rate_rad_s, double speed_m_s = 0.0) {
        px4_msgs::msg::VehicleOdometry odometry;
        odometry.pose_frame = iii_drone::adapters::px4::POSE_FRAME_LOCAL_NED;
        odometry.velocity_frame = iii_drone::adapters::px4::VELOCITY_FRAME_LOCAL_NED;
        odometry.q[0] = 1.0F;
        odometry.velocity[0] = static_cast<float>(speed_m_s);
        odometry.angular_velocity[2] = static_cast<float>(yaw_rate_rad_s);
        awareness->vehicle_odometry_adapter_history_->Store(
            iii_drone::adapters::px4::VehicleOdometryAdapter(odometry));
    }

    // Plans a one-waypoint path ending at the vehicle's pose, already past
    // its planned end, and starts its terminal hold.
    iii_drone::control::maneuver::Maneuver arriveAtEnd(std::optional<double> final_yaw = std::nullopt) {
        const auto pose = awareness->GetState();
        iii_drone::control::WaypointPathWaypoint destination;
        destination.position = pose.position();
        destination.yaw = final_yaw.value_or(pose.yaw());
        destination.transition = iii_drone::control::WaypointTransition::Stop;
        path->plan_ = path->planner_.plan(
            iii_drone::control::Reference(pose.position() - point_t(1.0F, 0.0F, 0.0F), pose.yaw()),
            {destination}, false, 0, iii_drone::control::WaypointPathConstraints{});
        path->execution_start_time_ = node->now() -
            rclcpp::Duration::from_seconds(path->plan_.prefixDurationS() + 0.1);
        path->active_repeat_ = false;
        sample(pose.position());
        path->computeReference(State());
        return path->current_maneuver_.Load();
    }

    void sample(const point_t & position = point_t::Zero()) {
        iii_drone::control::MeasuredOdometrySnapshot measured;
        measured.state = State(position, vector_t(0.24F, 0.0F, 0.0F), 0.0,
            vector_t::Zero(), node->now());
        measured.receipt_stamp = node->now();
        measured.source_sample_timestamp_us = sample_us;
        sample_us += 50'000;
        awareness->measured_odometry_.Store(
            std::optional<iii_drone::control::MeasuredOdometrySnapshot>(measured));
    }
};

}  // namespace

TEST(FollowWaypointPathStopProofTest, MovingAtTargetCannotCompleteAndDwellStartsAfterStop) {
    WaypointPathTerminalStopProof proof;
    ControlledCancellationConfig config;
    config.velocity_threshold_m_s = 0.08;
    config.yaw_rate_threshold_rad_s = 0.08;
    config.settle_time_s = 0.2;
    const auto start = WaypointPathTerminalStopProof::Clock::time_point{};

    EXPECT_FALSE(proof.observe(false, measured(0.0, 0.0), config, start));
    EXPECT_FALSE(proof.observe(true, measured(0.09, 0.0), config, start + std::chrono::seconds(1)));
    EXPECT_FALSE(proof.observe(true, measured(0.0, 0.09), config, start + std::chrono::seconds(2)));
    EXPECT_FALSE(proof.observe(true, measured(0.08, 0.08), config, start + std::chrono::seconds(3)));
    EXPECT_FALSE(proof.observe(true, measured(0.08, 0.08), config, start + std::chrono::milliseconds(3199)));
    EXPECT_TRUE(proof.observe(true, measured(0.08, 0.08), config, start + std::chrono::milliseconds(3200)));
}

TEST(FollowWaypointPathStopProofTest, AnyViolationOrNewExecutionRestartsDwell) {
    WaypointPathTerminalStopProof proof;
    ControlledCancellationConfig config;
    config.settle_time_s = 0.2;
    const auto start = WaypointPathTerminalStopProof::Clock::time_point{};
    const auto at = [&](int milliseconds, bool terminal, const State & state) {
        return proof.observe(
            terminal, state, config, start + std::chrono::milliseconds(milliseconds)
        );
    };

    EXPECT_FALSE(at(0, true, measured(0.0, 0.0)));
    EXPECT_FALSE(at(100, false, measured(0.0, 0.0)));  // Pose or planned duration violated.
    EXPECT_FALSE(at(200, true, measured(0.0, 0.0)));
    EXPECT_FALSE(at(300, true, measured(std::numeric_limits<double>::quiet_NaN(), 0.0)));
    EXPECT_FALSE(at(400, true, measured(0.0, 0.0)));
    EXPECT_FALSE(at(500, true, measured(0.0, std::numeric_limits<double>::infinity())));
    EXPECT_FALSE(at(600, true, measured(0.0, 0.0)));
    EXPECT_FALSE(at(700, true, measured(0.09, 0.0)));
    EXPECT_FALSE(at(800, true, measured(0.0, 0.0)));
    EXPECT_TRUE(at(1000, true, measured(0.0, 0.0)));

    proof.reset();  // New path or rebase.
    EXPECT_FALSE(at(1100, true, measured(0.0, 0.0)));
    EXPECT_FALSE(at(1299, true, measured(0.0, 0.0)));
    EXPECT_TRUE(at(1300, true, measured(0.0, 0.0)));
}

TEST(FollowWaypointPathTerminalServer, CompletesLikeFlyToPositionOnArrivalAndShortSettle) {
    PathServerFixture fixture;
    fixture.vehicle(0.0);
    auto maneuver = fixture.arriveAtEnd();
    ASSERT_TRUE(fixture.path->terminal_hold_);
    EXPECT_EQ(fixture.hover->terminalHoldBinding().request_identity, kPathRequest);
    const auto planned_end = fixture.path->plan_.prefix.references.back();
    EXPECT_LE(planned_end.velocity().norm(), 1.0e-5);
    EXPECT_LE(std::abs(planned_end.yaw_rate()), 1.0e-5);

    // No rest handshake: arrival within the thresholds plus the 0.2 s settle.
    const auto start = std::chrono::steady_clock::now();
    bool complete = false;
    while (!complete && std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        fixture.sample();
        fixture.path->computeReference(State());
        complete = fixture.path->hasSucceeded(maneuver);
    }
    EXPECT_TRUE(complete);
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
    // The hold keeps tracking, as after FlyToPosition; the successor
    // hand-off quiesces it.
    EXPECT_EQ(fixture.path->terminal_hold_->phase(),
        iii_drone::control::maneuver::TerminalTrackingHold::Phase::Tracking);
}

TEST(FollowWaypointPathTerminalServer, NoisyRecordedYawRateCompletesPromptly) {
    // Field 2026-12-08: settled under the cable within 0.2 m and 0.04 rad,
    // the EKF yaw rate was above 0.08 rad/s in 17-25 % of the samples. The
    // instantaneous gate held the spline 10-15 s; the windowed mean settles.
    PathServerFixture fixture;
    fixture.vehicle(0.0);
    auto maneuver = fixture.arriveAtEnd();
    // Deterministic noise around zero: every fifth sample +-0.12 rad/s
    // (20 % above 0.08), the others alternating +-0.04 rad/s.
    const double pattern[] = {0.04, -0.12, -0.04, 0.04, 0.12, -0.04, 0.04, -0.04, 0.12, -0.04,
        0.04, -0.12, -0.04, 0.04, -0.04};
    const auto start = std::chrono::steady_clock::now();
    bool complete = false;
    int tick = 0;
    while (!complete && std::chrono::steady_clock::now() - start < std::chrono::seconds(3)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        fixture.vehicle(pattern[tick++ % 15]);
        fixture.sample();
        fixture.path->computeReference(State());
        complete = fixture.path->hasSucceeded(maneuver);
    }
    EXPECT_TRUE(complete);
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
}

TEST(FollowWaypointPathTerminalServer, SustainedYawRotationDoesNotComplete) {
    PathServerFixture fixture;
    fixture.vehicle(0.0);
    auto maneuver = fixture.arriveAtEnd();
    bool complete = false;
    for (int tick = 0; tick < 30 && !complete; ++tick) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        fixture.vehicle(tick % 2 == 0 ? 0.11 : 0.13);
        fixture.sample();
        fixture.path->computeReference(State());
        complete = fixture.path->hasSucceeded(maneuver);
    }
    EXPECT_FALSE(complete);
    EXPECT_GT(std::abs(fixture.path->terminal_stop_proof_.filteredYawRateRadS()), 0.08);
}

TEST(FollowWaypointPathTerminalServer, FinalYawReplacesTheLastWaypointYaw) {
    PathServerFixture fixture;
    iii_drone::control::maneuver::follow_waypoint_path_maneuver_params_t params;
    params.frame_id = "world";
    params.waypoints.resize(2);
    params.waypoints[0].yaw = 0.25F;
    params.waypoints[1].yaw = 0.25F;
    params.use_final_yaw = true;
    params.final_yaw = 1.2F;
    const auto waypoints = fixture.path->transformWaypoints(params);
    ASSERT_EQ(waypoints.size(), 2U);
    EXPECT_NEAR(waypoints[0].yaw, 0.25, 1.0e-6);
    EXPECT_NEAR(waypoints[1].yaw, 1.2, 1.0e-6);
}

TEST(FollowWaypointPathCancellationServer, MovingPathStopRetainsAckedFiniteRest) {
    PathServerFixture fixture;
    const iii_drone::control::Reference moving(
        point_t::Zero(), 0.0, vector_t(0.2F, 0.0F, 0.0F), 0.0,
        vector_t::Zero(), 0.0);
    ControlledCancellationConfig config;
    fixture.path->controlled_stop_trajectory_.emplace(moving, config.limits);
    fixture.path->controlled_stop_start_time_ = fixture.path->streamNow() -
        std::chrono::seconds(10);
    const auto rest = fixture.path->controlled_stop_trajectory_->terminalReference(
        fixture.node->now());
    EXPECT_TRUE(rest.position().allFinite());
    EXPECT_NEAR(rest.velocity().norm(), 0.0, 1.0e-6);
    bool applied = false;
    fixture.path->RegisterAppliedRestReferenceCallback(
        [&applied, &rest](const std::string & owner,
            const iii_drone::control::Reference & candidate) {
            return applied && owner == kPathRequest &&
                (candidate.position() - rest.position()).norm() < 1.0e-6;
        });
    fixture.sample();
    EXPECT_FALSE(fixture.path->controlledCancellationComplete(config));
    applied = true;
    bool complete = false;
    for (int tick = 0; tick < 27 && !complete; ++tick) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        fixture.sample();
        complete = fixture.path->controlledCancellationComplete(config);
    }
    EXPECT_TRUE(complete);  // A .24 m/s biased velocity does not block measured-position proof.
    ASSERT_TRUE(fixture.path->terminal_hold_);
    EXPECT_TRUE(fixture.path->terminal_hold_->isQuiescent());
    EXPECT_EQ(fixture.hover->terminalHoldBinding().request_identity, kPathRequest);
    EXPECT_FALSE(fixture.path->controlledCancellationFailure());
}

// int-fix3g: the controlled stop is flown and completed in the node's ROS
// time (sim time under use_sim_time), not in wall time: at 0.3x SIM speed a
// wall-clock stop would finish 3x early relative to the vehicle.
TEST(FollowWaypointPathCancellationServer, ControlledStopRunsInTheSlowedSimClock) {
    PathServerFixture fixture;
    rcl_clock_t * clock = fixture.node->get_clock()->get_clock_handle();
    int64_t sim_ns = fixture.node->now().nanoseconds();
    ASSERT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(clock, sim_ns), RCL_RET_OK);
    const iii_drone::control::Reference moving(
        point_t::Zero(), 0.0, vector_t(0.2F, 0.0F, 0.0F), 0.0,
        vector_t::Zero(), 0.0);
    ControlledCancellationConfig config;
    fixture.path->controlled_stop_trajectory_.emplace(moving, config.limits);
    fixture.path->controlled_stop_start_time_ = fixture.path->streamNow();
    const double duration_s = fixture.path->controlled_stop_trajectory_->durationS();
    ASSERT_GT(duration_s, 0.0);

    // The whole stop duration passes in wall time, 0.3x of it in sim time.
    std::this_thread::sleep_for(std::chrono::duration<double>(duration_s + 0.05));
    sim_ns += static_cast<int64_t>(0.3 * duration_s * 1.0e9);
    ASSERT_EQ(rcl_set_ros_time_override(clock, sim_ns), RCL_RET_OK);
    // Still braking: the stop sampled at 0.3x of its duration, not at its end.
    EXPECT_GT(fixture.path->computeManagedReference(iii_drone::control::State()).velocity().norm(), 0.01);

    sim_ns += static_cast<int64_t>(0.75 * duration_s * 1.0e9);
    ASSERT_EQ(rcl_set_ros_time_override(clock, sim_ns), RCL_RET_OK);
    EXPECT_LT(fixture.path->computeManagedReference(iii_drone::control::State()).velocity().norm(), 1.0e-6);
    ASSERT_EQ(rcl_disable_ros_time_override(clock), RCL_RET_OK);
}

// int-fix3g: proving the cancelled path's stop judges the vehicle, so its
// 10 s bound runs in the node's time (sim time under use_sim_time): with the
// simulation standing still no wall time ends it, 11 simulated seconds do.
TEST(FollowWaypointPathCancellationServer, StopProofBoundRunsInTheNodesClock) {
    PathServerFixture fixture;
    rcl_clock_t * clock = fixture.node->get_clock()->get_clock_handle();
    int64_t sim_ns = fixture.node->now().nanoseconds();
    ASSERT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(clock, sim_ns), RCL_RET_OK);
    const iii_drone::control::Reference moving(
        point_t::Zero(), 0.0, vector_t(0.2F, 0.0F, 0.0F), 0.0,
        vector_t::Zero(), 0.0);
    ControlledCancellationConfig config;
    fixture.path->controlled_stop_trajectory_.emplace(moving, config.limits);
    fixture.path->controlled_stop_start_time_ = fixture.path->streamNow() - std::chrono::seconds(10);
    // No applied rest: the proof cannot succeed and runs into its bound.
    fixture.path->RegisterAppliedRestReferenceCallback(
        [](const std::string &, const iii_drone::control::Reference &) { return false; });
    fixture.sample();
    EXPECT_FALSE(fixture.path->controlledCancellationComplete(config));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    sim_ns += 9'000'000'000LL;
    ASSERT_EQ(rcl_set_ros_time_override(clock, sim_ns), RCL_RET_OK);
    EXPECT_FALSE(fixture.path->controlledCancellationComplete(config));
    EXPECT_FALSE(fixture.path->controlledCancellationFailure());
    sim_ns += 2'000'000'000LL;
    ASSERT_EQ(rcl_set_ros_time_override(clock, sim_ns), RCL_RET_OK);
    EXPECT_FALSE(fixture.path->controlledCancellationComplete(config));
    EXPECT_TRUE(fixture.path->controlledCancellationFailure());
    ASSERT_EQ(rcl_disable_ros_time_override(clock), RCL_RET_OK);
}


TEST(FollowWaypointPathRestsTest, PlanningLineNamesEveryMidRouteRest) {
    // N82: a 0.3 s dip of the approach reference to zero speed was a planned
    // Stop at the corridor boundary; the planning line names it, so the
    // flight record tells a planned rest from a stall.
    using iii_drone::control::WaypointPathWaypoint;
    using iii_drone::control::WaypointTransition;
    using iii_drone::control::maneuver::DescribeWaypointPathRests;
    const WaypointPathWaypoint boundary_stop{point_t(3.8, -2.5, 2.3), 0.0, WaypointTransition::Stop, 1.0, 0.0};
    const WaypointPathWaypoint boundary_blend{point_t(3.8, -2.5, 2.3), 0.0, WaypointTransition::Blend, 1.0, 0.0};
    const WaypointPathWaypoint end{point_t(1.5, -2.0, 2.3), 0.0, WaypointTransition::Stop, 1.0, 0.0};
    EXPECT_EQ(DescribeWaypointPathRests({boundary_stop, end}, false),
              "rests at waypoint(s) 0 of 2 (Stop transitions requested by the goal)");
    EXPECT_EQ(DescribeWaypointPathRests({boundary_blend, end}, false),
              "no rest before the end (every corner blended)");
    // A repeating path has no end: a Stop at its last waypoint is a rest too.
    EXPECT_EQ(DescribeWaypointPathRests({boundary_blend, end}, true),
              "rests at waypoint(s) 1 of 2 (Stop transitions requested by the goal)");
    EXPECT_EQ(DescribeWaypointPathRests({}, false), "no rest before the end (every corner blended)");
}

// Item 6 (field 2026-12-14: the return to the initial position settled 2.4 s
// after its planned end): the mission's final maneuver completes near the
// endpoint and slow; PX4 Hold takes over.
TEST(FollowWaypointPathMissionEndArrival, CompletesNearTheEndpointAndSlow) {
    using iii_drone::control::maneuver::MissionEndArrivalReached;
    // Field 10:37 at the planned end + 1.1 s: 0.286 m, 0.124 m/s.
    EXPECT_TRUE(MissionEndArrivalReached(0.286, 0.124, 0.033, 0.3, 0.2, 0.1));
    EXPECT_FALSE(MissionEndArrivalReached(0.354, 0.124, 0.033, 0.3, 0.2, 0.1));
    EXPECT_FALSE(MissionEndArrivalReached(0.2, 0.35, 0.033, 0.3, 0.2, 0.1));
    EXPECT_FALSE(MissionEndArrivalReached(0.2, 0.1, 0.2, 0.3, 0.2, 0.1));
    EXPECT_FALSE(MissionEndArrivalReached(std::nan(""), 0.1, 0.0, 0.3, 0.2, 0.1));
}

TEST(FollowWaypointPathMissionEndArrival, TheLogSaysWaypointZeroIsNotStoppedAt) {
    using iii_drone::control::WaypointPathWaypoint;
    using iii_drone::control::WaypointTransition;
    using iii_drone::types::point_t;
    const std::vector<WaypointPathWaypoint> route = {
        {point_t(0.0, 0.0, 17.4), 0.0, WaypointTransition::Stop, 1.0, 0.0},
        {point_t(6.0, 0.0, 17.4), 0.0, WaypointTransition::Blend, 1.0, 0.0},
        {point_t(6.0, 0.0, 10.0), 0.0, WaypointTransition::Stop, 1.0, 0.0},
    };
    EXPECT_EQ(iii_drone::control::maneuver::DescribeWaypointPathRests(route, false),
        "rests at waypoint(s) 0 of 3 (Stop transitions requested by the goal)");
    EXPECT_EQ(iii_drone::control::maneuver::DescribeWaypointPathRests(route, false, true),
        "no rest before the end (every corner blended); no stop at waypoint 0 (the path starts at it)");
}
