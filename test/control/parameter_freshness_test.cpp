// Runtime-editable parameters are read at use (docs/configuration-system.md,
// "Parameter freshness"): a value changed through the Configuration view while
// a hold, a hover, a stream or a session runs takes effect without a restart.

#include <gtest/gtest.h>

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#define private public
#define protected public
#include <iii_drone_core/control/maneuver/follow_waypoint_path_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/hover_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/hover_by_object_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/fly_to_object_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>
#include <iii_drone_interfaces/action/fly_to_object.hpp>
#include <iii_drone_interfaces/action/hover_by_object.hpp>
#include <iii_drone_core/control/maneuver/hover_on_cable_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/terminal_tracking_hold.hpp>
#undef protected
#undef private
#include <iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp>
#include <iii_drone_core/control/maneuver/object_tracking_session.hpp>
#include "../ros_test_isolation.hpp"

using iii_drone::configuration::Configuration;
using iii_drone::configuration::configuration_entry_t;
using iii_drone::control::ControlledCancellationConfig;
using iii_drone::control::Reference;
using iii_drone::control::State;
using iii_drone::control::TerminalPositionTrackingController;
using iii_drone::control::maneuver::ManeuverReferenceSafetyConfig;
using iii_drone::control::maneuver::ManeuverReferenceSafetyDecision;
using iii_drone::control::maneuver::ManeuverReferenceSafetyGuard;
using iii_drone::control::maneuver::ObjectTrackingSession;
using iii_drone::control::maneuver::TerminalTrackingHold;
using iii_drone::types::point_t;
using iii_drone::types::vector_t;

namespace {

constexpr char kReached[] = "/control/maneuver_controller/reached_position_euclidean_distance_threshold";
constexpr char kClearance[] = "/control/trajectory_generator/cable_aware_clearance_m";
constexpr char kMaxVelocity[] = "/control/trajectory_interpolator/interpolation_max_velocity_m_s";
constexpr char kMaxAcceleration[] = "/control/trajectory_interpolator/interpolation_max_acceleration_m_s2";
constexpr char kMaxJerk[] = "/control/trajectory_interpolator/interpolation_max_jerk_m_s3";
constexpr char kMaxUp[] = "/control/trajectory_interpolator/interpolation_max_up_velocity_m_s";
constexpr char kMaxDown[] = "/control/trajectory_interpolator/interpolation_max_down_velocity_m_s";
constexpr char kMaxYawRate[] = "/control/trajectory_interpolator/interpolation_max_yaw_rate_rad_s";
constexpr char kMaxEucDist[] = "/control/maneuver_controller/hover_by_object_max_euc_dist";
constexpr char kMinimumAltitude[] = "/control/maneuver_controller/minimum_target_altitude";
constexpr char kMinStandoff[] = "/control/maneuver_controller/object_min_standoff_m";
constexpr char kOnCableZVelocity[] = "/control/maneuver_controller/hover_on_cable_default_z_velocity";
constexpr char kOnCableYawRate[] = "/control/maneuver_controller/hover_on_cable_default_yaw_rate";
constexpr char kRequest[] = "mri1-00000000000000010000000000000001-0000000000000001";
constexpr char kSuccessor[] = "mri1-00000000000000020000000000000002-0000000000000002";

// A parameter store an operator can change while a view of it is in use.
struct Parameters {
    std::mutex mutex;
    std::map<std::string, double> values;
    // Frame ids (the object target frame check reads /tf/drone_frame_id).
    std::map<std::string, std::string> strings{{"/tf/drone_frame_id", "drone"}};

    void set(const std::string & name, double value) {
        std::lock_guard<std::mutex> lock(mutex);
        values[name] = value;
    }

    Configuration::SharedPtr view() {
        std::vector<configuration_entry_t> entries;
        {
            std::lock_guard<std::mutex> lock(mutex);
            for (const auto & [name, value] : values) {
                (void)value;
                entries.push_back({name, rclcpp::ParameterType::PARAMETER_DOUBLE});
            }
            for (const auto & [name, value] : strings) {
                (void)value;
                entries.push_back({name, rclcpp::ParameterType::PARAMETER_STRING});
            }
        }
        return std::make_shared<Configuration>(
            "parameter-freshness-test", entries,
            [this](const std::string & name) {
                std::lock_guard<std::mutex> lock(mutex);
                const auto text = strings.find(name);
                if (text != strings.end()) {
                    return rclcpp::Parameter(name, text->second);
                }
                return rclcpp::Parameter(name, values.at(name));
            });
    }
};

struct Fixture {
    bool initialized_here = !rclcpp::ok();
    std::unique_ptr<rclcpp_lifecycle::LifecycleNode> node;
    std::shared_ptr<Parameters> parameters = std::make_shared<Parameters>();
    Configuration::SharedPtr config;
    iii_drone::control::CombinedDroneAwarenessHandler::SharedPtr awareness;
    rcl_clock_t * clock_handle = nullptr;
    int64_t now_ns = 10'000'000'000LL;
    uint64_t sample_us = 1'000'000;

    explicit Fixture(const std::string & name) {
        if (initialized_here) iii_drone_test::IsolatedInit();
        node = std::make_unique<rclcpp_lifecycle::LifecycleNode>(name);
        parameters->set(kReached, 0.5);
        parameters->set(kClearance, 1.0);
        parameters->set(kMaxVelocity, 1.0);
        parameters->set(kMaxAcceleration, 0.5);
        parameters->set(kMaxJerk, 0.5);
        parameters->set(kMaxUp, 1.0);
        parameters->set(kMaxDown, 1.0);
        parameters->set(kMaxYawRate, 0.5);
        parameters->set("/control/maneuver_controller/waypoint_path_start_tolerance_m", 0.3);
        parameters->set("/control/maneuver_controller/mission_end_arrival_distance_m", 0.3);
        parameters->set("/control/maneuver_controller/mission_end_arrival_max_speed_m_s", 0.2);
        parameters->set(kMaxEucDist, 0.25);
        parameters->set(kMinimumAltitude, 0.0);
        parameters->set(kMinStandoff, 0.5);
        parameters->set(kOnCableZVelocity, 0.1);
        parameters->set(kOnCableYawRate, 0.0);
        for (const char * name : {
                "/control/maneuver_controller/reached_yaw_error_threshold",
                "/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2",
                "/control/maneuver_controller/controlled_cancel_max_jerk_m_s3",
                "/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2",
                "/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3"}) {
            parameters->set(name, 0.5);
        }
        parameters->set("/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s", 0.08);
        parameters->set("/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s", 0.08);
        parameters->set("/control/maneuver_controller/controlled_cancel_settle_time_s", 0.2);
        config = parameters->view();
        awareness = std::make_shared<iii_drone::control::CombinedDroneAwarenessHandler>(
            config, std::make_shared<tf2_ros::Buffer>(node->get_clock()), node.get());
        clock_handle = node->get_clock()->get_clock_handle();
        EXPECT_EQ(rcl_enable_ros_time_override(clock_handle), RCL_RET_OK);
        EXPECT_EQ(rcl_set_ros_time_override(clock_handle, now_ns), RCL_RET_OK);
    }

    ~Fixture() {
        awareness.reset();
        node.reset();
        if (initialized_here) rclcpp::shutdown();
    }

    // One 50 ms odometry sample of a vehicle that stays where it is.
    void tick(const point_t & position = point_t::Zero()) {
        now_ns += 50'000'000LL;
        ASSERT_EQ(rcl_set_ros_time_override(clock_handle, now_ns), RCL_RET_OK);
        iii_drone::control::MeasuredOdometrySnapshot measured;
        measured.receipt_stamp = node->now();
        measured.state = State(position, vector_t::Zero(), 0.0, vector_t::Zero(), measured.receipt_stamp);
        measured.source_sample_timestamp_us = sample_us;
        sample_us += 50'000;
        awareness->measured_odometry_.Store(
            std::optional<iii_drone::control::MeasuredOdometrySnapshot>(measured));
    }

    TerminalTrackingHold::ParameterSource source(const char * name) const {
        auto view = config;
        return [view, name] { return view->GetParameter(name).as_double(); };
    }
};

}  // namespace

///////////////////////////////////////////////////////////////////////////////
// Terminal tracking hold
///////////////////////////////////////////////////////////////////////////////

TEST(ParameterFreshness, TerminalHoldAppliesAnArrivalToleranceChangedDuringTheHold) {
    Fixture fixture("freshness_terminal_arrival");
    TerminalPositionTrackingController::Limits limits;
    limits.maximum_tracking_time_s = 0.3;
    // The vehicle stays 0.24 m from the nominal: inside a 0.5 m tolerance.
    TerminalTrackingHold hold(
        Reference(point_t(0.24F, 0.0F, 0.0F), 0.0), fixture.awareness,
        fixture.node->get_clock(), TerminalTrackingHold::Clearance{},
        TerminalTrackingHold::ParameterSource{}, fixture.source(kReached), limits);
    for (int i = 0; i < 20; ++i) {
        fixture.tick();
        hold.GetReference();
        ASSERT_EQ(hold.phase(), TerminalTrackingHold::Phase::Tracking) << hold.failureReason();
    }
    EXPECT_DOUBLE_EQ(hold.controller_.arrivalTolerance(), 0.5);

    // Tightened while the hold runs: the next evaluation uses it, and the
    // 0.24 m error now times out as non-convergence.
    fixture.parameters->set(kReached, 0.05);
    for (int i = 0; i < 12 && hold.phase() == TerminalTrackingHold::Phase::Tracking; ++i) {
        fixture.tick();
        hold.GetReference();
    }
    EXPECT_DOUBLE_EQ(hold.controller_.arrivalTolerance(), 0.05);
    EXPECT_NE(hold.phase(), TerminalTrackingHold::Phase::Tracking);
    EXPECT_NE(hold.failureReason().find("did not converge"), std::string::npos)
        << hold.failureReason();
    EXPECT_EQ(hold.failureCode(), iii_drone::control::maneuver::ReasonCode::TERMINAL_TRACKING_FAILED);
}

TEST(ParameterFreshness, TerminalHoldFailsIntoItsCommittedStopWhenTheClearanceIsRaised) {
    Fixture fixture("freshness_terminal_clearance");
    TerminalTrackingHold hold(
        Reference(point_t(0.24F, 0.0F, 0.0F), 0.0), fixture.awareness,
        fixture.node->get_clock(), [](const point_t &) { return 2.0; },
        fixture.source(kClearance), fixture.source(kReached));
    Reference last;
    for (int i = 0; i < 10; ++i) {
        fixture.tick();
        last = hold.GetReference();
        ASSERT_EQ(hold.phase(), TerminalTrackingHold::Phase::Tracking) << hold.failureReason();
    }

    // The cable is 2.0 m away; requiring 2.5 m exhausts the clearance. The
    // hold stops on its committed segment: the command does not jump.
    fixture.parameters->set(kClearance, 2.5);
    fixture.tick();
    const Reference stopping = hold.GetReference();
    EXPECT_NE(hold.phase(), TerminalTrackingHold::Phase::Tracking);
    EXPECT_NE(hold.failureReason().find("cable clearance"), std::string::npos)
        << hold.failureReason();
    EXPECT_EQ(hold.failureCode(), iii_drone::control::maneuver::ReasonCode::TERMINAL_CLEARANCE_EXHAUSTED);
    EXPECT_LT((stopping.position() - last.position()).norm(), 0.01);
    EXPECT_LT((stopping.velocity() - last.velocity()).norm(), 0.01);
}

TEST(ParameterFreshness, TerminalHoldFailsSafeOnAnInvalidArrivalTolerance) {
    Fixture fixture("freshness_terminal_invalid");
    TerminalTrackingHold hold(
        Reference(point_t(0.24F, 0.0F, 0.0F), 0.0), fixture.awareness,
        fixture.node->get_clock(), TerminalTrackingHold::Clearance{},
        TerminalTrackingHold::ParameterSource{}, fixture.source(kReached));
    fixture.tick();
    hold.GetReference();
    ASSERT_EQ(hold.phase(), TerminalTrackingHold::Phase::Tracking) << hold.failureReason();
    fixture.parameters->set(kReached, -1.0);
    fixture.tick();
    hold.GetReference();
    EXPECT_NE(hold.phase(), TerminalTrackingHold::Phase::Tracking);
    EXPECT_NE(hold.failureReason().find("arrival tolerance is invalid"), std::string::npos)
        << hold.failureReason();
}

///////////////////////////////////////////////////////////////////////////////
// Follow waypoint path: a replan after a stop uses the limits as they are then
///////////////////////////////////////////////////////////////////////////////

TEST(ParameterFreshness, WaypointPathReplanUsesTheCurrentInterpolatorLimits) {
    Fixture fixture("freshness_waypoint_replan");
    auto path = std::make_shared<iii_drone::control::maneuver::FollowWaypointPathManeuverServer>(
        fixture.node.get(), fixture.awareness, "follow_waypoint_path_fresh", 1, 1, fixture.config);
    const State stopped(point_t(0.0, 0.0, 2.0), vector_t::Zero(), 0.0, vector_t::Zero());
    auto replan = [&](const point_t & target) {
        path->active_waypoints_ = {
            {target, 0.0, iii_drone::control::WaypointTransition::Stop, 0.0, 0.0}};
        path->active_repeat_ = false;
        std::string reason;
        EXPECT_TRUE(path->rebaseExecution(stopped, reason)) << reason;
        return path->plan_.prefixDurationS();
    };

    // A path always flies at the configured limits, read when it (re)plans.
    const double slow_s = replan(point_t(6.0, 0.0, 2.0));
    fixture.parameters->set(kMaxVelocity, 2.0);
    fixture.parameters->set(kMaxAcceleration, 1.0);
    fixture.parameters->set(kMaxJerk, 1.0);
    const double fast_s = replan(point_t(6.0, 0.0, 2.0));
    EXPECT_LT(fast_s, slow_s - 0.5);

    // The climb limit too: a vertical replan slows when it is lowered.
    const double climb_fast_s = replan(point_t(0.0, 0.0, 8.0));
    fixture.parameters->set(kMaxUp, 0.3);
    const double climb_slow_s = replan(point_t(0.0, 0.0, 8.0));
    EXPECT_GT(climb_slow_s, climb_fast_s + 0.5);
    const auto resolved = path->resolveConstraints();
    EXPECT_DOUBLE_EQ(resolved.nominal_speed_m_s, 2.0);
    EXPECT_DOUBLE_EQ(resolved.max_up_velocity_m_s, 0.3);
    EXPECT_DOUBLE_EQ(resolved.max_down_velocity_m_s, 1.0);
    EXPECT_DOUBLE_EQ(resolved.max_acceleration_m_s2, 1.0);
    EXPECT_DOUBLE_EQ(resolved.max_jerk_m_s3, 1.0);
    EXPECT_DOUBLE_EQ(resolved.start_stop_skip_distance_m, 0.3);
    // The waypoint-0 tolerance is read at every path start too.
    fixture.parameters->set("/control/maneuver_controller/waypoint_path_start_tolerance_m", 0.0);
    EXPECT_DOUBLE_EQ(path->resolveConstraints().start_stop_skip_distance_m, 0.0);
}

///////////////////////////////////////////////////////////////////////////////
// Hover by object and hover on cable
///////////////////////////////////////////////////////////////////////////////

TEST(ParameterFreshness, HoverByObjectReadsItsMaximumObjectDistanceAtUse) {
    Fixture fixture("freshness_hover_by_object");
    auto server = std::make_shared<iii_drone::control::maneuver::HoverByObjectManeuverServer>(
        fixture.node.get(), fixture.awareness, "hover_by_object_fresh", 1, 1, false, fixture.config);
    iii_drone::types::transform_matrix_t target = iii_drone::types::transform_matrix_t::Identity();
    target(0, 3) = 0.5F;
    const State state(point_t::Zero(), vector_t::Zero(), 0.0, vector_t::Zero());
    EXPECT_FALSE(server->validateTargetTransform(target, state));
    fixture.parameters->set(kMaxEucDist, 1.0);
    EXPECT_TRUE(server->validateTargetTransform(target, state));
}

// The minimum stand-off of an object target: a goal closer to the object is
// refused with the reason, wherever it comes from (trees, GUI, MCP), and the
// minimum is read at use. The trees stand off 1.5 m.
template <typename ActionT, typename ServerT>
std::string StandoffRejection(
    ServerT & server, iii_drone::control::maneuver::maneuver_type_t type, double standoff_m,
    const std::string & frame = "drone"
) {
    auto goal = std::make_shared<typename ActionT::Goal>();
    goal->target.target_type = iii_drone_interfaces::msg::Target::TARGET_TYPE_CABLE;
    goal->target.target_id = 3;
    goal->target.reference_frame_id = frame;
    goal->target.target_transform.translation.z = standoff_m;
    goal->target.target_transform.rotation.w = 1.0;
    iii_drone::control::maneuver::Maneuver maneuver(type, rclcpp_action::GoalUUID{});
    maneuver.template SetFromGoal<ActionT>(goal);
    (void)iii_drone::control::maneuver::TakeGoalRejectionReason();
    // The default awareness is not offboard: a goal that passes the stand-off
    // check is refused for that instead.
    EXPECT_FALSE(server.CanExecuteManeuver(maneuver, iii_drone::adapters::CombinedDroneAwarenessAdapter()));
    return iii_drone::control::maneuver::TakeGoalRejectionReason();
}

TEST(ParameterFreshness, ObjectManeuversRefuseNonDroneFramesAndReadTheirMinimumStandoffAtUse) {
    Fixture fixture("freshness_object_standoff");
    auto hover = std::make_shared<iii_drone::control::maneuver::HoverByObjectManeuverServer>(
        fixture.node.get(), fixture.awareness, "hover_by_object_standoff", 1, 1, false, fixture.config);
    auto approach = std::make_shared<iii_drone::control::maneuver::FlyToObjectManeuverServer>(
        fixture.node.get(), fixture.awareness, "fly_to_object_standoff", 1, 1, fixture.config, nullptr);
    using iii_drone::control::maneuver::MANEUVER_TYPE_FLY_TO_OBJECT;
    using iii_drone::control::maneuver::MANEUVER_TYPE_HOVER_BY_OBJECT;
    using FlyToObject = iii_drone_interfaces::action::FlyToObject;
    using HoverByObject = iii_drone_interfaces::action::HoverByObject;

    for (int pass = 0; pass < 2; ++pass) {
        const auto check = [&](double standoff_m, const std::string & frame = "drone") {
            return pass == 0
                ? StandoffRejection<HoverByObject>(*hover, MANEUVER_TYPE_HOVER_BY_OBJECT, standoff_m, frame)
                : StandoffRejection<FlyToObject>(*approach, MANEUVER_TYPE_FLY_TO_OBJECT, standoff_m, frame);
        };
        // Only drone-fixed frames (user decision 2026-12-11): world is refused.
        const std::string world = check(1.5, "world");
        EXPECT_NE(world.find("'world' is not fixed to the drone"), std::string::npos) << world;
        EXPECT_EQ(check(1.5, "").find("not fixed to the drone"), std::string::npos);  // empty: the drone frame
        fixture.parameters->set(kMinStandoff, 0.5);
        // A zero transform (the former Custom Operation default): refused.
        const std::string zero = check(0.0);
        EXPECT_NE(zero.find("0.00 m from the object"), std::string::npos) << zero;
        EXPECT_NE(zero.find("at least 0.50 m"), std::string::npos) << zero;
        // The trees' 1.5 m passes the stand-off check.
        EXPECT_EQ(check(1.5).find("stand-off"), std::string::npos);
        EXPECT_EQ(check(0.5).find("stand-off"), std::string::npos);
        // A raised minimum applies at once.
        fixture.parameters->set(kMinStandoff, 2.0);
        EXPECT_NE(check(1.5).find("at least 2.00 m"), std::string::npos);
    }
}

TEST(ParameterFreshness, HoverOnCableAfterLandingReadsItsDefaultRatesAtEveryReference) {
    Fixture fixture("freshness_hover_on_cable");
    auto server = std::make_shared<iii_drone::control::maneuver::HoverOnCableManeuverServer>(
        fixture.node.get(), fixture.awareness, "hover_on_cable_fresh", 1, 1, fixture.config);
    server->use_default_rates_ = true;
    const State state;
    Reference reference = server->GetReference(state);
    EXPECT_NEAR(reference.velocity()(2), 0.1, 1.0e-6);
    EXPECT_DOUBLE_EQ(reference.yaw_rate(), 0.0);

    fixture.parameters->set(kOnCableZVelocity, 0.3);
    fixture.parameters->set(kOnCableYawRate, 0.2);
    reference = server->GetReference(state);
    EXPECT_NEAR(reference.velocity()(2), 0.3, 1.0e-6);
    EXPECT_DOUBLE_EQ(reference.yaw_rate(), 0.2);

    // An invalid default never becomes a downward push: zero-rate hold.
    fixture.parameters->set(kOnCableZVelocity, -1.0);
    reference = server->GetReference(state);
    EXPECT_NEAR(reference.velocity()(2), 0.0, 1.0e-6);

    // A goal's own rates are the goal's.
    server->target_z_velocity_ = 0.5;
    server->target_yaw_rate_ = -0.1;
    server->use_default_rates_ = false;
    reference = server->GetReference(state);
    EXPECT_NEAR(reference.velocity()(2), 0.5, 1.0e-6);
    EXPECT_DOUBLE_EQ(reference.yaw_rate(), -0.1);
}

///////////////////////////////////////////////////////////////////////////////
// Object tracking session: cancellation limits read at cancel time
///////////////////////////////////////////////////////////////////////////////

TEST(ParameterFreshness, ObjectTrackingSessionReadsItsCancellationLimitsAtUse) {
    auto mutex = std::make_shared<std::mutex>();
    auto current = std::make_shared<ControlledCancellationConfig>();
    ObjectTrackingSession::Limits limits;
    limits.cancellation_config_source = [mutex, current] {
        std::lock_guard<std::mutex> lock(*mutex);
        return *current;
    };
    const rclcpp::Time t0(10, 0, RCL_ROS_TIME);
    const Reference seed(point_t(0.0F, 0.0F, 2.0F), 0.0, vector_t(0.2F, 0.0F, 0.0F), 0.0,
        vector_t::Zero(), 0.0, t0);
    ObjectTrackingSession session(
        [](const Reference & start, const Reference &, bool) { return start; },
        seed, kRequest, 1, t0, 0.0, limits);
    EXPECT_DOUBLE_EQ(session.cancellationConfig().limits.max_acceleration_m_s2, 0.5);

    // What a cancellation starting now plans with.
    {
        std::lock_guard<std::mutex> lock(*mutex);
        current->limits.max_acceleration_m_s2 = 0.9;
        current->settle_time_s = 0.4;
    }
    EXPECT_DOUBLE_EQ(session.cancellationConfig().limits.max_acceleration_m_s2, 0.9);
    EXPECT_DOUBLE_EQ(session.cancellationConfig().settle_time_s, 0.4);

    // A successor adoption certifies its stop with the limits as they are now.
    {
        std::lock_guard<std::mutex> lock(*mutex);
        current->limits.max_acceleration_m_s2 = 0.0;
    }
    std::string reason;
    const rclcpp::Time t1(10, 100'000'000, RCL_ROS_TIME);
    EXPECT_FALSE(session.Adopt(kRequest, 1, kSuccessor, 2, seed.CopyWithNewStamp(t1), t1, reason));
    EXPECT_NE(reason.find("stop failed"), std::string::npos) << reason;
    {
        std::lock_guard<std::mutex> lock(*mutex);
        current->limits.max_acceleration_m_s2 = 0.5;
    }
    EXPECT_TRUE(session.Adopt(kRequest, 1, kSuccessor, 2, seed.CopyWithNewStamp(t1), t1, reason))
        << reason;
}

TEST(ParameterFreshness, ObjectTrackingStopInProgressKeepsItsPlan) {
    auto mutex = std::make_shared<std::mutex>();
    auto current = std::make_shared<ControlledCancellationConfig>();
    ObjectTrackingSession::Limits limits;
    limits.cancellation_config_source = [mutex, current] {
        std::lock_guard<std::mutex> lock(*mutex);
        return *current;
    };
    const rclcpp::Time t0(10, 0, RCL_ROS_TIME);
    const Reference seed(point_t(0.0F, 0.0F, 2.0F), 0.0, vector_t(0.4F, 0.0F, 0.0F), 0.0,
        vector_t::Zero(), 0.0, t0);
    ObjectTrackingSession reference_session(
        [](const Reference & start, const Reference &, bool) { return start; },
        seed, kRequest, 1, t0, 0.0, limits);
    ObjectTrackingSession changed_session(
        [](const Reference & start, const Reference &, bool) { return start; },
        seed, kRequest, 1, t0, 0.0, limits);
    const rclcpp::Time t_stop(10, 50'000'000, RCL_ROS_TIME);
    reference_session.FailureReference(t_stop, "test stop");
    changed_session.FailureReference(t_stop, "test stop");
    {
        std::lock_guard<std::mutex> lock(*mutex);
        current->limits.max_acceleration_m_s2 = 2.0;
        current->limits.max_jerk_m_s3 = 5.0;
    }
    const rclcpp::Time t_later(10, 550'000'000, RCL_ROS_TIME);
    const Reference expected = reference_session.FailureReference(t_later, "test stop");
    const Reference sampled = changed_session.FailureReference(t_later, "test stop");
    EXPECT_LT((sampled.position() - expected.position()).norm(), 1.0e-9);
    EXPECT_LT((sampled.velocity() - expected.velocity()).norm(), 1.0e-9);
}

///////////////////////////////////////////////////////////////////////////////
// Reference continuity guard
///////////////////////////////////////////////////////////////////////////////

TEST(ParameterFreshness, ReferenceGuardAppliesTolerancesChangedDuringTheStream) {
    auto config = std::make_shared<ManeuverReferenceSafetyConfig>();
    config->position_tolerance_m = 0.25;
    config->max_jerk_m_s3 = 0.0;
    ManeuverReferenceSafetyGuard guard([config] { return *config; });
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    using std::chrono::milliseconds;
    EXPECT_EQ(guard.observeReference(Reference(point_t(0.0F, 0.0F, 1.0F), 0.0), start).decision,
        ManeuverReferenceSafetyDecision::ACCEPT);
    EXPECT_EQ(guard.observeReference(
            Reference(point_t(0.1F, 0.0F, 1.0F), 0.0), start + milliseconds(10)).decision,
        ManeuverReferenceSafetyDecision::ACCEPT);

    // The same 0.1 m step is outside a tightened envelope.
    config->position_tolerance_m = 0.05;
    const auto evaluation = guard.observeReference(
        Reference(point_t(0.2F, 0.0F, 1.0F), 0.0), start + milliseconds(20));
    EXPECT_EQ(evaluation.decision, ManeuverReferenceSafetyDecision::BEGIN_STOP);
    EXPECT_DOUBLE_EQ(evaluation.position_limit_m, 0.05);
    EXPECT_EQ(evaluation.reason_code, iii_drone::control::maneuver::ReasonCode::CONTINUITY_REJECT);
}

TEST(ParameterFreshness, ReferenceGuardAppliesALossTimeoutChangedDuringTheStream) {
    auto config = std::make_shared<ManeuverReferenceSafetyConfig>();
    config->loss_timeout = std::chrono::milliseconds(500);
    ManeuverReferenceSafetyGuard guard([config] { return *config; });
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    using std::chrono::milliseconds;
    ASSERT_EQ(guard.observeReference(Reference(point_t(0.0F, 0.0F, 1.0F), 0.0), start).decision,
        ManeuverReferenceSafetyDecision::ACCEPT);
    EXPECT_EQ(guard.observeMiss(start + milliseconds(300)).decision,
        ManeuverReferenceSafetyDecision::HOLD_LAST);
    config->loss_timeout = std::chrono::milliseconds(200);
    const auto lost = guard.observeMiss(start + milliseconds(300));
    EXPECT_EQ(lost.decision, ManeuverReferenceSafetyDecision::BEGIN_STOP);
    EXPECT_EQ(lost.reason_code, iii_drone::control::maneuver::ReasonCode::REFERENCE_LOSS);
}

TEST(ParameterFreshness, ReferenceGuardLatchesOnAnInvalidConfiguration) {
    auto config = std::make_shared<ManeuverReferenceSafetyConfig>();
    ManeuverReferenceSafetyGuard guard([config] { return *config; });
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    ASSERT_EQ(guard.observeReference(Reference(point_t(0.0F, 0.0F, 1.0F), 0.0), start).decision,
        ManeuverReferenceSafetyDecision::ACCEPT);
    config->velocity_tolerance_m_s = -1.0;
    const auto evaluation = guard.observeReference(
        Reference(point_t(0.0F, 0.0F, 1.0F), 0.0), start + std::chrono::milliseconds(10));
    EXPECT_EQ(evaluation.decision, ManeuverReferenceSafetyDecision::BEGIN_STOP);
    EXPECT_NE(evaluation.reason.find("invalid"), std::string::npos) << evaluation.reason;
}
