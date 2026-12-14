// The cable-aware fly-to's start-up while it plans (N84, 2026-12-12).
//
// N79's SIM series planned one goal four times (6.2, 6.5, 7.2 and 7.4 s):
// while the plan was computed the maneuver "held" the measured state, which
// moved with the vehicle (0.1 m/s), but the plan started where planning
// began. The first planned reference was 0.30 to 0.74 m from the last hold
// reference; the consumer's continuity envelope (0.25 m) rejected it, ran a
// bounded stop and rebased, and the rebase planned again from the new
// position. These tests drive the server's real start-up against a
// trajectory generator that answers late, with the vehicle drifting while it
// waits, and check what the consumer would see.
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include <iii_drone_configuration/configuration.hpp>

#define private public
#define protected public
#include <iii_drone_core/control/maneuver/cable_aware_fly_to_position_maneuver_server.hpp>
#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>
#undef protected
#undef private
#include <iii_drone_core/adapters/reference_adapter.hpp>
#include <iii_drone_core/adapters/reference_trajectory_adapter.hpp>
#include <iii_drone_core/adapters/state_adapter.hpp>
#include <iii_drone_core/control/cable_aware_trajectory_planner.hpp>
#include <iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp>
#include <iii_drone_core/control/trajectory_generator_client.hpp>
#include <iii_drone_core/utils/math.hpp>
#include "../ros_test_isolation.hpp"

namespace {

using iii_drone::configuration::Configuration;
using iii_drone::configuration::configuration_entry_t;
using iii_drone::control::Reference;
using iii_drone::control::State;
using iii_drone::control::maneuver::ManeuverReferenceSafetyConfig;
using iii_drone::control::maneuver::ManeuverReferenceSafetyDecision;
using iii_drone::control::maneuver::ManeuverReferenceSafetyGuard;
using iii_drone::types::point_t;
using iii_drone::types::vector_t;
using ComputeTrajectory = iii_drone_interfaces::srv::ComputeReferenceTrajectory;

constexpr char kServiceName[] = "/control/trajectory_generator/compute_reference_trajectory";

class RclcppContext {
public:
    RclcppContext() : initialized_here_(!rclcpp::ok()) {
        if (initialized_here_) iii_drone_test::IsolatedInit();
    }
    ~RclcppContext() {
        if (initialized_here_) rclcpp::shutdown();
    }

private:
    bool initialized_here_;
};

Configuration::SharedPtr makeConfiguration(double planning_time_limit_s) {
    const std::vector<std::pair<std::string, double>> doubles{
        {"/control/trajectory_generator/cable_aware_clearance_m", 2.0},
        {"/control/trajectory_generator/cable_aware_grid_resolution_m", 0.5},
        {"/control/trajectory_generator/cable_aware_grid_margin_m", 3.0},
        {"/control/trajectory_generator/cable_aware_planning_time_limit_s", planning_time_limit_s},
        {"/control/trajectory_interpolator/interpolation_avg_velocity_m_s", 0.45},
        {"/control/trajectory_interpolator/interpolation_max_velocity_m_s", 0.45},
        {"/control/trajectory_interpolator/interpolation_max_up_velocity_m_s", 1.0},
        {"/control/trajectory_interpolator/interpolation_max_down_velocity_m_s", 0.8},
        {"/control/trajectory_interpolator/interpolation_max_acceleration_m_s2", 0.5},
        {"/control/dt", 0.2},
        {"/control/maneuver_controller/minimum_target_altitude", 0.5},
        {"/control/maneuver_controller/ground_estimate_max_rise_m", 1.0},
        {"/control/maneuver_controller/reached_position_euclidean_distance_threshold", 0.1},
        {"/control/maneuver_controller/reached_yaw_error_threshold", 0.1},
    };
    const std::vector<std::pair<std::string, int>> ints{
        {"/control/trajectory_generator/cable_aware_max_astar_expansions", 50000},
        {"/control/trajectory_interpolator/reference_trajectory_length_N", 10},
        {"/control/maneuver_controller/generate_trajectories_poll_period_ms", 1},
        {"/control/maneuver_controller/generate_trajectories_timeout_ms", 1000},
        {"/control/maneuver_controller/ground_estimate_window_size", 10},
        {"/control/maneuver_controller/ground_estimate_update_period_ms", 100000},
    };
    std::vector<configuration_entry_t> entries;
    for (const auto & [name, value] : doubles) entries.push_back({name, rclcpp::ParameterType::PARAMETER_DOUBLE});
    for (const auto & [name, value] : ints) entries.push_back({name, rclcpp::ParameterType::PARAMETER_INTEGER});
    entries.push_back({"/tf/world_frame_id", rclcpp::ParameterType::PARAMETER_STRING});
    return std::make_shared<Configuration>("cable-aware-planning-start-test", entries,
        [doubles, ints](const std::string & name) {
            if (name == "/tf/world_frame_id") return rclcpp::Parameter(name, "world");
            for (const auto & [key, value] : doubles) if (key == name) return rclcpp::Parameter(name, value);
            for (const auto & [key, value] : ints) if (key == name) return rclcpp::Parameter(name, value);
            return rclcpp::Parameter(name, 0.0);
        });
}

// The stored overview of N79's SIM series 1 (int2 2026-12-12_14-42-34Z).
iii_drone::adapters::PowerlineAdapter makeSeriesOverview() {
    const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
    const auto identity = iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0.0F, 0.0F, 0.0F));
    const std::vector<point_t> positions{
        point_t(-0.04966213053742063F, -1.658194151354921F, 9.226853370666504F),
        point_t(-1.621014831031082F, -1.2796877388447785F, 6.228427886962891F),
        point_t(1.4429229554728062F, -2.0177068292198377F, 4.321866989135742F),
        point_t(-1.6192437396385935F, -1.2801087859417932F, 2.4369544982910156F),
    };
    std::vector<iii_drone::adapters::SingleLineAdapter> lines;
    for (std::size_t i = 0; i < positions.size(); ++i) {
        lines.emplace_back(stamp, "world", static_cast<int>(i + 1), positions[i], positions[i], identity, true);
    }
    return iii_drone::adapters::PowerlineAdapter(stamp, lines,
        iii_drone::types::createPlane(point_t(-0.95F, -1.43F, 0.6F),
            vector_t(0.23418733477592468F, 0.9721914529800415F, 0.0F)));
}

// A trajectory generator with the real cable-aware planner that answers each
// planning request only after an injected delay.
class SlowCableAwareGenerator {
public:
    SlowCableAwareGenerator(double planning_delay_s, double planning_time_limit_s)
    : node_("slow_cable_aware_generator"),
      planner_(makeConfiguration(planning_time_limit_s), &node_),
      powerline_(makeSeriesOverview()),
      planning_delay_s_(planning_delay_s) {
        group_ = node_.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        service_ = node_.create_service<ComputeTrajectory>(kServiceName,
            [this](const ComputeTrajectory::Request::SharedPtr request, ComputeTrajectory::Response::SharedPtr response) {
                serve(*request, *response);
            }, rclcpp::ServicesQoS(), group_);
        executor_.add_node(node_.get_node_base_interface());
        spinner_ = std::thread([this] { executor_.spin(); });
        // cancel() before spin() has begun is lost (spin() sets the flag again) and the
        // destructor's join() then waits forever: a short test on a loaded host hung so
        // (W7 n1216b/c 1.3). Wait until it spins.
        for (int i = 0; i < 5000 && !executor_.is_spinning(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    ~SlowCableAwareGenerator() {
        stopping_ = true;
        executor_.cancel();
        spinner_.join();
        executor_.remove_node(node_.get_node_base_interface());
    }

    int planningRequests() const { return planning_requests_.load(); }
    std::optional<point_t> plannedStart() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return planned_start_;
    }
    std::optional<double> requestedFloor() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requested_floor_;
    }

private:
    void serve(const ComputeTrajectory::Request & request, ComputeTrajectory::Response & response) {
        const State state = iii_drone::adapters::StateAdapter(request.state).state();
        const Reference goal = iii_drone::adapters::ReferenceAdapter(request.reference).reference();
        std::lock_guard<std::mutex> planner_lock(planner_mutex_);
        const bool plans = planner_.NeedsPlan(goal, request.reset);
        if (plans) {
            ++planning_requests_;
            std::lock_guard<std::mutex> lock(mutex_);
            planned_start_ = state.position();
            requested_floor_ = request.has_altitude_floor
                ? std::optional<double>(request.altitude_floor_m) : std::nullopt;
        }
        if (plans && planning_delay_s_ > 0.0) {
            const auto until = std::chrono::steady_clock::now() +
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(planning_delay_s_));
            while (!stopping_ && std::chrono::steady_clock::now() < until) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
        try {
            const auto trajectory = planner_.ComputeReferenceTrajectory(state, goal, powerline_, request.reset,
                request.has_altitude_floor ? std::optional<double>(request.altitude_floor_m) : std::nullopt);
            response.success = true;
            response.reference_trajectory = iii_drone::adapters::ReferenceTrajectoryAdapter(trajectory).ToMsg();
        } catch (const std::exception & error) {
            // As TrajectoryGeneratorNode: the planner's stable code goes with the error.
            response.success = false;
            response.error_message = error.what();
            const auto * coded = dynamic_cast<const iii_drone::control::maneuver::CodedFailure *>(&error);
            response.reason_code = coded ? coded->code() : iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED;
        }
        if (plans) response.plan_summary = planner_.LastPlanSummary().Describe();
    }

    rclcpp_lifecycle::LifecycleNode node_;
    iii_drone::control::CableAwareTrajectoryPlanner planner_;
    iii_drone::adapters::PowerlineAdapter powerline_;
    double planning_delay_s_;
    rclcpp::CallbackGroup::SharedPtr group_;
    rclcpp::Service<ComputeTrajectory>::SharedPtr service_;
    rclcpp::executors::MultiThreadedExecutor executor_;
    std::thread spinner_;
    std::mutex planner_mutex_;
    mutable std::mutex mutex_;
    std::atomic<int> planning_requests_{0};
    std::atomic<bool> stopping_{false};
    std::optional<point_t> planned_start_;
    std::optional<double> requested_floor_;
};

// The maneuver controller's side: the server with a real trajectory
// generator client, its awareness at ground altitude zero.
struct PlanningStartFixture {
    explicit PlanningStartFixture(double planning_time_limit_s)
    : node("cable_aware_planning_start"),
      config(makeConfiguration(planning_time_limit_s)),
      awareness(std::make_shared<iii_drone::control::CombinedDroneAwarenessHandler>(
          config, std::make_shared<tf2_ros::Buffer>(node.get_clock()), &node)) {
        awareness->combined_drone_awareness_adapter_ = std::make_shared<
            iii_drone::utils::Atomic<iii_drone::adapters::CombinedDroneAwarenessAdapter>>();
        client_group = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        client = std::make_shared<iii_drone::control::TrajectoryGeneratorClient>(&node, config, client_group);
        server = std::make_shared<iii_drone::control::maneuver::CableAwareFlyToPositionManeuverServer>(
            &node, awareness, "cable_aware_fly_to_position_planning_start", 1, 1, config, client);
        executor.add_node(node.get_node_base_interface());
        spinner = std::thread([this] { executor.spin(); });
        // cancel() before spin() has begun is lost (spin() sets the flag again) and the
        // destructor's join() then waits forever: a short test on a loaded host hung so
        // (W7 n1216b/c 1.3). Wait until it spins.
        for (int i = 0; i < 5000 && !executor.is_spinning(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    ~PlanningStartFixture() {
        executor.cancel();
        spinner.join();
        executor.remove_node(node.get_node_base_interface());
    }

    // As startExecution, without the action goal: the target and a fresh start.
    void start(const Reference & target) {
        server->target_reference_ = target;
        server->first_iteration_ = true;
        server->waiting_for_initial_plan_ = false;
        server->has_failed_ = false;
        std::lock_guard<std::mutex> lock(server->planning_mutex_);
        server->planning_anchor_.reset();
        server->plans_requested_ = 0;
    }

    rclcpp_lifecycle::LifecycleNode node;
    Configuration::SharedPtr config;
    std::shared_ptr<iii_drone::control::CombinedDroneAwarenessHandler> awareness;
    rclcpp::CallbackGroup::SharedPtr client_group;
    std::shared_ptr<iii_drone::control::TrajectoryGeneratorClient> client;
    std::shared_ptr<iii_drone::control::maneuver::CableAwareFlyToPositionManeuverServer> server;
    rclcpp::executors::MultiThreadedExecutor executor;
    std::thread spinner;
};

// A goal of N79's series (series 1, "to_activation5_start_outside"): from
// the high entry side across the top of the corridor to the low side. It
// plans an A* path over the conductors.
const point_t kSeriesStart(6.924F, -1.512F, 11.464F);
const point_t kSeriesTarget(-3.079F, 1.839F, 2.517F);

}  // namespace

// The goal is planned once, however long the plan takes: the vehicle holds a
// fixed anchor (where planning began, at rest) and the plan starts exactly
// there, so the consumer's continuity envelope accepts every reference from
// the hold into the planned path although the measured position drifted
// 0.5 m while it waited.
TEST(CableAwarePlanningStart, ASlowPlanStartsOnceAndContinuesTheHold) {
    RclcppContext context;
    SlowCableAwareGenerator generator(2.5, 5.0);
    PlanningStartFixture fixture(5.0);
    fixture.start(Reference(kSeriesTarget, -1.66));

    ManeuverReferenceSafetyGuard guard{ManeuverReferenceSafetyConfig{}};
    const vector_t drift(0.2F, 0.0F, 0.0F);  // the vehicle drifts 0.2 m/s meanwhile
    const auto started = std::chrono::steady_clock::now();
    const auto deadline = started + std::chrono::seconds(12);
    std::optional<Reference> anchor;
    bool streaming = false;
    double streamed_m = 0.0;
    std::optional<point_t> first_streamed;
    int tick = 0;
    while (std::chrono::steady_clock::now() < deadline) {
        const double t = 0.05 * tick;
        const State state(kSeriesStart + drift * static_cast<float>(t), drift, -1.9,
            vector_t::Zero(), fixture.node.now());
        const Reference reference = fixture.server->computeReference(state);
        ASSERT_FALSE(fixture.server->has_failed_.Load()) << "tick " << tick;
        const auto evaluation = guard.observeReference(reference, ManeuverReferenceSafetyGuard::Clock::from(fixture.node.now()));
        ASSERT_EQ(evaluation.decision, ManeuverReferenceSafetyDecision::ACCEPT)
            << "tick " << tick << ": " << evaluation.reason << " (position error "
            << evaluation.position_error_m << " m of " << evaluation.position_limit_m << " m)";
        if (!anchor) anchor = reference;
        if (fixture.server->waiting_for_initial_plan_.Load()) {
            // Holding the anchor, not the drifting vehicle.
            EXPECT_LT((reference.position() - anchor->position()).norm(), 1.0e-5) << "tick " << tick;
            EXPECT_LT(reference.velocity().norm(), 1.0e-6) << "tick " << tick;
        } else {
            if (!streaming) {
                streaming = true;
                first_streamed = reference.position();
            }
            streamed_m = std::max(streamed_m,
                static_cast<double>((reference.position() - anchor->position()).norm()));
            if (streamed_m > 1.0) break;
        }
        ++tick;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    ASSERT_TRUE(streaming) << "the plan never arrived";
    // The plan took the injected 2.5 s; the stream starts at the anchor.
    EXPECT_LT((*first_streamed - anchor->position()).norm(), 1.0e-4);
    EXPECT_GT(streamed_m, 1.0) << "the planned stream moves on";
    EXPECT_EQ(generator.planningRequests(), 1) << "the goal is planned once";
    ASSERT_TRUE(generator.plannedStart().has_value());
    EXPECT_LT((*generator.plannedStart() - anchor->position()).norm(), 1.0e-5)
        << "the plan starts at the anchor, not at the drifted vehicle";
    // The floor: the ground estimate (0 here) plus the minimum target altitude.
    ASSERT_TRUE(generator.requestedFloor().has_value());
    EXPECT_NEAR(*generator.requestedFloor(), 0.5, 1.0e-9);
    // Its summary reaches the start line.
    EXPECT_NE(fixture.client->lastPlanSummary().find("A* path"), std::string::npos)
        << fixture.client->lastPlanSummary();
    EXPECT_EQ(fixture.server->plans_requested_, 1);
}

// A plan that runs past the planning time limit fails the goal clearly, with
// its duration, instead of holding indefinitely: the generator's planner
// refuses it at the limit.
TEST(CableAwarePlanningStart, APlanBeyondTheTimeLimitFailsWithItsDuration) {
    RclcppContext context;
    // The planner itself enforces a 1 us limit: any plan exceeds it (a 1 ms
    // limit was not enough once the cross-section search planned this goal
    // in about 1 ms).
    SlowCableAwareGenerator generator(0.0, 1.0e-6);
    PlanningStartFixture fixture(0.5);
    fixture.start(Reference(kSeriesTarget, -1.66));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    const State state(kSeriesStart, vector_t::Zero(), -1.9, vector_t::Zero(), fixture.node.now());
    while (std::chrono::steady_clock::now() < deadline && !fixture.server->has_failed_.Load()) {
        fixture.server->computeReference(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_TRUE(fixture.server->has_failed_.Load());
    EXPECT_EQ(generator.planningRequests(), 1);
    const std::string error = fixture.client->lastErrorMessage();
    EXPECT_NE(error.find("planning exceeded its 1e-06 s time limit"), std::string::npos) << error;
    EXPECT_NE(error.find("cable_aware_planning_time_limit_s"), std::string::npos) << error;
    // The goal's failure carries the stable code to its result.
    EXPECT_EQ(fixture.client->lastErrorCode(), iii_drone::control::maneuver::ReasonCode::PLANNING_TIME_LIMIT);
    EXPECT_EQ(fixture.server->noted_failure().code, iii_drone::control::maneuver::ReasonCode::PLANNING_TIME_LIMIT);
    EXPECT_NE(fixture.server->noted_failure().reason.find("planning exceeded"), std::string::npos);
}

// A trajectory generator that never answers (a lost request or response)
// fails the goal 2 s after the planning time limit, naming both.
TEST(CableAwarePlanningStart, ANeverAnsweredPlanFailsAfterTheLimitAndItsAllowance) {
    RclcppContext context;
    SlowCableAwareGenerator generator(30.0, 60.0);
    PlanningStartFixture fixture(0.5);
    fixture.start(Reference(kSeriesTarget, -1.66));
    const State state(kSeriesStart, vector_t::Zero(), -1.9, vector_t::Zero(), fixture.node.now());
    const auto started = std::chrono::steady_clock::now();
    const auto deadline = started + std::chrono::seconds(6);
    while (std::chrono::steady_clock::now() < deadline && !fixture.server->has_failed_.Load()) {
        fixture.server->computeReference(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    ASSERT_TRUE(fixture.server->has_failed_.Load());
    // The 0.5 s limit plus the 2.0 s allowance.
    EXPECT_GE(elapsed_s, 2.5);
    EXPECT_LT(elapsed_s, 4.0);
    EXPECT_EQ(fixture.server->noted_failure().code, iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED);
    // The generator is still busy with the request; the goal does not wait.
    fixture.client->Reset();
}

// A cable-aware target inside the clearance plus the arrival tolerance is
// refused with the stable code TARGET_TOO_CLOSE_TO_CONDUCTOR (clients decide
// on the code: the SIM harness's straight fallback, the deploy workflow);
// a target outside it is admitted.
TEST(CableAwarePlanningStart, ATargetTooCloseToAConductorIsRefusedWithItsCode) {
    RclcppContext context;
    // The fixture's trajectory client waits for the generator's service.
    SlowCableAwareGenerator generator(0.0, 5.0);
    PlanningStartFixture fixture(5.0);
    const auto overview = makeSeriesOverview();
    using iii_drone::control::maneuver::ReasonCode;
    (void)iii_drone::control::maneuver::TakeGoalRejection();
    // 1.8 m straight above conductor 4, whatever the (horizontal) line
    // direction: 2.0 m clearance + 0.1 m tolerance + 1 mm are required.
    const iii_drone::control::maneuver::fly_to_position_maneuver_params_t close(
        "world", point_t(-1.6192F, -1.2801F, 2.4370F + 1.8F), 0.0F);
    EXPECT_FALSE(fixture.server->targetSatisfiesCableClearance(close, overview));
    const auto refusal = iii_drone::control::maneuver::TakeGoalRejection();
    EXPECT_EQ(refusal.code, ReasonCode::TARGET_TOO_CLOSE_TO_CONDUCTOR);
    EXPECT_NE(refusal.reason.find("a cable-aware target must be at least 2.1010 m from every conductor"),
        std::string::npos) << refusal.reason;

    const iii_drone::control::maneuver::fly_to_position_maneuver_params_t far(
        "world", point_t(-1.62F, 30.0F, 30.0F), 0.0F);
    EXPECT_TRUE(fixture.server->targetSatisfiesCableClearance(far, overview));
    EXPECT_TRUE(iii_drone::control::maneuver::TakeGoalRejection().empty());
}
