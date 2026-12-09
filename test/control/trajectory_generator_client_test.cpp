#include <chrono>
#include <atomic>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <iii_drone_core/adapters/reference_adapter.hpp>
#include <iii_drone_core/control/maneuver/object_tracking_session.hpp>
#include <iii_drone_core/control/trajectory_generator_client.hpp>
#include "../ros_test_isolation.hpp"

namespace {

using iii_drone::configuration::Configuration;
using iii_drone::configuration::configuration_entry_t;
using iii_drone::control::Reference;
using iii_drone::control::State;
using iii_drone::control::TrajectoryGeneratorClient;
using iii_drone::control::positional;
using iii_drone::types::point_t;
using iii_drone::types::vector_t;
using ComputeTrajectory = iii_drone_interfaces::srv::ComputeReferenceTrajectory;

constexpr char kServiceName[] =
    "/control/trajectory_generator/compute_reference_trajectory";

class RclcppContext {
public:
    RclcppContext() : initialized_here_(!rclcpp::ok()) {
        if (initialized_here_) {
            iii_drone_test::IsolatedInit();
        }
    }

    ~RclcppContext() {
        if (initialized_here_) {
            rclcpp::shutdown();
        }
    }

private:
    bool initialized_here_;
};

Configuration::SharedPtr makeConfiguration() {
    const std::vector<configuration_entry_t> entries{
        {"/control/maneuver_controller/generate_trajectories_poll_period_ms",
            rclcpp::ParameterType::PARAMETER_INTEGER},
        {"/control/maneuver_controller/generate_trajectories_timeout_ms",
            rclcpp::ParameterType::PARAMETER_INTEGER},
    };
    return std::make_shared<Configuration>(
        "trajectory_generator_client_test",
        entries,
        [](const std::string & name) {
            if (name == "/control/maneuver_controller/generate_trajectories_poll_period_ms") {
                return rclcpp::Parameter(name, 1);
            }
            return rclcpp::Parameter(name, 1000);
        }
    );
}

Reference responseReference(size_t request_number) {
    const double offset = static_cast<double>(request_number * 10U);
    return Reference(
        point_t(50.0 + offset, 60.0, 70.0),
        0.7,
        vector_t(1.0, 2.0, 3.0),
        0.4,
        vector_t::Zero(),
        0.0,
        rclcpp::Time(200 + static_cast<int32_t>(request_number), 0)
    );
}

}  // namespace

TEST(TrajectoryGeneratorClientTest, FailedEmptyReplanPreservesCacheAndResetClearsFailure) {
    RclcppContext context;
    rclcpp_lifecycle::LifecycleNode node("trajectory_generator_client_empty_response_test");
    std::atomic_size_t service_request_count{0U};
    auto service = node.create_service<ComputeTrajectory>(
        kServiceName,
        [&service_request_count](
            const ComputeTrajectory::Request::SharedPtr,
            ComputeTrajectory::Response::SharedPtr response
        ) {
            const size_t request_number = ++service_request_count;
            if (request_number == 2U) {
                response->success = false;
                // Even an empty service error must be surfaced as a failure.
                return;
            }
            response->success = true;
            response->reference_trajectory.references.push_back(
                iii_drone::adapters::ReferenceAdapter(
                    responseReference(request_number)
                ).ToMsg()
            );
        }
    );
    auto callback_group = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    TrajectoryGeneratorClient client(&node, makeConfiguration(), callback_group);
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node.get_node_base_interface());
    std::thread spin_thread([&executor] { executor.spin(); });

    const State first_state(
        point_t(1.0, 2.0, 3.0), vector_t(0.0, 0.0, 0.0), 0.2,
        vector_t(0.0, 0.0, 0.0), rclcpp::Time(10, 0)
    );
    const Reference target(point_t(4.0, 5.0, 6.0), -0.2);
    const Reference first_plan = client.ComputeReference(
        first_state, target, true, true, positional
    );
    EXPECT_NEAR(first_plan.position().x(), 60.0, 1.0e-12);

    // A failed replan surfaces the failure and keeps the last usable plan.
    const State later_state(
        first_state.position(), first_state.velocity(), first_state.yaw(),
        first_state.angular_velocity(), first_state.stamp() + rclcpp::Duration::from_seconds(0.2)
    );
    EXPECT_THROW(
        client.ComputeReference(later_state, target, true, false, positional),
        std::runtime_error
    );
    const Reference preserved_plan = client.GetReferenceTrajectory().references()[0];
    EXPECT_NEAR(preserved_plan.position().x(), 60.0, 1.0e-12);

    // A reset clears the failure and the next plan is used again.
    const State recovery_state(
        point_t(-1.0, -2.0, -3.0), vector_t(0.1, 0.2, 0.3), -0.4,
        vector_t(0.0, 0.0, 0.5), rclcpp::Time(11, 0)
    );
    const Reference recovered_plan = client.ComputeReference(
        recovery_state, target, true, true, positional
    );
    EXPECT_NEAR(recovered_plan.position().x(), 80.0, 1.0e-12);
    EXPECT_TRUE(client.lastRequestSucceeded());

    executor.cancel();
    spin_thread.join();
    EXPECT_EQ(service_request_count.load(), 3U);
    executor.remove_node(node.get_node_base_interface());
}

TEST(TrajectoryGeneratorClientTest, InterpolationRequestsAreSentOnEveryCall) {
    RclcppContext context;
    rclcpp_lifecycle::LifecycleNode node("trajectory_generator_client_interpolation_test");
    std::atomic_size_t service_request_count{0U};
    auto service = node.create_service<ComputeTrajectory>(
        kServiceName,
        [&service_request_count](
            const ComputeTrajectory::Request::SharedPtr,
            ComputeTrajectory::Response::SharedPtr response
        ) {
            const size_t request_number = ++service_request_count;
            const Reference result = responseReference(request_number);
            response->success = true;
            response->reference_trajectory.references.push_back(
                iii_drone::adapters::ReferenceAdapter(result).ToMsg()
            );
        }
    );
    auto callback_group = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    TrajectoryGeneratorClient client(&node, makeConfiguration(), callback_group);
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node.get_node_base_interface());
    std::thread spin_thread([&executor] { executor.spin(); });

    const rclcpp::Time stamp(3'000'000'000);
    const Reference start(point_t(0.0, 0.0, 1.0), 0.0, vector_t::Zero(), 0.0,
        vector_t::Zero(), 0.0, stamp);
    const Reference target(point_t(1.0, 0.0, 1.0), 0.0, vector_t::Zero(), 0.0,
        vector_t::Zero(), 0.0, stamp);
    static_cast<void>(client.ComputeReference(start, target, true, true, positional));
    static_cast<void>(client.ComputeReference(start, target, true, false, positional));

    // State-seeded requests 50 ms apart are each sent; nothing throttles them
    // to a control step.
    for (int index = 0; index < 3; ++index) {
        const State state(
            point_t(0.0, 0.0, 1.0), vector_t::Zero(), 0.0, vector_t::Zero(),
            rclcpp::Time(4'000'000'000 + static_cast<int64_t>(index) * 50'000'000)
        );
        const Reference output = client.ComputeReference(
            state, target, true, index == 0, positional
        );
        EXPECT_TRUE(output.position().allFinite());
    }

    executor.cancel();
    spin_thread.join();
    EXPECT_EQ(service_request_count.load(), 5U);
    executor.remove_node(node.get_node_base_interface());
}

TEST(TrajectoryGeneratorClientTest, ObjectTrackingStaleCauseThroughBoundedPositionalRpc) {
    using Session = iii_drone::control::maneuver::ObjectTrackingSession;
    using iii_drone::control::MeasuredOdometrySnapshot;
    using iii_drone::control::bounded_positional;
    RclcppContext context;
    rclcpp_lifecycle::LifecycleNode node("object_tracking_stale_rpc_test");
    std::atomic<int> service_delay_ms{270};
    std::atomic<int> bounded_requests{0};
    auto stamp = [](int64_t nanoseconds) {
        return rclcpp::Time(nanoseconds, RCL_ROS_TIME);
    };
    const Reference seed(point_t(0.0f, 0.0f, 2.0f), 0.0, vector_t::Zero(),
        0.0, vector_t::Zero(), 0.0, stamp(100'000'000'000LL));
    auto service = node.create_service<ComputeTrajectory>(
        kServiceName,
        [&](const ComputeTrajectory::Request::SharedPtr request,
            ComputeTrajectory::Response::SharedPtr response) {
            if (request->trajectory_mode.mode == bounded_positional &&
                request->use_start_reference) {
                ++bounded_requests;
            }
            const int delay = service_delay_ms.load();
            if (delay > 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(delay));
            }
            response->success = true;
            response->reference_trajectory.references.push_back(
                iii_drone::adapters::ReferenceAdapter(seed).ToMsg());
        });
    auto callback_group = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    TrajectoryGeneratorClient client(&node, makeConfiguration(), callback_group);
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node.get_node_base_interface());
    std::thread spin_thread([&executor] { executor.spin(); });

    const std::string owner = "mri1-object-stale-rpc-0000000000000001";
    const Reference target(point_t(0.2f, 0.0f, 2.0f), 0.0, vector_t::Zero(),
        0.0, vector_t::Zero(), 0.0, stamp(100'000'000'000LL));
    auto planner = [&](const Reference & start, const Reference & goal, bool reset) {
        return client.ComputeReference(start, goal, true, reset, bounded_positional);
    };
    auto measuredAt = [&](int64_t receipt_ns, uint64_t sample_us) {
        MeasuredOdometrySnapshot measured;
        measured.state = State(seed.position(), vector_t::Zero(), 0.0,
            vector_t::Zero(), stamp(receipt_ns));
        measured.receipt_stamp = stamp(receipt_ns);
        measured.source_sample_timestamp_us = sample_us;
        return measured;
    };
    Reference output;
    std::string reason;

    // The real blocking client call takes longer than the unchanged command
    // freshness budget, while the next measured sample itself is fresh.
    Session delayed(planner, seed, owner, 1, stamp(100'000'000'000LL),
        1.0, Session::Limits{});
    EXPECT_TRUE(delayed.Compute(target,
        measuredAt(100'000'000'000LL, 100'000'000), stamp(100'000'000'000LL),
        owner, 1, 1.0, 0.4, output, reason)) << reason;
    EXPECT_FALSE(delayed.Compute(target,
        measuredAt(100'300'000'000LL, 100'300'000), stamp(100'300'000'000LL),
        owner, 1, 1.0, 0.4, output, reason));
    EXPECT_NE(reason.find("odometry_stale=false"), std::string::npos) << reason;
    EXPECT_NE(reason.find("command_stale=true"), std::string::npos) << reason;
    EXPECT_NE(reason.find("odometry_age_s=0.000000"), std::string::npos) << reason;
    EXPECT_NE(reason.find("command_age_s=0.300000"), std::string::npos) << reason;
    const std::string planner_field = "prior_planner_rpc_ms=";
    const auto planner_field_at = reason.find(planner_field);
    EXPECT_NE(planner_field_at, std::string::npos) << reason;
    if (planner_field_at != std::string::npos) {
        EXPECT_GE(std::stod(reason.substr(planner_field_at + planner_field.size())), 250.0);
    }
    EXPECT_NE(reason.find("prior_stop_certification_ms="), std::string::npos) << reason;
    EXPECT_NE(reason.find("emission_ros_ns=100300000000"), std::string::npos) << reason;
    EXPECT_NE(reason.find("emission_clock_type=" +
        std::to_string(static_cast<int>(RCL_ROS_TIME))), std::string::npos) << reason;
    EXPECT_NE(reason.find("last_command_ros_ns=100000000000"), std::string::npos) << reason;
    EXPECT_NE(reason.find("receipt_ros_ns=100300000000"), std::string::npos) << reason;
    EXPECT_NE(reason.find("source_sample_us=100300000"), std::string::npos) << reason;
    EXPECT_NE(reason.find("reset_counter=0"), std::string::npos) << reason;

    // A duplicate PX4 sample retains its original receipt stamp; the newly
    // emitted command remains fresh when that measured age crosses 250 ms.
    service_delay_ms = 0;
    Session duplicate(planner, seed.CopyWithNewStamp(stamp(200'000'000'000LL)),
        owner, 2, stamp(200'000'000'000LL), 1.0, Session::Limits{});
    EXPECT_TRUE(duplicate.Compute(target,
        measuredAt(199'760'000'000LL, 199'760'000), stamp(200'000'000'000LL),
        owner, 2, 1.0, 0.4, output, reason)) << reason;
    EXPECT_FALSE(duplicate.Compute(target,
        measuredAt(199'760'000'000LL, 199'760'000), stamp(200'020'000'000LL),
        owner, 2, 1.0, 0.4, output, reason));
    EXPECT_NE(reason.find("odometry_stale=true"), std::string::npos) << reason;
    EXPECT_NE(reason.find("command_stale=false"), std::string::npos) << reason;
    EXPECT_NE(reason.find("odometry_age_s=0.260000"), std::string::npos) << reason;
    EXPECT_NE(reason.find("command_age_s=0.020000"), std::string::npos) << reason;
    EXPECT_EQ(bounded_requests.load(), 2);

    executor.cancel();
    spin_thread.join();
    executor.remove_node(node.get_node_base_interface());
}
