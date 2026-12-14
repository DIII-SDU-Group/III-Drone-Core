#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include <px4_msgs/msg/vehicle_odometry.hpp>

#include <iii_drone_configuration/configuration.hpp>
#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>
#include "../ros_test_isolation.hpp"

using namespace std::chrono_literals;
using iii_drone::control::CombinedDroneAwarenessHandler;

namespace {

rclcpp::Parameter awarenessParameter(const std::string & name) {
    if (name.rfind("/tf/", 0) == 0) return rclcpp::Parameter(name, std::string("frame"));
    if (name.find("cable_latch_confirm_min_frames") != std::string::npos) return rclcpp::Parameter(name, 4);
    if (name.find("cable_latch_confirm_min_duration_s") != std::string::npos) return rclcpp::Parameter(name, 2.5);
    if (name.find("cable_latch_use_closed_window") != std::string::npos) return rclcpp::Parameter(name, false);
    if (name.find("use_gripper_status_condition") != std::string::npos) {
        return rclcpp::Parameter(name, false);
    }
    if (name.find("_ms") != std::string::npos || name.find("window_size") != std::string::npos) {
        return rclcpp::Parameter(name, 100);
    }
    return rclcpp::Parameter(name, 0.5);
}

}  // namespace

// HIL soak runs 6 and 7: maneuver_controller's odometry callback shared the node's
// default (MutuallyExclusive) group with every other awareness callback and
// kept one sample, so a ~200 ms default-group callback silently dropped the
// PX4 samples in between and the object-tracking continuity guard failed a
// FlyToObject approach. Odometry ingress must keep a continuous sample
// sequence while the default group is busy.
TEST(OdometryIngress, StaysContinuousWhileTheDefaultCallbackGroupIsBlocked) {
    const bool initialized_here = !rclcpp::ok();
    if (initialized_here) iii_drone_test::IsolatedInit();
    {
        auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("odometry_ingress_starvation_test");
        std::vector<iii_drone::configuration::configuration_entry_t> entries;
        for (const char * name : {
                "/control/maneuver_controller/combined_drone_awareness_pub_period_ms",
                "/control/maneuver_controller/ground_estimate_update_period_ms",
                "/control/maneuver_controller/ground_estimate_window_size",
                "/control/maneuver_controller/ground_estimate_max_rise_m",
                "/control/maneuver_controller/landed_altitude_threshold",
                "/control/maneuver_controller/on_cable_max_euc_distance",
                "/control/maneuver_controller/use_gripper_status_condition",
                "/control/maneuver_controller/cable_latch_confirm_min_frames",
                "/control/maneuver_controller/cable_latch_confirm_min_duration_s",
                "/control/maneuver_controller/cable_latch_use_closed_window",
                "/tf/cable_gripper_frame_id", "/tf/drone_frame_id",
                "/tf/ground_frame_id", "/tf/world_frame_id"}) {
            entries.push_back({name, awarenessParameter(name).get_type()});
        }
        auto configuration = std::make_shared<iii_drone::configuration::Configuration>(
            "odometry-ingress-starvation-test", entries, awarenessParameter);
        auto awareness = std::make_shared<CombinedDroneAwarenessHandler>(
            configuration, std::make_shared<tf2_ros::Buffer>(node->get_clock()), node.get());
        awareness->Start();

        // Occupies every thread of the node's executor for 300 ms (HIL run 7:
        // with its own callback group the ingress still waited ~190 ms for a
        // free pool thread): the default group and a second, reentrant one.
        // Both blockers hold their thread for the same 300 ms, counted from the
        // moment both are in (under load the second timer may fire late; the
        // stall must not shrink then: W7 n1216 and CI 12-13 saw 10 and 13 of
        // the 20 samples the check below needs).
        std::atomic<bool> start_block{false};
        std::atomic<int> blocking{0};
        std::atomic<int> blocked{0};
        auto block_once = [&](std::atomic<bool> & done) {
            if (!start_block || done.exchange(true)) return;
            ++blocked;
            const auto give_up = std::chrono::steady_clock::now() + 2s;
            while (blocked.load() < 2 && std::chrono::steady_clock::now() < give_up) {
                std::this_thread::sleep_for(1ms);
            }
            ++blocking;
            std::this_thread::sleep_for(300ms);
            --blocking;
        };
        std::atomic<bool> default_done{false};
        std::atomic<bool> reentrant_done{false};
        auto default_blocker = node->create_wall_timer(5ms, [&]() { block_once(default_done); });
        auto reentrant_group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        auto reentrant_blocker = node->create_wall_timer(
            5ms, [&]() { block_once(reentrant_done); }, reentrant_group);

        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        executor.add_node(node->get_node_base_interface());
        std::thread spinner([&executor]() { executor.spin(); });

        auto publisher_node = std::make_shared<rclcpp::Node>("odometry_ingress_publisher");
        rclcpp::QoS qos(rclcpp::KeepLast(1));
        qos.best_effort().transient_local();  // as PX4's uXRCE-DDS publishers
        auto publisher = publisher_node->create_publisher<px4_msgs::msg::VehicleOdometry>(
            "/fmu/out/vehicle_odometry", qos);
        while (publisher->get_subscription_count() == 0) std::this_thread::sleep_for(10ms);

        px4_msgs::msg::VehicleOdometry odometry;
        odometry.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
        odometry.q = {1.0f, 0.0f, 0.0f, 0.0f};
        uint64_t sample_us = 1000000;
        int published_while_blocked = 0;
        std::map<uint64_t, int64_t> published_at_ns;  // sample -> steady time of its publish
        // Warm up for 200 ms, stall the executor for 300 ms, then 60 ms more
        // once the stall is over: the whole stall stays inside the 64-entry
        // ingress history. Samples follow an 8 ms grid (sleep_until), so a
        // loaded host delays them but does not thin them out.
        const auto begin = std::chrono::steady_clock::now();
        const auto give_up = begin + 5s;
        auto next = begin;
        std::chrono::steady_clock::time_point stall_over{};
        while (std::chrono::steady_clock::now() < give_up) {
            const auto now = std::chrono::steady_clock::now();
            if (now > begin + 200ms) start_block = true;
            if (stall_over == std::chrono::steady_clock::time_point{} && blocked.load() == 2 &&
                blocking.load() == 0 && published_while_blocked > 0) {
                stall_over = now;
            }
            if (stall_over != std::chrono::steady_clock::time_point{} && now > stall_over + 60ms) break;
            sample_us += 8000;  // PX4 publishes vehicle_odometry at 125 Hz
            odometry.timestamp = sample_us;
            odometry.timestamp_sample = sample_us;
            published_at_ns[sample_us] = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            publisher->publish(odometry);
            if (blocking == 2) ++published_while_blocked;
            next += 8ms;
            std::this_thread::sleep_until(next);
        }
        std::this_thread::sleep_for(100ms);
        ASSERT_EQ(blocked.load(), 2);
        ASSERT_GT(published_while_blocked, 20);
        ASSERT_EQ(blocking.load(), 0);

        const auto diagnostics = awareness->TryGetOdometryIngressDiagnostics();
        ASSERT_TRUE(diagnostics.available);
        ASSERT_GT(diagnostics.history_count, 32u);
        uint64_t max_interval_us = 0;
        int64_t max_latency_ns = 0;
        for (size_t i = 0; i < diagnostics.history_count; ++i) {
            const auto & current = diagnostics.history[i];
            const auto published = published_at_ns.find(current.source_sample_timestamp_us);
            if (published != published_at_ns.end()) {
                max_latency_ns = std::max(max_latency_ns, current.callback_entry_steady_ns - published->second);
            }
            if (i == 0) continue;
            const auto & previous = diagnostics.history[i - 1];
            if (current.source_sample_timestamp_us > previous.source_sample_timestamp_us) {
                max_interval_us = std::max(max_interval_us,
                    current.source_sample_timestamp_us - previous.source_sample_timestamp_us);
            }
        }
        // Best-effort loopback may drop a rare sample; a 300 ms default-group
        // stall must not.
        EXPECT_LE(max_interval_us, 40000u);
        // And they are ingested promptly, not as a late backlog: each within
        // 100 ms of its publish, where a backlog behind the stall waits up to
        // 300 ms. Measured from the publish, not between ingress entries, so a
        // host that delays the publisher does not count against the ingress;
        // the bound leaves room for a CPU-quota-throttled container (~50 ms).
        EXPECT_LE(max_latency_ns, 100000000);

        executor.cancel();
        spinner.join();
        awareness->Stop();
    }
    if (initialized_here) rclcpp::shutdown();
}
