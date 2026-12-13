// The awareness's has_found_initial_location_ is set by the first update that
// determines a location and kept until the handler stops or starts again.
// Until 2026-12-13 the fallback for a disarmed vehicle off the cable and above
// the landed threshold (on a conductor without a latch, a structure, higher
// terrain) cleared the flag whenever it was set, so it flipped on every vehicle
// status and every odometry update while the location stayed ON_GROUND. The
// ground estimator then sampled only while it was set, checked just before the
// odometry update's own location update: with one status per odometry sample
// it found the flag cleared at every sample and never evaluated the rest (N87,
// the 3-of-6 flaky AwarenessRecompute ground test). The estimator no longer
// reads the flag; this test keeps the flag itself stable.
//
// Fed in strict lock step: one status, then one odometry sample, each applied
// before the next is sent; wall time only decides when a lost best-effort
// message is resent, never what is fed.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <iii_drone_configuration/configuration.hpp>
#define private public
#define protected public
#include <iii_drone_core/control/combined_drone_awareness_handler.hpp>
#undef protected
#undef private
#include "../ros_test_isolation.hpp"

using namespace std::chrono_literals;
using iii_drone::adapters::DRONE_LOCATION_IN_FLIGHT;
using iii_drone::adapters::DRONE_LOCATION_ON_GROUND;
using iii_drone::control::CombinedDroneAwarenessHandler;

namespace {

rclcpp::Parameter flagParameter(const std::string & name) {
    if (name.rfind("/tf/", 0) == 0) return rclcpp::Parameter(name, std::string("frame"));
    if (name.find("cable_latch_confirm_min_frames") != std::string::npos) return rclcpp::Parameter(name, 4);
    if (name.find("cable_latch_confirm_min_duration_s") != std::string::npos) return rclcpp::Parameter(name, 2.5);
    if (name.find("cable_latch_use_closed_window") != std::string::npos) return rclcpp::Parameter(name, false);
    if (name.find("use_gripper_status_condition") != std::string::npos) return rclcpp::Parameter(name, false);
    if (name.find("_ms") != std::string::npos) return rclcpp::Parameter(name, 100);
    if (name.find("window_size") != std::string::npos) return rclcpp::Parameter(name, 5);
    if (name.find("ground_estimate_max_rise_m") != std::string::npos) return rclcpp::Parameter(name, 1.0);
    return rclcpp::Parameter(name, 0.5);  // landed_altitude_threshold, on_cable_max_euc_distance
}

class RclcppScope {
public:
    RclcppScope() : initialized_here_(!rclcpp::ok()) {
        if (initialized_here_) iii_drone_test::IsolatedInit();
    }
    ~RclcppScope() {
        if (initialized_here_) rclcpp::shutdown();
    }
private:
    bool initialized_here_;
};

class LockStepAwareness {
public:
    explicit LockStepAwareness(const std::string & name) {
        node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(name);
        std::vector<iii_drone::configuration::configuration_entry_t> entries;
        for (const char * parameter : {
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
            entries.push_back({parameter, flagParameter(parameter).get_type()});
        }
        auto configuration = std::make_shared<iii_drone::configuration::Configuration>(
            name, entries, flagParameter);
        awareness_ = std::make_shared<CombinedDroneAwarenessHandler>(
            configuration, std::make_shared<tf2_ros::Buffer>(node_->get_clock()), node_.get());
        awareness_->Start();
        executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
        executor_->add_node(node_->get_node_base_interface());
        spinner_ = std::thread([this]() { executor_->spin(); });

        publisher_node_ = std::make_shared<rclcpp::Node>(name + "_px4");
        rclcpp::QoS px4_qos(rclcpp::KeepLast(1));
        px4_qos.best_effort().transient_local();  // as PX4's uXRCE-DDS publishers
        status_ = publisher_node_->create_publisher<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status_v1", px4_qos);
        odometry_ = publisher_node_->create_publisher<px4_msgs::msg::VehicleOdometry>("/fmu/out/vehicle_odometry", px4_qos);
        local_position_ = publisher_node_->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", px4_qos);
        for (const auto & publisher : std::vector<rclcpp::PublisherBase *>{
                status_.get(), odometry_.get(), local_position_.get()}) {
            while (publisher->get_subscription_count() == 0) std::this_thread::sleep_for(10ms);
        }
    }

    ~LockStepAwareness() {
        stopSpinning();
        if (started_) awareness_->Stop();
    }

    // Lifecycle transitions run on the node's executor in the maneuver
    // controller, never beside it: stop spinning before Stop()/Start().
    void stopSpinning() {
        if (!spinner_.joinable()) return;
        executor_->cancel();
        spinner_.join();
    }
    void stop() { awareness_->Stop(); started_ = false; }

    // One status, then (after after_status) one odometry sample 10 ms of
    // sample time later; the local position goes with the first step only.
    bool step(bool armed, double altitude_up, const std::function<void()> & after_status = {}) {
        using Clock = std::chrono::steady_clock;
        auto deliver = [](auto send, auto applied) {
            for (int attempt = 0; attempt < 10; ++attempt) {
                send();
                const auto deadline = Clock::now() + 500ms;
                while (Clock::now() < deadline) {
                    if (applied()) return true;
                    std::this_thread::sleep_for(1ms);
                }
            }
            return applied();
        };
        sample_us_ += 10000;
        px4_msgs::msg::VehicleStatus status;
        status.timestamp = sample_us_;
        status.arming_state = armed
            ? px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED
            : px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        status.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        status.nav_state_timestamp = 1000;
        const uint64_t status_us = sample_us_;
        if (!deliver([&] { status_->publish(status); }, [&] {
                const auto evidence = awareness_->GetVehicleNavigationEvidence();
                return evidence.latest && evidence.latest->source_timestamp_us == status_us &&
                    awareness_->adapter().armed() == armed;
            })) return false;
        if (after_status) after_status();

        ++steps_;
        const float x = static_cast<float>(steps_) * 1e-3F;
        px4_msgs::msg::VehicleLocalPosition local;
        local.timestamp = sample_us_;
        local.timestamp_sample = sample_us_;
        local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = true;
        local.xy_global = local.z_global = true;
        local.ref_timestamp = 1000;
        local.ref_lat = 55.4;
        local.ref_lon = 10.4;
        local.ref_alt = 488.25F;
        local.x = x;
        local.z = static_cast<float>(-altitude_up);
        px4_msgs::msg::VehicleOdometry odometry;
        odometry.timestamp = sample_us_;
        odometry.timestamp_sample = sample_us_;
        odometry.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
        odometry.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED;
        odometry.q = {1.0f, 0.0f, 0.0f, 0.0f};
        odometry.position = {x, 0.0f, static_cast<float>(-altitude_up)};
        const bool with_local = !local_sent_;
        const bool applied = deliver(
            [&] {
                if (with_local) local_position_->publish(local);
                odometry_->publish(odometry);
            },
            [&] { return std::abs(awareness_->adapter().state().position().x() - x) < 1e-6F; });
        local_sent_ = local_sent_ || applied;
        return applied;
    }

    CombinedDroneAwarenessHandler & awareness() { return *awareness_; }
    bool flag() const { return awareness_->has_found_initial_location_.Load(); }

private:
    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
    CombinedDroneAwarenessHandler::SharedPtr awareness_;
    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread spinner_;
    rclcpp::Node::SharedPtr publisher_node_;
    rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr status_;
    rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_;
    rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_;
    uint64_t sample_us_ = 1000000;
    int steps_ = 0;
    bool local_sent_ = false;
    bool started_ = true;
};

}  // namespace

// A disarmed rest on a conductor 2.3 m up after a flight (landed threshold 0.5
// m here): the flag stays set after every status and every odometry update,
// the location stays ON_GROUND, and the ground estimator evaluates the rest
// (not learned: above the rise limit after a flight).
TEST(DroneLocationFlag, StaysSetForADisarmedRestAboveTheLandedThreshold) {
    RclcppScope rclcpp_scope;
    LockStepAwareness lock_step("drone_location_flag_rest_test");
    for (int i = 0; i < 30; ++i) ASSERT_TRUE(lock_step.step(false, 0.0)) << "ground step " << i;
    EXPECT_TRUE(lock_step.flag());
    for (int i = 0; i < 20; ++i) ASSERT_TRUE(lock_step.step(true, 6.0)) << "flight step " << i;
    EXPECT_EQ(lock_step.awareness().adapter().drone_location(), DRONE_LOCATION_IN_FLIGHT);
    int cleared_after_status = 0;
    int cleared_after_odometry = 0;
    int not_on_ground = 0;
    for (int i = 0; i < 40; ++i) {
        ASSERT_TRUE(lock_step.step(false, 2.3, [&] { if (!lock_step.flag()) ++cleared_after_status; }))
            << "rest step " << i;
        if (!lock_step.flag()) ++cleared_after_odometry;
        if (lock_step.awareness().adapter().drone_location() != DRONE_LOCATION_ON_GROUND) ++not_on_ground;
    }
    EXPECT_EQ(cleared_after_status, 0);
    EXPECT_EQ(cleared_after_odometry, 0);
    EXPECT_EQ(not_on_ground, 0);
    const std::string description = lock_step.awareness().GroundEstimateDescription();
    EXPECT_NE(description.find("not learned"), std::string::npos) << description;
    EXPECT_NEAR(lock_step.awareness().adapter().ground_altitude_estimate(), 0.0, 1e-5);
}

// A stop (lifecycle deactivate) clears the flag, and so does the next start:
// the location is then found afresh. (A Stop -> Start -> Stop cycle in one test
// process hangs at process exit in about 4 of 10 runs under load, independent
// of this flag; reported separately, so Start is not exercised here.)
TEST(DroneLocationFlag, IsClearedByStop) {
    RclcppScope rclcpp_scope;
    LockStepAwareness lock_step("drone_location_flag_restart_test");
    for (int i = 0; i < 5; ++i) ASSERT_TRUE(lock_step.step(false, 0.0)) << "step " << i;
    EXPECT_TRUE(lock_step.flag());
    lock_step.stopSpinning();
    lock_step.stop();
    EXPECT_FALSE(lock_step.flag());
}
