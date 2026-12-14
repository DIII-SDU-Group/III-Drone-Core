#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>

#include <magnetic_charger_gripper_interfaces/msg/gripper_status.hpp>
#include <iii_drone_interfaces/msg/powerline.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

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
    if (name.find("_ms") != std::string::npos) return rclcpp::Parameter(name, 100);
    if (name.find("window_size") != std::string::npos) return rclcpp::Parameter(name, 5);
    if (name.find("ground_estimate_max_rise_m") != std::string::npos) return rclcpp::Parameter(name, 1.0);
    return rclcpp::Parameter(name, 0.5);
}

// A disarmed vehicle on the ground: the handler, its executor and PX4-like
// publishers of status, odometry and local position.
class GroundedAwareness {
public:
    explicit GroundedAwareness(const std::string & name) {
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
            entries.push_back({parameter, awarenessParameter(parameter).get_type()});
        }
        auto configuration = std::make_shared<iii_drone::configuration::Configuration>(
            name, entries, awarenessParameter);
        awareness_ = std::make_shared<CombinedDroneAwarenessHandler>(
            configuration, std::make_shared<tf2_ros::Buffer>(node_->get_clock()), node_.get());
        awareness_->Start();
        executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
            rclcpp::ExecutorOptions(), 2);
        executor_->add_node(node_->get_node_base_interface());
        spinner_ = std::thread([this]() { executor_->spin(); });
        // cancel() before spin() has begun is lost (spin() sets the flag again) and the
        // destructor's join() then waits forever: a short test on a loaded host hung so
        // (W7 n1216b/c 1.3). Wait until it spins.
        for (int i = 0; i < 5000 && !executor_->is_spinning(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));

        publisher_node_ = std::make_shared<rclcpp::Node>(name + "_px4");
        rclcpp::QoS px4_qos(rclcpp::KeepLast(1));
        px4_qos.best_effort().transient_local();  // as PX4's uXRCE-DDS publishers
        status_ = publisher_node_->create_publisher<px4_msgs::msg::VehicleStatus>(
            "/fmu/out/vehicle_status_v1", px4_qos);
        odometry_ = publisher_node_->create_publisher<px4_msgs::msg::VehicleOdometry>(
            "/fmu/out/vehicle_odometry", px4_qos);
        local_position_ = publisher_node_->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", px4_qos);
        gripper_ = publisher_node_->create_publisher<magnetic_charger_gripper_interfaces::msg::GripperStatus>(
            "/payload/charger_gripper/gripper_status", 10);
        powerline_ = publisher_node_->create_publisher<iii_drone_interfaces::msg::Powerline>(
            "/perception/pl_mapper/powerline", 10);
        for (const auto & publisher : std::vector<rclcpp::PublisherBase *>{
                status_.get(), odometry_.get(), local_position_.get(), gripper_.get(), powerline_.get()}) {
            while (publisher->get_subscription_count() == 0) std::this_thread::sleep_for(10ms);
        }
    }

    ~GroundedAwareness() {
        executor_->cancel();
        spinner_.join();
        awareness_->Stop();
    }

    // One PX4 cycle: status, local position (reference altitude
    // reference_altitude_amsl) and odometry at the ground.
    void publishCycle(double reference_altitude_amsl, bool armed = false, double altitude_up = 0.0) {
        sample_us_ += 10000;
        px4_msgs::msg::VehicleStatus status;
        status.timestamp = sample_us_;
        status.arming_state = armed
            ? px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED
            : px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
        status.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        status_->publish(status);

        px4_msgs::msg::VehicleLocalPosition local;
        local.timestamp = sample_us_;
        local.timestamp_sample = sample_us_;
        local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = true;
        local.xy_global = local.z_global = true;
        local.ref_timestamp = 1000;
        local.ref_lat = 55.4;
        local.ref_lon = 10.4;
        local.ref_alt = static_cast<float>(reference_altitude_amsl);
        local_position_->publish(local);

        px4_msgs::msg::VehicleOdometry odometry;
        odometry.timestamp = sample_us_;
        odometry.timestamp_sample = sample_us_;
        odometry.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
        odometry.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED;
        odometry.q = {1.0f, 0.0f, 0.0f, 0.0f};
        odometry.position = {0.0f, 0.0f, static_cast<float>(-altitude_up)};
        odometry_->publish(odometry);
    }

    // One PX4 cycle in lock step with the handler: the status, then the
    // local position and odometry 10 ms of sample time later, each fed only
    // after the handler has applied the one before (no wall-time pacing). The
    // odometry's x carries a step counter, so the step is applied when the
    // awareness state shows it. A message the handler has not applied within
    // 0.5 s is sent again, identical (best-effort DDS may drop one while the
    // reader is still matching the writer, under load at start-up), up to 10
    // times: wall time only decides when to resend, never what is fed.
    bool step(bool armed, double altitude_up, double reference_altitude_amsl = 488.25) {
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
        status.nav_state_timestamp = 1000;  // the handler keeps a status with a valid nav-state time
        // Applied when the handler holds this status (its sample time) and the
        // awareness shows its arming state.
        const uint64_t status_us = sample_us_;
        if (!deliver([&] { status_->publish(status); },
                     [&] {
                         const auto evidence = awareness_->GetVehicleNavigationEvidence();
                         return evidence.latest && evidence.latest->source_timestamp_us == status_us &&
                             awareness_->adapter().armed() == armed;
                     })) return false;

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
        local.ref_alt = static_cast<float>(reference_altitude_amsl);
        local.x = x;
        local.z = static_cast<float>(-altitude_up);

        px4_msgs::msg::VehicleOdometry odometry;
        odometry.timestamp = sample_us_;
        odometry.timestamp_sample = sample_us_;
        odometry.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
        odometry.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED;
        odometry.q = {1.0f, 0.0f, 0.0f, 0.0f};
        odometry.position = {x, 0.0f, static_cast<float>(-altitude_up)};
        // The local position (the reference altitude and reset provenance) is
        // sent with the first step only: afterwards every step is exactly one
        // vehicle status and one odometry update, the interleaving in which the
        // pre-2026-12-13 estimator never evaluated a disarmed rest above the
        // landed threshold (its location flag toggled twice per step).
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

    void publishGripper(bool open) {
        magnetic_charger_gripper_interfaces::msg::GripperStatus status;
        status.gripper_status = open
            ? magnetic_charger_gripper_interfaces::msg::GripperStatus::GRIPPER_STATUS_OPEN
            : magnetic_charger_gripper_interfaces::msg::GripperStatus::GRIPPER_STATUS_CLOSED;
        gripper_->publish(status);
    }

    // One line at the gripper (all frames are "frame" here: the gripper is at
    // the drone), with the mapper's estimate.
    void publishLineAtTheGripper(uint8_t estimate) {
        iii_drone_interfaces::msg::Powerline powerline;
        powerline.estimate = estimate;
        iii_drone_interfaces::msg::SingleLine line;
        line.header.frame_id = "frame";
        line.id = 3;
        line.in_field_of_view = true;
        line.pose.orientation.w = 1.0;
        powerline.lines.push_back(line);
        powerline.projection_plane.normal.x = 1.0;
        powerline_->publish(powerline);
    }

    CombinedDroneAwarenessHandler & awareness() { return *awareness_; }
    rclcpp::Node & publisher_node() { return *publisher_node_; }

private:
    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
    CombinedDroneAwarenessHandler::SharedPtr awareness_;
    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread spinner_;
    rclcpp::Node::SharedPtr publisher_node_;
    rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr status_;
    rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_;
    rclcpp::Publisher<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_;
    rclcpp::Publisher<magnetic_charger_gripper_interfaces::msg::GripperStatus>::SharedPtr gripper_;
    rclcpp::Publisher<iii_drone_interfaces::msg::Powerline>::SharedPtr powerline_;
    uint64_t sample_us_ = 1000000;
    int steps_ = 0;
    bool local_sent_ = false;
};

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

}  // namespace

// The ground's AMSL altitude used to come from a 100 Hz global-position
// subscription; PX4 derives the global altitude from the local position's
// reference altitude, which the handler already receives.
TEST(AwarenessRecompute, GroundAmslIsTheEstimatePlusTheLocalReferenceAltitude) {
    RclcppScope rclcpp_scope;
    GroundedAwareness grounded("awareness_ground_amsl_test");
    const auto end = std::chrono::steady_clock::now() + 1500ms;
    while (std::chrono::steady_clock::now() < end) {
        grounded.publishCycle(488.25);
        std::this_thread::sleep_for(10ms);
    }
    const auto adapter = grounded.awareness().adapter();
    EXPECT_NEAR(adapter.ground_altitude_estimate(), 0.0, 1e-6);
    EXPECT_NEAR(adapter.ground_altitude_estimate_amsl(), 488.25, 1e-3);
}

// SIM soak-4 S011: after a flight the vehicle was put down by PX4 Land on
// conductor 4, 2.3 m up, disarmed and off any cable target. The ground estimate
// keeps the ground it rested on before (ground_estimate_max_rise_m, 1.0 m in
// this test's configuration), and its description names the held rest.
//
// Fed in lock step (status, then odometry, each applied before the next).
// Before 2026-12-13 the estimator only sampled while the location's
// has_found_initial_location_ held, which a disarmed vehicle above the landed
// threshold toggles on each status and each odometry update: with exactly one
// status per odometry sample it was false at every odometry sample and the rest
// on the conductor was never evaluated (this test, paced by wall time with a
// local position per cycle, failed 3 of 6 runs; in this lock step it fails
// every run on that code).
TEST(AwarenessRecompute, ARestOnAConductorAfterAFlightIsNotLearnedAsGround) {
    RclcppScope rclcpp_scope;
    GroundedAwareness grounded("awareness_ground_held_test");
    auto steps = [&](int count, bool armed, double altitude_up) {
        for (int i = 0; i < count; ++i) {
            ASSERT_TRUE(grounded.step(armed, altitude_up)) << "step " << i << " not applied after 10 sends";
        }
    };
    // 100 ms sample period (test configuration), 10 ms per step: 30 steps
    // take 3 samples; the window is 5.
    steps(60, false, 0.0);
    EXPECT_NEAR(grounded.awareness().adapter().ground_altitude_estimate(), 0.0, 1e-6);
    steps(20, true, 6.0);
    // The first disarmed sample after the flight is evaluated at once.
    steps(1, false, 2.3);
    std::string description = grounded.awareness().GroundEstimateDescription();
    EXPECT_NE(description.find("not learned"), std::string::npos) << description;
    steps(60, false, 2.3);
    const auto adapter = grounded.awareness().adapter();
    EXPECT_NEAR(adapter.ground_altitude_estimate(), 0.0, 1e-6);
    EXPECT_NEAR(adapter.ground_altitude_estimate_amsl(), 488.25, 1e-3);
    description = grounded.awareness().GroundEstimateDescription();
    EXPECT_NE(description.find("not learned"), std::string::npos) << description;
    EXPECT_NE(description.find("after a flight"), std::string::npos) << description;
    // Carried off the structure and set down on the ground: learned again
    // (5-sample window, one sample per 10 steps).
    steps(60, false, 0.1);
    EXPECT_NEAR(grounded.awareness().adapter().ground_altitude_estimate(), 0.1, 1e-5);
}

// A landing on terrain within the rise limit (1.0 m here) but above the landed
// threshold (0.5 m here) is learned whatever the location says: the same
// toggling used to skip it.
TEST(AwarenessRecompute, ARestWithinTheRiseLimitIsLearnedAfterAFlight) {
    RclcppScope rclcpp_scope;
    GroundedAwareness grounded("awareness_ground_rise_test");
    auto steps = [&](int count, bool armed, double altitude_up) {
        for (int i = 0; i < count; ++i) {
            ASSERT_TRUE(grounded.step(armed, altitude_up)) << "step " << i << " not applied after 10 sends";
        }
    };
    steps(60, false, 0.0);
    steps(20, true, 4.0);
    steps(60, false, 0.8);
    EXPECT_NEAR(grounded.awareness().adapter().ground_altitude_estimate(), 0.8, 1e-5);
}

// Every /tf listener receives each ground frame; only rviz shows it. With a
// steady estimate it is published once and then once a second, not at the
// estimate's 10 Hz (test parameters) or 20 Hz (flight parameters).
TEST(AwarenessRecompute, SteadyGroundFrameIsPublishedOnceASecond) {
    RclcppScope rclcpp_scope;
    GroundedAwareness grounded("awareness_ground_frame_test");
    std::atomic<int> ground_frames{0};
    auto subscription = grounded.publisher_node().create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", 100, [&ground_frames](const tf2_msgs::msg::TFMessage::SharedPtr message) {
            ground_frames += static_cast<int>(message->transforms.size());
        });
    rclcpp::executors::SingleThreadedExecutor listener;
    listener.add_node(grounded.publisher_node().get_node_base_interface());
    // Settle the estimate, then count over two seconds.
    auto publish_for = [&](std::chrono::milliseconds duration) {
        const auto end = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < end) {
            grounded.publishCycle(488.25);
            listener.spin_some(5ms);
            std::this_thread::sleep_for(5ms);
        }
    };
    publish_for(1000ms);
    ground_frames = 0;
    publish_for(2000ms);
    EXPECT_GE(ground_frames.load(), 1);
    EXPECT_LE(ground_frames.load(), 3);
}

// Gripper status arrives at 50-100 Hz and recomputes the awareness only when
// open/closed changes: every change must still reach it.
TEST(AwarenessRecompute, GripperChangesReachTheAwareness) {
    RclcppScope rclcpp_scope;
    GroundedAwareness grounded("awareness_gripper_test");
    auto expect_gripper = [&](bool open) {
        const auto end = std::chrono::steady_clock::now() + 1000ms;
        while (std::chrono::steady_clock::now() < end) {
            grounded.publishCycle(488.25);
            grounded.publishGripper(open);
            std::this_thread::sleep_for(10ms);
            if (grounded.awareness().gripper_open() == open) return true;
        }
        return false;
    };
    EXPECT_TRUE(expect_gripper(false));
    EXPECT_TRUE(expect_gripper(true));
    EXPECT_TRUE(expect_gripper(false));
}

// 2026-12-11 (N65): a frozen PL mapper left behind by a finished mission keeps
// its lines fixed next to the gripper wherever the drone goes. Armed on the
// ground, Core counted that as "on cable" and refused the takeoff. Frozen lines
// put the vehicle on the cable only with a confirmed latch; measured lines by
// their distance, as before.
TEST(AwarenessRecompute, FrozenLinesAloneDoNotPutTheVehicleOnTheCable) {
    using Msg = iii_drone_interfaces::msg::Powerline;
    using iii_drone::adapters::DRONE_LOCATION_IN_FLIGHT;
    using iii_drone::adapters::DRONE_LOCATION_ON_CABLE;
    RclcppScope rclcpp_scope;
    GroundedAwareness armed("awareness_frozen_lines_test");
    auto location_for = [&](uint8_t estimate, std::optional<bool> gripper_open, std::chrono::milliseconds duration) {
        const auto end = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < end) {
            armed.publishCycle(488.25, true);
            armed.publishLineAtTheGripper(estimate);
            if (gripper_open) armed.publishGripper(*gripper_open);
            std::this_thread::sleep_for(20ms);
        }
        return armed.awareness().adapter().drone_location();
    };
    // Frozen, no latch (gripper open): in flight, not on the cable.
    EXPECT_EQ(location_for(Msg::ESTIMATE_FROZEN, true, 1000ms), DRONE_LOCATION_IN_FLIGHT);
    // Measured lines at the gripper: on the cable, as before.
    EXPECT_EQ(location_for(Msg::ESTIMATE_MEASURED, true, 1000ms), DRONE_LOCATION_ON_CABLE);
    // Frozen again: off the cable.
    EXPECT_EQ(location_for(Msg::ESTIMATE_FROZEN, true, 1000ms), DRONE_LOCATION_IN_FLIGHT);
    // Really perched: a confirmed latch (CLOSED for over the confirmation
    // window) with the frozen line: on the cable (use_gripper_status_condition
    // is false here, so this is the frozen-line path).
    EXPECT_EQ(location_for(Msg::ESTIMATE_FROZEN, false, 3500ms), DRONE_LOCATION_ON_CABLE);
}
