#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>

#include <iii_drone_core/utils/opti_track_pose_relay_node/opti_track_pose_relay_node.hpp>
#include "../ros_test_isolation.hpp"

using namespace std::chrono_literals;
using namespace iii_drone::utils::opti_track_pose_relay;
using namespace iii_drone::utils::opti_track_pose_relay_node;
using namespace iii_drone::utils::opti_track_body_alignment;

namespace {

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

std::string valueOf(const diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key) {
    for (const auto & entry : status.values) {
        if (entry.key == key) {
            return entry.value;
        }
    }
    return "<missing>";
}

class TemporaryDirectory {
public:
    TemporaryDirectory() {
        static int counter = 0;
        path_ = std::filesystem::temp_directory_path() /
            ("opti_track_pose_relay_node_" + std::to_string(::getpid()) + "_" + std::to_string(++counter));
        std::filesystem::remove_all(path_);
        std::filesystem::create_directories(path_);
    }
    ~TemporaryDirectory() { std::filesystem::remove_all(path_); }
    std::string file(const std::string & name) const { return (path_ / name).string(); }

private:
    std::filesystem::path path_;
};

// As the Runtime API writes it.
void writeCalibration(const std::string & path, int64_t rigid_body_id, double yaw_deg) {
    std::ofstream(path) << "schema: \"iii.opti-track-calibration/v1\"\n"
        << "rigid_body_id: " << rigid_body_id << "\n"
        << "body_alignment_roll_deg: 0.0\n"
        << "body_alignment_pitch_deg: 0.0\n"
        << "body_alignment_yaw_deg: " << yaw_deg << "\n"
        << "calibrated_at: \"2026-12-09T12:00:00+00:00\"\n"
        << "source: \"calibration\"\n";
}

PoseRelayConfiguration relayConfiguration(
    int64_t rigid_body_id,
    const std::string & calibration_file,
    int64_t lab_ros_domain_id = 0,
    bool send_origin = true
) {
    PoseRelayConfiguration configuration;
    configuration.parameters.rigid_body_id = rigid_body_id;
    configuration.parameters.lab_ros_domain_id = lab_ros_domain_id;
    configuration.parameters.send_origin = send_origin;
    configuration.parameters.calibration_file = calibration_file;
    configuration.errors = ValidatePoseRelayParameters(configuration.parameters);
    return configuration;
}

int64_t testDomain() {
    return static_cast<int64_t>(rclcpp::contexts::get_global_default_context()->get_domain_id());
}

RelayCalibrationState calibrated(double yaw_deg = 0.0) {
    RelayCalibrationState state;
    state.calibrated = true;
    state.file = "/cal/calibration.yaml";
    state.calibration.rigid_body_id = 7;
    state.calibration.alignment = BodyAlignment{0.0, 0.0, yaw_deg};
    state.calibration.calibrated_at = "2026-12-07T10:11:12+00:00";
    state.calibration.source = "calibration";
    return state;
}

}  // namespace

TEST(OptiTrackPoseRelayMessages, VisualOdometryIsANedPoseWithUnknownVelocity) {
    NedPose pose;
    pose.position = {1.0, -2.0, -3.0};
    pose.orientation = {0.5, 0.5, -0.5, -0.5};
    const auto message = MakeVisualOdometry(pose, 1'791'000'000'123'456ULL, 1.0e-4, 4.0e-4);

    EXPECT_EQ(message.timestamp, 1'791'000'000'123'456ULL);
    EXPECT_EQ(message.timestamp_sample, message.timestamp);
    EXPECT_EQ(message.pose_frame, px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED);
    EXPECT_FLOAT_EQ(message.position[0], 1.0F);
    EXPECT_FLOAT_EQ(message.position[1], -2.0F);
    EXPECT_FLOAT_EQ(message.position[2], -3.0F);
    EXPECT_FLOAT_EQ(message.q[0], 0.5F);
    EXPECT_FLOAT_EQ(message.q[1], 0.5F);
    EXPECT_FLOAT_EQ(message.q[2], -0.5F);
    EXPECT_FLOAT_EQ(message.q[3], -0.5F);
    EXPECT_EQ(message.velocity_frame, px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_UNKNOWN);
    for (std::size_t i = 0; i < 3; ++i) {
        EXPECT_TRUE(std::isnan(message.velocity[i]));
        EXPECT_TRUE(std::isnan(message.angular_velocity[i]));
        EXPECT_TRUE(std::isnan(message.velocity_variance[i]));
        EXPECT_FLOAT_EQ(message.position_variance[i], 1.0e-4F);
        EXPECT_FLOAT_EQ(message.orientation_variance[i], 4.0e-4F);
    }
    EXPECT_EQ(message.reset_counter, 0);
    EXPECT_EQ(message.quality, 0);
}

TEST(OptiTrackPoseRelayMessages, OriginCommandCarriesLatitudeLongitudeAltitude) {
    const auto command = MakeSetGpsGlobalOriginCommand(55.3672, 10.4310, 20.0, 123'456, 1, 1);
    EXPECT_EQ(command.command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN);
    EXPECT_DOUBLE_EQ(command.param5, 55.3672);
    EXPECT_DOUBLE_EQ(command.param6, 10.4310);
    EXPECT_FLOAT_EQ(command.param7, 20.0F);
    EXPECT_FLOAT_EQ(command.param1, 0.0F);
    EXPECT_EQ(command.timestamp, 123'456u);
    EXPECT_EQ(command.target_system, 1);
    EXPECT_EQ(command.target_component, 1);
    EXPECT_EQ(command.source_system, 1);
    EXPECT_EQ(command.source_component, 1);
    EXPECT_EQ(command.confirmation, 0);
    EXPECT_TRUE(command.from_external);
}

TEST(OptiTrackPoseRelayMessages, HealthCarriesEveryValue) {
    HealthReport report;
    report.level = HealthLevel::WARN;
    report.message = "input gap 230 ms";
    report.input_rate_hz = 119.96;
    report.output_rate_hz = 50.0;
    report.last_input_age_ms = 4.04;
    report.max_input_gap_ms = 230.0;
    report.stale = false;
    report.forwarding = true;
    report.rejected_samples = 3;
    const auto status = MakeHealthStatus(report, true, 7, calibrated(88.5));

    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    EXPECT_EQ(status.name, "opti_track_pose_relay");
    EXPECT_EQ(status.message, "forwarding: input gap 230 ms");
    const std::vector<std::pair<std::string, std::string>> expected{
        {"input_rate_hz", "120.0"},
        {"output_rate_hz", "50.0"},
        {"last_input_age_ms", "4.0"},
        {"max_input_gap_ms", "230.0"},
        {"lab_stamp_age_ms", "nan"},
        {"stale", "false"},
        {"origin_sent", "true"},
        {"rigid_body_id", "7"},
        {"rejected_samples", "3"},
        {"forwarding", "true"},
        {"calibrated", "true"},
        {"calibration_message", ""},
        {"calibration_file", "/cal/calibration.yaml"},
        {"calibrated_at", "2026-12-07T10:11:12+00:00"},
        {"calibration_source", "calibration"},
        {"body_alignment_roll_deg", "0.0"},
        {"body_alignment_pitch_deg", "0.0"},
        {"body_alignment_yaw_deg", "88.5"},
    };
    ASSERT_EQ(status.values.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        EXPECT_EQ(status.values[i].key, expected[i].first);
        EXPECT_EQ(status.values[i].value, expected[i].second) << expected[i].first;
    }

    report.level = HealthLevel::OK;
    EXPECT_EQ(MakeHealthStatus(report, false, 7, calibrated()).level, diagnostic_msgs::msg::DiagnosticStatus::OK);
    report.level = HealthLevel::ERROR;
    report.forwarding = false;
    report.message = "stale: last pose 300 ms ago (timeout 150 ms)";
    const auto stale = MakeHealthStatus(report, false, 7, calibrated());
    EXPECT_EQ(stale.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
    EXPECT_EQ(stale.message, "stale: last pose 300 ms ago (timeout 150 ms)");
}

TEST(OptiTrackPoseRelayMessages, WithoutACalibrationTheHealthIsAnErrorNamingWhy) {
    HealthReport report;
    report.level = HealthLevel::OK;
    report.message = "ok";
    report.stale = false;
    RelayCalibrationState none;
    none.file = "/cal/calibration.yaml";
    none.reason = "no calibration file at /cal/calibration.yaml";
    const auto status = MakeHealthStatus(report, false, 7, none);
    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
    EXPECT_EQ(status.message, "not calibrated: no calibration file at /cal/calibration.yaml; pose stream: ok");
    EXPECT_EQ(valueOf(status, "calibrated"), "false");
    EXPECT_EQ(valueOf(status, "forwarding"), "false");
    EXPECT_EQ(valueOf(status, "calibration_message"), "no calibration file at /cal/calibration.yaml");
    EXPECT_EQ(valueOf(status, "body_alignment_yaw_deg"), "nan");
}

TEST(OptiTrackPoseRelayNode, UnsetRigidBodyIdKeepsTheRelayIdle) {
    RclcppContext context;
    const auto configuration = ReadPoseRelayConfiguration(
        [](const char * name) -> const char * { return std::string(name) == "HOME" ? "/home/iii" : nullptr; });
    OptiTrackPoseRelayNode node(configuration, "pose_relay_unset_test", "/opti_track_test");
    EXPECT_NE(node.configuration_error().find("III_OPTI_TRACK_RIGID_BODY_ID is not configured"), std::string::npos)
        << node.configuration_error();
    EXPECT_FALSE(node.calibration_state().calibrated);
}

TEST(OptiTrackPoseRelayNode, InvalidConfigurationKeepsTheRelayIdleAndReportsIt) {
    RclcppContext context;
    // Stays up (a supervised restart would only repeat the error), reports
    // the error, and neither relays nor claims readiness.
    auto relay = std::make_shared<OptiTrackPoseRelayNode>(
        relayConfiguration(-1, "/tmp/unused-calibration.yaml"), "pose_relay_idle_test", "/opti_track_test");
    ASSERT_FALSE(relay->configuration_error().empty());
    auto peer = std::make_shared<rclcpp::Node>("pose_relay_idle_peer");

    std::mutex mutex;
    std::vector<diagnostic_msgs::msg::DiagnosticStatus> health;
    auto health_sub = peer->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
        kHealthTopic, rclcpp::QoS(rclcpp::KeepLast(10)),
        [&](const diagnostic_msgs::msg::DiagnosticStatus::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            health.push_back(*message);
        });
    int heartbeats = 0;
    auto fresh_sub = peer->create_subscription<std_msgs::msg::Header>(
        kFreshTopic, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
        [&](const std_msgs::msg::Header::ConstSharedPtr) {
            std::lock_guard<std::mutex> lock(mutex);
            ++heartbeats;
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(relay);
    executor.add_node(peer);
    std::thread spinner([&executor]() { executor.spin(); });
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    std::size_t received = 0;
    while (received < 3 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(20ms);
        std::lock_guard<std::mutex> lock(mutex);
        received = health.size();
    }
    executor.cancel();
    spinner.join();

    std::lock_guard<std::mutex> lock(mutex);
    ASSERT_GE(health.size(), 3u);
    for (const auto & status : health) {
        EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
        EXPECT_EQ(status.name, "opti_track_pose_relay");
        EXPECT_NE(status.message.find("not relaying, invalid settings: "
            "III_OPTI_TRACK_RIGID_BODY_ID is not configured"), std::string::npos) << status.message;
        EXPECT_EQ(valueOf(status, "calibrated"), "false");
        EXPECT_EQ(valueOf(status, "stale"), "true");
        EXPECT_EQ(valueOf(status, "origin_sent"), "false");
        EXPECT_EQ(valueOf(status, "rigid_body_id"), "-1");
    }
    EXPECT_EQ(heartbeats, 0);
    // Its health publisher is discovered, so would be the others.
    EXPECT_EQ(peer->count_publishers(kVisualOdometryTopic), 0u);
    EXPECT_EQ(peer->count_publishers(kFreshTopic), 0u);
    EXPECT_EQ(peer->count_publishers("/fmu/in/vehicle_command"), 0u);
    EXPECT_EQ(peer->count_subscribers("/fmu/out/vehicle_status_v1"), 0u);
}


TEST(OptiTrackPoseRelayNode, RelaysLabPosesToPx4AndSetsTheOrigin) {
    RclcppContext context;
    const auto domain = static_cast<int64_t>(
        rclcpp::contexts::get_global_default_context()->get_domain_id());

    // The lab gateway shares the test's domain here; on the aircraft it is
    // the lab's domain, joined by the relay's second context. The rigid
    // body's axes are the flight controller's: a zero calibration.
    TemporaryDirectory directory;
    writeCalibration(directory.file("calibration.yaml"), 7, 0.0);
    auto relay = std::make_shared<OptiTrackPoseRelayNode>(
        relayConfiguration(7, directory.file("calibration.yaml"), domain),
        "pose_relay_end_to_end_test", "/opti_track_test");
    ASSERT_TRUE(relay->calibration_state().calibrated) << relay->calibration_state().reason;
    auto peer = std::make_shared<rclcpp::Node>("pose_relay_end_to_end_peer");

    std::mutex mutex;
    std::vector<px4_msgs::msg::VehicleOdometry> odometry;
    std::vector<px4_msgs::msg::VehicleCommand> commands;
    std::vector<diagnostic_msgs::msg::DiagnosticStatus> health;
    std::vector<std_msgs::msg::Header> heartbeats;
    std::vector<std::chrono::steady_clock::time_point> heartbeat_receipts;
    std::optional<std::chrono::steady_clock::time_point> stale_receipt;
    auto odometry_sub = peer->create_subscription<px4_msgs::msg::VehicleOdometry>(
        "/fmu/in/vehicle_visual_odometry", rclcpp::QoS(rclcpp::KeepLast(100)).best_effort(),
        [&](const px4_msgs::msg::VehicleOdometry::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            odometry.push_back(*message);
        });
    auto command_sub = peer->create_subscription<px4_msgs::msg::VehicleCommand>(
        "/fmu/in/vehicle_command", rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
        [&](const px4_msgs::msg::VehicleCommand::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            commands.push_back(*message);
        });
    auto health_sub = peer->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
        "/opti_track/pose_relay/health", rclcpp::QoS(rclcpp::KeepLast(10)),
        [&](const diagnostic_msgs::msg::DiagnosticStatus::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            health.push_back(*message);
            if (!stale_receipt && !odometry.empty() && valueOf(*message, "stale") == "true") {
                stale_receipt = std::chrono::steady_clock::now();
            }
        });
    auto fresh_sub = peer->create_subscription<std_msgs::msg::Header>(
        "/opti_track/pose_relay/fresh", rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
        [&](const std_msgs::msg::Header::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            heartbeats.push_back(*message);
            heartbeat_receipts.push_back(std::chrono::steady_clock::now());
        });

    auto pose_pub = peer->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/body_splitter/body_7/pose", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
    rclcpp::QoS px4_out_qos(rclcpp::KeepLast(1));
    px4_out_qos.best_effort().transient_local();  // as PX4's uXRCE-DDS writers
    auto status_pub = peer->create_publisher<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status_v1", px4_out_qos);
    auto local_position_pub = peer->create_publisher<px4_msgs::msg::VehicleLocalPosition>(
        "/fmu/out/vehicle_local_position", px4_out_qos);
    auto flags_pub = peer->create_publisher<px4_msgs::msg::EstimatorStatusFlags>(
        "/fmu/out/estimator_status_flags", px4_out_qos);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(relay);
    executor.add_node(peer);
    std::thread spinner([&executor]() { executor.spin(); });

    const auto discovered = [&]() {
        return pose_pub->get_subscription_count() > 0 && fresh_sub->get_publisher_count() > 0 &&
            odometry_sub->get_publisher_count() > 0 && command_sub->get_publisher_count() > 0 &&
            status_pub->get_subscription_count() > 0 && flags_pub->get_subscription_count() > 0 &&
            local_position_pub->get_subscription_count() > 0;
    };
    const auto discovery_deadline = std::chrono::steady_clock::now() + 10s;
    while (!discovered() && std::chrono::steady_clock::now() < discovery_deadline) {
        std::this_thread::sleep_for(10ms);
    }
    ASSERT_TRUE(discovered());

    px4_msgs::msg::VehicleStatus status;
    status.timestamp = 123'456;
    status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    status.system_id = 1;
    status.component_id = 1;
    px4_msgs::msg::VehicleLocalPosition local_position;
    local_position.xy_global = false;
    px4_msgs::msg::EstimatorStatusFlags flags;
    flags.cs_ev_pos = true;

    // A 90 degree yaw about the lab's Z (up) axis.
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = 1.0;
    pose.pose.position.y = 2.0;
    pose.pose.position.z = 3.0;
    pose.pose.orientation.w = std::cos(M_PI / 4.0);
    pose.pose.orientation.z = std::sin(M_PI / 4.0);

    const auto publish_start = std::chrono::steady_clock::now();
    int published = 0;
    while (std::chrono::steady_clock::now() - publish_start < 1500ms) {
        pose.header.stamp = peer->now();
        pose_pub->publish(pose);
        if (published % 12 == 0) {
            status_pub->publish(status);
            local_position_pub->publish(local_position);
            flags_pub->publish(flags);
        }
        ++published;
        std::this_thread::sleep_for(std::chrono::microseconds(8333));
    }
    const double publish_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - publish_start).count();

    // The stream stops: the relay reports it stale and stops its heartbeat.
    bool reported_stale = false;
    const auto stale_deadline = std::chrono::steady_clock::now() + 3s;
    while (!reported_stale && std::chrono::steady_clock::now() < stale_deadline) {
        std::this_thread::sleep_for(50ms);
        std::lock_guard<std::mutex> lock(mutex);
        reported_stale = !health.empty() && valueOf(health.back(), "stale") == "true" &&
            health.back().level == diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    }
    std::this_thread::sleep_for(1100ms);  // two more health periods

    executor.cancel();
    spinner.join();

    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_TRUE(reported_stale);

    // Forwarded, converted to NED/FRD, at most at the output rate.
    ASSERT_GE(odometry.size(), 10u) << "published " << published << " lab poses";
    EXPECT_LE(static_cast<double>(odometry.size()), publish_s * 50.0 + 3.0);
    const double c = std::cos(M_PI / 4.0);
    const auto now_us = static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
    for (const auto & message : odometry) {
        EXPECT_EQ(message.pose_frame, px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED);
        EXPECT_FLOAT_EQ(message.position[0], 1.0F);
        EXPECT_FLOAT_EQ(message.position[1], -2.0F);
        EXPECT_FLOAT_EQ(message.position[2], -3.0F);
        EXPECT_NEAR(message.q[0], c, 1.0e-6);
        EXPECT_NEAR(message.q[1], 0.0, 1.0e-6);
        EXPECT_NEAR(message.q[2], 0.0, 1.0e-6);
        EXPECT_NEAR(message.q[3], -c, 1.0e-6);
        EXPECT_EQ(message.velocity_frame, px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_UNKNOWN);
        EXPECT_TRUE(std::isnan(message.velocity[0]));
        EXPECT_FLOAT_EQ(message.position_variance[0], 1.0e-4F);
        EXPECT_FLOAT_EQ(message.orientation_variance[2], 4.0e-4F);
        EXPECT_EQ(message.timestamp, message.timestamp_sample);
        EXPECT_NEAR(static_cast<double>(message.timestamp), now_us, 30.0e6);  // system clock
    }

    // Healthy while the stream ran.
    bool reported_fresh = false;
    for (const auto & status_message : health) {
        EXPECT_EQ(status_message.name, "opti_track_pose_relay");
        EXPECT_EQ(valueOf(status_message, "rigid_body_id"), "7");
        reported_fresh = reported_fresh || valueOf(status_message, "stale") == "false";
    }
    EXPECT_TRUE(reported_fresh);
    ASSERT_FALSE(health.empty());
    EXPECT_EQ(valueOf(health.back(), "origin_sent"), "true");

    // Readiness heartbeat at 2 Hz while forwarding, none once stale.
    EXPECT_GE(heartbeats.size(), 2u);
    EXPECT_LE(heartbeats.size(), static_cast<std::size_t>(publish_s * 2.0 + 2.0));
    for (const auto & heartbeat : heartbeats) {
        EXPECT_EQ(heartbeat.frame_id, "opti_track_pose_relay");
        EXPECT_GT(rclcpp::Time(heartbeat.stamp).nanoseconds(), 0);
    }
    ASSERT_TRUE(stale_receipt.has_value());
    for (const auto & receipt : heartbeat_receipts) {
        EXPECT_LT(receipt, *stale_receipt);
    }

    // Disarmed, no origin and vision position fusion intended: origin sent.
    ASSERT_FALSE(commands.empty());
    const auto & command = commands.front();
    EXPECT_EQ(command.command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN);
    EXPECT_DOUBLE_EQ(command.param5, 55.3672);
    EXPECT_DOUBLE_EQ(command.param6, 10.4310);
    EXPECT_FLOAT_EQ(command.param7, 0.0F);  // the vision frame's zero: PX4 local z = lab height
    EXPECT_EQ(command.timestamp, 123'456u);
    EXPECT_EQ(command.target_system, 1);
    EXPECT_EQ(command.target_component, 1);
    EXPECT_TRUE(command.from_external);
    // At most once per 5 s.
    EXPECT_EQ(commands.size(), 1u);
}

TEST(OptiTrackPoseRelayMessages, CalibrationStatusNamesStateProgressAndAlignment) {
    CalibrationSession session(120.0);
    const auto idle = MakeCalibrationStatus(session, 0, calibrated(90.0), 7);
    EXPECT_EQ(idle.name, "opti_track_body_alignment");
    EXPECT_EQ(idle.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
    EXPECT_EQ(valueOf(idle, "state"), "idle");
    EXPECT_EQ(valueOf(idle, "applied_yaw_deg"), "90.000");
    EXPECT_EQ(valueOf(idle, "timeout_s"), "120.0");
    EXPECT_EQ(valueOf(idle, "rigid_body_id"), "7");
    EXPECT_EQ(valueOf(idle, "calibration_file"), "/cal/calibration.yaml");
    EXPECT_EQ(valueOf(idle, "calibrated"), "true");
    EXPECT_EQ(valueOf(idle, "calibration_source"), "calibration");
    RelayCalibrationState none;
    none.file = "/cal/calibration.yaml";
    none.reason = "no calibration file at /cal/calibration.yaml";
    const auto uncalibrated = MakeCalibrationStatus(session, 0, none, 7);
    EXPECT_EQ(valueOf(uncalibrated, "calibrated"), "false");
    EXPECT_EQ(valueOf(uncalibrated, "calibration_message"), none.reason);
    EXPECT_EQ(valueOf(uncalibrated, "applied_yaw_deg"), "nan");

    std::string reason;
    ASSERT_TRUE(session.Start(1'000'000'000, "calibration-1-1", reason));
    EXPECT_FALSE(session.Start(1'000'000'000, "calibration-2-1", reason));
    EXPECT_NE(reason.find("already running"), std::string::npos);
    const auto collecting = MakeCalibrationStatus(session, 3'000'000'000, calibrated(), 7);
    EXPECT_EQ(collecting.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    EXPECT_EQ(valueOf(collecting, "state"), "collecting");
    EXPECT_EQ(valueOf(collecting, "session_id"), "calibration-1-1");
    EXPECT_EQ(valueOf(collecting, "elapsed_s"), "2.0");

    CalibrationEstimate estimate;
    estimate.valid = true;
    estimate.converged = true;
    estimate.progress = 1.0;
    estimate.alignment = BodyAlignment{1.0, -2.0, 89.5};
    session.Update(4'000'000'000, estimate);
    const auto done = MakeCalibrationStatus(session, 9'000'000'000, calibrated(), 7);
    EXPECT_EQ(valueOf(done, "state"), "succeeded");
    EXPECT_EQ(valueOf(done, "progress"), "1.000");
    EXPECT_EQ(valueOf(done, "result_yaw_deg"), "89.500");
    EXPECT_EQ(valueOf(done, "elapsed_s"), "3.0");  // frozen at the end
    // Saved once the relay loaded this session's result from the file.
    EXPECT_EQ(valueOf(done, "result_saved"), "false");
    EXPECT_EQ(valueOf(MakeCalibrationStatus(session, 9'000'000'000, calibrated(), 7, true), "result_saved"), "true");

    CalibrationSession timed_out(5.0);
    ASSERT_TRUE(timed_out.Start(0, "calibration-3-1", reason));
    CalibrationEstimate partial;
    partial.hint = "rotate about more axes: roll it left and right";
    timed_out.Update(6'000'000'000, partial);
    EXPECT_EQ(timed_out.state(), SessionState::FAILED);
    EXPECT_EQ(MakeCalibrationStatus(timed_out, 6'000'000'000, calibrated(), 7).level,
        diagnostic_msgs::msg::DiagnosticStatus::ERROR);
    EXPECT_NE(timed_out.message().find("roll it left and right"), std::string::npos);
}

TEST(OptiTrackPoseRelayNode, AppliesTheAlignmentAndRunsCalibrationSessions) {
    RclcppContext context;
    const auto domain = static_cast<int64_t>(
        rclcpp::contexts::get_global_default_context()->get_domain_id());
    // The nose is along the rigid body's right (-y in the lab): yaw 90.
    TemporaryDirectory directory;
    writeCalibration(directory.file("calibration.yaml"), 9, 90.0);
    auto relay = std::make_shared<OptiTrackPoseRelayNode>(
        relayConfiguration(9, directory.file("calibration.yaml"), domain, false),
        "pose_relay_alignment_test", "/opti_track_test");
    ASSERT_TRUE(relay->configuration_error().empty()) << relay->configuration_error();
    auto peer = std::make_shared<rclcpp::Node>("pose_relay_alignment_peer");

    std::mutex mutex;
    std::vector<px4_msgs::msg::VehicleOdometry> odometry;
    std::vector<diagnostic_msgs::msg::DiagnosticStatus> calibration;
    auto odometry_sub = peer->create_subscription<px4_msgs::msg::VehicleOdometry>(
        "/fmu/in/vehicle_visual_odometry", rclcpp::QoS(rclcpp::KeepLast(100)).best_effort(),
        [&](const px4_msgs::msg::VehicleOdometry::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            odometry.push_back(*message);
        });
    auto calibration_sub = peer->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
        kCalibrationStatusTopic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local(),
        [&](const diagnostic_msgs::msg::DiagnosticStatus::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            calibration.push_back(*message);
        });
    auto pose_pub = peer->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/body_splitter/body_9/pose", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
    auto start = peer->create_client<std_srvs::srv::Trigger>(kCalibrationStartService);
    auto cancel = peer->create_client<std_srvs::srv::Trigger>(kCalibrationCancelService);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(relay);
    executor.add_node(peer);
    std::thread spinner([&executor]() { executor.spin(); });
    const auto trigger = [&](const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client) {
        EXPECT_TRUE(client->wait_for_service(5s));
        auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        EXPECT_EQ(future.wait_for(5s), std::future_status::ready);
        return future.get();
    };
    const auto wait_until = [&](const std::function<bool()> & done) {
        const auto deadline = std::chrono::steady_clock::now() + 10s;
        while (std::chrono::steady_clock::now() < deadline) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (done()) {
                    return true;
                }
            }
            std::this_thread::sleep_for(20ms);
        }
        return false;
    };

    // Latched idle status from the start, with the calibration file's alignment.
    ASSERT_TRUE(wait_until([&]() { return !calibration.empty(); }));
    {
        std::lock_guard<std::mutex> lock(mutex);
        EXPECT_EQ(valueOf(calibration.back(), "state"), "idle");
        EXPECT_EQ(valueOf(calibration.back(), "applied_yaw_deg"), "90.000");
    }

    // Without a pose there is nothing to calibrate against.
    auto refused = trigger(start);
    EXPECT_FALSE(refused->success);
    EXPECT_NE(refused->message.find("no OptiTrack pose"), std::string::npos) << refused->message;

    // The rigid body faces lab +x (heading 0); the nose is 90 degrees to its
    // right, so PX4 gets heading -90 (west) after the flip and the alignment.
    const auto discovery_deadline = std::chrono::steady_clock::now() + 10s;
    while (pose_pub->get_subscription_count() == 0 && std::chrono::steady_clock::now() < discovery_deadline) {
        std::this_thread::sleep_for(10ms);
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.orientation.w = 1.0;
    std::atomic<bool> publishing{true};
    std::thread publisher([&]() {
        while (publishing) {
            pose_pub->publish(pose);
            std::this_thread::sleep_for(10ms);
        }
    });
    ASSERT_TRUE(wait_until([&]() { return odometry.size() >= 5; }));
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto & q = odometry.back().q;
        const Eigen::Quaterniond orientation(q[0], q[1], q[2], q[3]);
        const Eigen::Vector3d nose = orientation * Eigen::Vector3d::UnitX();
        EXPECT_NEAR(nose.x(), 0.0, 1e-5);
        EXPECT_NEAR(nose.y(), -1.0, 1e-5);
        // The calibration loaded at start changes nothing PX4 already fuses.
        EXPECT_EQ(odometry.back().reset_counter, 0);
    }

    auto started = trigger(start);
    ASSERT_TRUE(started->success) << started->message;
    EXPECT_EQ(started->message.rfind("calibration-1-", 0), 0u) << started->message;
    ASSERT_TRUE(wait_until([&]() { return valueOf(calibration.back(), "state") == "collecting"; }));
    EXPECT_EQ(peer->count_publishers(kAngularVelocityTopic) + relay->count_subscribers(kAngularVelocityTopic), 1u);
    auto again = trigger(start);
    EXPECT_FALSE(again->success);

    auto cancelled = trigger(cancel);
    EXPECT_TRUE(cancelled->success);
    ASSERT_TRUE(wait_until([&]() { return valueOf(calibration.back(), "state") == "cancelled"; }));
    EXPECT_EQ(relay->count_subscribers(kAngularVelocityTopic), 0u);
    EXPECT_FALSE(trigger(cancel)->success);
    {
        std::lock_guard<std::mutex> lock(mutex);
        EXPECT_EQ(valueOf(calibration.back(), "applied_yaw_deg"), "90.000");  // unchanged
    }

    publishing = false;
    publisher.join();
    executor.cancel();
    spinner.join();
}

TEST(OptiTrackPoseRelayNode, EachMissingCalibrationForwardsNothingAndSaysWhy) {
    RclcppContext context;
    TemporaryDirectory directory;
    const std::string missing = directory.file("missing.yaml");
    const std::string corrupt = directory.file("corrupt.yaml");
    std::ofstream(corrupt) << "schema: \"iii.opti-track-calib";
    const std::string other = directory.file("other.yaml");
    writeCalibration(other, 3, 0.0);
    const std::vector<std::pair<std::string, std::string>> cases{
        {missing, "no calibration file at " + missing},
        {corrupt, "calibration file " + corrupt + " is invalid"},
        {other, "is for rigid body 3, the relay is configured for rigid body 7"},
    };
    for (const auto & [file, reason] : cases) {
        SCOPED_TRACE(file);
        OptiTrackPoseRelayNode relay(relayConfiguration(7, file, testDomain()), "pose_relay_reason_test",
            "/opti_track_test");
        EXPECT_TRUE(relay.configuration_error().empty()) << relay.configuration_error();
        const auto state = relay.calibration_state();
        EXPECT_FALSE(state.calibrated);
        EXPECT_NE(state.reason.find(reason), std::string::npos) << state.reason;
        EXPECT_EQ(state.file, file);
    }
}

TEST(OptiTrackPoseRelayNode, ForwardsNothingUntilACalibrationIsSavedThenAtOnce) {
    RclcppContext context;
    TemporaryDirectory directory;
    const std::string file = directory.file("calibration.yaml");
    auto relay = std::make_shared<OptiTrackPoseRelayNode>(
        relayConfiguration(5, file, testDomain(), false), "pose_relay_uncalibrated_test", "/opti_track_test");
    ASSERT_TRUE(relay->configuration_error().empty()) << relay->configuration_error();
    ASSERT_FALSE(relay->calibration_state().calibrated);
    auto peer = std::make_shared<rclcpp::Node>("pose_relay_uncalibrated_peer");

    std::mutex mutex;
    std::vector<px4_msgs::msg::VehicleOdometry> odometry;
    std::vector<diagnostic_msgs::msg::DiagnosticStatus> health;
    std::vector<diagnostic_msgs::msg::DiagnosticStatus> calibration;
    int heartbeats = 0;
    auto odometry_sub = peer->create_subscription<px4_msgs::msg::VehicleOdometry>(
        kVisualOdometryTopic, rclcpp::QoS(rclcpp::KeepLast(100)).best_effort(),
        [&](const px4_msgs::msg::VehicleOdometry::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            odometry.push_back(*message);
        });
    auto health_sub = peer->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
        kHealthTopic, rclcpp::QoS(rclcpp::KeepLast(10)),
        [&](const diagnostic_msgs::msg::DiagnosticStatus::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            health.push_back(*message);
        });
    auto fresh_sub = peer->create_subscription<std_msgs::msg::Header>(
        kFreshTopic, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
        [&](const std_msgs::msg::Header::ConstSharedPtr) {
            std::lock_guard<std::mutex> lock(mutex);
            ++heartbeats;
        });
    auto calibration_sub = peer->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
        kCalibrationStatusTopic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local(),
        [&](const diagnostic_msgs::msg::DiagnosticStatus::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(mutex);
            calibration.push_back(*message);
        });
    auto pose_pub = peer->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/body_splitter/body_5/pose", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
    rclcpp::QoS px4_out_qos(rclcpp::KeepLast(1));
    px4_out_qos.best_effort().transient_local();
    auto status_pub = peer->create_publisher<px4_msgs::msg::VehicleStatus>("/fmu/out/vehicle_status_v1", px4_out_qos);
    auto start = peer->create_client<std_srvs::srv::Trigger>(kCalibrationStartService);
    auto cancel = peer->create_client<std_srvs::srv::Trigger>(kCalibrationCancelService);
    auto reload = peer->create_client<std_srvs::srv::Trigger>(kCalibrationReloadService);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(relay);
    executor.add_node(peer);
    std::thread spinner([&executor]() { executor.spin(); });
    const auto trigger = [&](const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client) {
        EXPECT_TRUE(client->wait_for_service(5s));
        auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        EXPECT_EQ(future.wait_for(5s), std::future_status::ready);
        return future.get();
    };
    const auto wait_until = [&](const std::function<bool()> & done, std::chrono::seconds limit = 10s) {
        const auto deadline = std::chrono::steady_clock::now() + limit;
        while (std::chrono::steady_clock::now() < deadline) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (done()) {
                    return true;
                }
            }
            std::this_thread::sleep_for(20ms);
        }
        return false;
    };

    const auto discovery_deadline = std::chrono::steady_clock::now() + 10s;
    while ((pose_pub->get_subscription_count() == 0 || status_pub->get_subscription_count() == 0) &&
           std::chrono::steady_clock::now() < discovery_deadline) {
        std::this_thread::sleep_for(10ms);
    }
    px4_msgs::msg::VehicleStatus status;
    status.timestamp = 1;
    status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    status_pub->publish(status);

    // Fresh poses flow, but without a calibration nothing reaches PX4.
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.orientation.w = 1.0;
    std::atomic<bool> publishing{true};
    std::thread publisher([&]() {
        while (publishing) {
            pose_pub->publish(pose);
            std::this_thread::sleep_for(10ms);
        }
    });
    ASSERT_TRUE(wait_until([&]() {
        return !health.empty() && valueOf(health.back(), "stale") == "false";
    }));
    std::this_thread::sleep_for(600ms);
    {
        std::lock_guard<std::mutex> lock(mutex);
        EXPECT_TRUE(odometry.empty());
        EXPECT_EQ(heartbeats, 0);
        const auto & last = health.back();
        EXPECT_EQ(last.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
        EXPECT_EQ(last.message.rfind("not calibrated: no calibration file at " + file, 0), 0u) << last.message;
        EXPECT_NE(last.message.find("; pose stream: ok"), std::string::npos) << last.message;
        EXPECT_EQ(valueOf(last, "calibrated"), "false");
        EXPECT_EQ(valueOf(last, "calibration_file"), file);
    }

    // The calibration runs without forwarding: it compares OptiTrack with the gyro.
    auto started = trigger(start);
    ASSERT_TRUE(started->success) << started->message;
    EXPECT_TRUE(trigger(cancel)->success);
    // A reload without a saved file keeps it uncalibrated.
    auto nothing = trigger(reload);
    EXPECT_FALSE(nothing->success);
    EXPECT_NE(nothing->message.find("not calibrated: no calibration file"), std::string::npos) << nothing->message;

    // The Runtime API saves a successful calibration and reloads: forwarding at once.
    writeCalibration(file, 5, 90.0);
    auto loaded = trigger(reload);
    ASSERT_TRUE(loaded->success) << loaded->message;
    EXPECT_NE(loaded->message.find("forwarding with roll 0.00, pitch 0.00, yaw 90.00 deg from " + file),
        std::string::npos) << loaded->message;
    ASSERT_TRUE(wait_until([&]() { return odometry.size() >= 5; }));
    uint8_t first_reset_counter;
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto & q = odometry.back().q;
        const Eigen::Vector3d nose = Eigen::Quaterniond(q[0], q[1], q[2], q[3]) * Eigen::Vector3d::UnitX();
        EXPECT_NEAR(nose.y(), -1.0, 1e-5);
        first_reset_counter = odometry.back().reset_counter;
        // Nothing was forwarded before: no reset (SIM 2026-12-10, where a
        // counter changed without cause made EKF2 reset again and again).
        EXPECT_EQ(first_reset_counter, 0);
        for (const auto & message : odometry) {
            EXPECT_EQ(message.reset_counter, first_reset_counter);
        }
        EXPECT_EQ(valueOf(calibration.back(), "calibrated"), "true");
        EXPECT_EQ(valueOf(calibration.back(), "applied_yaw_deg"), "90.000");
    }
    ASSERT_TRUE(wait_until([&]() { return heartbeats > 0; }));
    ASSERT_TRUE(wait_until([&]() {
        return valueOf(health.back(), "calibrated") == "true" &&
            health.back().message.rfind("forwarding: ", 0) == 0;
    }));

    // Reloading the same calibration does not reset PX4's heading again.
    EXPECT_TRUE(trigger(reload)->success);
    std::this_thread::sleep_for(200ms);
    {
        std::lock_guard<std::mutex> lock(mutex);
        EXPECT_EQ(odometry.back().reset_counter, first_reset_counter);
    }

    // A changed alignment after forwarding resets PX4 to it once.
    writeCalibration(file, 5, 0.0);
    std::size_t before_change;
    {
        std::lock_guard<std::mutex> lock(mutex);
        before_change = odometry.size();
    }
    EXPECT_TRUE(trigger(reload)->success);
    ASSERT_TRUE(wait_until([&]() { return odometry.size() >= before_change + 5; }));
    uint8_t changed_reset_counter;
    {
        std::lock_guard<std::mutex> lock(mutex);
        changed_reset_counter = odometry.back().reset_counter;
        EXPECT_NE(changed_reset_counter, first_reset_counter);
        const auto & q = odometry.back().q;
        const Eigen::Vector3d nose = Eigen::Quaterniond(q[0], q[1], q[2], q[3]) * Eigen::Vector3d::UnitX();
        EXPECT_NEAR(nose.x(), 1.0, 1e-5);
    }
    std::this_thread::sleep_for(200ms);
    {
        std::lock_guard<std::mutex> lock(mutex);
        EXPECT_EQ(odometry.back().reset_counter, changed_reset_counter);
    }

    // Armed: the relay keeps what it forwards with.
    status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    status_pub->publish(status);
    std::this_thread::sleep_for(300ms);
    std::filesystem::remove(file);
    auto refused = trigger(reload);
    EXPECT_FALSE(refused->success);
    EXPECT_NE(refused->message.find("the vehicle is armed"), std::string::npos) << refused->message;
    EXPECT_TRUE(relay->calibration_state().calibrated);

    // Disarmed again, the removed file withdraws the calibration: forwarding stops.
    status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    status_pub->publish(status);
    std::this_thread::sleep_for(300ms);
    EXPECT_FALSE(trigger(reload)->success);
    std::size_t forwarded;
    {
        std::lock_guard<std::mutex> lock(mutex);
        forwarded = odometry.size();
    }
    std::this_thread::sleep_for(300ms);
    {
        std::lock_guard<std::mutex> lock(mutex);
        EXPECT_LE(odometry.size(), forwarded + 1);
    }

    publishing = false;
    publisher.join();
    executor.cancel();
    spinner.join();
}
