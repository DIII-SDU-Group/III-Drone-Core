#include <array>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include <iii_drone_core/control/maneuver/maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/object_yaw_guard.hpp>
#include <iii_drone_core/control/maneuver_controller_node/fly_to_object_configuration.hpp>
#include <iii_drone_core/control/maneuver_controller_node/trajectory_generator_client_configuration.hpp>
#include "../ros_test_isolation.hpp"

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

struct CancellationConfigProbe : iii_drone::control::maneuver::ManeuverServer {
    using ManeuverServer::controlledCancellationConfigFrom;
};

void DeclareFlyToObjectParameters(
    iii_drone::control::maneuver_controller_node::detail::LifecycleConfigurator & configurator)
{
    using Type = rclcpp::ParameterType;
    const std::array<std::pair<const char *, Type>, 17> parameters{{
        {"/control/maneuver_controller/reached_position_euclidean_distance_threshold", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/minimum_target_altitude", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/fly_to_object_target_low_pass_time_constant_s", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/fly_to_object_target_loss_grace_s", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/reference_stream_timeout_ms", Type::PARAMETER_INTEGER},
        {"/control/maneuver_controller/maneuver_execution_period_ms", Type::PARAMETER_INTEGER},
        {"/tf/world_frame_id", Type::PARAMETER_STRING},
        {"/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/controlled_cancel_max_jerk_m_s3", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/controlled_cancel_settle_time_s", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/object_yaw_max_correction_rad", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/object_yaw_max_correction_rate_rad_s", Type::PARAMETER_DOUBLE},
        {"/control/maneuver_controller/object_yaw_consistency_tolerance_rad", Type::PARAMETER_DOUBLE},
    }};
    for (const auto & [name, type] : parameters) {
        configurator.DeclareParameter(name, type);
    }
}

TEST(ManeuverControllerConfigurationTest, TrajectoryClientViewDeclaresEveryRequiredParameter) {
    RclcppContext context;
    rclcpp_lifecycle::LifecycleNode node("trajectory_client_configuration_test");
    iii_drone::control::maneuver_controller_node::detail::LifecycleConfigurator configurator(
        &node, "maneuver_controller"
    );

    iii_drone::control::maneuver_controller_node::detail::ConfigureTrajectoryGeneratorClient(
        configurator
    );

    const auto configuration = configurator.GetConfiguration("trajectory_generator_client");
    const std::array<std::pair<std::string, rclcpp::ParameterType>, 2> required_parameters{{
        {"/control/maneuver_controller/generate_trajectories_poll_period_ms",
            rclcpp::ParameterType::PARAMETER_INTEGER},
        {"/control/maneuver_controller/generate_trajectories_timeout_ms",
            rclcpp::ParameterType::PARAMETER_INTEGER},
    }};

    for (const auto & [name, expected_type] : required_parameters) {
        SCOPED_TRACE(name);
        EXPECT_TRUE(configuration->HasParameter(name));
        ASSERT_TRUE(node.has_parameter(name));
        EXPECT_EQ(configuration->GetParameter(name).get_type(), expected_type);
    }
}

TEST(ManeuverControllerConfigurationTest, NoConfigurationSelectsACableLandingController) {
    // Cable landing always runs the line PID. A stale parameter file that still
    // names another controller is not declared and reaches no configuration view.
    RclcppContext context;
    for (const char * stale : {"trajectory_generator", "mpc", "line_pid"}) {
        SCOPED_TRACE(stale);
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("/control/maneuver_controller/cable_landing_controller_type", stale),
            rclcpp::Parameter("/control/maneuver_controller/reference_stream_timeout_ms", 1473),
        });
        rclcpp_lifecycle::LifecycleNode node(
            std::string("no_landing_selector_test_") + stale, "/", options);
        iii_drone::control::maneuver_controller_node::detail::LifecycleConfigurator configurator(
            &node, "maneuver_controller");
        DeclareFlyToObjectParameters(configurator);
        iii_drone::control::maneuver_controller_node::detail::ConfigureFlyToObjectManeuverServer(
            configurator);
        const auto configuration = configurator.GetConfiguration("fly_to_object_maneuver_server");
        EXPECT_FALSE(configuration->HasParameter(
            "/control/maneuver_controller/cable_landing_controller_type"));
        EXPECT_FALSE(node.has_parameter(
            "/control/maneuver_controller/cable_landing_controller_type"));
        EXPECT_EQ(configuration->GetParameter(
            "/control/maneuver_controller/reference_stream_timeout_ms").as_int(), 1473);
    }
}

TEST(ManeuverControllerConfigurationTest, FlyToObjectViewFeedsConfiguredCancellationLimits) {
    RclcppContext context;
    const std::array<std::pair<const char *, double>, 7> values{{
        {"/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2", 0.31},
        {"/control/maneuver_controller/controlled_cancel_max_jerk_m_s3", 0.72},
        {"/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2", 0.83},
        {"/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3", 1.29},
        {"/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s", 0.043},
        {"/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s", 0.054},
        {"/control/maneuver_controller/controlled_cancel_settle_time_s", 0.37},
    }};
    std::vector<rclcpp::Parameter> overrides;
    for (const auto & [name, value] : values) {
        overrides.emplace_back(name, value);
    }
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    rclcpp_lifecycle::LifecycleNode node("fly_to_object_cancellation_configuration_test", "/", options);
    iii_drone::control::maneuver_controller_node::detail::LifecycleConfigurator configurator(
        &node, "maneuver_controller");
    DeclareFlyToObjectParameters(configurator);
    iii_drone::control::maneuver_controller_node::detail::ConfigureFlyToObjectManeuverServer(
        configurator);
    const auto configuration = configurator.GetConfiguration("fly_to_object_maneuver_server");
    for (const auto & [name, value] : values) {
        SCOPED_TRACE(name);
        ASSERT_TRUE(configuration->HasParameter(name));
        EXPECT_DOUBLE_EQ(configuration->GetParameter(name).as_double(), value);
    }
    const auto cancellation = CancellationConfigProbe::controlledCancellationConfigFrom(
        configuration);
    EXPECT_DOUBLE_EQ(cancellation.limits.max_acceleration_m_s2, values[0].second);
    EXPECT_DOUBLE_EQ(cancellation.limits.max_jerk_m_s3, values[1].second);
    EXPECT_DOUBLE_EQ(cancellation.limits.max_yaw_acceleration_rad_s2, values[2].second);
    EXPECT_DOUBLE_EQ(cancellation.limits.max_yaw_jerk_rad_s3, values[3].second);
    EXPECT_DOUBLE_EQ(cancellation.velocity_threshold_m_s, values[4].second);
    EXPECT_DOUBLE_EQ(cancellation.yaw_rate_threshold_rad_s, values[5].second);
    EXPECT_DOUBLE_EQ(cancellation.settle_time_s, values[6].second);
}

TEST(ManeuverControllerConfigurationTest, FlyToObjectViewFeedsObjectYawLimits) {
    RclcppContext context;
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("/control/maneuver_controller/object_yaw_max_correction_rad", 0.12),
        rclcpp::Parameter("/control/maneuver_controller/object_yaw_max_correction_rate_rad_s", 0.021),
        rclcpp::Parameter("/control/maneuver_controller/object_yaw_consistency_tolerance_rad", 0.27),
    });
    rclcpp_lifecycle::LifecycleNode node("fly_to_object_yaw_limits_configuration_test", "/", options);
    iii_drone::control::maneuver_controller_node::detail::LifecycleConfigurator configurator(
        &node, "maneuver_controller");
    DeclareFlyToObjectParameters(configurator);
    iii_drone::control::maneuver_controller_node::detail::ConfigureFlyToObjectManeuverServer(
        configurator);
    const auto limits = iii_drone::control::maneuver::ObjectYawGuard::LimitsFrom(
        configurator.GetConfiguration("fly_to_object_maneuver_server"));
    EXPECT_DOUBLE_EQ(limits.max_correction_rad, 0.12);
    EXPECT_DOUBLE_EQ(limits.max_correction_rate_rad_s, 0.021);
    EXPECT_DOUBLE_EQ(limits.consistency_tolerance_rad, 0.27);
}

}  // namespace
