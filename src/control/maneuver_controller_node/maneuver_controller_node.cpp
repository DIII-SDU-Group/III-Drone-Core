/*****************************************************************************/
// Includes
/*****************************************************************************/

#include "iii_drone_core/control/maneuver_controller_node/maneuver_controller_node.hpp"
#include "iii_drone_core/control/maneuver_controller_node/fly_to_object_configuration.hpp"
#include "iii_drone_core/control/maneuver/object_yaw_guard.hpp"
#include "iii_drone_core/control/maneuver_controller_node/trajectory_generator_client_configuration.hpp"
#include <iii_drone_core/control/maneuver/maneuver_profile_policy.hpp>
#include <iii_drone_core/utils/multi_threaded_executor.hpp>
#include <iii_drone_core/utils/runtime_profile.hpp>

using namespace iii_drone::control::maneuver_controller_node;
using namespace iii_drone::control::maneuver;
using namespace iii_drone::control;
using namespace iii_drone::types;
using namespace iii_drone::math;

namespace {

using LifecycleConfigurator = iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>;
using ParameterType = rclcpp::ParameterType;
using ConfigurationEntry = iii_drone::configuration::configuration_entry_t;

void DeclareManagedParameters(LifecycleConfigurator & configurator)
{
    const auto bool_t = ParameterType::PARAMETER_BOOL;
    const auto int_t = ParameterType::PARAMETER_INTEGER;
    const auto double_t = ParameterType::PARAMETER_DOUBLE;
    const auto string_t = ParameterType::PARAMETER_STRING;

    configurator.DeclareParameter("/control/maneuver_controller/ground_estimate_window_size", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/ground_estimate_update_period_ms", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/landed_altitude_threshold", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/on_cable_max_euc_distance", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/combined_drone_awareness_pub_period_ms", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/maneuver_publish_period_ms", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/maneuver_register_update_timeout_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/maneuver_start_timeout_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/maneuver_queue_size", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/maneuver_execution_period_ms", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/reference_stream_timeout_ms", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/maneuver_completion_token_acquisition_timeout_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/use_nans_when_hovering", bool_t);
    configurator.DeclareParameter("/control/maneuver_controller/no_maneuver_idle_cnt_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/hover_by_object_max_euc_dist", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/hover_on_cable_default_z_velocity", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/hover_on_cable_default_yaw_rate", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_push_takeoff_request_acceleration", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_push_jerk", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_push_start_timeout_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_push_thrust_over_hover", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_push_max_thrust", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/reached_position_euclidean_distance_threshold", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/fly_to_position_blend_radius", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/reached_yaw_error_threshold", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/minimum_target_altitude", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_max_jerk_m_s3", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/controlled_cancel_settle_time_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_min_z_distance", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_max_z_distance", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_max_initial_distance_error", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_max_initial_yaw_error", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_safety_zone_radius", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_safety_margin_max_xy_position_error", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_safety_margin_max_xy_velocity", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_safety_margin_max_yaw_error", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_safety_margin_max_yaw_rate", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_safety_margin_max_negative_vertical_distance", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_safety_margin_cone_slope", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_safety_margin_cone_tolerance", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_gripper_v_gate_apex_z", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_gripper_v_gate_reference_z", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_gripper_v_gate_half_width_at_reference_z", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_gripper_v_gate_center_y", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_gripper_v_gate_violation_grace_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_gripper_capture_z", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_reached_position_euclidean_distance_threshold", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_ascent_velocity", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_max_along_velocity", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_max_cross_velocity", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_max_yaw_rate", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_max_dt_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_along_kp", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_along_ki", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_along_kd", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_along_integral_limit", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_cross_kp", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_cross_ki", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_cross_kd", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_cross_integral_limit", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_yaw_kp", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_yaw_ki", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_yaw_kd", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_line_pid_yaw_integral_limit", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_target_lock_max_orthogonal_distance", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/use_gripper_status_condition", bool_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_latch_use_closed_window", bool_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_latch_confirm_min_frames", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_latch_confirm_min_duration_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_latch_push_timeout_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_latch_min_push_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_hold_check_max_reentries", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_stall_min_commanded_ascent", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_stall_velocity_fraction", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_landing_stall_hold_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_push_rise_guard_contact_allowance_m", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_push_rise_guard_max_rise_velocity_m_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_push_rise_guard_max_rise_m", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_hold_check_stages", int_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_hold_check_min_thrust_fraction", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_hold_check_stage_duration_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_hold_check_final_hold_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_hold_check_max_sink_m", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_hold_check_max_sink_velocity_m_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_takeoff_min_target_cable_distance", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_takeoff_max_target_cable_distance", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/cable_takeoff_reached_pose_norm_threshold", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/fly_to_object_target_low_pass_time_constant_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/fly_to_object_target_loss_grace_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/object_yaw_max_correction_rad", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/object_yaw_max_correction_rate_rad_s", double_t);
    configurator.DeclareParameter("/control/maneuver_controller/object_yaw_consistency_tolerance_rad", double_t);
    configurator.DeclareParameter("/control/trajectory_generator/cable_aware_clearance_m", double_t);
    configurator.DeclareParameter("/control/trajectory_interpolator/interpolation_max_velocity_m_s", double_t);
    configurator.DeclareParameter("/control/trajectory_interpolator/interpolation_max_acceleration_m_s2", double_t);
    configurator.DeclareParameter("/control/trajectory_interpolator/interpolation_max_jerk_m_s3", double_t);
    configurator.DeclareParameter("/control/trajectory_interpolator/interpolation_max_yaw_rate_rad_s", double_t);
    configurator.DeclareParameter("/control/trajectory_interpolator/interpolation_max_up_velocity_m_s", double_t);
    configurator.DeclareParameter("/control/trajectory_interpolator/interpolation_max_down_velocity_m_s", double_t);
    configurator.DeclareParameter("/tf/cable_gripper_frame_id", string_t);
    configurator.DeclareParameter("/tf/drone_frame_id", string_t);
    configurator.DeclareParameter("/tf/world_frame_id", string_t);
    configurator.DeclareParameter("/tf/ground_frame_id", string_t);

    configurator.CreateConfiguration("combined_drone_awareness_handler", {
        ConfigurationEntry("/control/maneuver_controller/ground_estimate_window_size", int_t),
        ConfigurationEntry("/control/maneuver_controller/ground_estimate_update_period_ms", int_t),
        ConfigurationEntry("/control/maneuver_controller/landed_altitude_threshold", double_t),
        ConfigurationEntry("/control/maneuver_controller/on_cable_max_euc_distance", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_reached_position_euclidean_distance_threshold", double_t),
        ConfigurationEntry("/control/maneuver_controller/combined_drone_awareness_pub_period_ms", int_t),
        ConfigurationEntry("/control/maneuver_controller/use_gripper_status_condition", bool_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_use_closed_window", bool_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_confirm_min_frames", int_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_confirm_min_duration_s", double_t),
        ConfigurationEntry("/tf/cable_gripper_frame_id", string_t),
        ConfigurationEntry("/tf/drone_frame_id", string_t),
        ConfigurationEntry("/tf/world_frame_id", string_t),
        ConfigurationEntry("/tf/ground_frame_id", string_t),
    });
    configurator.CreateConfiguration("maneuver_scheduler", {
        ConfigurationEntry("/control/maneuver_controller/maneuver_publish_period_ms", int_t),
        ConfigurationEntry("/control/maneuver_controller/maneuver_register_update_timeout_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/maneuver_start_timeout_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/maneuver_queue_size", int_t),
        ConfigurationEntry("/control/maneuver_controller/maneuver_execution_period_ms", int_t),
        ConfigurationEntry("/control/maneuver_controller/reference_stream_timeout_ms", int_t),
        ConfigurationEntry("/control/maneuver_controller/maneuver_completion_token_acquisition_timeout_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/use_nans_when_hovering", bool_t),
        ConfigurationEntry("/control/maneuver_controller/no_maneuver_idle_cnt_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/hover_by_object_max_euc_dist", double_t),
        ConfigurationEntry("/control/maneuver_controller/hover_on_cable_default_z_velocity", double_t),
        ConfigurationEntry("/control/maneuver_controller/hover_on_cable_default_yaw_rate", double_t),
    });
    configurator.CreateConfiguration("object_yaw_guard", {
        ConfigurationEntry("/control/maneuver_controller/object_yaw_max_correction_rad", double_t),
        ConfigurationEntry("/control/maneuver_controller/object_yaw_max_correction_rate_rad_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/object_yaw_consistency_tolerance_rad", double_t),
    });
    iii_drone::control::maneuver_controller_node::detail::ConfigureTrajectoryGeneratorClient(
        configurator
    );
    configurator.CreateConfiguration("hover_by_object_maneuver_server", {
        ConfigurationEntry("/control/maneuver_controller/hover_by_object_max_euc_dist", double_t),
        ConfigurationEntry("/control/maneuver_controller/minimum_target_altitude", double_t),
    });
    configurator.CreateConfiguration("hover_on_cable_maneuver_server", {
        ConfigurationEntry("/tf/cable_gripper_frame_id", string_t),
        ConfigurationEntry("/control/maneuver_controller/hover_on_cable_default_z_velocity", double_t),
        ConfigurationEntry("/control/maneuver_controller/hover_on_cable_default_yaw_rate", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_takeoff_request_acceleration", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_jerk", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_start_timeout_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_thrust_over_hover", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_max_thrust", double_t),
    });
    configurator.CreateConfiguration("fly_to_position_maneuver_server", {
        ConfigurationEntry("/control/maneuver_controller/reached_position_euclidean_distance_threshold", double_t),
        ConfigurationEntry("/control/maneuver_controller/fly_to_position_blend_radius", double_t),
        ConfigurationEntry("/control/maneuver_controller/reached_yaw_error_threshold", double_t),
        ConfigurationEntry("/control/maneuver_controller/minimum_target_altitude", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_jerk_m_s3", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_settle_time_s", double_t),
        ConfigurationEntry("/control/trajectory_generator/cable_aware_clearance_m", double_t),
        ConfigurationEntry("/tf/world_frame_id", string_t),
    });
    configurator.CreateConfiguration("follow_waypoint_path_maneuver_server", {
        ConfigurationEntry("/control/maneuver_controller/reached_position_euclidean_distance_threshold", double_t),
        ConfigurationEntry("/control/maneuver_controller/reached_yaw_error_threshold", double_t),
        ConfigurationEntry("/control/maneuver_controller/minimum_target_altitude", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_jerk_m_s3", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/controlled_cancel_settle_time_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/fly_to_position_blend_radius", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_velocity_m_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_acceleration_m_s2", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_jerk_m_s3", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_yaw_rate_rad_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_up_velocity_m_s", double_t),
        ConfigurationEntry("/control/trajectory_interpolator/interpolation_max_down_velocity_m_s", double_t),
        ConfigurationEntry("/tf/world_frame_id", string_t),
    });
    iii_drone::control::maneuver_controller_node::detail::ConfigureFlyToObjectManeuverServer(
        configurator);
    configurator.CreateConfiguration("cable_landing_maneuver_server", {
        ConfigurationEntry("/control/maneuver_controller/cable_landing_min_z_distance", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_max_z_distance", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_max_initial_distance_error", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_max_initial_yaw_error", double_t),
        ConfigurationEntry("/tf/cable_gripper_frame_id", string_t),
        ConfigurationEntry("/tf/drone_frame_id", string_t),
        ConfigurationEntry("/tf/world_frame_id", string_t),
        ConfigurationEntry("/control/maneuver_controller/hover_on_cable_default_z_velocity", double_t),
        ConfigurationEntry("/control/maneuver_controller/hover_on_cable_default_yaw_rate", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_safety_zone_radius", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_safety_margin_max_xy_position_error", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_safety_margin_max_xy_velocity", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_safety_margin_max_yaw_error", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_safety_margin_max_yaw_rate", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_safety_margin_max_negative_vertical_distance", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_safety_margin_cone_slope", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_safety_margin_cone_tolerance", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_gripper_v_gate_apex_z", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_gripper_v_gate_reference_z", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_gripper_v_gate_half_width_at_reference_z", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_gripper_v_gate_center_y", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_gripper_v_gate_violation_grace_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_gripper_capture_z", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_reached_position_euclidean_distance_threshold", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_ascent_velocity", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_max_along_velocity", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_max_cross_velocity", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_max_yaw_rate", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_max_dt_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_along_kp", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_along_ki", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_along_kd", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_along_integral_limit", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_cross_kp", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_cross_ki", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_cross_kd", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_cross_integral_limit", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_yaw_kp", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_yaw_ki", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_yaw_kd", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_line_pid_yaw_integral_limit", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_target_lock_max_orthogonal_distance", double_t),
        ConfigurationEntry("/control/maneuver_controller/maneuver_execution_period_ms", int_t),
        ConfigurationEntry("/control/maneuver_controller/use_gripper_status_condition", bool_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_takeoff_request_acceleration", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_jerk", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_thrust_over_hover", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_max_thrust", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_hold_check_stages", int_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_latch_push_timeout_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_hold_check_min_thrust_fraction", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_hold_check_stage_duration_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_hold_check_final_hold_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_hold_check_max_sink_m", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_hold_check_max_sink_velocity_m_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_hold_check_max_reentries", int_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_use_closed_window", bool_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_confirm_min_frames", int_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_confirm_min_duration_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_latch_min_push_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_stall_min_commanded_ascent", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_stall_velocity_fraction", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_landing_stall_hold_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_rise_guard_contact_allowance_m", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_rise_guard_max_rise_velocity_m_s", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_push_rise_guard_max_rise_m", double_t),
    });
    configurator.CreateConfiguration("cable_takeoff_maneuver_server", {
        ConfigurationEntry("/control/maneuver_controller/cable_takeoff_min_target_cable_distance", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_takeoff_max_target_cable_distance", double_t),
        ConfigurationEntry("/control/maneuver_controller/cable_takeoff_reached_pose_norm_threshold", double_t),
        ConfigurationEntry("/tf/drone_frame_id", string_t),
        ConfigurationEntry("/tf/world_frame_id", string_t),
        ConfigurationEntry("/tf/cable_gripper_frame_id", string_t),
    });
}

}  // namespace

/*****************************************************************************/
// Implementation
/*****************************************************************************/

ManeuverControllerNode::ManeuverControllerNode(
    const std::string & node_name,
    const std::string & node_namespace,
    const rclcpp::NodeOptions & options
) : rclcpp_lifecycle::LifecycleNode(
    node_name, 
    node_namespace, 
    options
) {
    auto set_logger_level = [this](int severity) {
        const rcutils_ret_t ret = rcutils_logging_set_logger_level(this->get_logger().get_name(), severity);
        if (ret != RCUTILS_RET_OK) {
            RCLCPP_WARN(this->get_logger(), "Failed to set logger level, rcutils_ret_t=%d", static_cast<int>(ret));
        }
    };

	const char * log_level_env = std::getenv("MANEUVER_CONTROLLER_LOG_LEVEL");
	std::string log_level = log_level_env == nullptr ? "" : log_level_env;

	if (log_level != "") {

		// Convert to upper case:
		std::transform(
			log_level.begin(), 
			log_level.end(), 
			log_level.begin(), 
			[](unsigned char c){ return std::toupper(c); }
		);

		if (log_level == "DEBUG") {
			set_logger_level(RCUTILS_LOG_SEVERITY_DEBUG);
		} else if (log_level == "INFO") {
			set_logger_level(RCUTILS_LOG_SEVERITY_INFO);
		} else if (log_level == "WARN") {
			set_logger_level(RCUTILS_LOG_SEVERITY_WARN);
		} else if (log_level == "ERROR") {
			set_logger_level(RCUTILS_LOG_SEVERITY_ERROR);
		} else if (log_level == "FATAL") {
			set_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
		}

	}

    trajectory_generator_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive
    );

    maneuver_execution_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive
    );

    // Resolved once per configure; empty falls back to III_SYSTEM_PROFILE.
    rcl_interfaces::msg::ParameterDescriptor runtime_profile_descriptor;
    runtime_profile_descriptor.description =
        "Runtime profile restricting the served maneuvers; empty uses III_SYSTEM_PROFILE";
    runtime_profile_descriptor.read_only = true;
    this->declare_parameter<std::string>(
        iii_drone::utils::kRuntimeProfileParameter,
        "",
        runtime_profile_descriptor
    );

    RCLCPP_INFO(get_logger(), "ManeuverControllerNode::ManeuverControllerNode(): Maneuver controller ready");
    
}

ManeuverControllerNode::~ManeuverControllerNode() {

    RCLCPP_INFO(get_logger(), "Shutting down maneuver controller node");

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn 
ManeuverControllerNode::on_configure(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(get_logger(), "ManeuverControllerNode::on_configure()");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_configure(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "ManeuverControllerNode::on_configure(): Failed to configure parent class."
        );
        return parent_return;
    }

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_configure(): Initializing configurator"
    );

    configurator_ = std::make_shared<iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>>(
        this,
        "maneuver_controller"
    );
    DeclareManagedParameters(*configurator_);
    configurator_->validate();

    runtime_profile_ = iii_drone::utils::ResolveRuntimeProfile(
        this->get_parameter(iii_drone::utils::kRuntimeProfileParameter).as_string()
    );
    if (runtime_profile_ == iii_drone::utils::kOptiTrackRuntimeProfile) {
        RCLCPP_INFO(
            get_logger(),
            "ManeuverControllerNode::on_configure(): Runtime profile %s: serving only hover, fly_to_position and follow_waypoint_path",
            runtime_profile_.c_str()
        );
    } else {
        RCLCPP_INFO(
            get_logger(),
            "ManeuverControllerNode::on_configure(): Runtime profile '%s': all maneuvers available",
            runtime_profile_.c_str()
        );
    }

    // tf
    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_configure(): Initializing tf"
    );

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::on_configure(): Initializing combined drone awareness handler");

    combined_drone_awareness_handler_ = std::make_shared<CombinedDroneAwarenessHandler>(
        configurator_->GetConfiguration("combined_drone_awareness_handler"),
        tf_buffer_,
        this
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::on_configure(): Initializing trajectory generator client");

    trajectory_generator_client_ = std::make_shared<TrajectoryGeneratorClient>(
        this,
        configurator_->GetConfiguration("trajectory_generator_client"),
        trajectory_generator_cb_group_
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::on_configure(): Initializing maneuver scheduler");

    maneuver_scheduler_ = std::make_unique<ManeuverScheduler>(
        this,
        combined_drone_awareness_handler_,
        configurator_->GetConfiguration("maneuver_scheduler"),
        maneuver_execution_cb_group_
    );

    iii_drone::control::maneuver::CameraDirectionAvailability::Process().Clear();
    camera_direction_status_sub_ = this->create_subscription<iii_drone_interfaces::msg::StringStamped>(
        "/perception/pl_dir_computer/camera_direction_status",
        10,
        [](const iii_drone_interfaces::msg::StringStamped::SharedPtr msg) {
            iii_drone::control::maneuver::CameraDirectionAvailability::Process().Report(msg->data);
        }
    );


    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ManeuverControllerNode::on_cleanup(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(get_logger(), "ManeuverControllerNode::on_cleanup()");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_cleanup(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "ManeuverControllerNode::on_cleanup(): Failed to cleanup parent class."
        );
        return parent_return;
    }

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_cleanup(): Cleaning up maneuver scheduler"
    );

    camera_direction_status_sub_.reset();
    iii_drone::control::maneuver::CameraDirectionAvailability::Process().Clear();

    maneuver_scheduler_.reset();
    maneuver_scheduler_ = nullptr;

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_cleanup(): Cleaning up trajectory generator client"
    );

    trajectory_generator_client_.reset();
    trajectory_generator_client_ = nullptr;

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_cleanup(): Cleaning up combined drone awareness handler"
    );

    combined_drone_awareness_handler_.reset();
    combined_drone_awareness_handler_ = nullptr;

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_cleanup(): Cleaning up tf"
    );

    tf_listener_.reset();
    tf_listener_ = nullptr;

    tf_buffer_.reset();
    tf_buffer_ = nullptr;

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_cleanup(): Cleaning up configurator"
    );

    configurator_.reset();
    configurator_ = nullptr;

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ManeuverControllerNode::on_activate(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(get_logger(), "ManeuverControllerNode::on_activate()");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_activate(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "ManeuverControllerNode::on_activate(): Failed to activate parent class."
        );
        return parent_return;
    }

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_activate(): Starting combined drone awareness handler"
    );

    combined_drone_awareness_handler_->Start();

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_activate(): Starting maneuver scheduler"
    );

    maneuver_scheduler_->Start();

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::on_activate(): Registering maneuver servers");

    registerManeuverServers();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ManeuverControllerNode::on_deactivate(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(get_logger(), "ManeuverControllerNode::on_deactivate()");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_deactivate(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "ManeuverControllerNode::on_deactivate(): Failed to deactivate parent class."
        );
        return parent_return;
    }


    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::on_deactivate(): Unregistering maneuver servers");

    unregisterManeuverServers();

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_deactivate(): Stopping maneuver scheduler"
    );

    maneuver_scheduler_->Stop();

    RCLCPP_DEBUG(
        get_logger(),
        "ManeuverControllerNode::on_deactivate(): Stopping combined drone awareness handler"
    );

    combined_drone_awareness_handler_->Stop();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ManeuverControllerNode::on_shutdown(const rclcpp_lifecycle::State & state) {

    RCLCPP_INFO(get_logger(), "ManeuverControllerNode::on_shutdown()");

    CallbackReturn parent_return = rclcpp_lifecycle::LifecycleNode::on_shutdown(state);

    if (parent_return != CallbackReturn::SUCCESS) {
        RCLCPP_ERROR(
            this->get_logger(), 
            "ManeuverControllerNode::on_shutdown(): Failed to shutdown parent class."
        );
        return parent_return;
    }

    // Create and start thread detached which sleeps for 1 second, then shuts down rclcpp
    std::thread shutdown_thread([this](){
        std::this_thread::sleep_for(std::chrono::seconds(1));
        rclcpp::shutdown();
    });
    shutdown_thread.detach();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;

}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ManeuverControllerNode::on_error(const rclcpp_lifecycle::State & state) {
    // ERROR, not FATAL: the process lives on (FATAL is for a process end).
    RCLCPP_ERROR(
        this->get_logger(),
        "ManeuverControllerNode: lifecycle error from state %s; see the preceding error",
        state.label().c_str());

    return rclcpp_lifecycle::LifecycleNode::on_error(state);

}

void ManeuverControllerNode::registerManeuverServer(
    maneuver_type_t maneuver_type,
    const ManeuverServer::SharedPtr & maneuver_server
) {

    // Unavailable servers stay up and registered: clients that create a client
    // for every maneuver get an immediate rejection instead of a missing server.
    if (!ManeuverAvailableInProfile(maneuver_type, runtime_profile_)) {
        maneuver_server->SetUnavailable(
            ManeuverUnavailableMessage(maneuver_server->action_name(), runtime_profile_)
        );
        RCLCPP_INFO(
            get_logger(),
            "ManeuverControllerNode::registerManeuverServer(): %s: rejecting all goals in the %s profile",
            maneuver_server->action_name().c_str(),
            runtime_profile_.c_str()
        );
    }

    maneuver_scheduler_->RegisterManeuverServer(maneuver_type, maneuver_server);

}

void ManeuverControllerNode::registerManeuverServers() {

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Creating hover maneuver server");
    
    hover_maneuver_server_ = std::make_shared<HoverManeuverServer>(
        this,
        combined_drone_awareness_handler_,
        "hover",
        configurator_->GetParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/use_nans_when_hovering").as_bool()
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Registering hover maneuver server");

    registerManeuverServer(
        MANEUVER_TYPE_HOVER,
        std::dynamic_pointer_cast<ManeuverServer>(hover_maneuver_server_)
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Creating hover by object maneuver server");

    hover_by_object_maneuver_server_ = std::make_shared<HoverByObjectManeuverServer>(
        this,
        combined_drone_awareness_handler_,
        "hover_by_object",
        configurator_->GetParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/use_nans_when_hovering").as_bool(),
        configurator_->GetConfiguration("hover_by_object_maneuver_server")
    );

    hover_by_object_maneuver_server_->SetYawGuardConfiguration(
        configurator_->GetConfiguration("object_yaw_guard"));

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Registering hover by object maneuver server");

    registerManeuverServer(
        MANEUVER_TYPE_HOVER_BY_OBJECT,
        std::dynamic_pointer_cast<ManeuverServer>(hover_by_object_maneuver_server_)
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Creating hover on cable maneuver server");

    hover_on_cable_maneuver_server_ = std::make_shared<HoverOnCableManeuverServer>(
        this,
        combined_drone_awareness_handler_,
        "hover_on_cable",
        configurator_->GetParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms").as_int(),
        configurator_->GetConfiguration("hover_on_cable_maneuver_server")
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Registering hover on cable maneuver server");

    registerManeuverServer(
        MANEUVER_TYPE_HOVER_ON_CABLE,
        std::dynamic_pointer_cast<ManeuverServer>(hover_on_cable_maneuver_server_)
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Creating fly to position maneuver server");

    fly_to_position_maneuver_server_ = std::make_shared<FlyToPositionManeuverServer>(
        this,
        combined_drone_awareness_handler_,
        "fly_to_position",
        configurator_->GetParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms").as_int(),
        configurator_->GetConfiguration("fly_to_position_maneuver_server"),
        trajectory_generator_client_
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Registering fly to position maneuver server");

    registerManeuverServer(
        MANEUVER_TYPE_FLY_TO_POSITION,
        std::dynamic_pointer_cast<ManeuverServer>(fly_to_position_maneuver_server_)
    );

    follow_waypoint_path_maneuver_server_ = std::make_shared<FollowWaypointPathManeuverServer>(
        this,
        combined_drone_awareness_handler_,
        "follow_waypoint_path",
        configurator_->GetParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms").as_int(),
        configurator_->GetConfiguration("follow_waypoint_path_maneuver_server")
    );
    registerManeuverServer(
        MANEUVER_TYPE_FOLLOW_WAYPOINT_PATH,
        std::dynamic_pointer_cast<ManeuverServer>(follow_waypoint_path_maneuver_server_)
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Creating cable-aware fly to position maneuver server");

    cable_aware_fly_to_position_maneuver_server_ = std::make_shared<CableAwareFlyToPositionManeuverServer>(
        this,
        combined_drone_awareness_handler_,
        "cable_aware_fly_to_position",
        configurator_->GetParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms").as_int(),
        configurator_->GetConfiguration("fly_to_position_maneuver_server"),
        trajectory_generator_client_
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Registering cable-aware fly to position maneuver server");

    registerManeuverServer(
        MANEUVER_TYPE_CABLE_AWARE_FLY_TO_POSITION,
        std::dynamic_pointer_cast<ManeuverServer>(cable_aware_fly_to_position_maneuver_server_)
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Creating fly to object maneuver server");

    fly_to_object_maneuver_server_ = std::make_shared<FlyToObjectManeuverServer>(
        this,
        combined_drone_awareness_handler_,
        "fly_to_object",
        configurator_->GetParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms").as_int(),
        configurator_->GetConfiguration("fly_to_object_maneuver_server"),
        trajectory_generator_client_
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Registering fly to object maneuver server");

    registerManeuverServer(
        MANEUVER_TYPE_FLY_TO_OBJECT,
        std::dynamic_pointer_cast<ManeuverServer>(fly_to_object_maneuver_server_)
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Creating cable landing maneuver server");

    cable_landing_maneuver_server_ = std::make_shared<CableLandingManeuverServer>(
        this,
        combined_drone_awareness_handler_,
        "cable_landing",
        configurator_->GetParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms").as_int(),
        configurator_->GetConfiguration("cable_landing_maneuver_server")
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Registering cable landing maneuver server");

    registerManeuverServer(
        MANEUVER_TYPE_CABLE_LANDING,
        std::dynamic_pointer_cast<ManeuverServer>(cable_landing_maneuver_server_)
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Creating cable takeoff maneuver server");

    cable_takeoff_maneuver_server_ = std::make_shared<CableTakeoffManeuverServer>(
        this,
        combined_drone_awareness_handler_,
        "cable_takeoff",
        configurator_->GetParameter("/control/maneuver_controller/maneuver_wait_for_execute_poll_ms").as_int(),
        configurator_->GetParameter("/control/maneuver_controller/maneuver_evaluate_done_poll_ms").as_int(),
        configurator_->GetConfiguration("cable_takeoff_maneuver_server"),
        trajectory_generator_client_
    );

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Registering cable takeoff maneuver server");

    registerManeuverServer(
        MANEUVER_TYPE_CABLE_TAKEOFF,
        std::dynamic_pointer_cast<ManeuverServer>(cable_takeoff_maneuver_server_)
    );

    RCLCPP_INFO(get_logger(), "ManeuverControllerNode::registerManeuverServers(): Finished registering maneuver servers");

}

void ManeuverControllerNode::unregisterManeuverServers() {

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::unregisterManeuverServers(): Unregistering maneuver servers");

    maneuver_scheduler_->UnregisterManeuverServer(MANEUVER_TYPE_HOVER);
    maneuver_scheduler_->UnregisterManeuverServer(MANEUVER_TYPE_HOVER_BY_OBJECT);
    maneuver_scheduler_->UnregisterManeuverServer(MANEUVER_TYPE_HOVER_ON_CABLE);
    maneuver_scheduler_->UnregisterManeuverServer(MANEUVER_TYPE_FLY_TO_POSITION);
    maneuver_scheduler_->UnregisterManeuverServer(MANEUVER_TYPE_FOLLOW_WAYPOINT_PATH);
    maneuver_scheduler_->UnregisterManeuverServer(MANEUVER_TYPE_CABLE_AWARE_FLY_TO_POSITION);
    maneuver_scheduler_->UnregisterManeuverServer(MANEUVER_TYPE_FLY_TO_OBJECT);
    maneuver_scheduler_->UnregisterManeuverServer(MANEUVER_TYPE_CABLE_LANDING);
    maneuver_scheduler_->UnregisterManeuverServer(MANEUVER_TYPE_CABLE_TAKEOFF);

    hover_maneuver_server_.reset();
    hover_maneuver_server_ = nullptr;

    hover_by_object_maneuver_server_.reset();
    hover_by_object_maneuver_server_ = nullptr;

    hover_on_cable_maneuver_server_.reset();
    hover_on_cable_maneuver_server_ = nullptr;

    fly_to_position_maneuver_server_.reset();
    fly_to_position_maneuver_server_ = nullptr;

    follow_waypoint_path_maneuver_server_.reset();
    follow_waypoint_path_maneuver_server_ = nullptr;

    cable_aware_fly_to_position_maneuver_server_.reset();
    cable_aware_fly_to_position_maneuver_server_ = nullptr;

    fly_to_object_maneuver_server_.reset();
    fly_to_object_maneuver_server_ = nullptr;

    cable_landing_maneuver_server_.reset();
    cable_landing_maneuver_server_ = nullptr;

    cable_takeoff_maneuver_server_.reset();
    cable_takeoff_maneuver_server_ = nullptr;

    RCLCPP_DEBUG(get_logger(), "ManeuverControllerNode::unregisterManeuverServers(): Finished unregistering maneuver servers");

}

int main(int argc, char * argv[]) {
    
    setvbuf(stdout, NULL, _IONBF, BUFSIZ);
    rclcpp::init(argc, argv);

    iii_drone::utils::MultiThreadedExecutor executor;

    auto node = std::make_shared<ManeuverControllerNode>();
    // auto trajectory_generator_node = std::make_shared<iii_drone::control::trajectory_generator_node::TrajectoryGeneratorNode>();

    executor.add_node(node->get_node_base_interface());
    // executor.add_node(trajectory_generator_node->get_node_base_interface());

    try {
        
        executor.spin();

    } catch(const std::exception& e) {
        RCLCPP_FATAL(node->get_logger(), "ManeuverControllerNode main loop failed: %s", e.what());
        node.reset();

    }
    
	if (rclcpp::ok()) {
		node.reset();
		rclcpp::shutdown();
	}

    return 0;


}
