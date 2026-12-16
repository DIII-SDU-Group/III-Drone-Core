#pragma once

#include <algorithm>
#include <vector>

#include <iii_drone_configuration/configurator.hpp>
#include <iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp>

#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace iii_drone::control::maneuver_controller_node::detail {

/**
 * The configuration entries of the cable push maneuvers (CableLanding and
 * HoverOnCable), each with the parameters ReferenceContinuityRamp reads to
 * size the push ramps (the mission executor's reference continuity envelope
 * and setpoint period). W7 SIM 2026-12-12: without them every cable landing
 * was refused at its start ("Parameter /mission/reference_continuity_... not
 * found").
 */
inline std::vector<iii_drone::configuration::configuration_entry_t> WithReferenceContinuityRamp(
    std::vector<iii_drone::configuration::configuration_entry_t> entries)
{
    // Literal names (ReferenceContinuityRamp::kParameters; the schema
    // consistency scan resolves literals, and a configuration test checks the
    // two lists agree).
    using iii_drone::configuration::configuration_entry_t;
    const auto double_t = rclcpp::ParameterType::PARAMETER_DOUBLE;
    for (auto & entry : std::vector<configuration_entry_t>{
             configuration_entry_t("/mission/reference_continuity_acceleration_tolerance_m_s2", double_t),
             configuration_entry_t("/control/maneuver_controller/controlled_cancel_max_jerk_m_s3", double_t),
             configuration_entry_t("/control/trajectory_interpolator/interpolation_max_jerk_m_s3", double_t),
             configuration_entry_t("/control/dt", double_t)}) {
        const bool present = std::any_of(entries.begin(), entries.end(),
            [&entry](const auto & existing) { return existing.full_name == entry.full_name; });
        if (!present) entries.push_back(std::move(entry));
    }
    return entries;
}

inline std::vector<iii_drone::configuration::configuration_entry_t> HoverOnCableConfigurationEntries()
{
    using iii_drone::configuration::configuration_entry_t;
    const auto string_t = rclcpp::ParameterType::PARAMETER_STRING;
    const auto double_t = rclcpp::ParameterType::PARAMETER_DOUBLE;
    return WithReferenceContinuityRamp({
        configuration_entry_t("/tf/cable_gripper_frame_id", string_t),
        configuration_entry_t("/control/maneuver_controller/hover_on_cable_default_z_velocity", double_t),
        configuration_entry_t("/control/maneuver_controller/hover_on_cable_default_yaw_rate", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_takeoff_request_acceleration", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_jerk", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_start_timeout_s", double_t),
        configuration_entry_t("/control/maneuver_controller/hover_on_cable_push_thrust_over_hover", double_t),
        configuration_entry_t("/control/maneuver_controller/hover_on_cable_rise_guard_contact_allowance_m", double_t),
        configuration_entry_t("/control/maneuver_controller/hover_on_cable_rise_guard_max_rise_velocity_m_s", double_t),
        configuration_entry_t("/control/maneuver_controller/hover_on_cable_rise_guard_max_rise_m", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_max_thrust", double_t),
    });
}

inline std::vector<iii_drone::configuration::configuration_entry_t> CableLandingConfigurationEntries()
{
    using iii_drone::configuration::configuration_entry_t;
    const auto bool_t = rclcpp::ParameterType::PARAMETER_BOOL;
    const auto int_t = rclcpp::ParameterType::PARAMETER_INTEGER;
    const auto double_t = rclcpp::ParameterType::PARAMETER_DOUBLE;
    const auto string_t = rclcpp::ParameterType::PARAMETER_STRING;
    return WithReferenceContinuityRamp({
        configuration_entry_t("/control/maneuver_controller/cable_landing_min_z_distance", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_max_z_distance", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_max_initial_distance_error", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_max_initial_yaw_error", double_t),
        configuration_entry_t("/tf/cable_gripper_frame_id", string_t),
        configuration_entry_t("/tf/drone_frame_id", string_t),
        configuration_entry_t("/tf/world_frame_id", string_t),
        configuration_entry_t("/control/maneuver_controller/hover_on_cable_default_z_velocity", double_t),
        configuration_entry_t("/control/maneuver_controller/hover_on_cable_default_yaw_rate", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_safety_zone_radius", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_safety_margin_max_xy_position_error", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_safety_margin_max_xy_velocity", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_safety_margin_max_yaw_error", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_safety_margin_max_yaw_rate", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_safety_margin_max_negative_vertical_distance", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_safety_margin_cone_slope", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_safety_margin_cone_tolerance", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_gripper_v_gate_apex_z", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_gripper_v_gate_reference_z", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_gripper_v_gate_half_width_at_reference_z", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_gripper_v_gate_center_y", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_gripper_v_gate_violation_grace_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_gripper_capture_z", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_reached_position_euclidean_distance_threshold", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_ascent_velocity", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_max_along_velocity", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_max_cross_velocity", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_max_yaw_rate", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_max_dt_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_along_kp", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_along_ki", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_along_kd", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_along_integral_limit", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_cross_kp", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_cross_ki", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_cross_kd", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_cross_integral_limit", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_yaw_kp", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_yaw_ki", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_yaw_kd", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_line_pid_yaw_integral_limit", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_target_lock_max_orthogonal_distance", double_t),
        configuration_entry_t("/control/maneuver_controller/maneuver_execution_period_ms", int_t),
        configuration_entry_t("/control/maneuver_controller/use_gripper_status_condition", bool_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_takeoff_request_acceleration", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_jerk", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_thrust_over_hover", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_max_thrust", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_hold_check_stages", int_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_latch_push_timeout_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_hold_check_min_thrust_fraction", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_hold_check_stage_duration_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_hold_check_final_hold_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_hold_check_max_sink_m", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_hold_check_max_sink_velocity_m_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_hold_check_max_reentries", int_t),
        configuration_entry_t("/control/maneuver_controller/cable_latch_use_closed_window", bool_t),
        configuration_entry_t("/control/maneuver_controller/cable_latch_confirm_min_frames", int_t),
        configuration_entry_t("/control/maneuver_controller/cable_latch_confirm_min_duration_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_latch_min_push_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_board_fresh_frame_wait_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_stall_min_commanded_ascent", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_stall_velocity_fraction", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_landing_stall_hold_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_rise_guard_contact_allowance_m", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_rise_guard_max_rise_velocity_m_s", double_t),
        configuration_entry_t("/control/maneuver_controller/cable_push_rise_guard_max_rise_m", double_t),
    });
}

}  // namespace iii_drone::control::maneuver_controller_node::detail
