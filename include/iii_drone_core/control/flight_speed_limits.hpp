#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>

#include <iii_drone_configuration/configuration.hpp>

#include <iii_drone_core/utils/runtime_profile.hpp>
#include <iii_drone_core/utils/types.hpp>

namespace iii_drone::control {

/**
 * Speed limits of every planned flight reference: the speed (3-D norm, which
 * bounds the horizontal speed), the climb speed and the descent speed.
 *
 * The stack must never command faster than the PX4 limits of the profile it
 * flies under (MPC_XY_VEL_MAX, MPC_Z_VEL_MAX_UP, MPC_Z_VEL_MAX_DN): PX4 would
 * clamp the reference, the reference would run ahead of the vehicle, and the
 * reference-continuity guard and maneuver completion would see a vehicle that
 * cannot follow its reference.
 */
struct FlightSpeedLimits {
    double max_speed_m_s = std::numeric_limits<double>::infinity();
    double max_up_m_s = std::numeric_limits<double>::infinity();
    double max_down_m_s = std::numeric_limits<double>::infinity();
};

/** Share of a PX4 velocity limit the stack may command. */
inline constexpr double kPx4VelocityLimitMargin = 0.9;

/**
 * Profile caps: 90 % of the profile's PX4 baseline velocity limits
 * (deployment/px4/parameters/<profile>.params; scripts/workspace/
 * test_px4_baselines.py checks these numbers against the baselines).
 * real and opti_track fly the same `real` parameter set (two parameter
 * families); the cap is what keeps the lab's references inside the lab's
 * PX4 caps. A cap only limits: the tracked parameters stay the source.
 *   real:        MPC_XY_VEL_MAX 5.0, MPC_Z_VEL_MAX_UP 2.0, MPC_Z_VEL_MAX_DN 1.5
 *   opti_track:  MPC_XY_VEL_MAX 1.5, MPC_Z_VEL_MAX_UP 1.0, MPC_Z_VEL_MAX_DN 1.0
 * sim and hil fly PX4 SITL's defaults and have no cap here.
 */
inline constexpr double kRealProfileMaxSpeedCapMS = 4.5;
inline constexpr double kRealProfileMaxUpCapMS = 1.8;
inline constexpr double kRealProfileMaxDownCapMS = 1.35;
inline constexpr double kOptiTrackProfileMaxSpeedCapMS = 1.35;
inline constexpr double kOptiTrackProfileMaxUpCapMS = 0.9;
inline constexpr double kOptiTrackProfileMaxDownCapMS = 0.9;

inline std::optional<FlightSpeedLimits> ProfileSpeedCaps(const std::string & runtime_profile) {
    if (runtime_profile == iii_drone::utils::kOptiTrackRuntimeProfile) {
        return FlightSpeedLimits{
            kOptiTrackProfileMaxSpeedCapMS, kOptiTrackProfileMaxUpCapMS, kOptiTrackProfileMaxDownCapMS};
    }
    if (runtime_profile == "real") {
        return FlightSpeedLimits{
            kRealProfileMaxSpeedCapMS, kRealProfileMaxUpCapMS, kRealProfileMaxDownCapMS};
    }
    return std::nullopt;
}

inline FlightSpeedLimits CapFlightSpeedLimits(
    FlightSpeedLimits limits, const std::optional<FlightSpeedLimits> & caps
) {
    if (caps) {
        limits.max_speed_m_s = std::min(limits.max_speed_m_s, caps->max_speed_m_s);
        limits.max_up_m_s = std::min(limits.max_up_m_s, caps->max_up_m_s);
        limits.max_down_m_s = std::min(limits.max_down_m_s, caps->max_down_m_s);
    }
    return limits;
}

/**
 * The configured trajectory interpolation limits
 * (/control/trajectory_interpolator/interpolation_max_velocity_m_s,
 * ..._max_up_velocity_m_s, ..._max_down_velocity_m_s) capped by the runtime
 * profile (the node's III_SYSTEM_PROFILE). Read at each use.
 */
inline FlightSpeedLimits ConfiguredFlightSpeedLimits(
    const iii_drone::configuration::Configuration & configuration,
    const std::string & runtime_profile
) {
    FlightSpeedLimits limits;
    limits.max_speed_m_s = configuration.GetParameter(
        "/control/trajectory_interpolator/interpolation_max_velocity_m_s").as_double();
    limits.max_up_m_s = configuration.GetParameter(
        "/control/trajectory_interpolator/interpolation_max_up_velocity_m_s").as_double();
    limits.max_down_m_s = configuration.GetParameter(
        "/control/trajectory_interpolator/interpolation_max_down_velocity_m_s").as_double();
    return CapFlightSpeedLimits(limits, ProfileSpeedCaps(runtime_profile));
}

/** The process's runtime profile (III_SYSTEM_PROFILE), normalised. */
inline std::string ProcessRuntimeProfile() {
    return iii_drone::utils::ResolveRuntimeProfile("");
}

/**
 * How far a velocity uses its limits: the largest of speed / max speed,
 * climb / max up and descent / max down (z up). At most 1 is admissible.
 */
inline double VelocityLimitRatio(const FlightSpeedLimits & limits, const iii_drone::types::vector_t & velocity) {
    const double vertical = velocity.z();
    return std::max({
        static_cast<double>(velocity.norm()) / limits.max_speed_m_s,
        std::max(vertical, 0.0) / limits.max_up_m_s,
        std::max(-vertical, 0.0) / limits.max_down_m_s,
    });
}

/** The fastest admissible speed along a direction (any length). */
inline double DirectionalSpeedLimit(const FlightSpeedLimits & limits, const iii_drone::types::vector_t & direction) {
    const double norm = direction.norm();
    if (!(norm > 1.0e-12)) return limits.max_speed_m_s;
    const double ratio = VelocityLimitRatio(limits, direction / norm);
    return ratio > 0.0 ? 1.0 / ratio : limits.max_speed_m_s;
}

}  // namespace iii_drone::control
