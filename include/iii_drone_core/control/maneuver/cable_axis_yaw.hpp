#pragma once

#include <cmath>

namespace iii_drone {
namespace control {
namespace maneuver {

/**
 * @brief The signed yaw error from current_yaw to target_yaw, in (-pi, pi].
 */
inline double ShortestYawError(double current_yaw, double target_yaw) {
    return std::atan2(std::sin(target_yaw - current_yaw), std::cos(target_yaw - current_yaw));
}

/**
 * @brief The signed yaw error from current_yaw to the nearest direction of a
 * cable axis at target_yaw, in [-pi/2, pi/2]: a cable has no direction, so
 * target_yaw and target_yaw + pi are the same axis.
 */
inline double ShortestCableAxisYawError(double current_yaw, double target_yaw) {
    double error = ShortestYawError(current_yaw, target_yaw);
    if (error > M_PI_2) {
        error -= M_PI;
    } else if (error < -M_PI_2) {
        error += M_PI;
    }
    return error;
}

/**
 * @brief The yaw command of fly-to-object and hover-by-object: the perceived
 * cable axis, at its direction nearest the current heading, expressed next to
 * the current heading. Recomputed from every perception update: the
 * maneuvers follow the cable axis continuously (user decision 2026-12-11; the
 * 2026-12-09 frozen heading and its correction bounds are gone).
 */
inline double CableAxisYawClosestTo(double current_yaw, double perceived_cable_axis_yaw) {
    return current_yaw + ShortestCableAxisYawError(current_yaw, perceived_cable_axis_yaw);
}

}  // namespace maneuver
}  // namespace control
}  // namespace iii_drone
