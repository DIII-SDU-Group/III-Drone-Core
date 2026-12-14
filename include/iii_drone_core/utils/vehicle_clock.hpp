#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>

#include <rclcpp/clock.hpp>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace utils {

    /**
     * @brief The time on which ages and timeouts that judge the vehicle or the
     * world are measured (sample freshness, latch evidence, push and hold
     * timing, release and landing timeouts).
     *
     * Without use_sim_time (the aircraft, HIL): the steady clock, as before.
     * With use_sim_time (SIM): the node's ROS clock, i.e. simulation time, so
     * these checks stretch with Gazebo/PX4 lockstep when the simulation runs
     * slower than real time. The ROS time is returned as a steady_clock
     * time_point (nanoseconds since the ROS epoch): only differences between
     * two VehicleNow() values of the same clock are meaningful.
     *
     * Liveness checks of real I/O (serial bytes, processes, DDS links) stay on
     * std::chrono::steady_clock.
     */
    inline std::chrono::steady_clock::time_point VehicleNow(rclcpp::Clock & clock) {
        if (clock.get_clock_type() == RCL_ROS_TIME && clock.ros_time_is_active()) {
            return std::chrono::steady_clock::time_point(
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::nanoseconds(clock.now().nanoseconds())));
        }
        return std::chrono::steady_clock::now();
    }

    inline std::chrono::steady_clock::time_point VehicleNow(const rclcpp::Clock::SharedPtr & clock) {
        return clock ? VehicleNow(*clock) : std::chrono::steady_clock::now();
    }

} // namespace utils
} // namespace iii_drone
