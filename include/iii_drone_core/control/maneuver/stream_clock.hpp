#pragma once

#include <chrono>

#include <rclcpp/time.hpp>

namespace iii_drone::control::maneuver {

/**
 * Time that judges a sim-time-driven reference or acknowledgement stream.
 *
 * Maneuver producers and the mode loop that consumes and acknowledges their
 * references run on ROS timers: under use_sim_time they follow /clock, so a
 * slowed Gazebo slows the stream. Deadlines on that stream (delivery,
 * continuity, bounded-stop trajectories, acknowledgement ages) are measured
 * in the node's ROS time, never in steady time; on the aircraft ROS time is
 * wall time and nothing changes. Steady clocks remain for real I/O waits
 * (service calls) and process liveness.
 *
 * A distinct clock type: a StreamClock time point cannot be mixed with a
 * steady_clock one by accident.
 */
struct StreamClock {
    using duration = std::chrono::nanoseconds;
    using rep = duration::rep;
    using period = duration::period;
    using time_point = std::chrono::time_point<StreamClock, duration>;
    static constexpr bool is_steady = false;

    static time_point from(const rclcpp::Time & time) {
        return time_point(duration(time.nanoseconds()));
    }

    // Steady time in StreamClock units, for owners without a ROS clock
    // (pure-logic unit tests). Never mix it with ROS-derived points.
    static time_point steadyNow() {
        return time_point(std::chrono::duration_cast<duration>(
            std::chrono::steady_clock::now().time_since_epoch()));
    }
};

}  // namespace iii_drone::control::maneuver
