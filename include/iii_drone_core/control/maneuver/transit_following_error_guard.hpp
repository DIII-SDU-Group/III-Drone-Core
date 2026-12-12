#pragma once

#include <cmath>
#include <optional>
#include <string>

#include <iii_drone_core/utils/types.hpp>

namespace iii_drone::control::maneuver {

/**
 * @brief The in-transit following-error limits
 * (/control/maneuver_controller/transit_following_error_limit_m and
 * _duration_s). Either one at 0 disables the guard.
 */
struct TransitFollowingErrorLimits {
    double limit_m = 0.0;
    double duration_s = 0.0;

    bool enabled() const {
        return std::isfinite(limit_m) && std::isfinite(duration_s) &&
            limit_m > 0.0 && duration_s > 0.0;
    }
};

/** One comparison of the maneuver's reference with the measured vehicle. */
struct TransitFollowingErrorSample {
    /** The vehicle's time (ROS time; sim time under use_sim_time), seconds. */
    double time_s = 0.0;
    iii_drone::types::point_t reference_position = iii_drone::types::point_t::Zero();
    iii_drone::types::vector_t reference_velocity = iii_drone::types::vector_t::Zero();
    iii_drone::types::point_t vehicle_position = iii_drone::types::point_t::Zero();
    iii_drone::types::vector_t vehicle_velocity = iii_drone::types::vector_t::Zero();
    /** The vehicle's attitude (roll, pitch, yaw), radians; NaN when unknown. */
    double vehicle_roll_rad = std::nan("");
    double vehicle_pitch_rad = std::nan("");
    double vehicle_yaw_rad = std::nan("");
};

/** Why and where the guard tripped. */
struct TransitFollowingErrorTrip {
    /** The error at the trip, and the largest since it went above the limit. */
    double error_m = 0.0;
    double peak_error_m = 0.0;
    /** How long the error has been above the limit. */
    double above_limit_s = 0.0;
    TransitFollowingErrorLimits limits;
    iii_drone::types::point_t vehicle_position = iii_drone::types::point_t::Zero();
    iii_drone::types::point_t reference_position = iii_drone::types::point_t::Zero();
    double reference_speed_m_s = 0.0;
    double vehicle_speed_m_s = 0.0;
    iii_drone::types::vector_t vehicle_velocity = iii_drone::types::vector_t::Zero();
    double vehicle_roll_rad = std::nan("");
    double vehicle_pitch_rad = std::nan("");
    double vehicle_yaw_rad = std::nan("");
};

/**
 * @brief Detects a vehicle that no longer follows its maneuver's reference.
 *
 * A reference-following maneuver (FlyToPosition, CableAwareFlyToPosition,
 * FollowWaypointPath, FlyToObject, HoverByObject) advances its reference on
 * its own clock. A vehicle held by an obstacle the stored overview does not
 * show (an unmapped conductor, a tree) falls further and further behind it
 * (soak-2 S006, 2026-12-12: the reference ran 41 s and 7.7 m ahead of a
 * vehicle hung on a conductor). The guard trips once the distance between the
 * reference and the measured vehicle has stayed above limit_m for duration_s.
 *
 * Pure and single-threaded: the caller serializes Observe/Reset, reads the
 * limits at each use and resets the guard whenever the comparison does not
 * apply (an excluded phase, a paused stream, a rebase, a new execution).
 */
class TransitFollowingErrorGuard {
public:
    /**
     * An observation more than this after the previous one starts the
     * above-limit time again: the guard did not watch in between.
     */
    static constexpr double kMaxObservationGapS = 1.0;
    /** Below this speed the vehicle counts as stopped (the likely cause). */
    static constexpr double kStoppedSpeedM_s = 0.3;

    /**
     * Compares one sample with the limits current now. Returns the trip once,
     * at the first observation at which the error has been above the limit
     * for the duration; afterwards the guard stays tripped (and returns
     * nothing) until Reset. Disabled limits or a non-finite sample reset the
     * above-limit time.
     */
    std::optional<TransitFollowingErrorTrip> Observe(
        const TransitFollowingErrorSample & sample,
        const TransitFollowingErrorLimits & limits);

    void Reset();

    bool tripped() const { return tripped_; }
    /** The error of the last finite observation, metres. */
    double lastErrorM() const { return last_error_m_; }

    /**
     * The operator-readable failure, complete enough for the flight record
     * alone: the maneuver and its request, the error and how long, the
     * reference and vehicle positions, the vehicle's velocity and attitude,
     * the likely cause and the action taken. `maneuver` and `phase` name what
     * was flown, `elapsed_s` is the time since the maneuver started, `target`
     * (when known) its nominal target and `action` what happens now.
     */
    static std::string Describe(
        const TransitFollowingErrorTrip & trip,
        const std::string & maneuver,
        const std::string & request_identity,
        const std::string & phase,
        double elapsed_s,
        const std::optional<iii_drone::types::point_t> & target,
        const std::string & action);

private:
    bool tripped_ = false;
    std::optional<double> last_time_s_;
    std::optional<double> above_since_s_;
    double peak_error_m_ = 0.0;
    double last_error_m_ = 0.0;
};

}  // namespace iii_drone::control::maneuver
