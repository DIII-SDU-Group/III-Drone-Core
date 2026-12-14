#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

#include <iii_drone_core/utils/types.hpp>

namespace iii_drone::control {

/**
 * @brief One look at the vehicle for the ground altitude estimate: where it
 * is and what says it is (not) resting on the ground.
 */
struct GroundAltitudeObservation {
    /** Receipt time, for the age of the estimate in its description. */
    std::chrono::steady_clock::time_point now{};
    /**
     * The odometry sample's own time (PX4's clock), nanoseconds; 0 when
     * unknown (then the receipt time paces the samples).
     */
    int64_t sample_time_ns = 0;
    /** World-frame position, z up [m]. */
    iii_drone::types::point_t position = iii_drone::types::point_t::Zero();
    bool armed = false;
    /** A cable target is set (a cable landing, a hover on the cable). */
    bool has_cable_target = false;
    /** The charger/gripper board confirms a latch on a conductor. */
    bool gripper_latched = false;
    /** The awareness places the vehicle on a cable. */
    bool on_cable = false;
};

/**
 * @brief What the estimator did with one observation.
 */
enum class GroundAltitudeOutcome {
    /** Armed: not resting, nothing learned; the next rest follows a flight. */
    Flying,
    /**
     * Disarmed, but within sample_period of the last disarmed sample taken:
     * nothing changes (the estimate takes one sample per period).
     */
    Skipped,
    /** Resting on the ground: the altitude went into the estimate. */
    Learned,
    /** Resting on a cable (target, latch or on-cable location): not ground. */
    HeldOnCable,
    /**
     * Resting after a flight higher above the estimate than the rise limit:
     * on a conductor, a pylon or a structure, not on the ground.
     */
    HeldElevated,
};

const char * GroundAltitudeOutcomeName(GroundAltitudeOutcome outcome);

/**
 * @brief The ground (terrain) altitude in the world frame, learned from where
 * the vehicle rests disarmed.
 *
 * Core has no terrain model and no downward range sensor: the ground estimate
 * is the altitude at which the vehicle last rested on the ground, disarmed, a
 * mean over the last window_size samples. Every minimum-altitude check (a
 * target's minimum_target_altitude, the cable-aware planner's floor, a
 * waypoint path, fly-to-object and hover-by-object floors, the reference-loss
 * stop) and the mission's take-off and origin read it.
 *
 * A vehicle also rests disarmed where the ground is not: latched on a
 * conductor, or put down by a PX4 Land on top of a conductor, a pylon or a
 * structure (SIM soak-4 S011: Land from an inspection waypoint descended onto
 * conductor 4, 2.3 m up, and the old estimator took 2.29 m as the ground, so
 * the next staging target 1.6 m up was refused). The estimator therefore
 * never learns while:
 *   - a cable target is set, the gripper reports a latch, or the vehicle is
 *     on the cable;
 *   - after a flight (any arming since the last learned rest), the rest lies
 *     more than max_rise_m above the estimate. The vehicle cannot rest below
 *     the terrain, so a lower rest is always learned; a much higher one
 *     after a flight is an obstacle top. Carried by hand (disarmed
 *     throughout) it learns every altitude it is put down at, as before.
 * The first rest after Core starts is learned whatever its height (nothing to
 * compare it with) unless it is on the cable; until then the estimate is
 * 0 m, the height of the local frame's origin (PX4 sets it where its
 * estimator started, normally on the ground at power-on).
 */
class GroundAltitudeEstimator {
public:
    struct Config {
        std::size_t window_size = 10;
        /** 0 or less: every rest off the cable is learned (the old rule). */
        double max_rise_m = 1.0;
        /**
         * One disarmed sample per period (ground_estimate_update_period_ms),
         * paced by the samples' own times: every disarmed odometry sample is
         * offered and none depends on when a callback or a timer ran.
         */
        std::chrono::nanoseconds sample_period{std::chrono::milliseconds(50)};
    };

    GroundAltitudeOutcome Observe(const GroundAltitudeObservation & observation, const Config & config);

    double estimate() const { return estimate_; }
    bool learned() const { return last_sample_.has_value(); }

    /** Whether the outcome of this observation differs from the previous one. */
    bool outcome_changed() const { return outcome_changed_; }

    /** The rest the estimate was last learned at (world frame). */
    const iii_drone::types::point_t & learned_position() const { return learned_position_; }
    /** The rest that was last held (not learned), with its rise above the estimate. */
    const iii_drone::types::point_t & held_position() const { return held_position_; }
    double held_rise_m() const { return held_rise_m_; }

    /**
     * @brief The estimate with its source and age for a log line, e.g.
     * "ground estimate 0.000 m (learned resting disarmed at world (0.12,
     * -0.03, 0.00) m, last sample 312.4 s ago)" or "ground
     * estimate 0.000 m (default: the local origin's height; no ground rest
     * since Core started)", plus the held rest when the last one was held.
     */
    std::string Describe(std::chrono::steady_clock::time_point now) const;

private:
    double estimate_ = 0.0;
    std::deque<double> window_;
    std::optional<std::chrono::steady_clock::time_point> last_sample_;
    iii_drone::types::point_t learned_position_ = iii_drone::types::point_t::Zero();
    // An arming since the last learned rest: the next rest follows a flight.
    bool flown_since_learned_ = false;
    // The time of the last disarmed sample taken (sample or receipt clock).
    std::optional<int64_t> last_disarmed_sample_ns_;
    std::optional<GroundAltitudeOutcome> last_outcome_;
    bool outcome_changed_ = false;
    iii_drone::types::point_t held_position_ = iii_drone::types::point_t::Zero();
    double held_rise_m_ = 0.0;
    std::optional<GroundAltitudeOutcome> held_reason_;
    std::optional<std::chrono::steady_clock::time_point> held_since_;
};

}  // namespace iii_drone::control
