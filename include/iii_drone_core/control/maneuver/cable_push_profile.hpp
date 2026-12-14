#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    /**
     * @brief Upward push of a vehicle holding a cable from below, commanded as
     * a vertical acceleration setpoint.
     *
     * PX4 turns an acceleration setpoint into thrust = hover thrust * (1 + a/g),
     * so the push force is set by the target. A velocity setpoint cannot bound
     * it: the cable stops the vehicle, the velocity error never closes and
     * PX4's integrator winds thrust up to its maximum.
     *
     * PX4 keeps thrust at zero until an upward setpoint takes it out of its
     * takeoff state machine (and for its spool-up time after arming). The
     * profile therefore first requests takeoff with a small acceleration and
     * ramps to the target at a bounded jerk only while PX4 applies the push:
     * it reports the vehicle airborne and its position controller commands
     * thrust. Far above the ground PX4 reports airborne as soon as it arms,
     * so the land detector alone does not show that thrust is on.
     */
    class CablePushProfile {
    public:
        using Clock = std::chrono::steady_clock;

        /**
         * @brief What PX4 reports about the push.
         */
        enum class Px4 {
            /** Airborne and commanding at least kMinPushingThrust. */
            kPushing,
            /** Fresh evidence of landed, maybe landed, ground contact or no thrust. */
            kNotPushing,
            /** No fresh land-detector or thrust sample. */
            kUnknown,
        };

        /**
         * @brief Normalized thrust above which PX4 applies the push; before
         * takeoff PX4 commands zero, any push is near hover thrust.
         */
        static constexpr double kMinPushingThrust = 0.1;

        static Px4 Classify(bool evidence_fresh, bool airborne, double thrust_up) {
            if (!evidence_fresh) return Px4::kUnknown;
            return airborne && thrust_up >= kMinPushingThrust ? Px4::kPushing : Px4::kNotPushing;
        }

        /**
         * @brief PX4's acceleration setpoint (up) at or below which its
         * position controller holds the not-taken-off idle setpoint: PX4
         * commands 100 m/s^2 down (zero thrust) until its take-off logic
         * accepts an upward setpoint.
         */
        static constexpr double kNotTakenOffAccelerationUp = -50.0;

        /**
         * @brief What PX4 reported about a push, for its failure line: the
         * land detector (age in s) and the position controller's thrust and
         * acceleration setpoint; names PX4's not-taken-off idle setpoint.
         * A negative age means no sample.
         */
        static std::string DescribePx4(
            double land_age_s, bool landed, bool maybe_landed, bool ground_contact,
            double setpoint_age_s, double thrust_up, double acceleration_up
        ) {
            char land[128];
            if (land_age_s < 0.0) {
                std::snprintf(land, sizeof(land), "PX4 land detector: no sample");
            } else {
                std::snprintf(land, sizeof(land),
                    "PX4 land detector: landed %d, maybe landed %d, ground contact %d (%.1f s old)",
                    landed ? 1 : 0, maybe_landed ? 1 : 0, ground_contact ? 1 : 0, land_age_s);
            }
            char setpoint[320];
            if (setpoint_age_s < 0.0) {
                std::snprintf(setpoint, sizeof(setpoint), "PX4 thrust setpoint: no fresh sample");
            } else {
                std::snprintf(setpoint, sizeof(setpoint),
                    "PX4 thrust %.3f, acceleration setpoint %.1f m/s^2 up (%.1f s old)%s",
                    thrust_up, acceleration_up, setpoint_age_s,
                    acceleration_up <= kNotTakenOffAccelerationUp
                        ? ": PX4's not-taken-off idle (zero thrust); its take-off logic did not accept the "
                          "upward setpoint (an external mode without PX4's offboard control flag never does; "
                          "see the mission executor's ControlModeConfigGuard)"
                        : "");
            }
            return std::string(land) + "; " + setpoint;
        }

        struct Limits {
            /**
             * @brief Acceleration commanded until PX4 applies the push; it
             * only has to be upward to request takeoff.
             */
            double takeoff_request_acceleration_m_s2 = 0.2;

            /**
             * @brief Ramp rate between accelerations while PX4 pushes.
             */
            double jerk_m_s3 = 1.0;

            /**
             * @brief Time from start within which PX4 must apply the push.
             */
            std::chrono::duration<double> start_timeout{8.0};
        };

        CablePushProfile(
            double target_acceleration_m_s2,
            Limits limits,
            Clock::time_point started_at
        ) : target_(target_acceleration_m_s2),
            limits_(limits),
            started_at_(started_at),
            acceleration_(limits.takeoff_request_acceleration_m_s2) {
            if (!(target_ > 0.0) || !std::isfinite(target_)) {
                throw std::invalid_argument("cable push target acceleration must be positive and finite");
            }
            if (!(limits_.takeoff_request_acceleration_m_s2 > 0.0) ||
                limits_.takeoff_request_acceleration_m_s2 > target_ ||
                !(limits_.jerk_m_s3 > 0.0) ||
                !(limits_.start_timeout.count() > 0.0)) {
                throw std::invalid_argument(
                    "cable push limits need 0 < takeoff request <= target, a positive jerk and timeout");
            }
        }

        /**
         * @brief Advances the push to now and returns the upward acceleration
         * to command. The ramp advances only while PX4 applies the push;
         * unknown holds it. Once PX4 has applied the push, explicit evidence
         * that it no longer does fails it.
         */
        double Update(Clock::time_point now, Px4 px4) {
            if (px4 == Px4::kPushing) {
                pushing_seen_ = true;
            } else if (px4 == Px4::kNotPushing && pushing_seen_) {
                pushing_lost_ = true;
            }
            if (px4 == Px4::kPushing && px4_ == Px4::kPushing && last_update_) {
                const double dt = std::max(
                    0.0, std::chrono::duration<double>(now - *last_update_).count());
                const double step = limits_.jerk_m_s3 * dt;
                const double remaining = target_ - acceleration_;
                acceleration_ = std::abs(remaining) <= step
                    ? target_ : acceleration_ + std::copysign(step, remaining);
            }
            last_update_ = now;
            px4_ = px4;
            return acceleration_;
        }

        /**
         * @brief Changes the acceleration the push ramps to (at least the
         * takeoff request acceleration).
         */
        void SetTarget(double target_acceleration_m_s2) {
            if (!std::isfinite(target_acceleration_m_s2)) {
                throw std::invalid_argument("cable push target acceleration must be finite");
            }
            target_ = std::max(target_acceleration_m_s2, limits_.takeoff_request_acceleration_m_s2);
        }

        /**
         * @brief The push acceleration that makes PX4 command push_ratio times
         * the thrust the vehicle actually needs to hover.
         *
         * PX4 realizes an acceleration setpoint as px4_hover_thrust *
         * (1 + a/g), with the hover thrust it assumes; measured_hover_thrust is
         * the thrust the vehicle actually hovers at. The result is capped so
         * the commanded thrust stays at or below max_thrust and is at least
         * min_acceleration.
         */
        static double CalibratedAcceleration(
            double push_ratio,
            double measured_hover_thrust,
            double px4_hover_thrust,
            double max_thrust,
            double min_acceleration
        ) {
            constexpr double g = 9.80665;
            const double wanted = g * (push_ratio * measured_hover_thrust / px4_hover_thrust - 1.0);
            const double cap = g * (max_thrust / px4_hover_thrust - 1.0);
            return std::max(min_acceleration, std::min(wanted, cap));
        }

        double acceleration() const { return acceleration_; }

        double target() const { return target_; }

        /**
         * @brief PX4 applies the push and it has reached its target.
         */
        bool established() const {
            return px4_ == Px4::kPushing && !pushing_lost_ && acceleration_ == target_;
        }

        /**
         * @brief PX4 never applied the push within the timeout, or stopped
         * applying it (landed, maybe landed, ground contact or no thrust).
         */
        bool failed(Clock::time_point now) const {
            return pushing_lost_ ||
                (!pushing_seen_ && now - started_at_ > limits_.start_timeout);
        }

        bool pushingLost() const { return pushing_lost_; }

    private:
        double target_;
        Limits limits_;
        Clock::time_point started_at_;
        double acceleration_;
        std::optional<Clock::time_point> last_update_;
        Px4 px4_ = Px4::kUnknown;
        bool pushing_seen_ = false;
        bool pushing_lost_ = false;
    };

    /**
     * @brief Decides when a cable push must stop pushing.
     *
     * Pressed against the conductor the vehicle does not move, so the
     * acceleration setpoint only sets the push force. Once the gripper has
     * opened, or if the vehicle slips off the conductor, nothing stops it:
     * the push's acceleration above hover would accelerate it upward without
     * bound. The guard trips when the vehicle rises faster than
     * max_rise_velocity for kRiseVelocityHold (filters estimator noise) or
     * more than max_rise above where the push started; from then on the push
     * stops (HoverOnCable holds altitude, the cable landing ramps down to
     * hover). With a 1.8 m/s^2 push above hover the vehicle trips the guard
     * about 0.25 s after it is free, at about 0.45 m/s and 0.06 m of rise.
     *
     * The cable landing's latch push starts at a contact declared from the
     * conductor estimate (the gripper at capture height), while the vehicle
     * still ascends at the line PID's rate; in SIM the gripper was then 5-13
     * cm below the conductor and reached it rising at about 0.4 m/s, so the
     * speed criterion aborted genuine landings (2026-12-10). That push gives
     * the speed criterion a contact allowance: it applies only once the
     * vehicle has risen more than the allowance above where the push started
     * (max_rise still applies throughout). The cable landing reads its limits
     * from cable_push_rise_guard_* at the start of each landing; in the
     * landing the guard only ends the push, it never fails the landing.
     */
    class CablePushRiseGuard {
    public:
        using Clock = std::chrono::steady_clock;

        static constexpr double kMaxRiseVelocity = 0.3;
        static constexpr std::chrono::milliseconds kRiseVelocityHold{100};
        static constexpr double kMaxRise = 0.3;

        struct Limits {
            /** The speed criterion applies only above this rise (m), at most max_rise_m. */
            double contact_allowance_m = 0.0;
            /** Rise speed (m/s, for kRiseVelocityHold) that trips the guard. */
            double max_rise_velocity_m_s = kMaxRiseVelocity;
            /** Rise above the push start (m) that trips the guard. */
            double max_rise_m = kMaxRise;
        };

        CablePushRiseGuard() = default;
        explicit CablePushRiseGuard(const Limits & limits) : limits_(Sanitized(limits)) {}

        /**
         * @brief Advances the guard with the vehicle's vertical position and
         * velocity (z up); returns whether the push must stop. Non-finite
         * samples leave it unchanged.
         */
        bool Update(Clock::time_point now, double z, double vz) {
            if (tripped_) return true;
            if (!std::isfinite(z) || !std::isfinite(vz)) return false;
            if (!start_z_) start_z_ = z;
            if (vz > limits_.max_rise_velocity_m_s && z - *start_z_ > limits_.contact_allowance_m) {
                if (!rising_since_) rising_since_ = now;
            } else {
                rising_since_.reset();
            }
            const bool rising = rising_since_ && now - *rising_since_ >= kRiseVelocityHold;
            if (rising || z - *start_z_ > limits_.max_rise_m) {
                tripped_ = true;
                trip_vz_ = vz;
                trip_rise_ = z - *start_z_;
            }
            return tripped_;
        }

        bool tripped() const { return tripped_; }
        double trip_vz() const { return trip_vz_; }
        double trip_rise() const { return trip_rise_; }
        const Limits & limits() const { return limits_; }

    private:
        static Limits Sanitized(const Limits & limits) {
            Limits sanitized;
            sanitized.max_rise_velocity_m_s = std::isfinite(limits.max_rise_velocity_m_s) &&
                limits.max_rise_velocity_m_s > 0.0 ? limits.max_rise_velocity_m_s : kMaxRiseVelocity;
            sanitized.max_rise_m = std::isfinite(limits.max_rise_m) && limits.max_rise_m > 0.0
                ? limits.max_rise_m : kMaxRise;
            sanitized.contact_allowance_m = std::isfinite(limits.contact_allowance_m) &&
                limits.contact_allowance_m > 0.0
                ? std::min(limits.contact_allowance_m, sanitized.max_rise_m) : 0.0;
            return sanitized;
        }

        Limits limits_{};
        std::optional<double> start_z_;
        std::optional<Clock::time_point> rising_since_;
        bool tripped_ = false;
        double trip_vz_ = 0.0;
        double trip_rise_ = 0.0;
    };

} // namespace maneuver
} // namespace control
} // namespace iii_drone
