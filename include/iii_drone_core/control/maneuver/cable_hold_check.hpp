#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    /**
     * @brief Verifies that the conductor carries the aircraft before a cable
     * landing is declared (and PX4 Land may follow): a staged thrust
     * reduction below hover while the vertical position and velocity are
     * watched.
     *
     * 2026-12-08 (15:23 and 15:27 records): the gripper touched the conductor
     * without retaining it, the board reported CLOSED for one to three frames
     * and the stack commanded PX4 Land "on the cable"; the aircraft descended
     * to the ground. A latch the board reports is therefore not enough: the
     * aircraft must be seen hanging on the conductor.
     *
     * The thrust targets are absolute, from the hover thrust Core measured in
     * free flight before the landing (PX4's own hover thrust estimate drifts
     * while the aircraft pushes against the conductor):
     * - stage 0 (settle): hover thrust for stage_duration; the conductor
     *   relaxes from the push. The reference height is taken at its end.
     * - stages 1..N: hover thrust x (1 - i (1 - min_thrust_fraction) / N),
     *   stage_duration each, the last one final_hold.
     *
     * The check fails (the aircraft is not carried) when, in stages 1..N, the
     * aircraft sinks more than max_sink below the reference height, or sinks
     * faster than max_sink_velocity for kVelocityPersistence; when PX4 does
     * not bring its commanded thrust down to a stage's target (within
     * kThrustTolerance) by the end of that stage; or when the samples it needs
     * are missing. A free aircraft at 0.95 x hover thrust sinks at 0.5 m/s^2:
     * 0.15 m/s after 0.3 s, 2.3 cm. On failure the caller holds position
     * (hover) and never lands.
     */
    class CableHoldCheck {
    public:
        using Clock = std::chrono::steady_clock;

        static constexpr double kGravity = 9.80665;
        /** Normalized thrust PX4 may command above a stage's target at its end. */
        static constexpr double kThrustTolerance = 0.03;
        /** A sink velocity must last this long (filters estimator noise). */
        static constexpr std::chrono::milliseconds kVelocityPersistence{100};
        /** In the settle stage only a gross sink fails the check. */
        static constexpr double kSettleSinkFactor = 3.0;
        /** Plausible measured hover thrust (normalized). */
        static constexpr double kMinHoverThrust = 0.05;
        static constexpr double kMaxHoverThrust = 0.95;
        /** Acceleration setpoints the check commands stay within +-0.5 g. */
        static constexpr double kMaxAbsAcceleration = 0.5 * kGravity;

        struct Config {
            int stages = 4;
            double min_thrust_fraction = 0.8;
            double stage_duration_s = 0.5;
            double final_hold_s = 1.0;
            double max_sink_m = 0.05;
            double max_sink_velocity_m_s = 0.15;
        };

        enum class Phase { kIdle, kRunning, kPassed, kFailed };

        /**
         * @brief Starts the check. Fails at once without a plausible measured
         * hover thrust or with an invalid configuration.
         */
        void Start(Clock::time_point now, const Config & config, double measured_hover_thrust, double z) {
            config_ = config;
            hover_thrust_ = measured_hover_thrust;
            started_at_ = now;
            stage_ = 0;
            stage_started_at_ = now;
            start_z_ = std::isfinite(z) ? std::optional<double>(z) : std::nullopt;
            reference_z_.reset();
            sinking_since_.reset();
            last_thrust_up_.reset();
            max_sink_seen_ = 0.0;
            failure_.clear();
            phase_ = Phase::kRunning;
            if (!(config_.stages >= 1) || !(config_.min_thrust_fraction > 0.0) ||
                !(config_.min_thrust_fraction < 1.0) || !(config_.stage_duration_s > 0.0) ||
                !(config_.final_hold_s > 0.0) || !(config_.max_sink_m > 0.0) ||
                !(config_.max_sink_velocity_m_s > 0.0)) {
                fail("invalid cable hold check configuration");
                return;
            }
            if (!std::isfinite(hover_thrust_) || hover_thrust_ < kMinHoverThrust ||
                hover_thrust_ > kMaxHoverThrust) {
                fail("no hover thrust measured in free flight before the landing: the thrust reduction "
                     "cannot be referred to the aircraft's weight");
                return;
            }
            if (!start_z_) {
                fail("no vertical position at the start of the cable hold check");
            }
        }

        /**
         * @brief Advances the check with the vehicle's height and vertical
         * velocity (z up) and the thrust PX4 commands (normalized, up; NaN
         * when no fresh sample); returns the phase.
         */
        Phase Update(Clock::time_point now, double z, double vz, double px4_thrust_up) {
            if (phase_ != Phase::kRunning) return phase_;
            if (!std::isfinite(z) || !std::isfinite(vz)) {
                fail("no vertical position or velocity during the cable hold check");
                return phase_;
            }
            if (std::isfinite(px4_thrust_up)) last_thrust_up_ = px4_thrust_up;

            const double stage_elapsed = std::chrono::duration<double>(now - stage_started_at_).count();
            char text[256];

            if (stage_ == 0) {
                const double settle_sink = *start_z_ - z;
                max_sink_seen_ = std::max(max_sink_seen_, settle_sink);
                if (settle_sink > kSettleSinkFactor * config_.max_sink_m) {
                    std::snprintf(text, sizeof(text),
                        "the aircraft sank %.3f m at hover thrust %.3f (limit %.3f m): the conductor does not "
                        "carry it", settle_sink, hover_thrust_, kSettleSinkFactor * config_.max_sink_m);
                    fail(text);
                    return phase_;
                }
                if (stage_elapsed >= config_.stage_duration_s) {
                    reference_z_ = z;
                    advance(now);
                }
                return phase_;
            }

            const double sink = *reference_z_ - z;
            max_sink_seen_ = std::max(max_sink_seen_, sink);
            if (sink > config_.max_sink_m) {
                std::snprintf(text, sizeof(text),
                    "the aircraft sank %.3f m (limit %.3f m) at %.2f x hover thrust (stage %d of %d): the "
                    "conductor does not carry it", sink, config_.max_sink_m, StageFraction(), stage_,
                    config_.stages);
                fail(text);
                return phase_;
            }
            if (-vz > config_.max_sink_velocity_m_s) {
                if (!sinking_since_) sinking_since_ = now;
                if (now - *sinking_since_ >= kVelocityPersistence) {
                    std::snprintf(text, sizeof(text),
                        "the aircraft sinks at %.2f m/s (limit %.2f m/s) at %.2f x hover thrust (stage %d of %d): "
                        "the conductor does not carry it", -vz, config_.max_sink_velocity_m_s, StageFraction(),
                        stage_, config_.stages);
                    fail(text);
                    return phase_;
                }
            } else {
                sinking_since_.reset();
            }

            const double duration = stage_ == config_.stages ? config_.final_hold_s : config_.stage_duration_s;
            if (stage_elapsed >= duration) {
                // PX4 must actually have brought its thrust down: otherwise
                // the stage says nothing about the conductor.
                if (!last_thrust_up_) {
                    fail("no PX4 thrust setpoint during the cable hold check");
                    return phase_;
                }
                if (*last_thrust_up_ > TargetThrust() + kThrustTolerance) {
                    std::snprintf(text, sizeof(text),
                        "PX4 commands thrust %.3f, above the stage target %.3f (%.2f x hover thrust %.3f, "
                        "tolerance %.2f): the thrust reduction was not applied",
                        *last_thrust_up_, TargetThrust(), StageFraction(), hover_thrust_, kThrustTolerance);
                    fail(text);
                    return phase_;
                }
                if (stage_ == config_.stages) {
                    phase_ = Phase::kPassed;
                } else {
                    advance(now);
                }
            }
            return phase_;
        }

        /** Fails the check from outside (e.g. the latch was lost). */
        void Fail(const std::string & reason) {
            if (phase_ == Phase::kRunning || phase_ == Phase::kPassed) fail(reason);
        }

        Phase phase() const { return phase_; }
        int stage() const { return stage_; }
        const std::string & failure() const { return failure_; }
        double hover_thrust() const { return hover_thrust_; }
        double max_sink_seen() const { return max_sink_seen_; }
        std::optional<double> reference_z() const { return reference_z_; }

        /** The current stage's fraction of the hover thrust. */
        double StageFraction() const {
            if (stage_ <= 0 || config_.stages <= 0) return 1.0;
            const int stage = std::min(stage_, config_.stages);
            return 1.0 - stage * (1.0 - config_.min_thrust_fraction) / config_.stages;
        }

        /** The normalized thrust the current stage asks for. */
        double TargetThrust() const { return StageFraction() * hover_thrust_; }

        /**
         * @brief The upward acceleration setpoint that makes PX4 command
         * target_thrust, given its current commanded thrust and acceleration
         * setpoint (PX4 realizes a as its hover thrust * (1 + a/g)); NaN when
         * PX4's hover thrust cannot be derived.
         */
        static double AccelerationFor(double target_thrust, double px4_thrust_up, double px4_acceleration_up) {
            if (!std::isfinite(target_thrust) || !std::isfinite(px4_thrust_up) ||
                !std::isfinite(px4_acceleration_up)) {
                return std::nan("");
            }
            const double ratio = 1.0 + px4_acceleration_up / kGravity;
            if (!(ratio > 0.05)) return std::nan("");
            const double px4_hover = px4_thrust_up / ratio;
            if (!(px4_hover > kMinHoverThrust)) return std::nan("");
            const double acceleration = kGravity * (target_thrust / px4_hover - 1.0);
            return std::clamp(acceleration, -kMaxAbsAcceleration, kMaxAbsAcceleration);
        }

        /**
         * @brief Rate-limits the acceleration setpoint the latch phases
         * command (z up), so that the references the mission executor
         * compares stay inside its reference continuity envelope
         * (ManeuverReferenceSafetyGuard: reference_continuity_acceleration_
         * tolerance_m_s2, 0.75 by default, plus its jerk bound times the gap).
         *
         * Without it the step from the latch push (about +3 m/s^2) to the
         * hold check's settle stage (about 0) in one reference violated the
         * envelope: the executor began its bounded reference-loss stop and
         * every SIM cable landing aborted right after "latch confirmed"
         * (2026-12-10, integration of the cable latch confirmation).
         *
         * The rate is the caller's (ReferenceContinuityRamp::
         * MaxAccelerationJerk from the envelope and the executor's setpoint
         * period): the executor reads only every fourth or fifth reference,
         * so a rate sized for a consumer that sees every reference (4 m/s^3)
         * still violated the envelope when the two references it compared
         * were produced a period further apart than its own ticks (W7 6.4,
         * 2026-12-11: 0.992 m/s^2 in 0.200 s against 0.95 m/s^2).
         */
        class AccelerationRamp {
        public:
            /** At most this change between two references, whatever the gap. */
            static constexpr double kMaxStepM_s2 = 0.4;

            /**
             * Starts at the acceleration last commanded (NaN: no ramp), ramping
             * at jerk_m_s3 (m/s^3, positive).
             */
            void Reset(double from, Clock::time_point at, double jerk_m_s3) {
                value_ = from;
                at_ = at;
                jerk_m_s3_ = std::isfinite(jerk_m_s3) && jerk_m_s3 > 0.0 ? jerk_m_s3 : kFallbackJerkM_s3;
            }

            /** The ramp rate (m/s^3). */
            double jerk() const { return jerk_m_s3_; }

            /** The time (s) a ramp from `from` to `to` takes at this rate. */
            double DurationS(double from, double to) const {
                if (!std::isfinite(from) || !std::isfinite(to)) return 0.0;
                return std::abs(to - from) / jerk_m_s3_;
            }

            /** The next setpoint toward target (NaN target: NaN). */
            double Step(double target, Clock::time_point now) {
                if (!std::isfinite(target)) return target;
                if (!std::isfinite(value_) || !at_) {
                    value_ = target;
                    at_ = now;
                    return value_;
                }
                const double dt = std::max(0.0, std::chrono::duration<double>(now - *at_).count());
                const double limit = std::min(jerk_m_s3_ * dt, kMaxStepM_s2);
                value_ += std::clamp(target - value_, -limit, limit);
                at_ = now;
                return value_;
            }

            /** Whether the setpoint has reached target (within tolerance). */
            bool Reached(double target, double tolerance = 0.05) const {
                return std::isfinite(value_) && std::isfinite(target) && std::abs(value_ - target) <= tolerance;
            }

            double value() const { return value_; }

        private:
            /** A rate that keeps the default envelope with any slack below 0.75 s. */
            static constexpr double kFallbackJerkM_s3 = 1.0;

            double value_ = std::nan("");
            std::optional<Clock::time_point> at_;
            double jerk_m_s3_ = kFallbackJerkM_s3;
        };

    private:
        void advance(Clock::time_point now) {
            ++stage_;
            stage_started_at_ = now;
            sinking_since_.reset();
        }

        void fail(const std::string & reason) {
            phase_ = Phase::kFailed;
            failure_ = reason;
        }

        Config config_;
        Phase phase_ = Phase::kIdle;
        double hover_thrust_ = std::nan("");
        Clock::time_point started_at_{};
        int stage_ = 0;
        Clock::time_point stage_started_at_{};
        std::optional<double> start_z_;
        std::optional<double> reference_z_;
        std::optional<Clock::time_point> sinking_since_;
        std::optional<double> last_thrust_up_;
        double max_sink_seen_ = 0.0;
        std::string failure_;
    };

} // namespace maneuver
} // namespace control
} // namespace iii_drone
