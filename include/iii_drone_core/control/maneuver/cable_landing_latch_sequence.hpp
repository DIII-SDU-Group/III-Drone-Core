#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>

/*****************************************************************************/
// The decisions of the cable landing's end (cable landing rework, agreed
// 2026-12-11): when the approach becomes the latch push, when the push ends
// in the cable hold check, and when a failure re-enters the hold check.
// ROS-free, so every branch is unit tested; CableLandingManeuverServer
// drives them with the board's evidence and the vehicle state.
/*****************************************************************************/

namespace iii_drone {
namespace control {
namespace maneuver {

    namespace detail {

        /**
         * @brief The climb rate the line PID commands: the configured rate
         * while the cross error is centred, otherwise the stall floor (the
         * climb always makes progress, and a stall can always be judged).
         * Never below the floor.
         */
        inline double LinePidAscentVelocity(bool centred, double configured, double floor) {
            const double minimum = std::isfinite(floor) && floor > 0.0 ? floor : 0.0;
            if (!centred || !std::isfinite(configured)) return minimum;
            return std::max(configured, minimum);
        }

    }  // namespace detail

    /**
     * @brief Contact by a stalled climb: the measured climb rate stays below
     * velocity_fraction x the commanded one, at a commanded climb of at
     * least min_commanded_ascent, near the conductor, for hold_s.
     */
    class CableLandingStall {
    public:
        using Clock = std::chrono::steady_clock;

        struct Config {
            double velocity_fraction = 0.5;
            double min_commanded_ascent = 0.05;
            double hold_s = 0.3;
        };

        /** Returns whether the climb has stalled for hold_s. */
        bool Update(Clock::time_point now, const Config & config, double commanded, double measured,
            bool near_conductor) {
            const bool stalled = near_conductor && std::isfinite(commanded) && std::isfinite(measured) &&
                commanded >= config.min_commanded_ascent && measured < config.velocity_fraction * commanded;
            if (!stalled) {
                since_.reset();
                return false;
            }
            if (!since_) since_ = now;
            return std::chrono::duration<double>(now - *since_).count() >= config.hold_s;
        }

        void Reset() { since_.reset(); }

    private:
        std::optional<Clock::time_point> since_;
    };

    /**
     * @brief The latch push's decisions, at every reference while it pushes.
     *
     * - A latch (the first fresh CLOSED frame, or the CLOSED window when it
     *   is enabled): keep pushing until min_push_s after the first CLOSED
     *   frame, then go to the hold check; the latest frame must still be
     *   CLOSED. An OPEN (or a silent board) after the latch aborts: re-check.
     *   A rise-guard trip during that minimum push while CLOSED goes
     *   straight to the hold check.
     * - No latch: a rise-guard trip, PX4 no longer applying the push, no
     *   CLOSED frame within push_timeout_s, or (with the window) a CLOSED run
     *   not confirmed within push_timeout_s + confirmation_grace_s: stop
     *   pushing and re-check the gripper before failing
     *   (CableHoldCheckReentries).
     *
     * The rise guard only decides when to stop pushing; it never fails the
     * landing by itself.
     */
    class CableLatchPush {
    public:
        using Clock = std::chrono::steady_clock;

        struct Config {
            double push_timeout_s = 6.0;
            double min_push_s = 2.0;
            /** Extra time for a CLOSED run to be confirmed (window only; 0 without). */
            double confirmation_grace_s = 0.0;
        };

        enum class Decision {
            /** Keep pushing. */
            kPush,
            /** Stop pushing: the latch is held, verify that the conductor carries the aircraft. */
            kHoldCheck,
            /** Stop pushing: re-check the gripper (CLOSED: the hold check; otherwise the landing fails). */
            kRecheck,
        };

        void Start(Clock::time_point now, const Config & config) {
            config_ = config;
            started_at_ = now;
            first_closed_at_.reset();
            closed_seen_ = false;
            latched_at_.reset();
            reason_.clear();
        }

        /**
         * @brief closed: the latest board frame is fresh and CLOSED;
         * latched: the board's CLOSED is confirmed (LatchCriteria);
         * rise_tripped: the rise guard says stop; px4_lost: PX4 stopped
         * applying the push.
         */
        Decision Update(Clock::time_point now, bool closed, bool latched, bool rise_tripped, bool px4_lost) {
            // The minimum push counts from the first CLOSED frame of the run
            // that became the latch.
            if (closed) {
                closed_seen_ = true;
                if (!first_closed_at_) first_closed_at_ = now;
            } else if (!latched_at_) {
                first_closed_at_.reset();
            }
            if (latched && closed && !latched_at_) latched_at_ = now;

            if (latched_at_) {
                if (!closed) {
                    reason_ = "the board no longer reports CLOSED after the latch (an OPEN frame or a silent board) "
                        "during the minimum push";
                    return Decision::kRecheck;
                }
                if (rise_tripped) {
                    reason_ = "the rise guard ended the minimum push with the gripper CLOSED";
                    return Decision::kHoldCheck;
                }
                if (SinceFirstClosedS(now) >= config_.min_push_s) {
                    reason_ = "the minimum push after the first CLOSED frame is done and the gripper is CLOSED";
                    return Decision::kHoldCheck;
                }
                if (px4_lost) {
                    reason_ = "PX4 stopped applying the latch push (landed, maybe landed, ground contact or no thrust)";
                    return Decision::kRecheck;
                }
                return Decision::kPush;
            }

            if (rise_tripped) {
                reason_ = "the rise guard ended the latch push without a latch: nothing holds the vehicle at the "
                    "conductor";
                return Decision::kRecheck;
            }
            if (px4_lost) {
                reason_ = "PX4 stopped applying the latch push (landed, maybe landed, ground contact or no thrust)";
                return Decision::kRecheck;
            }
            const double elapsed = ElapsedS(now);
            if (!closed && elapsed > config_.push_timeout_s) {
                reason_ = closed_seen_
                    ? "no latch within the push timeout (a CLOSED run ended without being confirmed)"
                    : "no CLOSED frame within the push timeout";
                return Decision::kRecheck;
            }
            if (elapsed > config_.push_timeout_s + std::max(0.0, config_.confirmation_grace_s)) {
                reason_ = "a CLOSED run was not confirmed as a latch within the push timeout and its grace";
                return Decision::kRecheck;
            }
            return Decision::kPush;
        }

        double ElapsedS(Clock::time_point now) const {
            return started_at_ ? std::chrono::duration<double>(now - *started_at_).count() : 0.0;
        }

        double SinceFirstClosedS(Clock::time_point now) const {
            return first_closed_at_ ? std::chrono::duration<double>(now - *first_closed_at_).count() : 0.0;
        }

        bool latched() const { return latched_at_.has_value(); }
        bool closed_seen() const { return closed_seen_; }
        /** Why the last decision was not kPush. */
        const std::string & reason() const { return reason_; }
        const Config & config() const { return config_; }

    private:
        Config config_;
        std::optional<Clock::time_point> started_at_;
        std::optional<Clock::time_point> first_closed_at_;
        bool closed_seen_ = false;
        std::optional<Clock::time_point> latched_at_;
        std::string reason_;
    };

    /**
     * @brief The pre-failure CLOSED re-check: before the landing fails from
     * the latch push or the hold check, a gripper that still reports CLOSED
     * restarts the hold check, at most max_reentries times per landing.
     */
    class CableHoldCheckReentries {
    public:
        void Reset(int max_reentries) {
            max_ = std::max(0, max_reentries);
            used_ = 0;
        }

        /** Whether to restart the hold check (and count it) instead of failing. */
        bool TryReenter(bool closed) {
            if (!closed || used_ >= max_) return false;
            ++used_;
            return true;
        }

        int used() const { return used_; }
        int max() const { return max_; }
        bool exhausted() const { return used_ >= max_; }

    private:
        int max_ = 0;
        int used_ = 0;
    };

} // namespace maneuver
} // namespace control
} // namespace iii_drone
