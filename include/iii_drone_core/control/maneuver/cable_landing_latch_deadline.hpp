#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>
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
     * @brief Bounds a cable landing in time, so an unarmed or failing gripper
     * never keeps the vehicle climbing into the conductor indefinitely, while
     * the push that makes the gripper latch keeps its full time.
     *
     * The landing ascends against the conductor (line PID, 0.2 m/s) until the
     * board reports CLOSED; it succeeds only on a fresh latched CLOSED (1 Hz
     * status). The window counts from contact, as Core sees it: the gripper
     * at capture height (the frozen conductor estimate within
     * cable_landing_gripper_capture_z of the gripper). From there the latch
     * has kLatchTimeoutAfterCapture: SIM reports CLOSED up to 1.9 s after
     * contact (latch plus the 1 Hz frame), the real gripper may need more
     * push time, so four times that. If the estimate is off and capture
     * height is never seen, entering the near-conductor zone (the landing's
     * 0.5 m safety zone, 2.5 s of ascent) starts kLatchTimeoutNearConductor
     * (2.5 s + 8 s + 4.5 s for centering holds). kMaxExecution bounds the
     * whole landing (a 2 m approach at 0.2 m/s takes 10 s).
     */
    class CableLandingLatchDeadline {
    public:
        using Clock = std::chrono::steady_clock;

        static constexpr std::chrono::milliseconds kLatchTimeoutAfterCapture{8000};
        static constexpr std::chrono::milliseconds kLatchTimeoutNearConductor{15000};
        static constexpr std::chrono::milliseconds kMaxExecution{60000};

        void Start(Clock::time_point now) {
            started_at_ = now;
            capture_since_.reset();
            near_since_.reset();
        }

        bool started() const { return started_at_.has_value(); }

        std::optional<Clock::time_point> capture_since() const { return capture_since_; }
        std::optional<Clock::time_point> near_since() const { return near_since_; }

        /**
         * @brief Advances the deadline; returns why the landing must abort,
         * or nullopt. Capture height and the near zone, once reached, stay
         * reached: losing them does not restart a window.
         */
        std::optional<std::string> Update(
            Clock::time_point now,
            bool at_capture_height,
            bool near_conductor,
            bool latched
        ) {
            if (!started_at_ || latched) return std::nullopt;
            if (at_capture_height && !capture_since_) capture_since_ = now;
            if ((near_conductor || at_capture_height) && !near_since_) near_since_ = now;
            char text[220];
            if (capture_since_ && now - *capture_since_ > kLatchTimeoutAfterCapture) {
                std::snprintf(
                    text, sizeof(text),
                    "no latched CLOSED from the gripper within %.1f s of reaching capture height (contact): "
                    "the gripper is not armed or did not latch; aborting the landing",
                    std::chrono::duration<double>(kLatchTimeoutAfterCapture).count());
                return std::string(text);
            }
            if (near_since_ && now - *near_since_ > kLatchTimeoutNearConductor) {
                std::snprintf(
                    text, sizeof(text),
                    "no latched CLOSED from the gripper within %.1f s of reaching the conductor zone; "
                    "aborting the landing",
                    std::chrono::duration<double>(kLatchTimeoutNearConductor).count());
                return std::string(text);
            }
            if (now - *started_at_ > kMaxExecution) {
                std::snprintf(
                    text, sizeof(text),
                    "no latched CLOSED within %.0f s of the landing start; aborting the landing",
                    std::chrono::duration<double>(kMaxExecution).count());
                return std::string(text);
            }
            return std::nullopt;
        }

    private:
        std::optional<Clock::time_point> started_at_;
        std::optional<Clock::time_point> capture_since_;
        std::optional<Clock::time_point> near_since_;
    };

} // namespace maneuver
} // namespace control
} // namespace iii_drone
