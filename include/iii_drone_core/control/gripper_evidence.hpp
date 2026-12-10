#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {

    /**
     * @brief What counts as a latch: at least min_frames consecutive CLOSED
     * board frames, no OPEN frame between them and no gap longer than the
     * status age limit, whose first and last frames lie at least min_span
     * apart (receive times), and the last one fresh.
     *
     * 2026-12-08 (15:23 and 15:27 records): the board reported CLOSED for one
     * and for three frames while the gripper touched the conductor without
     * retaining it, and the stack took a single frame as a latch. The floors
     * (two frames over 1.5 s) are enforced whatever the parameters say.
     *
     * With require_charging the charger must also show the conductor's
     * power: in every genuine latch of 2026-12-08 (13:18:49, 15:28:11) the
     * charger reported CHARGING from the frame after the first CLOSED, its
     * (3-frame averaged) power rising to a plateau of 43-49 W within three
     * frames; in both false latches it stayed DISABLED at 0 W. A latch then
     * needs a fresh CHARGING status with the last two power samples of the
     * CLOSED run at or above min_charging_power_w and within
     * charging_plateau_tolerance of each other (a rising power is not yet a
     * latch), or a fresh FULLY_CHARGED status.
     */
    struct LatchCriteria {
        static constexpr int kFloorFrames = 2;
        static constexpr double kFloorSpanS = 1.5;

        int min_frames = 4;
        double min_span_s = 2.5;
        bool require_charging = false;
        double min_charging_power_w = 5.0;
        double charging_plateau_tolerance = 0.2;

        /** The criteria raised to the floors. */
        LatchCriteria Sanitized() const {
            LatchCriteria criteria;
            criteria.min_frames = min_frames < kFloorFrames ? kFloorFrames : min_frames;
            criteria.min_span_s = !(min_span_s >= kFloorSpanS) ? kFloorSpanS : min_span_s;
            criteria.require_charging = require_charging;
            criteria.min_charging_power_w = std::isfinite(min_charging_power_w) && min_charging_power_w > 0.0
                ? min_charging_power_w : 0.0;
            criteria.charging_plateau_tolerance =
                std::isfinite(charging_plateau_tolerance) && charging_plateau_tolerance >= 0.0
                ? charging_plateau_tolerance : 0.0;
            return criteria;
        }
    };

    /**
     * @brief What the stack knows about the magnetic gripper, from the
     * charger/gripper board's status (gripper_status, 1 Hz, no stamp) and the
     * charger/gripper node's commanded state (gripper_commanded, on every
     * change and at least every 1 s).
     *
     * Freshness is judged by receive time. A board status older than
     * kStatusMaxAge is unknown: never latched (and never "closed"). A
     * commanded CLOSE counts only from a sample no older than
     * kCommandedMaxAge, after at least kMinCommandedSamples samples (a
     * transient_local sample alone may be a stale one handed over on
     * subscription).
     *
     * With the magnetic gripper, CLOSE arms it: the board keeps reporting
     * OPEN until a conducting cable enters the gripper. The board's CLOSED is
     * an undebounced sample of its latch sensor, taken once per frame: it
     * also reads CLOSED when the gripper only touches the conductor
     * (2026-12-08). "Latched" is therefore a confirmed run of CLOSED frames
     * (LatchCriteria); any OPEN frame or a stale status ends it. A release is
     * likewise confirmed only by kReleaseMinFrames consecutive OPEN frames
     * over kReleaseMinSpan.
     */
    class GripperEvidence {
    public:
        using Clock = std::chrono::steady_clock;

        /** Two and a half board periods (1 Hz). */
        static constexpr std::chrono::milliseconds kStatusMaxAge{2500};

        /** The node republishes its commanded state at least every 1 s. */
        static constexpr std::chrono::milliseconds kCommandedMaxAge{2500};

        static constexpr std::uint64_t kMinCommandedSamples = 2;

        /** A release (the board reports OPEN) needs two frames over one board period. */
        static constexpr int kReleaseMinFrames = 2;
        static constexpr std::chrono::milliseconds kReleaseMinSpan{900};

        /** GripperCommandState.command values. */
        static constexpr std::uint8_t kCommandUnknown = 0;
        static constexpr std::uint8_t kCommandOpen = 1;
        static constexpr std::uint8_t kCommandClose = 2;

        void OnStatus(bool closed, Clock::time_point received_at) {
            // A frame after a gap (or out of order) starts a new run: a frame
            // may have been missed in between.
            const bool gap = !status_received_at_ || received_at < *status_received_at_ ||
                received_at - *status_received_at_ > kStatusMaxAge;
            if (closed) {
                if (gap || !status_closed_.value_or(false) || !closed_run_since_) {
                    closed_run_since_ = received_at;
                    closed_run_frames_ = 0;
                }
                ++closed_run_frames_;
                open_run_since_.reset();
                open_run_frames_ = 0;
            } else {
                if (gap || status_closed_.value_or(true) || !open_run_since_) {
                    open_run_since_ = received_at;
                    open_run_frames_ = 0;
                }
                ++open_run_frames_;
                closed_run_since_.reset();
                closed_run_frames_ = 0;
            }
            status_closed_ = closed;
            status_received_at_ = received_at;
            // A run is confirmed once, at a frame; the charger's evidence is
            // needed only for that (its power varies once the aircraft arms).
            if (!closed || closed_run_frames_ == 1) run_confirmed_ = false;
            if (closed && !run_confirmed_ && RunMeetsCriteria()) run_confirmed_ = true;
        }

        /** ChargerStatus.charger_status values. */
        static constexpr std::uint8_t kChargerDisabled = 0;
        static constexpr std::uint8_t kChargerCharging = 1;
        static constexpr std::uint8_t kChargerFullyCharged = 2;

        /** The charger's status, published with every board frame. */
        void OnChargerStatus(std::uint8_t status, Clock::time_point received_at) {
            charger_status_ = status;
            charger_status_received_at_ = received_at;
        }

        /** The charger's (averaged) charging power, published with every board frame. */
        void OnChargingPower(double watts, Clock::time_point received_at) {
            previous_power_ = last_power_;
            last_power_ = PowerSample{watts, received_at};
        }

        /**
         * @brief The charger confirms the conductor's power for the current
         * CLOSED run (LatchCriteria::require_charging); empty when it does,
         * otherwise why not.
         */
        std::string ChargingRefusal(Clock::time_point now) const {
            char text[200];
            if (!charger_status_received_at_ || now < *charger_status_received_at_ ||
                now - *charger_status_received_at_ > kStatusMaxAge) {
                return "no fresh charger status";
            }
            if (charger_status_ == kChargerFullyCharged) return {};
            if (charger_status_ != kChargerCharging) {
                std::snprintf(text, sizeof(text), "the charger reports status %u, not CHARGING",
                    static_cast<unsigned>(charger_status_));
                return text;
            }
            // Only samples of the current CLOSED run count.
            const auto in_run = [this, now](const std::optional<PowerSample> & sample) {
                return sample && closed_run_since_ && sample->received_at >= *closed_run_since_ &&
                    now >= sample->received_at && now - sample->received_at <= kStatusMaxAge &&
                    std::isfinite(sample->watts);
            };
            if (!in_run(last_power_) || !in_run(previous_power_)) {
                return "fewer than two charging power samples since the first CLOSED frame";
            }
            const double minimum = criteria_.min_charging_power_w;
            if (last_power_->watts < minimum || previous_power_->watts < minimum) {
                std::snprintf(text, sizeof(text), "charging power %.1f W then %.1f W, below %.1f W",
                    previous_power_->watts, last_power_->watts, minimum);
                return text;
            }
            const double larger = std::max(last_power_->watts, previous_power_->watts);
            if (std::abs(last_power_->watts - previous_power_->watts) >
                criteria_.charging_plateau_tolerance * larger) {
                std::snprintf(text, sizeof(text),
                    "charging power %.1f W then %.1f W is still changing (plateau within %.0f %%)",
                    previous_power_->watts, last_power_->watts, 100.0 * criteria_.charging_plateau_tolerance);
                return text;
            }
            return {};
        }

        /** What counts as a latch (raised to the floors). */
        void SetLatchCriteria(const LatchCriteria & criteria) { criteria_ = criteria.Sanitized(); }

        const LatchCriteria & latch_criteria() const { return criteria_; }

        void OnCommanded(std::uint8_t command, Clock::time_point received_at) {
            commanded_ = command;
            commanded_received_at_ = received_at;
            ++commanded_samples_;
        }

        bool HasStatus() const { return status_received_at_.has_value(); }

        /** The last status said CLOSED (however old). */
        bool LastStatusClosed() const { return status_closed_.value_or(false); }

        bool StatusFresh(Clock::time_point now) const {
            return status_received_at_ && now >= *status_received_at_ &&
                now - *status_received_at_ <= kStatusMaxAge;
        }

        /** The last frame reports CLOSED and is fresh (one frame: not a latch). */
        bool ClosedFrameFresh(Clock::time_point now) const {
            return StatusFresh(now) && LastStatusClosed();
        }

        /** Consecutive CLOSED frames of the current run (0 when the last frame is OPEN). */
        int ClosedRunFrames() const { return closed_run_frames_; }

        /** Seconds between the first and the last CLOSED frame of the current run. */
        double ClosedRunSpanS() const {
            if (!closed_run_since_ || !status_received_at_ || closed_run_frames_ == 0) return 0.0;
            return std::chrono::duration<double>(*status_received_at_ - *closed_run_since_).count();
        }

        /**
         * @brief Latched: the board's CLOSED is confirmed (LatchCriteria) and
         * its last frame is fresh. Any OPEN frame or a stale status ends it.
         */
        bool Latched(Clock::time_point now) const {
            return ClosedFrameFresh(now) && run_confirmed_;
        }

        /** The current CLOSED run meets the criteria at its last frame. */
        bool RunMeetsCriteria() const {
            return status_received_at_ && LastStatusClosed() && closed_run_frames_ >= criteria_.min_frames &&
                ClosedRunSpanS() >= criteria_.min_span_s &&
                (!criteria_.require_charging || ChargingRefusal(*status_received_at_).empty());
        }

        /** A fresh CLOSED run that is not (yet) confirmed as a latch. */
        bool LatchPending(Clock::time_point now) const {
            return ClosedFrameFresh(now) && !Latched(now);
        }

        /** A fresh board frame reports OPEN (one frame: not a release). */
        bool FreshOpen(Clock::time_point now) const {
            return StatusFresh(now) && !LastStatusClosed();
        }

        /**
         * @brief The board reports OPEN in kReleaseMinFrames consecutive
         * frames over at least kReleaseMinSpan, the last one fresh.
         */
        bool ReleaseConfirmed(Clock::time_point now) const {
            return FreshOpen(now) && open_run_since_ && open_run_frames_ >= kReleaseMinFrames &&
                *status_received_at_ - *open_run_since_ >= kReleaseMinSpan;
        }

        /** The board's status, for logs. */
        std::string DescribeStatus(Clock::time_point now) const {
            if (!status_received_at_) return "no gripper status frame from the board";
            char text[512];
            if (LastStatusClosed()) {
                std::snprintf(
                    text, sizeof(text),
                    "board reports CLOSED in %d consecutive frame(s) over %.1f s (a latch needs %d over %.1f s), "
                    "last frame %.1f s old%s%s",
                    closed_run_frames_, ClosedRunSpanS(), criteria_.min_frames, criteria_.min_span_s,
                    StatusAgeS(now), criteria_.require_charging ? "; charger: " : "",
                    criteria_.require_charging
                        ? (ChargingRefusal(now).empty() ? "confirms" : ChargingRefusal(now).c_str()) : "");
            } else {
                std::snprintf(
                    text, sizeof(text), "board reports OPEN (%d consecutive frame(s)), last frame %.1f s old",
                    open_run_frames_, StatusAgeS(now));
            }
            return text;
        }

        /** Seconds since the last board frame; -1 when none. */
        double StatusAgeS(Clock::time_point now) const {
            if (!status_received_at_) return -1.0;
            return std::chrono::duration<double>(now - *status_received_at_).count();
        }

        bool CommandedFresh(Clock::time_point now) const {
            return commanded_received_at_ && commanded_samples_ >= kMinCommandedSamples &&
                now >= *commanded_received_at_ && now - *commanded_received_at_ <= kCommandedMaxAge;
        }

        /** The charger/gripper node is sending CLOSE (the gripper is armed). */
        bool CommandedClose(Clock::time_point now) const {
            return CommandedFresh(now) && commanded_ == kCommandClose;
        }

        /**
         * @brief A fresh sample shows the node no longer sends CLOSE (OPEN or
         * UNKNOWN). A stale commanded state is not evidence of this.
         */
        bool CommandedNotClose(Clock::time_point now) const {
            return CommandedFresh(now) && commanded_ != kCommandClose;
        }

        /**
         * @brief Why a cable landing may not start: empty when the node
         * commands CLOSE and the board status is fresh.
         */
        std::string CableLandingRefusal(Clock::time_point now) const {
            char text[256];
            if (!commanded_received_at_) {
                return "no gripper commanded state received (/payload/charger_gripper/gripper_commanded): "
                    "the gripper close (arm) command is not verified";
            }
            if (!CommandedFresh(now)) {
                std::snprintf(
                    text, sizeof(text),
                    "gripper commanded state is stale (%.1f s old, %llu samples): the gripper close (arm) "
                    "command is not verified",
                    std::chrono::duration<double>(now - *commanded_received_at_).count(),
                    static_cast<unsigned long long>(commanded_samples_));
                return text;
            }
            if (commanded_ != kCommandClose) {
                std::snprintf(
                    text, sizeof(text),
                    "the charger/gripper node commands %s, not CLOSE: send the gripper close (arm) command first",
                    commanded_ == kCommandOpen ? "OPEN" : "UNKNOWN");
                return text;
            }
            if (!StatusFresh(now)) {
                if (!status_received_at_) {
                    return "no gripper status frame from the board: a latch could not be seen";
                }
                std::snprintf(
                    text, sizeof(text),
                    "the board's last gripper status frame is %.1f s old (limit %.1f s): a latch could not be seen",
                    StatusAgeS(now), std::chrono::duration<double>(kStatusMaxAge).count());
                return text;
            }
            return {};
        }

    private:
        std::optional<bool> status_closed_;
        std::optional<Clock::time_point> status_received_at_;
        std::optional<Clock::time_point> closed_run_since_;
        int closed_run_frames_ = 0;
        std::optional<Clock::time_point> open_run_since_;
        int open_run_frames_ = 0;
        LatchCriteria criteria_;
        bool run_confirmed_ = false;
        struct PowerSample {
            double watts;
            Clock::time_point received_at;
        };
        std::uint8_t charger_status_ = kChargerDisabled;
        std::optional<Clock::time_point> charger_status_received_at_;
        std::optional<PowerSample> last_power_;
        std::optional<PowerSample> previous_power_;
        std::uint8_t commanded_ = kCommandUnknown;
        std::optional<Clock::time_point> commanded_received_at_;
        std::uint64_t commanded_samples_ = 0;
    };

} // namespace control
} // namespace iii_drone
