#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <utility>
#include <optional>
#include <string>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace control {

    /**
     * @brief What counts as a latch (cable landing rework, 2026-12-11): the
     * board's CLOSED flag only. Firmware v2 derives CLOSED from the sensed
     * current against field-tuned HIGH/LOW thresholds; the board never gives
     * a false OPEN, but it can give a false CLOSED (a flicker while the
     * gripper only touches the conductor, 2026-12-08). The cable landing
     * therefore keeps pushing after the first CLOSED and verifies the hold
     * (CableHoldCheck); the charger's power is no latch evidence.
     *
     * - use_window false: the first fresh CLOSED frame confirms the latch.
     * - use_window true: at least min_frames consecutive CLOSED frames, no
     *   OPEN frame between them and no gap longer than the status age limit,
     *   whose first and last frames lie at least min_span apart (receive
     *   times), the last one fresh. The floors (two frames over 1.5 s) hold
     *   whatever the parameters say.
     *
     * Either way, any OPEN frame or a stale status after the confirmation is
     * a latch loss. Mission's gripper_safety::LatchCriteria is the same rule.
     */
    struct LatchCriteria {
        static constexpr int kFloorFrames = 2;
        static constexpr double kFloorSpanS = 1.5;

        bool use_window = false;
        int min_frames = 4;
        double min_span_s = 2.5;

        /** The criteria raised to the floors (the window's only). */
        LatchCriteria Sanitized() const {
            LatchCriteria criteria;
            criteria.use_window = use_window;
            criteria.min_frames = min_frames < kFloorFrames ? kFloorFrames : min_frames;
            criteria.min_span_s = !(min_span_s >= kFloorSpanS) ? kFloorSpanS : min_span_s;
            return criteria;
        }

        /** Frames a run needs (1 without the window). */
        int RequiredFrames() const { return use_window ? min_frames : 1; }
        /** First-to-last span a run needs (0 without the window). */
        double RequiredSpanS() const { return use_window ? min_span_s : 0.0; }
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
     * OPEN until a conducting cable enters the gripper. "Latched" is the
     * board's CLOSED as LatchCriteria confirms it (the first fresh CLOSED
     * frame, or a window of them); any OPEN frame or a stale status ends it.
     * The criteria come from a source read when a CLOSED run begins
     * (SetLatchCriteriaSource: runtime-editable parameters), so a run is
     * judged by the values current at its start. A release is confirmed only
     * by kReleaseMinFrames consecutive OPEN frames over kReleaseMinSpan.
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
        static constexpr int kReleaseMinFrames = 1;  // field 2026-12-14: the first OPEN frame
        static constexpr std::chrono::milliseconds kReleaseMinSpan{0};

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
                    // A new run is judged by the criteria current now.
                    if (criteria_source_) criteria_ = criteria_source_().Sanitized();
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
            // A run is confirmed once, at a frame; an OPEN frame or a new run
            // starts over.
            if (!closed || closed_run_frames_ == 1) run_confirmed_ = false;
            if (closed && !run_confirmed_ && RunMeetsCriteria()) run_confirmed_ = true;
        }

        /** What counts as a latch (raised to the floors), until a source replaces it. */
        void SetLatchCriteria(const LatchCriteria & criteria) { criteria_ = criteria.Sanitized(); }

        /**
         * @brief Where the criteria come from: called (and its result kept)
         * whenever a CLOSED run begins. Without a source SetLatchCriteria's
         * criteria hold.
         */
        void SetLatchCriteriaSource(std::function<LatchCriteria()> source) {
            criteria_source_ = std::move(source);
        }

        const LatchCriteria & latch_criteria() const { return criteria_; }

        void OnCommanded(std::uint8_t command, Clock::time_point received_at) {
            commanded_ = command;
            commanded_received_at_ = received_at;
            ++commanded_samples_;
        }

        bool HasStatus() const { return status_received_at_.has_value(); }

        /** When the last board frame was received (none: no frame yet). */
        std::optional<Clock::time_point> LastStatusAt() const { return status_received_at_; }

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
            return status_received_at_ && LastStatusClosed() &&
                closed_run_frames_ >= criteria_.RequiredFrames() &&
                ClosedRunSpanS() >= criteria_.RequiredSpanS();
        }

        /** A fresh CLOSED run that is not (yet) confirmed as a latch (only with the window). */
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
                char rule[96];
                if (criteria_.use_window) {
                    std::snprintf(rule, sizeof(rule), "a latch needs %d over %.1f s",
                        criteria_.min_frames, criteria_.min_span_s);
                } else {
                    std::snprintf(rule, sizeof(rule), "the first CLOSED frame is a latch");
                }
                std::snprintf(
                    text, sizeof(text),
                    "board reports CLOSED in %d consecutive frame(s) over %.1f s (%s), last frame %.1f s old",
                    closed_run_frames_, ClosedRunSpanS(), rule, StatusAgeS(now));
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
        std::function<LatchCriteria()> criteria_source_;
        bool run_confirmed_ = false;
        std::uint8_t commanded_ = kCommandUnknown;
        std::optional<Clock::time_point> commanded_received_at_;
        std::uint64_t commanded_samples_ = 0;
    };

} // namespace control
} // namespace iii_drone
