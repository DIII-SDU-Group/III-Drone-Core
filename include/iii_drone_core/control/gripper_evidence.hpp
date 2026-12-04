#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>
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
     * OPEN until a conducting cable enters and the gripper latches, then
     * CLOSED. "Latched" is therefore a fresh CLOSED frame.
     */
    class GripperEvidence {
    public:
        using Clock = std::chrono::steady_clock;

        /** Two and a half board periods (1 Hz). */
        static constexpr std::chrono::milliseconds kStatusMaxAge{2500};

        /** The node republishes its commanded state at least every 1 s. */
        static constexpr std::chrono::milliseconds kCommandedMaxAge{2500};

        static constexpr std::uint64_t kMinCommandedSamples = 2;

        /** GripperCommandState.command values. */
        static constexpr std::uint8_t kCommandUnknown = 0;
        static constexpr std::uint8_t kCommandOpen = 1;
        static constexpr std::uint8_t kCommandClose = 2;

        void OnStatus(bool closed, Clock::time_point received_at) {
            status_closed_ = closed;
            status_received_at_ = received_at;
        }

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

        /** A fresh board frame reports CLOSED. */
        bool Latched(Clock::time_point now) const {
            return StatusFresh(now) && LastStatusClosed();
        }

        /** A fresh board frame reports OPEN. */
        bool FreshOpen(Clock::time_point now) const {
            return StatusFresh(now) && !LastStatusClosed();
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
        std::uint8_t commanded_ = kCommandUnknown;
        std::optional<Clock::time_point> commanded_received_at_;
        std::uint64_t commanded_samples_ = 0;
    };

} // namespace control
} // namespace iii_drone
