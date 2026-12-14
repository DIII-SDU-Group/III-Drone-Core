#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>
#include <mutex>
#include <optional>

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace iii_drone {
namespace utils {

    /**
     * @brief Edge-triggered logging of a condition that matters only when it
     * lasts: a missing transform, a sensor stream that stopped.
     *
     * Hot paths (sensor callbacks, timers) report every observation; the
     * class says when to log: once when the condition has lasted ``grace``
     * (``Observe(true, ...)`` returns ``Edge::Began``) and once when it ends
     * after that (``Edge::Ended``, with how long it lasted). A short glitch,
     * such as the transform buffer still filling at activation, logs nothing.
     * Thread-safe.
     */
    class SustainedCondition {
    public:
        using Clock = std::chrono::steady_clock;

        enum class Edge { None, Began, Ended };

        explicit SustainedCondition(Clock::duration grace) : grace_(grace) {}

        /**
         * @brief Report whether the condition holds now.
         *
         * @param holds Whether the condition holds.
         * @param now The current time.
         * @param duration_s Set to how long the condition has held (Began) or
         * held (Ended), in seconds.
         * @return Whether to log a beginning or an end now.
         */
        Edge Observe(bool holds, Clock::time_point now, double & duration_s) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (holds) {
                if (!since_) {
                    since_ = now;
                }
                duration_s = std::chrono::duration<double>(now - *since_).count();
                if (!reported_ && now - *since_ >= grace_) {
                    reported_ = true;
                    return Edge::Began;
                }
                return Edge::None;
            }
            const bool was_reported = reported_;
            duration_s = since_ ? std::chrono::duration<double>(now - *since_).count() : 0.0;
            since_.reset();
            reported_ = false;
            return was_reported ? Edge::Ended : Edge::None;
        }

        /**
         * @brief Forget the condition (a restart): nothing is logged for it.
         */
        void Reset() {
            std::lock_guard<std::mutex> lock(mutex_);
            since_.reset();
            reported_ = false;
        }

    private:
        const Clock::duration grace_;
        std::mutex mutex_;
        std::optional<Clock::time_point> since_;
        bool reported_ = false;
    };

} // namespace utils
} // namespace iii_drone
