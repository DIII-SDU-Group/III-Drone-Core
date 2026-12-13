#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include <rclcpp/rclcpp.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace utils {

    /**
     * @brief Names the step a lifecycle transition is in, and says so in the
     * log when the transition takes long.
     *
     * A transition callback (on_activate, on_deactivate, ...) runs on the
     * node's executor and blocks the lifecycle service until it returns;
     * Supervision only sees a transition that does not complete. With a watch
     * in the callback, a transition still running after `warn_after` logs a
     * WARN naming the node's transition, its current step and how long that
     * step has run, and again every `warn_every`; when such a transition ends
     * an INFO gives its total. Fast transitions log nothing.
     *
     * Usage: TransitionWatch watch(get_logger(), "on_deactivate");
     *        watch.Step("stopping the maneuver scheduler"); ...
     * The watch ends (and joins its thread) when it goes out of scope or at
     * Finish().
     */
    class TransitionWatch {
    public:
        static constexpr std::chrono::milliseconds kDefaultWarnAfter{2000};
        static constexpr std::chrono::milliseconds kDefaultWarnEvery{5000};

        TransitionWatch(
            rclcpp::Logger logger,
            std::string transition,
            std::chrono::milliseconds warn_after = kDefaultWarnAfter,
            std::chrono::milliseconds warn_every = kDefaultWarnEvery
        ) : logger_(std::move(logger)),
            transition_(std::move(transition)),
            warn_after_(warn_after),
            warn_every_(warn_every),
            started_(std::chrono::steady_clock::now()),
            step_started_(started_),
            step_("starting") {
            thread_ = std::thread([this]() { watch(); });
        }

        ~TransitionWatch() {
            Finish();
        }

        TransitionWatch(const TransitionWatch &) = delete;
        TransitionWatch & operator=(const TransitionWatch &) = delete;

        void Step(std::string step) {
            std::lock_guard<std::mutex> lock(mutex_);
            step_ = std::move(step);
            step_started_ = std::chrono::steady_clock::now();
        }

        void Finish() {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (done_) return;
                done_ = true;
            }
            cv_.notify_all();
            if (thread_.joinable()) thread_.join();
            if (warnings_ > 0) {
                RCLCPP_INFO(
                    logger_,
                    "%s finished after %.1f s (last step: %s)",
                    transition_.c_str(),
                    seconds(std::chrono::steady_clock::now() - started_),
                    step_.c_str()
                );
            }
        }

        int warnings() const {
            std::lock_guard<std::mutex> lock(mutex_);
            return warnings_;
        }

    private:
        static double seconds(std::chrono::steady_clock::duration duration) {
            return std::chrono::duration<double>(duration).count();
        }

        void watch() {
            std::unique_lock<std::mutex> lock(mutex_);
            auto next = started_ + warn_after_;
            while (!cv_.wait_until(lock, next, [this]() { return done_; })) {
                const auto now = std::chrono::steady_clock::now();
                ++warnings_;
                RCLCPP_WARN(
                    logger_,
                    "%s has taken %.1f s: waiting on step '%s' for %.1f s",
                    transition_.c_str(),
                    seconds(now - started_),
                    step_.c_str(),
                    seconds(now - step_started_)
                );
                next = now + warn_every_;
            }
        }

        rclcpp::Logger logger_;
        const std::string transition_;
        const std::chrono::milliseconds warn_after_;
        const std::chrono::milliseconds warn_every_;
        const std::chrono::steady_clock::time_point started_;

        mutable std::mutex mutex_;
        std::condition_variable cv_;
        std::chrono::steady_clock::time_point step_started_;
        std::string step_;
        bool done_ = false;
        int warnings_ = 0;
        std::thread thread_;
    };

} // namespace utils
} // namespace iii_drone
