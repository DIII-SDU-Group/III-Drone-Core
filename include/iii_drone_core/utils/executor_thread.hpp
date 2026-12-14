#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <functional>
#include <memory>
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
     * @brief Stops an executor whose spin() runs on another thread, and
     * always ends that spin().
     *
     * rclcpp's Executor::cancel() (28.1.x) only clears the executor's
     * `spinning` flag and triggers its interrupt guard condition. Both can be
     * lost:
     *  - a cancel() before the spinning thread has entered spin() is undone by
     *    spin()'s own spinning.exchange(true), and spin() then runs until the
     *    context shuts down (N94: a Stop() right after a Start() under load);
     *  - rmw_fastrtps can drop an interrupt trigger that races an rmw_wait
     *    (see multi_threaded_executor.hpp), and a wait set without traffic
     *    then never wakes.
     * Either way the owner's join() waits forever: a lifecycle deactivation
     * or a destructor that never returns.
     *
     * CancelUntilSpinEnds() re-sends cancel() until the spinning thread reports
     * that spin() returned, so neither loss can hold it. A stop that still
     * takes long is a thread that has not reached spin() yet (the flight
     * recorder's setup) or a callback on that executor that does not return:
     * logged as a WARN naming the owner and the executor, from kStopWarnAfter
     * on and then every kStopWarnEvery, so the record says who waits on what.
     */
    class ExecutorSpinSignal {
    public:
        void MarkSpinEnded() {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                ended_ = true;
            }
            cv_.notify_all();
        }

        bool WaitForSpinEnd(std::chrono::milliseconds timeout) {
            std::unique_lock<std::mutex> lock(mutex_);
            return cv_.wait_for(lock, timeout, [this]() { return ended_; });
        }

        bool SpinEnded() const {
            std::lock_guard<std::mutex> lock(mutex_);
            return ended_;
        }

    private:
        mutable std::mutex mutex_;
        std::condition_variable cv_;
        bool ended_ = false;
    };

    inline constexpr std::chrono::milliseconds kExecutorCancelResendPeriod{50};
    inline constexpr std::chrono::milliseconds kStopWarnAfter{1000};
    inline constexpr std::chrono::milliseconds kStopWarnEvery{5000};

    /**
     * @brief Cancels `executor` until `signal` reports its spin() ended.
     * @return the number of cancel() calls it took.
     */
    inline int CancelUntilSpinEnds(
        rclcpp::Executor & executor,
        ExecutorSpinSignal & signal,
        const rclcpp::Logger & logger,
        const std::string & owner,
        const std::string & executor_name
    ) {
        const auto started = std::chrono::steady_clock::now();
        auto next_warning = started + kStopWarnAfter;
        bool warned = false;
        int cancels = 0;
        while (true) {
            executor.cancel();
            ++cancels;
            if (signal.WaitForSpinEnd(kExecutorCancelResendPeriod)) break;
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_warning) {
                warned = true;
                RCLCPP_WARN(
                    logger,
                    "%s: stopping: waited %.1f s for its %s executor thread to leave spin() "
                    "(spin() not yet entered or a callback on it not returned; cancel sent %d times)",
                    owner.c_str(),
                    std::chrono::duration<double>(now - started).count(),
                    executor_name.c_str(),
                    cancels
                );
                next_warning = now + kStopWarnEvery;
            }
        }
        if (warned) {
            RCLCPP_INFO(
                logger,
                "%s: stopping: its %s executor thread left spin() after %.1f s",
                owner.c_str(),
                executor_name.c_str(),
                std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count()
            );
        }
        return cancels;
    }

    /**
     * @brief One executor spun on a thread of its own, started and stopped
     * any number of times, in any order.
     *
     * Start() after Start() and Stop() without Start() are no-ops. Stop()
     * returns only after the thread has been joined, so a Stop() leaves no
     * thread behind and nothing of the owner runs on it afterwards.
     */
    class ExecutorThread {
    public:
        using ErrorHandler = std::function<void(const std::exception &)>;

        ExecutorThread(rclcpp::Logger logger, std::string owner, std::string name)
            : logger_(std::move(logger)), owner_(std::move(owner)), name_(std::move(name)) {}

        ~ExecutorThread() {
            Stop();
        }

        ExecutorThread(const ExecutorThread &) = delete;
        ExecutorThread & operator=(const ExecutorThread &) = delete;

        /**
         * @brief Spins `executor` on a new thread. An exception out of spin()
         * goes to `on_error` (on that thread) when given, else it is logged
         * as an ERROR; either way the thread ends.
         */
        void Start(std::shared_ptr<rclcpp::Executor> executor, ErrorHandler on_error = {}) {
            if (thread_.joinable()) return;
            executor_ = std::move(executor);
            signal_ = std::make_shared<ExecutorSpinSignal>();
            thread_ = std::thread(
                [executor = executor_, signal = signal_, on_error = std::move(on_error),
                 logger = logger_, owner = owner_, name = name_]() {
                    try {
                        executor->spin();
                    } catch (const std::exception & error) {
                        if (on_error) {
                            on_error(error);
                        } else {
                            RCLCPP_ERROR(
                                logger, "%s: its %s executor thread stopped: %s",
                                owner.c_str(), name.c_str(), error.what());
                        }
                    }
                    signal->MarkSpinEnded();
                }
            );
        }

        /**
         * @brief Ends the executor's spin() and joins its thread.
         * @return the number of cancel() calls it took (0: not running).
         */
        int Stop() {
            if (!thread_.joinable()) return 0;
            const int cancels = CancelUntilSpinEnds(*executor_, *signal_, logger_, owner_, name_);
            thread_.join();
            executor_.reset();
            signal_.reset();
            return cancels;
        }

        bool running() const {
            return thread_.joinable();
        }

    private:
        rclcpp::Logger logger_;
        const std::string owner_;
        const std::string name_;
        std::shared_ptr<rclcpp::Executor> executor_;
        std::shared_ptr<ExecutorSpinSignal> signal_;
        std::thread thread_;
    };

} // namespace utils
} // namespace iii_drone
