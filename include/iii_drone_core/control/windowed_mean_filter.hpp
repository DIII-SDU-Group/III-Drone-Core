#pragma once

#include <cmath>
#include <deque>
#include <utility>

namespace iii_drone::control {

/**
 * Sliding-window mean of a sampled signal (a moving-average low-pass).
 *
 * Settle checks use it for the measured yaw rate: the EKF yaw rate of a
 * hovering aircraft is noisy (field 2026-12-08: above 0.08 rad/s in 17-25 %
 * of the samples while the heading stayed within 0.04 rad), so an
 * instantaneous threshold restarted every dwell and held completions for
 * 10-15 s. The mean over the window still rejects a sustained rotation.
 *
 * Times are seconds on any monotonic axis; a sample older than the newest
 * one restarts the window.
 */
class WindowedMeanFilter {
public:
    explicit WindowedMeanFilter(double window_s = 0.5) : window_s_(window_s) {}

    void reset() { samples_.clear(); }

    /** Adds one sample; returns false (and restarts) on a non-finite value or a time going backwards. */
    bool add(double time_s, double value) {
        if (!std::isfinite(time_s) || !std::isfinite(value) ||
            (!samples_.empty() && time_s < samples_.back().first)) {
            reset();
            return false;
        }
        if (!samples_.empty() && time_s == samples_.back().first) {
            samples_.back().second = value;
        } else {
            samples_.emplace_back(time_s, value);
        }
        while (samples_.size() > 1 && time_s - samples_.front().first > window_s_) {
            samples_.pop_front();
        }
        return true;
    }

    bool empty() const { return samples_.empty(); }

    /** True once the samples span at least half the window. */
    bool covered() const {
        return !samples_.empty() &&
            samples_.back().first - samples_.front().first + 1.0e-9 >= 0.5 * window_s_;
    }

    double mean() const {
        if (samples_.empty()) return 0.0;
        double sum = 0.0;
        for (const auto & sample : samples_) sum += sample.second;
        return sum / static_cast<double>(samples_.size());
    }

    double window_s() const { return window_s_; }

private:
    double window_s_;
    std::deque<std::pair<double, double>> samples_;
};

}  // namespace iii_drone::control
