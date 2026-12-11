#pragma once

#include <chrono>
#include <cstddef>
#include <deque>
#include <string>

namespace iii_drone {
namespace perception {

/**
 * @brief Whether the camera currently gives a usable cable direction.
 *
 * Counts the camera line directions of a sliding window that were accepted
 * (within the corridor tolerance) against all camera outputs. The direction
 * is unavailable when fewer than min_accepted were accepted in the window, or
 * fewer than min_accepted_fraction of the outputs: the camera does not see the
 * cable reliably (low light, no cable in view). Consumers then hold the yaw
 * and never take a cable yaw from the camera.
 *
 * Calibrated on 2026-12-08: at the sensing hover the flights until 15:29 UTC
 * (sun down to -5.5 deg) accepted 93-100 % of 2.4-6 outputs/s; the 15:30 flight
 * (sun -5.9 deg) 34 %, which this marks unavailable.
 */
class CameraDirectionEvidence {
public:
    using Clock = std::chrono::steady_clock;

    struct Assessment {
        bool available = false;
        std::size_t accepted = 0;
        std::size_t total = 0;
        std::string reason;
    };

    explicit CameraDirectionEvidence(
        double window_s = 3.0,
        std::size_t min_accepted = 3,
        double min_accepted_fraction = 0.5
    ) : window_(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(window_s))),
        window_s_(window_s),
        min_accepted_(min_accepted),
        min_accepted_fraction_(min_accepted_fraction) {}

    void Add(bool accepted, Clock::time_point at) {
        samples_.push_back({at, accepted});
        prune(at);
    }

    void Reset() { samples_.clear(); }

    Assessment Assess(Clock::time_point now) {
        prune(now);
        Assessment assessment;
        assessment.total = samples_.size();
        for (const auto & sample : samples_) {
            if (sample.accepted) {
                assessment.accepted++;
            }
        }
        const double fraction = assessment.total == 0 ? 0.0
            : static_cast<double>(assessment.accepted) / static_cast<double>(assessment.total);
        assessment.available = assessment.accepted >= min_accepted_ && fraction >= min_accepted_fraction_;
        if (assessment.available) {
            return assessment;
        }
        if (assessment.total == 0) {
            assessment.reason = "no camera line detected in the last " + seconds() +
                " s (low light, or no cable in view)";
        } else if (fraction >= min_accepted_fraction_) {
            // Enough of them agree, there are just too few (W7 2026-12-11:
            // "only 1 of 1 ... agree" blamed the agreement and the light).
            assessment.reason = "only " + std::to_string(assessment.total) +
                " camera line detection(s) in the last " + seconds() + " s (" +
                std::to_string(assessment.accepted) + " along the corridor axis, " +
                std::to_string(min_accepted_) + " needed): the cable is barely in view";
        } else {
            // SIM 2026-12-11: at the sensing position a pylon cross-arm (90 deg
            // off the axis) outnumbered the conductors.
            assessment.reason = "only " + std::to_string(assessment.accepted) + " of " +
                std::to_string(assessment.total) + " camera line directions in the last " + seconds() +
                " s agree with the corridor axis: the camera does not see the cable reliably "
                "(low light, or another structure such as a pylon cross-arm in view)";
        }
        return assessment;
    }

private:
    struct Sample {
        Clock::time_point at;
        bool accepted;
    };

    void prune(Clock::time_point now) {
        while (!samples_.empty() && now - samples_.front().at > window_) {
            samples_.pop_front();
        }
    }

    std::string seconds() const {
        const int tenths = static_cast<int>(window_s_ * 10.0 + 0.5);
        return std::to_string(tenths / 10) + "." + std::to_string(tenths % 10);
    }

    Clock::duration window_;
    double window_s_;
    std::size_t min_accepted_;
    double min_accepted_fraction_;
    std::deque<Sample> samples_;
};

}  // namespace perception
}  // namespace iii_drone
