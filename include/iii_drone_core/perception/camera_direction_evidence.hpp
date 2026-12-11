#pragma once

#include <chrono>
#include <cstddef>
#include <deque>
#include <string>

namespace iii_drone {
namespace perception {

/**
 * @brief Whether the camera currently gives a cable direction.
 *
 * Counts the camera line directions of a sliding window that the direction
 * estimate used. The direction is unavailable when fewer than min_detections
 * arrived in the window: the camera does not see the cable (low light, no
 * cable in view). Mission's GetGripperAlignmentYaw then holds and takes no
 * cable yaw from the camera.
 *
 * Nothing here compares a direction with the stored overview: perception does
 * not depend on it (user decision 2026-12-11). Mission checks the alignment
 * yaw against the corridor axis.
 */
class CameraDirectionEvidence {
public:
    using Clock = std::chrono::steady_clock;

    struct Assessment {
        bool available = false;
        std::size_t detections = 0;
        std::string reason;
    };

    explicit CameraDirectionEvidence(
        double window_s = 3.0,
        std::size_t min_detections = 3
    ) : window_(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(window_s))),
        window_s_(window_s),
        min_detections_(min_detections) {}

    /**
     * @brief A camera line direction the estimate used, at the given time.
     */
    void Add(Clock::time_point at) {
        samples_.push_back(at);
        prune(at);
    }

    void Reset() { samples_.clear(); }

    Assessment Assess(Clock::time_point now) {
        prune(now);
        Assessment assessment;
        assessment.detections = samples_.size();
        assessment.available = assessment.detections >= min_detections_;
        if (assessment.available) {
            return assessment;
        }
        if (assessment.detections == 0) {
            assessment.reason = "no camera line detected in the last " + seconds() +
                " s (low light, or no cable in view)";
        } else {
            assessment.reason = "only " + std::to_string(assessment.detections) +
                " camera line detection(s) in the last " + seconds() + " s (" +
                std::to_string(min_detections_) + " needed): the cable is barely in view";
        }
        return assessment;
    }

private:
    void prune(Clock::time_point now) {
        while (!samples_.empty() && now - samples_.front() > window_) {
            samples_.pop_front();
        }
    }

    std::string seconds() const {
        const int tenths = static_cast<int>(window_s_ * 10.0 + 0.5);
        return std::to_string(tenths / 10) + "." + std::to_string(tenths % 10);
    }

    Clock::duration window_;
    double window_s_;
    std::size_t min_detections_;
    std::deque<Clock::time_point> samples_;
};

}  // namespace perception
}  // namespace iii_drone
