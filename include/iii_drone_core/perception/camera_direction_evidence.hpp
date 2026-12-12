#pragma once

#include <chrono>
#include <cstddef>
#include <deque>
#include <optional>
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

/**
 * @brief When pl_dir_computer logs the camera direction's availability.
 *
 * Losing the camera direction is an expected condition, not a fault: at
 * cable contact the conductor fills the camera image and the Hough transform
 * finds no thin line (soak S001, 2026-12-12), and on approach or departure
 * the cable can leave the view. The fused direction keeps being predicted
 * from the attitude, and the one consumer that needs the camera
 * (Mission's GetGripperAlignmentYaw) holds and logs its own WARN when it
 * acts on the loss. So the node logs these lines at INFO, one per state
 * change, and at most one loss line per min_interval: a loss that begins
 * within min_interval of the last loss line is reported once it has lasted
 * to the end of that interval, and a recovery line is logged only for a loss
 * that was reported. Losses that ended unreported are counted and named in
 * the next loss line.
 */
class CameraDirectionAvailabilityLog {
public:
    using Clock = std::chrono::steady_clock;

    enum class Line {
        None,             ///< Log nothing (DEBUG at most).
        NotYetAvailable,  ///< First assessment after a start: unavailable.
        Available,        ///< First assessment after a start: available.
        Unavailable,      ///< The direction is lost (or still lost after a suppressed loss).
        AvailableAgain    ///< A reported loss ended.
    };

    explicit CameraDirectionAvailabilityLog(
        Clock::duration min_interval = std::chrono::seconds(10)
    ) : min_interval_(min_interval) {}

    Line Observe(bool available, Clock::time_point now) {
        if (!available_) {
            available_ = available;
            if (available) {
                return Line::Available;
            }
            unavailable_since_ = now;
            loss_reported_ = true;
            last_loss_line_ = now;
            return Line::NotYetAvailable;
        }
        if (available) {
            if (*available_) {
                return Line::None;
            }
            available_ = true;
            unavailable_for_s_ = std::chrono::duration<double>(now - unavailable_since_).count();
            if (loss_reported_) {
                loss_reported_ = false;
                return Line::AvailableAgain;
            }
            ++unreported_losses_;
            return Line::None;
        }
        if (*available_) {
            available_ = false;
            unavailable_since_ = now;
        }
        unavailable_for_s_ = std::chrono::duration<double>(now - unavailable_since_).count();
        if (loss_reported_ || (last_loss_line_ && now - *last_loss_line_ < min_interval_)) {
            return Line::None;
        }
        loss_reported_ = true;
        last_loss_line_ = now;
        reported_unreported_losses_ = unreported_losses_;
        unreported_losses_ = 0;
        return Line::Unavailable;
    }

    /** How long the direction has been (Unavailable) or was (AvailableAgain) unavailable. */
    double UnavailableForS() const { return unavailable_for_s_; }

    /** Short losses that ended unreported before the loss just reported. */
    std::size_t UnreportedLosses() const { return reported_unreported_losses_; }

    /** A start: the next observation is the first assessment again. */
    void Reset() {
        available_.reset();
        loss_reported_ = false;
        last_loss_line_.reset();
        unavailable_for_s_ = 0.0;
        unreported_losses_ = 0;
        reported_unreported_losses_ = 0;
    }

private:
    Clock::duration min_interval_;
    std::optional<bool> available_;
    Clock::time_point unavailable_since_{};
    bool loss_reported_ = false;
    std::optional<Clock::time_point> last_loss_line_;
    double unavailable_for_s_ = 0.0;
    std::size_t unreported_losses_ = 0;
    std::size_t reported_unreported_losses_ = 0;
};

}  // namespace perception
}  // namespace iii_drone
