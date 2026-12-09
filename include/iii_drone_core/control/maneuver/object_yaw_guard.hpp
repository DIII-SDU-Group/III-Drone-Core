#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <mutex>
#include <stdexcept>
#include <string>

#include <iii_drone_configuration/configuration.hpp>

namespace iii_drone {
namespace control {
namespace maneuver {

/**
 * @brief The camera's cable-direction availability as last reported by
 * /perception/pl_dir_computer/camera_direction_status, for this process.
 *
 * Only a fresh explicit "unavailable" report counts: a missing or stale
 * report leaves the object maneuvers to the corridor-validated perception and
 * the yaw bound.
 */
class CameraDirectionAvailability {
public:
    using Clock = std::chrono::steady_clock;

    static CameraDirectionAvailability & Process() {
        static CameraDirectionAvailability instance;
        return instance;
    }

    /** From a status string: "available" or "unavailable: <reason>". */
    void Report(const std::string & status, Clock::time_point at = Clock::now()) {
        std::lock_guard<std::mutex> lock(mutex_);
        available_ = status.rfind("unavailable", 0) != 0;
        reason_ = available_ ? std::string() : status;
        reported_at_ = at;
    }

    void Clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        reported_at_.reset();
        available_ = true;
        reason_.clear();
    }

    /** The reason, when a report at most max_age old says unavailable. */
    std::optional<std::string> Unavailable(
        Clock::time_point now = Clock::now(),
        Clock::duration max_age = std::chrono::seconds(3)) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!reported_at_ || available_ || now - *reported_at_ > max_age) {
            return std::nullopt;
        }
        return reason_;
    }

private:
    mutable std::mutex mutex_;
    std::optional<Clock::time_point> reported_at_;
    bool available_ = true;
    std::string reason_;
};

/**
 * @brief Bounds the yaw command of an object maneuver under the conductor
 * (fly-to-object, hover-by-object).
 *
 * The heading is frozen when the maneuver starts: the mission has aligned the
 * aircraft with the cable axis before (GetGripperAlignmentYaw, folded to the
 * nearest cable-axis direction, at most 90 degrees). After that, the perceived
 * cable axis may only correct the frozen heading by a small amount at a
 * bounded rate. A perceived axis further than the consistency tolerance from
 * the frozen heading is not followed at all: the command holds, and a
 * persistent inconsistency is reported.
 *
 * Why: the perceived line direction comes from the camera, which turns with
 * the aircraft. Re-aligning to it every cycle (2026-12-08 15-30-16Z) has no
 * fixed point when the direction is wrong, and the aircraft kept turning:
 * about 270 degrees in 23 s, about 2 m below the conductor.
 */
class ObjectYawGuard {
public:
    struct Limits {
        /** Largest total correction from the frozen heading (rad). */
        double max_correction_rad = 10.0 * M_PI / 180.0;
        /** Largest correction rate (rad/s). */
        double max_correction_rate_rad_s = 2.0 * M_PI / 180.0;
        /** A perceived axis further than this from the frozen heading is
         * inconsistent and never followed (rad). */
        double consistency_tolerance_rad = 20.0 * M_PI / 180.0;
        /** An inconsistency lasting this long is persistent (s). */
        double persistent_inconsistency_s = 1.0;
    };

    struct Result {
        /** The bounded yaw command. */
        double yaw = 0.0;
        /** The perceived axis is within the consistency tolerance. */
        bool consistent = true;
        /** Inconsistent for at least persistent_inconsistency_s. */
        bool persistent_inconsistency = false;
        /** The perceived axis relative to the frozen heading, folded to
         * [-pi/2, pi/2] (NaN for a non-finite perception). */
        double deviation_rad = 0.0;
        /** How long the perception has been inconsistent (s). */
        double inconsistent_for_s = 0.0;
        /** The heading was held because the camera direction is unavailable. */
        bool held_without_camera = false;
    };

    static constexpr const char * kMaxCorrectionParameter =
        "/control/maneuver_controller/object_yaw_max_correction_rad";
    static constexpr const char * kMaxCorrectionRateParameter =
        "/control/maneuver_controller/object_yaw_max_correction_rate_rad_s";
    static constexpr const char * kConsistencyToleranceParameter =
        "/control/maneuver_controller/object_yaw_consistency_tolerance_rad";

    /**
     * @brief The limits from a configuration view; a missing or invalid
     * value keeps its conservative default.
     */
    static Limits LimitsFrom(const iii_drone::configuration::Configuration::SharedPtr & configuration) {
        Limits limits;
        if (!configuration) {
            return limits;
        }
        auto read = [&](const char * name, double & value) {
            try {
                if (!configuration->HasParameter(name)) {
                    return;
                }
                const double candidate = configuration->GetParameter(name).as_double();
                if (std::isfinite(candidate) && candidate >= 0.0) {
                    value = candidate;
                }
            } catch (const std::exception &) {
                // Not readable: the conservative default stays.
            }
        };
        read(kMaxCorrectionParameter, limits.max_correction_rad);
        read(kMaxCorrectionRateParameter, limits.max_correction_rate_rad_s);
        read(kConsistencyToleranceParameter, limits.consistency_tolerance_rad);
        return limits;
    }

    /** The cable-axis error of an angle, folded to [-pi/2, pi/2]. */
    static double FoldCableAxis(double angle) {
        double wrapped = std::atan2(std::sin(angle), std::cos(angle));
        if (wrapped > M_PI_2) {
            wrapped -= M_PI;
        } else if (wrapped < -M_PI_2) {
            wrapped += M_PI;
        }
        return wrapped;
    }

    /**
     * @brief Freezes the heading. correction_rad continues a correction an
     * earlier maneuver already applied (the fly-to-object hand-off to
     * hover-by-object); it is clamped to the limit.
     *
     * @return False, and stays disengaged, for a non-finite heading.
     */
    bool Engage(double frozen_yaw, const Limits & limits, double correction_rad = 0.0) {
        if (!std::isfinite(frozen_yaw)) {
            Reset();
            return false;
        }
        limits_ = sanitized(limits);
        frozen_yaw_ = std::atan2(std::sin(frozen_yaw), std::cos(frozen_yaw));
        correction_rad_ = std::isfinite(correction_rad)
            ? std::clamp(correction_rad, -limits_.max_correction_rad, limits_.max_correction_rad)
            : 0.0;
        last_update_s_.reset();
        inconsistent_since_s_.reset();
        engaged_ = true;
        return true;
    }

    /**
     * @brief Applies limits read at the point of use (the parameters are
     * runtime-editable). A total correction beyond a reduced limit is clamped
     * to it at once: the bound always holds.
     */
    void SetLimits(const Limits & limits) {
        limits_ = sanitized(limits);
        if (std::isfinite(correction_rad_)) {
            correction_rad_ = std::clamp(
                correction_rad_, -limits_.max_correction_rad, limits_.max_correction_rad);
        } else {
            correction_rad_ = 0.0;
        }
    }

    void Reset() {
        engaged_ = false;
        frozen_yaw_ = 0.0;
        correction_rad_ = 0.0;
        last_update_s_.reset();
        inconsistent_since_s_.reset();
    }

    bool engaged() const { return engaged_; }
    double frozen_yaw() const { return frozen_yaw_; }
    double correction_rad() const { return correction_rad_; }
    const Limits & limits() const { return limits_; }

    /** The current bounded command, unwrapped near the frozen heading. */
    double CommandYaw() const { return frozen_yaw_ + correction_rad_; }

    /**
     * @brief One perception of the cable axis (any of its two equivalent
     * world yaws) at time now_s. Returns the bounded yaw command.
     *
     * The command is frozen_yaw + correction, with |correction| at most
     * max_correction_rad and changing at most max_correction_rate_rad_s;
     * calls at the same time do not move it twice. With camera_unavailable
     * the command holds whatever the perception says.
     */
    Result Update(double perceived_axis_yaw, double now_s, bool camera_unavailable = false) {
        Result result;
        if (!engaged_) {
            result.yaw = perceived_axis_yaw;
            result.consistent = std::isfinite(perceived_axis_yaw);
            result.deviation_rad = 0.0;
            return result;
        }

        double dt_s = 0.0;
        if (std::isfinite(now_s)) {
            if (last_update_s_) {
                dt_s = std::clamp(now_s - *last_update_s_, 0.0, 0.5);
            }
            if (!last_update_s_ || now_s > *last_update_s_) {
                last_update_s_ = now_s;
            }
        }

        const bool finite = std::isfinite(perceived_axis_yaw);
        const double deviation = finite
            ? FoldCableAxis(perceived_axis_yaw - frozen_yaw_)
            : std::numeric_limits<double>::quiet_NaN();
        result.deviation_rad = deviation;
        result.consistent = finite && std::abs(deviation) <= limits_.consistency_tolerance_rad &&
            !camera_unavailable;
        result.held_without_camera = camera_unavailable;

        if (result.consistent) {
            inconsistent_since_s_.reset();
            const double target = std::clamp(
                deviation, -limits_.max_correction_rad, limits_.max_correction_rad);
            const double max_step = limits_.max_correction_rate_rad_s * dt_s;
            correction_rad_ += std::clamp(target - correction_rad_, -max_step, max_step);
            correction_rad_ = std::clamp(
                correction_rad_, -limits_.max_correction_rad, limits_.max_correction_rad);
        } else if (std::isfinite(now_s)) {
            if (!inconsistent_since_s_) {
                inconsistent_since_s_ = now_s;
            }
            result.inconsistent_for_s = std::max(0.0, now_s - *inconsistent_since_s_);
            result.persistent_inconsistency =
                result.inconsistent_for_s >= limits_.persistent_inconsistency_s;
        }

        result.yaw = CommandYaw();
        return result;
    }

private:
    static Limits sanitized(Limits limits) {
        auto non_negative = [](double value, double fallback) {
            return std::isfinite(value) && value >= 0.0 ? value : fallback;
        };
        const Limits defaults;
        limits.max_correction_rad = std::min(
            non_negative(limits.max_correction_rad, defaults.max_correction_rad), M_PI_2);
        limits.max_correction_rate_rad_s = non_negative(
            limits.max_correction_rate_rad_s, defaults.max_correction_rate_rad_s);
        limits.consistency_tolerance_rad = std::min(
            non_negative(limits.consistency_tolerance_rad, defaults.consistency_tolerance_rad), M_PI_2);
        limits.persistent_inconsistency_s = non_negative(
            limits.persistent_inconsistency_s, defaults.persistent_inconsistency_s);
        return limits;
    }

    bool engaged_ = false;
    double frozen_yaw_ = 0.0;
    double correction_rad_ = 0.0;
    Limits limits_;
    std::optional<double> last_update_s_;
    std::optional<double> inconsistent_since_s_;
};

}  // namespace maneuver
}  // namespace control
}  // namespace iii_drone
