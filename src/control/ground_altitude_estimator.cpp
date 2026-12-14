#include <iii_drone_core/control/ground_altitude_estimator.hpp>

#include <cstdio>
#include <numeric>

namespace iii_drone::control {

const char * GroundAltitudeOutcomeName(GroundAltitudeOutcome outcome) {
    switch (outcome) {
        case GroundAltitudeOutcome::Flying: return "flying";
        case GroundAltitudeOutcome::Skipped: return "skipped";
        case GroundAltitudeOutcome::Learned: return "learned";
        case GroundAltitudeOutcome::HeldOnCable: return "held on the cable";
        case GroundAltitudeOutcome::HeldElevated: return "held elevated";
    }
    return "unknown";
}

GroundAltitudeOutcome GroundAltitudeEstimator::Observe(
    const GroundAltitudeObservation & observation,
    const Config & config
) {
    GroundAltitudeOutcome outcome;
    if (observation.armed) {
        flown_since_learned_ = true;
        // The first disarmed sample after a flight is taken at once.
        last_disarmed_sample_ns_.reset();
        outcome = GroundAltitudeOutcome::Flying;
    } else {
        // One sample per period, paced by the samples' own times: the outcome
        // depends only on the sequence of samples, never on callback timing.
        const int64_t time_ns = observation.sample_time_ns > 0
            ? observation.sample_time_ns
            : std::chrono::duration_cast<std::chrono::nanoseconds>(
                observation.now.time_since_epoch()).count();
        if (last_disarmed_sample_ns_ && time_ns >= *last_disarmed_sample_ns_ &&
            time_ns - *last_disarmed_sample_ns_ < config.sample_period.count()) {
            outcome_changed_ = false;
            return GroundAltitudeOutcome::Skipped;
        }
        last_disarmed_sample_ns_ = time_ns;
        if (observation.has_cable_target || observation.gripper_latched || observation.on_cable) {
            outcome = GroundAltitudeOutcome::HeldOnCable;
        } else {
            const double rise = observation.position.z() - estimate_;
            if (learned() && flown_since_learned_ && config.max_rise_m > 0.0 && rise > config.max_rise_m) {
                outcome = GroundAltitudeOutcome::HeldElevated;
            } else {
                outcome = GroundAltitudeOutcome::Learned;
            }
        }
    }

    outcome_changed_ = !last_outcome_ || *last_outcome_ != outcome;
    last_outcome_ = outcome;

    if (outcome == GroundAltitudeOutcome::Learned) {
        const std::size_t window_size = config.window_size > 0 ? config.window_size : 1;
        window_.push_back(observation.position.z());
        while (window_.size() > window_size) window_.pop_front();
        estimate_ = std::accumulate(window_.begin(), window_.end(), 0.0) /
            static_cast<double>(window_.size());
        last_sample_ = observation.now;
        learned_position_ = observation.position;
        flown_since_learned_ = false;
        held_reason_.reset();
        held_since_.reset();
    } else if (outcome == GroundAltitudeOutcome::HeldOnCable ||
               outcome == GroundAltitudeOutcome::HeldElevated) {
        held_position_ = observation.position;
        held_rise_m_ = observation.position.z() - estimate_;
        if (outcome_changed_ || !held_since_) held_since_ = observation.now;
        held_reason_ = outcome;
    }
    return outcome;
}

std::string GroundAltitudeEstimator::Describe(std::chrono::steady_clock::time_point now) const {
    char text[512];
    if (!learned()) {
        std::snprintf(
            text, sizeof(text),
            "ground estimate %.3f m (default: the local origin's height; no rest on the ground since Core started)",
            estimate_);
    } else {
        const double age_s = std::chrono::duration<double>(now - *last_sample_).count();
        std::snprintf(
            text, sizeof(text),
            "ground estimate %.3f m (learned resting disarmed at world (%.2f, %.2f, %.2f) m, last sample %.1f s ago)",
            estimate_, learned_position_.x(), learned_position_.y(), learned_position_.z(), age_s);
    }
    std::string description(text);
    if (held_reason_ && held_since_) {
        const double held_age_s = std::chrono::duration<double>(now - *held_since_).count();
        std::snprintf(
            text, sizeof(text),
            "; not learned: the rest at world (%.2f, %.2f, %.2f) m %.1f s ago, %.2f m above it, %s",
            held_position_.x(), held_position_.y(), held_position_.z(), held_age_s, held_rise_m_,
            *held_reason_ == GroundAltitudeOutcome::HeldOnCable
                ? "on the cable"
                : "after a flight (a conductor, pylon or structure)");
        description += text;
    }
    return description;
}

}  // namespace iii_drone::control
