#include <iii_drone_core/control/maneuver/transit_following_error_guard.hpp>

#include <algorithm>
#include <cstdio>

using iii_drone::types::point_t;

namespace iii_drone::control::maneuver {

namespace {

bool finite(const TransitFollowingErrorSample & sample) {
    return std::isfinite(sample.time_s) &&
        sample.reference_position.allFinite() && sample.vehicle_position.allFinite();
}

double finiteNorm(const iii_drone::types::vector_t & vector) {
    return vector.allFinite() ? static_cast<double>(vector.norm()) : 0.0;
}

}  // namespace

std::optional<TransitFollowingErrorTrip> TransitFollowingErrorGuard::Observe(
    const TransitFollowingErrorSample & sample,
    const TransitFollowingErrorLimits & limits)
{
    if (tripped_) {
        return std::nullopt;
    }
    if (!limits.enabled() || !finite(sample)) {
        above_since_s_.reset();
        last_time_s_.reset();
        return std::nullopt;
    }
    if (last_time_s_ &&
        (sample.time_s < *last_time_s_ || sample.time_s - *last_time_s_ > kMaxObservationGapS)) {
        above_since_s_.reset();
    }
    last_time_s_ = sample.time_s;

    const double error_m = static_cast<double>(
        (sample.reference_position - sample.vehicle_position).norm());
    last_error_m_ = error_m;
    if (!(error_m > limits.limit_m)) {
        above_since_s_.reset();
        return std::nullopt;
    }
    if (!above_since_s_) {
        above_since_s_ = sample.time_s;
        peak_error_m_ = error_m;
    }
    peak_error_m_ = std::max(peak_error_m_, error_m);
    const double above_s = sample.time_s - *above_since_s_;
    if (above_s < limits.duration_s) {
        return std::nullopt;
    }

    tripped_ = true;
    TransitFollowingErrorTrip trip;
    trip.error_m = error_m;
    trip.peak_error_m = peak_error_m_;
    trip.above_limit_s = above_s;
    trip.limits = limits;
    trip.vehicle_position = sample.vehicle_position;
    trip.reference_position = sample.reference_position;
    trip.reference_speed_m_s = finiteNorm(sample.reference_velocity);
    trip.vehicle_speed_m_s = finiteNorm(sample.vehicle_velocity);
    trip.vehicle_velocity = sample.vehicle_velocity;
    trip.vehicle_roll_rad = sample.vehicle_roll_rad;
    trip.vehicle_pitch_rad = sample.vehicle_pitch_rad;
    trip.vehicle_yaw_rad = sample.vehicle_yaw_rad;
    return trip;
}

void TransitFollowingErrorGuard::Reset() {
    tripped_ = false;
    last_time_s_.reset();
    above_since_s_.reset();
    peak_error_m_ = 0.0;
    last_error_m_ = 0.0;
}

std::string TransitFollowingErrorGuard::Describe(
    const TransitFollowingErrorTrip & trip,
    const std::string & maneuver,
    const std::string & request_identity,
    const std::string & phase,
    double elapsed_s,
    const std::optional<point_t> & target,
    const std::string & action)
{
    char buffer[1536];
    const point_t & vehicle = trip.vehicle_position;
    const point_t & reference = trip.reference_position;
    std::string where;
    {
        char where_buffer[256];
        if (target && target->allFinite()) {
            std::snprintf(where_buffer, sizeof(where_buffer),
                "the vehicle at [%.2f, %.2f, %.2f] m, %.2f m from its target [%.2f, %.2f, %.2f] m",
                vehicle.x(), vehicle.y(), vehicle.z(),
                static_cast<double>((*target - vehicle).norm()),
                target->x(), target->y(), target->z());
        } else {
            std::snprintf(where_buffer, sizeof(where_buffer),
                "the vehicle at [%.2f, %.2f, %.2f] m",
                vehicle.x(), vehicle.y(), vehicle.z());
        }
        where = where_buffer;
    }
    const bool stopped = trip.vehicle_speed_m_s < kStoppedSpeedM_s;
    char cause[384];
    if (stopped) {
        std::snprintf(cause, sizeof(cause),
            "the vehicle has stopped (%.2f m/s) while its reference moved on (%.2f m/s): it is most "
            "likely held by an obstacle, such as a conductor or a tree that the stored overview does "
            "not show",
            trip.vehicle_speed_m_s, trip.reference_speed_m_s);
    } else {
        std::snprintf(cause, sizeof(cause),
            "the vehicle moves at %.2f m/s but falls behind its reference (%.2f m/s): likely wind or "
            "too little thrust, or an obstacle it is dragging against",
            trip.vehicle_speed_m_s, trip.reference_speed_m_s);
    }
    constexpr double kDeg = 57.29577951308232;
    const auto & v = trip.vehicle_velocity;
    char state[256];
    std::snprintf(state, sizeof(state),
        "vehicle velocity [%.2f, %.2f, %.2f] m/s, attitude roll %.1f deg pitch %.1f deg yaw %.1f deg",
        v.allFinite() ? v.x() : NAN, v.allFinite() ? v.y() : NAN, v.allFinite() ? v.z() : NAN,
        trip.vehicle_roll_rad * kDeg, trip.vehicle_pitch_rad * kDeg, trip.vehicle_yaw_rad * kDeg);
    std::snprintf(buffer, sizeof(buffer),
        "%s (request %s) stopped following its reference (%s): %.2f m behind it (up to %.2f m) for "
        "%.1f s, more than the %.2f m transit following-error limit for %.1f s; %.1f s into the "
        "maneuver, %s, the reference at [%.2f, %.2f, %.2f] m (%.2f m/s), %s; %s. Action: %s",
        maneuver.c_str(), request_identity.c_str(), phase.c_str(), trip.error_m, trip.peak_error_m,
        trip.above_limit_s, trip.limits.limit_m, trip.limits.duration_s, elapsed_s, where.c_str(),
        reference.x(), reference.y(), reference.z(), trip.reference_speed_m_s, state, cause,
        action.c_str());
    return buffer;
}

}  // namespace iii_drone::control::maneuver
