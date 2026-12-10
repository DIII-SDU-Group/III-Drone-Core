#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <string>

#include <iii_drone_core/control/reference.hpp>
#include <iii_drone_core/control/maneuver/stream_clock.hpp>

namespace iii_drone::control::maneuver {

struct ManeuverReferenceSafetyConfig {
    std::chrono::milliseconds loss_timeout{500};
    double max_jerk_m_s3 = 1.0;
    double max_yaw_jerk_rad_s3 = 1.5;
    double position_tolerance_m = 0.25;
    double velocity_tolerance_m_s = 0.5;
    double acceleration_tolerance_m_s2 = 0.75;
    double yaw_tolerance_rad = 0.35;
    double yaw_rate_tolerance_rad_s = 0.5;
    double yaw_acceleration_tolerance_rad_s2 = 0.75;
};

enum class ManeuverReferenceSafetyDecision {
    ACCEPT,
    HOLD_LAST,
    BEGIN_STOP,
    REJECT_LATCHED,
};

struct ManeuverReferenceSafetyEvaluation {
    ManeuverReferenceSafetyDecision decision = ManeuverReferenceSafetyDecision::HOLD_LAST;
    std::string reason;
    double reference_age_s = 0.0;
    double position_error_m = 0.0;
    double position_limit_m = 0.0;
    double velocity_error_m_s = 0.0;
    double velocity_limit_m_s = 0.0;
    double acceleration_error_m_s2 = 0.0;
    double acceleration_limit_m_s2 = 0.0;
    double yaw_error_rad = 0.0;
    double yaw_limit_rad = 0.0;
    double yaw_rate_error_rad_s = 0.0;
    double yaw_rate_limit_rad_s = 0.0;
    double yaw_acceleration_error_rad_s2 = 0.0;
    double yaw_acceleration_limit_rad_s2 = 0.0;
};

class ManeuverReferenceSafetyGuard {
public:
    // The delivery deadline and the continuity extrapolation judge a
    // sim-time-driven stream: the time is the consumer's ROS time (a
    // TimeSource from its node clock). Without a source, steady time.
    using Clock = StreamClock;
    using TimePoint = Clock::time_point;
    using TimeSource = std::function<TimePoint()>;

    using ConfigSource = std::function<ManeuverReferenceSafetyConfig()>;

    explicit ManeuverReferenceSafetyGuard(ManeuverReferenceSafetyConfig config);
    /**
     * The tolerances, jerk bounds and loss timeout are read from the source
     * at every evaluation, so an operator change applies to the running
     * stream. They only decide whether a reference is accepted: a change
     * never moves a reference, and a tightened envelope (or a shorter
     * timeout the current reference age already exceeds) latches the fault
     * and begins the bounded stop, as any violation does. A source that
     * throws or returns an invalid configuration latches the fault too.
     * The source is read once here and must give a valid configuration.
     */
    explicit ManeuverReferenceSafetyGuard(
        ConfigSource config_source, TimeSource time_source = TimeSource());

    void reset();
    ManeuverReferenceSafetyEvaluation observeReference(const Reference & reference);
    ManeuverReferenceSafetyEvaluation observeReference(
        const Reference & reference,
        TimePoint received_at
    );
    /**
     * The first planned reference of a successor generation becomes the new
     * continuity baseline, but only if it continues the predecessor's
     * velocity: it is compared with the last accepted fully finite
     * (planned-flight) reference, still within the delivery deadline, using
     * the same velocity envelope as within a stream (expected velocity
     * v + a*dt, tolerance plus jerk*dt^2/2). The absolute speed is not
     * limited; only a velocity step at the handover latches the fault.
     * Without such a predecessor (first maneuver, after a hover or a reset)
     * it is accepted as before.
     */
    ManeuverReferenceSafetyEvaluation observeHandoverBaseline(const Reference & reference);
    ManeuverReferenceSafetyEvaluation observeHandoverBaseline(
        const Reference & reference,
        TimePoint received_at
    );
    ManeuverReferenceSafetyEvaluation observeMiss();
    ManeuverReferenceSafetyEvaluation observeMiss(TimePoint observed_at);
    TimePoint now() const;
    bool hasAcceptedReference() const;
    bool faultLatched() const;

private:
    ManeuverReferenceSafetyEvaluation latchFault(
        ManeuverReferenceSafetyEvaluation evaluation,
        std::string reason
    );

    // The configuration of the current evaluation; false when it is invalid.
    bool loadConfig(std::string & reason);

    ConfigSource config_source_;
    TimeSource time_source_;
    ManeuverReferenceSafetyConfig config_;
    std::optional<Reference> last_reference_;
    std::optional<TimePoint> last_reference_received_at_;
    // Last accepted planned-flight reference (all channels finite) and when.
    std::optional<Reference> last_finite_reference_;
    std::optional<TimePoint> last_finite_reference_received_at_;
    bool fault_latched_ = false;
};

}  // namespace iii_drone::control::maneuver
