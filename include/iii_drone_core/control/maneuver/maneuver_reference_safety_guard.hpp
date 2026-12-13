#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <limits>
#include <cmath>
#include <functional>
#include <optional>
#include <string>

#include <iii_drone_core/control/reference.hpp>
#include <iii_drone_core/control/maneuver/stream_clock.hpp>
#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>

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
    // With BEGIN_STOP: the fault's stable code (ManeuverReasonCode
    // CONTINUITY_REJECT for a continuity violation, REFERENCE_LOSS otherwise).
    std::string reason_code;
    double reference_age_s = 0.0;
    // How far apart the producer stamped the previous and this reference (its
    // own clock; NaN when either has no stamp). Against reference_age_s (the
    // consumer's gap) it shows a consumer that sampled every n-th reference
    // (W7 6.4: produced 0.248 s apart, compared 0.200 s apart).
    double producer_gap_s = std::numeric_limits<double>::quiet_NaN();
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
        std::string reason,
        std::string reason_code = ReasonCode::REFERENCE_LOSS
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

/**
 * @brief How fast a producer may ramp a reference's acceleration so that the
 * consumer's continuity envelope accepts every pair of references it
 * compares.
 *
 * The consumer (the PX4 mode's setpoint loop, one tick per /control/dt, 0.2 s)
 * reads only the latest of the producer's references (20 Hz) at each tick
 * and judges the change against the gap between its own ticks: tolerance +
 * jerk x gap. The two references it compares can have been produced up to
 * a producer period (more when one is delayed) further apart than its ticks,
 * so a ramp at rate R changes by R x (gap + slack) between them.
 *
 * W7 6.4 (w7-wk8, 2026-12-11): the hold check ramped the latch push down at
 * 4 m/s^3. The consumer compared references produced 0.248 s apart, 0.200 s
 * apart by its own clock: 0.992 m/s^2 against its 0.95 m/s^2 limit. It began
 * its bounded reference-loss stop and the landing aborted with the gripper
 * CLOSED. The ramp had been sized for a consumer that sees every reference.
 *
 * The rate returned spends half of the tolerance on a sampling slack of
 * kSamplingSlackS: R x (period + slack) = tolerance / 2 + jerk x period. For
 * the defaults (0.75 m/s^2, 1.0 m/s^3, 0.2 s) it is 1.92 m/s^3, which still
 * holds with up to 0.29 s of slack.
 */
struct ReferenceContinuityRamp {
    /** The consumer may compare references this much further apart than its ticks. */
    static constexpr double kSamplingSlackS = 0.1;
    /** The share of the acceleration tolerance a ramp may use up. */
    static constexpr double kToleranceShare = 0.5;
    /** Bounds of the result: a ramp always ends; never faster than a step-free ramp needs. */
    static constexpr double kMinJerkM_s3 = 0.2;
    static constexpr double kMaxJerkM_s3 = 4.0;

    static double MaxAccelerationJerk(
        double acceleration_tolerance_m_s2,
        double envelope_jerk_m_s3,
        double consumer_period_s
    ) {
        const double tolerance =
            std::isfinite(acceleration_tolerance_m_s2) && acceleration_tolerance_m_s2 > 0.0
                ? acceleration_tolerance_m_s2 : 0.0;
        const double jerk =
            std::isfinite(envelope_jerk_m_s3) && envelope_jerk_m_s3 > 0.0 ? envelope_jerk_m_s3 : 0.0;
        const double period =
            std::isfinite(consumer_period_s) && consumer_period_s > 0.0 ? consumer_period_s : 0.0;
        const double rate =
            (kToleranceShare * tolerance + jerk * period) / (period + kSamplingSlackS);
        return std::clamp(rate, kMinJerkM_s3, kMaxJerkM_s3);
    }

    /**
     * @brief MaxAccelerationJerk from the parameters the mission executor's
     * envelope reads now (ManeuverReferenceClient::referenceSafetyConfig: the
     * jerk bound is the larger of the controlled-cancel and the interpolation
     * jerk) and its setpoint period (/control/dt). Any configuration with
     * GetParameter(full_name) returning an rclcpp::Parameter.
     */
    static constexpr const char * kToleranceParameter =
        "/mission/reference_continuity_acceleration_tolerance_m_s2";
    static constexpr const char * kCancelJerkParameter =
        "/control/maneuver_controller/controlled_cancel_max_jerk_m_s3";
    static constexpr const char * kInterpolationJerkParameter =
        "/control/trajectory_interpolator/interpolation_max_jerk_m_s3";
    static constexpr const char * kPeriodParameter = "/control/dt";
    /**
     * The parameters MaxAccelerationJerk(configuration) reads (all doubles):
     * every Configuration it is given must hold them (the maneuver
     * controller's cable landing and HoverOnCable configurations add them
     * from this list).
     */
    static constexpr std::array<const char *, 4> kParameters = {
        kToleranceParameter, kCancelJerkParameter, kInterpolationJerkParameter, kPeriodParameter};

    template <typename ConfigurationT>
    static double MaxAccelerationJerk(const ConfigurationT & configuration) {
        const double tolerance = configuration.GetParameter(kToleranceParameter).as_double();
        const double jerk = std::max(
            configuration.GetParameter(kCancelJerkParameter).as_double(),
            configuration.GetParameter(kInterpolationJerkParameter).as_double());
        const double period = configuration.GetParameter(kPeriodParameter).as_double();
        return MaxAccelerationJerk(tolerance, jerk, period);
    }
};

}  // namespace iii_drone::control::maneuver
