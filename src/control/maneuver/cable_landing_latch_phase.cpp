/*****************************************************************************/
// The end of a cable landing: the latch push, the latch confirmation and the
// cable hold check (2026-12-08 false cable landings, flight review S1).
/*****************************************************************************/

#include <iii_drone_core/control/maneuver/cable_landing_maneuver_server.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

using namespace iii_drone::control::maneuver;
using namespace iii_drone::control;
using namespace iii_drone::types;

namespace {

constexpr double kGravity = 9.80665;

/** The ascent stalls when the vehicle rises at under this fraction of the commanded ascent ... */
constexpr double kStallVelocityFraction = 0.5;
/** ... while the commanded ascent is at least this (m/s) ... */
constexpr double kStallMinCommandedAscent = 0.05;
/** ... for this long, near the conductor. */
constexpr std::chrono::milliseconds kStallHold{300};
/** After the push timeout a CLOSED run still building gets this long to be confirmed. */
constexpr double kPushConfirmationGraceS = 3.0;
/**
 * The latch push's rise guard ignores the rise speed for this rise above the
 * push start: contact is declared from the conductor estimate, up to about
 * 0.13 m before the gripper touches (SIM, 2026-12-10).
 */
constexpr double kLatchPushContactAllowanceM = 0.15;
/** The push must ramp down to hover within this long after the latch is confirmed. */
constexpr double kSettleRampTimeoutS = 3.0;

double SecondsSince(std::chrono::steady_clock::time_point then, std::chrono::steady_clock::time_point now) {
    return std::chrono::duration<double>(now - then).count();
}

}  // namespace

Reference CableLandingManeuverServer::computeReference(const State & state) {

    if (!configuration_->GetParameter("/control/maneuver_controller/use_gripper_status_condition").as_bool()) {
        return computeApproachReference(state);
    }

    const auto now = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(latch_phase_mutex_);
        if (latch_phase_ != LatchPhase::kApproach) {
            return latchPhaseReference(state, Reference(), now);
        }
    }

    // The approach controller runs outside the phase lock (it may plan).
    const Reference approach = computeApproachReference(state);

    std::lock_guard<std::mutex> lock(latch_phase_mutex_);
    return latchPhaseReference(state, approach, now);

}

Reference CableLandingManeuverServer::latchPhaseReference(
    const State & state,
    const Reference & approach_reference,
    std::chrono::steady_clock::time_point now
) {

    auto cda_handler = awareness_handler();

    switch (latch_phase_) {
        case LatchPhase::kApproach: {
            if (cda_handler->gripper_evidence().ClosedFrameFresh(now)) {
                startLatchPush(state, now, "the board reports CLOSED");
                return latchPushReference(state, now);
            }
            if (contactDetected(state, approach_reference, now)) {
                return latchPushReference(state, now);
            }
            return approach_reference;
        }
        case LatchPhase::kPush:
            return latchPushReference(state, now);
        case LatchPhase::kHoldCheck:
        case LatchPhase::kPassed:
            return holdCheckReference(state, now);
        case LatchPhase::kFailed:
        default:
            return failureReference(state, now);
    }

}

bool CableLandingManeuverServer::contactDetected(
    const State & state,
    const Reference & approach_reference,
    std::chrono::steady_clock::time_point now
) {

    // The gripper at capture height (the frozen conductor estimate at the
    // gripper): the conductor is in the gripper.
    iii_drone::types::vector_t conductor_in_gripper;
    if (getTargetPointInCableGripperFrame(conductor_in_gripper) &&
        detail::ConductorEstimateShouldFreeze(
            conductor_in_gripper,
            configuration_->GetParameter("/control/maneuver_controller/cable_landing_gripper_capture_z").as_double())) {
        startLatchPush(state, now, "the gripper reached capture height");
        return true;
    }

    // The ascent stalls near the conductor: the gripper presses against it
    // (2026-12-08 15:27: the estimate was 0.34 m off at contact).
    const double commanded = approach_reference.velocity()(2);
    const double measured = state.velocity()(2);
    const bool stalled = std::isfinite(commanded) && std::isfinite(measured) &&
        commanded >= kStallMinCommandedAscent && measured < kStallVelocityFraction * commanded &&
        nearLockedConductor();
    if (!stalled) {
        stall_since_.reset();
        return false;
    }
    if (!stall_since_) stall_since_ = now;
    if (now - *stall_since_ < kStallHold) return false;
    startLatchPush(state, now, "the ascent stalled near the conductor");
    return true;

}

void CableLandingManeuverServer::startLatchPush(
    const State & state,
    std::chrono::steady_clock::time_point now,
    const char * cause
) {

    auto cda_handler = awareness_handler();

    const double ratio = configuration_->GetParameter(
        "/control/maneuver_controller/cable_push_thrust_over_hover").as_double();
    const double max_thrust = configuration_->GetParameter(
        "/control/maneuver_controller/cable_push_max_thrust").as_double();
    CablePushProfile::Limits limits;
    limits.takeoff_request_acceleration_m_s2 = configuration_->GetParameter(
        "/control/maneuver_controller/cable_push_takeoff_request_acceleration").as_double();
    limits.jerk_m_s3 = configuration_->GetParameter(
        "/control/maneuver_controller/cable_push_jerk").as_double();
    limits.start_timeout = std::chrono::duration<double>(configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_latch_push_timeout_s").as_double());

    // The push force from the hover thrust measured before the landing; PX4
    // realizes an acceleration a as its own hover thrust * (1 + a/g).
    double target = kGravity * (ratio - 1.0);
    const auto setpoint = cda_handler->px4_thrust_setpoint(now);
    double px4_hover = std::nan("");
    if (setpoint) {
        const double denominator = 1.0 + setpoint->acceleration_up / kGravity;
        if (denominator > 0.05) px4_hover = setpoint->thrust_up / denominator;
    }
    if (landing_hover_thrust_ && std::isfinite(px4_hover) && px4_hover > 0.05) {
        target = CablePushProfile::CalibratedAcceleration(
            ratio, *landing_hover_thrust_, px4_hover, max_thrust, limits.takeoff_request_acceleration_m_s2);
    } else if (std::isfinite(px4_hover) && px4_hover > 0.05) {
        target = std::min(target, kGravity * (max_thrust / px4_hover - 1.0));
    }
    target = std::max(target, limits.takeoff_request_acceleration_m_s2);

    latch_push_.emplace(target, limits, now);
    latch_push_rise_guard_ = CablePushRiseGuard(kLatchPushContactAllowanceM);
    latch_push_started_at_ = now;
    latch_phase_ = LatchPhase::kPush;
    cda_handler->SetCableContact(true);

    RCLCPP_INFO(
        node()->get_logger(),
        "CableLandingManeuverServer: contact (%s) at z=%.3f: pushing up at %.2f m/s^2 (%.2f x hover thrust %s, "
        "cap %.2f) until the latch is confirmed, at most %.1f s without a CLOSED frame; %s.",
        cause, state.position()(2), target, ratio,
        landing_hover_thrust_ ? std::to_string(*landing_hover_thrust_).c_str() : "not measured",
        max_thrust, limits.start_timeout.count(),
        cda_handler->gripper_evidence().DescribeStatus(now).c_str()
    );

}

Reference CableLandingManeuverServer::latchPushReference(
    const State & state,
    std::chrono::steady_clock::time_point now
) {

    auto cda_handler = awareness_handler();
    const auto evidence = cda_handler->gripper_evidence();

    if (evidence.Latched(now)) {
        hold_check_.Start(now, holdCheckConfig(), landing_hover_thrust_.value_or(std::nan("")),
            state.position()(2));
        if (hold_check_.phase() == CableHoldCheck::Phase::kFailed) {
            failLatchPhase(state, "the latch is confirmed but the cable hold check cannot run: " +
                hold_check_.failure());
            return failureReference(state, now);
        }
        latch_phase_ = LatchPhase::kHoldCheck;
        // The push is ramped down to hover first (the reference continuity
        // envelope admits no step); the check starts when it is there.
        hold_check_ramp_.Reset(latch_push_acceleration_, now);
        hold_check_settling_ = true;
        hold_check_settling_since_ = now;
        RCLCPP_INFO(
            node()->get_logger(),
            "CableLandingManeuverServer: latch confirmed (%s) after %.1f s of push; verifying that the conductor "
            "carries the aircraft (the push ramped down, then a staged thrust reduction from hover thrust %.3f).",
            evidence.DescribeStatus(now).c_str(), SecondsSince(latch_push_started_at_, now),
            hold_check_.hover_thrust()
        );
        return holdCheckReference(state, now);
    }

    const double timeout = configuration_->GetParameter(
        "/control/maneuver_controller/cable_landing_latch_push_timeout_s").as_double();
    const double elapsed = SecondsSince(latch_push_started_at_, now);
    const bool closed = evidence.ClosedFrameFresh(now);
    const double min_span = evidence.latch_criteria().min_span_s;
    if ((!closed && elapsed > timeout) ||
        elapsed > timeout + min_span + kPushConfirmationGraceS) {
        char text[512];
        std::snprintf(text, sizeof(text),
            "no confirmed latch within %.1f s of pushing up against the conductor (%s)",
            elapsed, evidence.DescribeStatus(now).c_str());
        failLatchPhase(state, text);
        return failureReference(state, now);
    }

    if (latch_push_rise_guard_.Update(now, state.position()(2), state.velocity()(2))) {
        char text[256];
        std::snprintf(text, sizeof(text),
            "the vehicle rose during the latch push (%.2f m/s, %.2f m above the push start): nothing holds it at "
            "the conductor", latch_push_rise_guard_.trip_vz(), latch_push_rise_guard_.trip_rise());
        failLatchPhase(state, text);
        return failureReference(state, now);
    }

    const auto land = cda_handler->px4_land_state();
    const auto setpoint = cda_handler->px4_thrust_setpoint(now);
    const bool fresh = land && setpoint &&
        now - land->received_at <= CombinedDroneAwarenessHandler::kPx4LandStateMaxAge;
    const auto px4 = CablePushProfile::Classify(
        fresh, fresh && !land->landed && !land->maybe_landed && !land->ground_contact,
        setpoint ? setpoint->thrust_up : 0.0);
    const double acceleration = latch_push_->Update(now, px4);
    latch_push_acceleration_ = acceleration;
    if (latch_push_->pushingLost()) {
        failLatchPhase(state, "PX4 stopped applying the latch push (landed, maybe landed, ground contact or "
            "no thrust)");
        return failureReference(state, now);
    }

    // Horizontal velocity held at zero, the vertical force set by the
    // acceleration (a velocity setpoint would wind PX4's integrator up
    // against the conductor), yaw held.
    return Reference(
        {NAN, NAN, NAN},
        NAN,
        vector_t(0.0, 0.0, NAN),
        0.0,
        vector_t(NAN, NAN, acceleration),
        NAN
    );

}

Reference CableLandingManeuverServer::holdCheckReference(
    const State & state,
    std::chrono::steady_clock::time_point now
) {

    auto cda_handler = awareness_handler();

    if (!cda_handler->gripper_latched(now)) {
        failLatchPhase(state, "the latch was lost after it was confirmed (" +
            cda_handler->gripper_evidence().DescribeStatus(now) + ")");
        return failureReference(state, now);
    }

    const auto setpoint = cda_handler->px4_thrust_setpoint(now);
    if (latch_phase_ == LatchPhase::kHoldCheck && !hold_check_settling_) {
        const auto previous_stage = hold_check_.stage();
        const auto phase = hold_check_.Update(
            now, state.position()(2), state.velocity()(2), setpoint ? setpoint->thrust_up : std::nan(""));
        if (phase == CableHoldCheck::Phase::kFailed) {
            failLatchPhase(state, "cable hold check failed: " + hold_check_.failure());
            return failureReference(state, now);
        }
        if (hold_check_.stage() != previous_stage) {
            RCLCPP_INFO(
                node()->get_logger(),
                "CableLandingManeuverServer: cable hold check stage %d: %.2f x hover thrust (%.3f), sink so far "
                "%.3f m.",
                hold_check_.stage(), hold_check_.StageFraction(), hold_check_.TargetThrust(),
                hold_check_.max_sink_seen()
            );
        }
        if (phase == CableHoldCheck::Phase::kPassed) {
            latch_phase_ = LatchPhase::kPassed;
        }
    }

    const double target = setpoint
        ? CableHoldCheck::AccelerationFor(hold_check_.TargetThrust(), setpoint->thrust_up, setpoint->acceleration_up)
        : std::nan("");
    if (!std::isfinite(target)) {
        failLatchPhase(state, "cable hold check: no fresh PX4 thrust setpoint to derive the thrust reduction from");
        return failureReference(state, now);
    }
    const double acceleration = hold_check_ramp_.Step(target, now);

    if (hold_check_settling_ && !hold_check_ramp_.Reached(target) &&
        SecondsSince(hold_check_settling_since_, now) > kSettleRampTimeoutS) {
        char text[192];
        std::snprintf(text, sizeof(text),
            "the push did not ramp down to hover thrust within %.1f s (setpoint %.2f m/s^2, target %.2f m/s^2)",
            kSettleRampTimeoutS, acceleration, target);
        failLatchPhase(state, text);
        return failureReference(state, now);
    }
    if (hold_check_settling_ && hold_check_ramp_.Reached(target)) {
        // Ramped down to hover: the check (its settle stage first) starts now.
        hold_check_settling_ = false;
        hold_check_.Start(now, holdCheckConfig(), landing_hover_thrust_.value_or(std::nan("")),
            state.position()(2));
        if (hold_check_.phase() == CableHoldCheck::Phase::kFailed) {
            failLatchPhase(state, "the cable hold check cannot run: " + hold_check_.failure());
            return failureReference(state, now);
        }
        RCLCPP_INFO(
            node()->get_logger(),
            "CableLandingManeuverServer: the push is ramped down to hover thrust (%.2f m/s^2 setpoint) after %.2f s; "
            "cable hold check stage 0 (settle).",
            acceleration, SecondsSince(hold_check_settling_since_, now)
        );
    }

    return Reference(
        {NAN, NAN, NAN},
        NAN,
        vector_t(0.0, 0.0, NAN),
        0.0,
        vector_t(NAN, NAN, acceleration),
        NAN
    );

}

void CableLandingManeuverServer::failLatchPhase(const State & state, const std::string & reason) {

    if (latch_phase_ == LatchPhase::kFailed) return;
    // A push up against the conductor ramps down to hover first (the
    // continuity envelope admits no acceleration step). A reduced thrust of
    // the hold check (negative) returns to the position hold at once: the
    // vehicle may be sinking.
    const double pushing = latch_phase_ == LatchPhase::kPush ? latch_push_acceleration_
        : (latch_phase_ == LatchPhase::kHoldCheck || latch_phase_ == LatchPhase::kPassed)
            ? hold_check_ramp_.value() : std::nan("");
    latch_failure_ramping_ = std::isfinite(pushing) && pushing > 0.05;
    latch_failure_ramp_started_ = std::chrono::steady_clock::now();
    latch_failure_ramp_.Reset(latch_failure_ramping_ ? pushing : std::nan(""), latch_failure_ramp_started_);
    latch_phase_ = LatchPhase::kFailed;
    latch_phase_failure_ = reason;
    hold_check_.Fail(reason);
    // Hover where the vehicle is: never follow it down, never land.
    latch_failure_hold_ = Reference(state.position(), state.yaw());
    awareness_handler()->SetCableContact(false);
    RCLCPP_ERROR(
        node()->get_logger(),
        "CableLandingManeuverServer: %s; holding position at z=%.3f.",
        reason.c_str(), state.position()(2)
    );

}

Reference CableLandingManeuverServer::failureReference(
    const State & state,
    std::chrono::steady_clock::time_point now
) {

    if (!latch_failure_ramping_) {
        return latch_failure_hold_.CopyWithNewStamp();
    }
    const double acceleration = latch_failure_ramp_.Step(0.0, now);
    if (latch_failure_ramp_.Reached(0.0)) {
        latch_failure_ramping_ = false;
        // Hover where the vehicle is now: never follow it down, never land.
        latch_failure_hold_ = Reference(state.position(), state.yaw());
        RCLCPP_INFO(  // log: edge latch_failure_ramping_
            node()->get_logger(),
            "CableLandingManeuverServer: the push is ramped down to hover after the failed latch phase; holding "
            "position at z=%.3f.",
            state.position()(2)
        );
        return latch_failure_hold_.CopyWithNewStamp();
    }
    return Reference(
        {NAN, NAN, NAN},
        NAN,
        vector_t(0.0, 0.0, NAN),
        0.0,
        vector_t(NAN, NAN, acceleration),
        NAN
    );

}

CableHoldCheck::Config CableLandingManeuverServer::holdCheckConfig() const {

    CableHoldCheck::Config config;
    config.stages = static_cast<int>(configuration_->GetParameter(
        "/control/maneuver_controller/cable_hold_check_stages").as_int());
    config.min_thrust_fraction = configuration_->GetParameter(
        "/control/maneuver_controller/cable_hold_check_min_thrust_fraction").as_double();
    config.stage_duration_s = configuration_->GetParameter(
        "/control/maneuver_controller/cable_hold_check_stage_duration_s").as_double();
    config.final_hold_s = configuration_->GetParameter(
        "/control/maneuver_controller/cable_hold_check_final_hold_s").as_double();
    config.max_sink_m = configuration_->GetParameter(
        "/control/maneuver_controller/cable_hold_check_max_sink_m").as_double();
    config.max_sink_velocity_m_s = configuration_->GetParameter(
        "/control/maneuver_controller/cable_hold_check_max_sink_velocity_m_s").as_double();
    return config;

}
