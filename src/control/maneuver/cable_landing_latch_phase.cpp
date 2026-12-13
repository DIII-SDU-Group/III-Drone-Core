/*****************************************************************************/
// The end of a cable landing: the latch push, the latch confirmation, the
// cable hold check and the pre-failure CLOSED re-check (2026-12-08 false cable
// landings, flight review S1; the cable landing rework agreed 2026-12-11).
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

/** With the CLOSED window, a CLOSED run still building gets this long after the push timeout. */
constexpr double kPushConfirmationGraceS = 3.0;
/**
 * The push must ramp down to hover within the ramp's own duration plus this
 * margin (at least kMinSettleRampTimeoutS) before the hold check starts.
 * The hover target is not known before the ramp (it follows PX4's thrust
 * setpoint); kSettleTargetAllowanceM_s2 covers its distance from zero.
 */
constexpr double kMinSettleRampTimeoutS = 3.0;
constexpr double kSettleRampMarginS = 1.5;
constexpr double kSettleTargetAllowanceM_s2 = 1.0;
/** hasFailed waits for the ramp after a failure this long past its duration. */
constexpr double kFailureRampMarginS = 1.0;

/** How long the CLOSED re-check waits for a board frame after contact (read at use). */
constexpr const char * kBoardFreshFrameWaitParameter = "/control/maneuver_controller/cable_landing_board_fresh_frame_wait_s";

double SecondsSince(std::chrono::steady_clock::time_point then, std::chrono::steady_clock::time_point now) {
    return std::chrono::duration<double>(now - then).count();
}

/** A reference that commands a vertical acceleration, holds horizontal velocity at zero and yaw. */
Reference AccelerationReference(double acceleration) {
    return Reference(
        {NAN, NAN, NAN},
        NAN,
        vector_t(0.0, 0.0, NAN),
        0.0,
        vector_t(NAN, NAN, acceleration),
        NAN
    );
}

}  // namespace

CableLandingManeuverServer::LandingParams CableLandingManeuverServer::readLandingParams() const {

    const std::string prefix = "/control/maneuver_controller/";
    const auto landing_parameter = [this, &prefix](const char * name) {
        return configuration_->GetParameter(prefix + name);
    };

    LandingParams params;
    params.capture_z = landing_parameter("cable_landing_gripper_capture_z").as_double();
    params.stall.velocity_fraction = landing_parameter("cable_landing_stall_velocity_fraction").as_double();
    params.stall.min_commanded_ascent = landing_parameter("cable_landing_stall_min_commanded_ascent").as_double();
    params.stall.hold_s = landing_parameter("cable_landing_stall_hold_s").as_double();
    params.push_thrust_over_hover = landing_parameter("cable_push_thrust_over_hover").as_double();
    params.push_max_thrust = landing_parameter("cable_push_max_thrust").as_double();
    params.push_limits.takeoff_request_acceleration_m_s2 = landing_parameter("cable_push_takeoff_request_acceleration").as_double();
    params.push_limits.jerk_m_s3 = landing_parameter("cable_push_jerk").as_double();
    params.latch_push_timeout_s = landing_parameter("cable_landing_latch_push_timeout_s").as_double();
    params.push_limits.start_timeout = std::chrono::duration<double>(params.latch_push_timeout_s);
    params.latch_min_push_s = landing_parameter("cable_latch_min_push_s").as_double();
    params.rise_guard.contact_allowance_m = landing_parameter("cable_push_rise_guard_contact_allowance_m").as_double();
    params.rise_guard.max_rise_velocity_m_s = landing_parameter("cable_push_rise_guard_max_rise_velocity_m_s").as_double();
    params.rise_guard.max_rise_m = landing_parameter("cable_push_rise_guard_max_rise_m").as_double();
    params.hold_check.stages = static_cast<int>(landing_parameter("cable_hold_check_stages").as_int());
    params.hold_check.min_thrust_fraction = landing_parameter("cable_hold_check_min_thrust_fraction").as_double();
    params.hold_check.stage_duration_s = landing_parameter("cable_hold_check_stage_duration_s").as_double();
    params.hold_check.final_hold_s = landing_parameter("cable_hold_check_final_hold_s").as_double();
    params.hold_check.max_sink_m = landing_parameter("cable_hold_check_max_sink_m").as_double();
    params.hold_check.max_sink_velocity_m_s = landing_parameter("cable_hold_check_max_sink_velocity_m_s").as_double();
    params.hold_check_max_reentries = static_cast<int>(landing_parameter("cable_hold_check_max_reentries").as_int());
    params.latch_criteria = LatchCriteriaFrom(*configuration_).Sanitized();
    // The executor compares only every fourth or fifth reference: every
    // acceleration ramp of the landing stays within what its envelope admits
    // at that sampling (W7 6.4, 2026-12-11).
    params.continuity_ramp_jerk_m_s3 = ReferenceContinuityRamp::MaxAccelerationJerk(*configuration_);
    params.push_limits.jerk_m_s3 = std::min(params.push_limits.jerk_m_s3, params.continuity_ramp_jerk_m_s3);
    return params;

}

CableLandingManeuverServer::LandingParams CableLandingManeuverServer::landingParams() const {
    std::lock_guard<std::mutex> lock(landing_params_mutex_);
    return landing_params_;
}

Reference CableLandingManeuverServer::computeReference(const State & state) {

    if (!configuration_->GetParameter("/control/maneuver_controller/use_gripper_status_condition").as_bool()) {
        return computeApproachReference(state);
    }

    const auto now = vehicle_now();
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

    // A failure hasFailed found from contact on (the V gate, the target
    // lost, the gripper no longer commanded CLOSE) ends the push through the
    // latch phase's own path: ramped down to hover, then the CLOSED re-check.
    if (routed_failure_) {
        const std::string reason = *routed_failure_;
        const std::string code = routed_failure_code_;
        const bool recheck = routed_failure_recheck_;
        routed_failure_.reset();
        switch (latch_phase_) {
            case LatchPhase::kPush:
            case LatchPhase::kHoldCheck:
            case LatchPhase::kPassed:
                if (!recheck) {
                    failLatchPhase(state, reason, code);
                    return failureReference(state, now);
                }
                return recheckOrFail(state, now, latchPhaseAcceleration(), reason, code);
            default:
                break;  // a re-check under way, or failed already: it decides
        }
    }

    switch (latch_phase_) {
        case LatchPhase::kApproach: {
            // Any fresh CLOSED frame, anywhere, starts the push (no distance
            // gate): descending never closes the gripper, so a CLOSED during
            // the climb is contact.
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
        case LatchPhase::kRecheckWait:
            return recheckWaitReference(state, now);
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

    const LandingParams params = landingParams();

    // The gripper at capture height (the frozen conductor estimate at the
    // gripper): the conductor is in the gripper.
    iii_drone::types::vector_t conductor_in_gripper;
    if (getTargetPointInCableGripperFrame(conductor_in_gripper) &&
        detail::ConductorEstimateShouldFreeze(conductor_in_gripper, params.capture_z)) {
        startLatchPush(state, now, "the gripper reached capture height");
        return true;
    }

    // The climb stalls near the conductor: the gripper presses against it
    // (2026-12-08 15:27: the estimate was 0.34 m off at contact).
    if (!latch_stall_.Update(now, params.stall, approach_reference.velocity()(2), state.velocity()(2),
            nearLockedConductor())) {
        return false;
    }
    startLatchPush(state, now, "the climb stalled near the conductor");
    return true;

}

void CableLandingManeuverServer::startLatchPush(
    const State & state,
    std::chrono::steady_clock::time_point now,
    const char * cause
) {

    auto cda_handler = awareness_handler();
    const LandingParams params = landingParams();
    const double ratio = params.push_thrust_over_hover;
    const double max_thrust = params.push_max_thrust;
    const CablePushProfile::Limits limits = params.push_limits;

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
    latch_push_rise_guard_ = CablePushRiseGuard(params.rise_guard);
    CableLatchPush::Config sequence;
    sequence.push_timeout_s = params.latch_push_timeout_s;
    sequence.min_push_s = params.latch_min_push_s;
    sequence.confirmation_grace_s = params.latch_criteria.use_window
        ? params.latch_criteria.min_span_s + kPushConfirmationGraceS : 0.0;
    latch_push_sequence_.Start(now, sequence);
    latch_push_started_at_ = now;
    latch_push_cause_ = cause;
    latch_phase_ = LatchPhase::kPush;
    cda_handler->SetCableContact(true);

    RCLCPP_INFO(
        node()->get_logger(),
        "CableLandingManeuverServer: contact (%s) at z=%.3f: pushing up at %.2f m/s^2 (%.2f x hover thrust %s, "
        "cap %.2f, ramped at %.2f m/s^3); on a latch (%s) for at least %.1f s after the first CLOSED frame, at most "
        "%.1f s without one; %s; from here the V gate, the rise guard and the latch decide (the approach's motion "
        "margins no longer apply).",
        cause, state.position()(2), target, ratio,
        landing_hover_thrust_ ? std::to_string(*landing_hover_thrust_).c_str() : "not measured",
        max_thrust, limits.jerk_m_s3,
        params.latch_criteria.use_window ? "the CLOSED window" : "the first CLOSED frame",
        params.latch_min_push_s, params.latch_push_timeout_s,
        cda_handler->gripper_evidence().DescribeStatus(now).c_str()
    );

}

Reference CableLandingManeuverServer::latchPushReference(
    const State & state,
    std::chrono::steady_clock::time_point now
) {

    auto cda_handler = awareness_handler();
    const auto evidence = cda_handler->gripper_evidence();

    const auto land = cda_handler->px4_land_state();
    const auto setpoint = cda_handler->px4_thrust_setpoint(now);
    const bool fresh = land && setpoint &&
        now - land->received_at <= CombinedDroneAwarenessHandler::kPx4LandStateMaxAge;
    const auto px4 = CablePushProfile::Classify(
        fresh, fresh && !land->landed && !land->maybe_landed && !land->ground_contact,
        setpoint ? setpoint->thrust_up : 0.0);
    latch_push_acceleration_ = latch_push_->Update(now, px4);

    const bool rise_tripped = latch_push_rise_guard_.Update(now, state.position()(2), state.velocity()(2));
    const bool was_latched = latch_push_sequence_.latched();
    const auto decision = latch_push_sequence_.Update(
        now, evidence.ClosedFrameFresh(now), evidence.Latched(now), rise_tripped, latch_push_->pushingLost());
    if (!was_latched && latch_push_sequence_.latched()) {
        RCLCPP_INFO(
            node()->get_logger(),
            "CableLandingManeuverServer: latch confirmed (%s) after %.1f s of push; pushing on until %.1f s after "
            "the first CLOSED frame.",
            evidence.DescribeStatus(now).c_str(), SecondsSince(latch_push_started_at_, now),
            latch_push_sequence_.config().min_push_s
        );
    }

    char text[640];
    switch (decision) {
        case CableLatchPush::Decision::kHoldCheck:
            if (rise_tripped) {
                std::snprintf(text, sizeof(text), "%s (%.2f m/s, %.2f m above the push start)",
                    latch_push_sequence_.reason().c_str(), latch_push_rise_guard_.trip_vz(),
                    latch_push_rise_guard_.trip_rise());
            } else {
                std::snprintf(text, sizeof(text), "%s (%.1f s after the first CLOSED frame)",
                    latch_push_sequence_.reason().c_str(), latch_push_sequence_.SinceFirstClosedS(now));
            }
            return startHoldCheck(state, now, latch_push_acceleration_, text);
        case CableLatchPush::Decision::kRecheck:
            if (rise_tripped) {
                std::snprintf(text, sizeof(text), "%s (%.2f m/s, %.2f m above the push start, after %.1f s of push)",
                    latch_push_sequence_.reason().c_str(), latch_push_rise_guard_.trip_vz(),
                    latch_push_rise_guard_.trip_rise(), latch_push_sequence_.ElapsedS(now));
            } else {
                std::snprintf(text, sizeof(text), "%s (after %.1f s of push, timeout %.1f s)",
                    latch_push_sequence_.reason().c_str(), latch_push_sequence_.ElapsedS(now),
                    latch_push_sequence_.config().push_timeout_s);
            }
            return recheckOrFail(state, now, latch_push_acceleration_, text);
        case CableLatchPush::Decision::kPush:
        default:
            break;
    }

    // Horizontal velocity held at zero, the vertical force set by the
    // acceleration (a velocity setpoint would wind PX4's integrator up
    // against the conductor), yaw held.
    return AccelerationReference(latch_push_acceleration_);

}

Reference CableLandingManeuverServer::startHoldCheck(
    const State & state,
    std::chrono::steady_clock::time_point now,
    double from_acceleration,
    const std::string & cause
) {

    const LandingParams params = landingParams();
    hold_check_ = CableHoldCheck();
    hold_check_.Start(now, params.hold_check, landing_hover_thrust_.value_or(std::nan("")), state.position()(2));
    if (hold_check_.phase() == CableHoldCheck::Phase::kFailed) {
        // Not a failure the gripper's state changes: no re-check.
        failLatchPhase(state, cause + "; the cable hold check cannot run: " + hold_check_.failure());
        return failureReference(state, now);
    }
    latch_phase_ = LatchPhase::kHoldCheck;
    // The push is ramped down to hover first (the reference continuity
    // envelope admits no step); the check starts when it is there. It holds
    // on the board state and the sink alone: the references are
    // acceleration-only, nothing here needs the conductor in view.
    hold_check_ramp_.Reset(from_acceleration, now, params.continuity_ramp_jerk_m_s3);
    hold_check_settling_ = true;
    hold_check_settling_since_ = now;
    hold_check_settling_timeout_s_ = std::max(kMinSettleRampTimeoutS,
        hold_check_ramp_.DurationS(std::isfinite(from_acceleration) ? std::abs(from_acceleration) : 0.0,
            -kSettleTargetAllowanceM_s2) + kSettleRampMarginS);
    RCLCPP_INFO(
        node()->get_logger(),
        "CableLandingManeuverServer: %s; verifying that the conductor carries the aircraft (ramped down to hover at "
        "%.2f m/s^3, then a staged thrust reduction from hover thrust %.3f, sink limits %.2f m and %.2f m/s).",
        cause.c_str(), hold_check_ramp_.jerk(), hold_check_.hover_thrust(), params.hold_check.max_sink_m,
        params.hold_check.max_sink_velocity_m_s
    );
    return holdCheckReference(state, now);

}

Reference CableLandingManeuverServer::recheckOrFail(
    const State & state,
    std::chrono::steady_clock::time_point now,
    double from_acceleration,
    const std::string & reason,
    const std::string & code
) {

    // The board reports at 1 Hz: a last frame from before contact says
    // nothing about a latch since. Wait (the push ramped down to hover) for
    // the next one before judging the gripper (soak-4b S018).
    const auto evidence = awareness_handler()->gripper_evidence();
    const auto last_frame = evidence.LastStatusAt();
    const bool frame_since_contact = last_frame && *last_frame > latch_push_started_at_;
    if (latch_phase_ != LatchPhase::kApproach &&
        detail::RecheckAwaitsFreshFrame(frame_since_contact, evidence.ClosedFrameFresh(now))) {
        recheck_wait_reason_ = reason;
        recheck_wait_code_ = code;
        recheck_wait_since_ = now;
        recheck_wait_ramp_.Reset(std::isfinite(from_acceleration) ? from_acceleration : 0.0, now,
            landingParams().continuity_ramp_jerk_m_s3);
        latch_phase_ = LatchPhase::kRecheckWait;
        RCLCPP_WARN(
            node()->get_logger(),
            "CableLandingManeuverServer: %s; the board has sent no frame since contact %.2f s ago (%s): ramping the "
            "push down to hover and waiting up to %.1f s for its next frame before the CLOSED re-check.",
            reason.c_str(), SecondsSince(latch_push_started_at_, now), evidence.DescribeStatus(now).c_str(),
            configuration_->GetParameter(kBoardFreshFrameWaitParameter).as_double()
        );
        return recheckWaitReference(state, now);
    }
    return decideRecheck(state, now, from_acceleration, reason, code);

}

Reference CableLandingManeuverServer::recheckWaitReference(
    const State & state,
    std::chrono::steady_clock::time_point now
) {

    const auto evidence = awareness_handler()->gripper_evidence();
    const auto last_frame = evidence.LastStatusAt();
    const bool frame_since_contact = last_frame && *last_frame > latch_push_started_at_;
    const double waited = SecondsSince(recheck_wait_since_, now);
    const double acceleration = recheck_wait_ramp_.Step(0.0, now);
    // Read at use, every tick of the wait.
    const double wait_s = configuration_->GetParameter(kBoardFreshFrameWaitParameter).as_double();
    char text[160];
    switch (detail::RecheckWaitDecision(frame_since_contact, waited, wait_s)) {
        case detail::RecheckWait::kDecide:
            std::snprintf(text, sizeof(text), "; the board's next frame came %.2f s later", waited);
            return decideRecheck(state, now, acceleration, recheck_wait_reason_ + text, recheck_wait_code_);
        case detail::RecheckWait::kBoardSilent:
            std::snprintf(text, sizeof(text), "; no board frame since contact within %.1f s (a silent board)",
                wait_s);
            // A routed failure keeps its own code; otherwise the gripper's
            // state is unknown: GRIPPER_NOT_READY.
            return decideRecheck(state, now, acceleration, recheck_wait_reason_ + text,
                recheck_wait_code_.empty() ? std::string(iii_drone::control::maneuver::ReasonCode::GRIPPER_NOT_READY)
                                           : recheck_wait_code_);
        case detail::RecheckWait::kWait:
        default:
            return AccelerationReference(acceleration);
    }

}

Reference CableLandingManeuverServer::decideRecheck(
    const State & state,
    std::chrono::steady_clock::time_point now,
    double from_acceleration,
    const std::string & reason,
    const std::string & code
) {

    const auto evidence = awareness_handler()->gripper_evidence();
    // A gripper no longer commanded CLOSE never goes back into the hold check.
    const bool closed = evidence.ClosedFrameFresh(now) && !evidence.CommandedNotClose(now);
    if (hold_check_reentries_.TryReenter(closed)) {
        RCLCPP_WARN(
            node()->get_logger(),
            "CableLandingManeuverServer: %s; the gripper still reports CLOSED (%s): restarting from the cable hold "
            "check (re-entry %d of %d).",
            reason.c_str(), evidence.DescribeStatus(now).c_str(), hold_check_reentries_.used(),
            hold_check_reentries_.max()
        );
        char cause[96];
        std::snprintf(cause, sizeof(cause), "hold check re-entry %d of %d",
            hold_check_reentries_.used(), hold_check_reentries_.max());
        return startHoldCheck(state, now, from_acceleration, cause);
    }

    char suffix[96];
    if (closed) {
        std::snprintf(suffix, sizeof(suffix),
            "; the gripper still reports CLOSED, but the hold check was restarted %d time(s) already",
            hold_check_reentries_.used());
    } else if (evidence.CommandedNotClose(now)) {
        std::snprintf(suffix, sizeof(suffix), "; the gripper is no longer commanded CLOSE");
    } else {
        std::snprintf(suffix, sizeof(suffix), "; the gripper does not report CLOSED");
    }
    failLatchPhase(state, reason + suffix + " (" + evidence.DescribeStatus(now) + ")", code);
    return failureReference(state, now);

}

double CableLandingManeuverServer::latchPhaseAcceleration() const {
    if (latch_phase_ == LatchPhase::kPush) return latch_push_acceleration_;
    if (latch_phase_ == LatchPhase::kRecheckWait) return recheck_wait_ramp_.value();
    if (latch_phase_ == LatchPhase::kHoldCheck || latch_phase_ == LatchPhase::kPassed) {
        return hold_check_ramp_.value();
    }
    return std::nan("");
}

Reference CableLandingManeuverServer::holdCheckReference(
    const State & state,
    std::chrono::steady_clock::time_point now
) {

    auto cda_handler = awareness_handler();

    // The check passes only while the gripper still reports CLOSED: any OPEN
    // frame (or a silent board) fails it.
    {
        const auto evidence = cda_handler->gripper_evidence();
        if (!evidence.ClosedFrameFresh(now)) {
            return recheckOrFail(state, now, hold_check_ramp_.value(),
                "the gripper no longer reports CLOSED during the cable hold check");
        }
    }

    const auto setpoint = cda_handler->px4_thrust_setpoint(now);
    if (latch_phase_ == LatchPhase::kHoldCheck && !hold_check_settling_) {
        const auto previous_stage = hold_check_.stage();
        const auto phase = hold_check_.Update(
            now, state.position()(2), state.velocity()(2), setpoint ? setpoint->thrust_up : std::nan(""));
        if (phase == CableHoldCheck::Phase::kFailed) {
            return recheckOrFail(state, now, hold_check_ramp_.value(),
                "cable hold check failed: " + hold_check_.failure());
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
        return recheckOrFail(state, now, hold_check_ramp_.value(),
            "cable hold check: no fresh PX4 thrust setpoint to derive the thrust reduction from");
    }
    const double acceleration = hold_check_ramp_.Step(target, now);

    if (hold_check_settling_ && !hold_check_ramp_.Reached(target) &&
        SecondsSince(hold_check_settling_since_, now) > hold_check_settling_timeout_s_) {
        char text[192];
        std::snprintf(text, sizeof(text),
            "the push did not ramp down to hover thrust within %.1f s (setpoint %.2f m/s^2, target %.2f m/s^2)",
            hold_check_settling_timeout_s_, acceleration, target);
        return recheckOrFail(state, now, acceleration, text);
    }
    if (hold_check_settling_ && hold_check_ramp_.Reached(target)) {
        // Ramped down to hover: the check (its settle stage first) starts now.
        hold_check_settling_ = false;
        hold_check_.Start(now, landingParams().hold_check, landing_hover_thrust_.value_or(std::nan("")),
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

    return AccelerationReference(acceleration);

}

void CableLandingManeuverServer::failLatchPhase(
    const State & state, const std::string & reason, const std::string & code) {

    if (latch_phase_ == LatchPhase::kFailed) return;
    latch_phase_failure_code_ = code.empty()
        ? std::string(iii_drone::control::maneuver::ReasonCode::MANEUVER_FAILED) : code;
    // A push up against the conductor ramps down to hover first (the
    // continuity envelope admits no acceleration step). A reduced thrust of
    // the hold check (negative) returns to the position hold at once: the
    // vehicle may be sinking.
    const double pushing = latchPhaseAcceleration();
    latch_failure_ramping_ = std::isfinite(pushing) && pushing > 0.05;
    latch_failure_ramp_started_ = vehicle_now();
    latch_failure_ramp_.Reset(latch_failure_ramping_ ? pushing : std::nan(""), latch_failure_ramp_started_,
        landingParams().continuity_ramp_jerk_m_s3);
    latch_failure_ramp_timeout_s_ =
        latch_failure_ramp_.DurationS(latch_failure_ramping_ ? pushing : 0.0, 0.0) + kFailureRampMarginS;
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
    return AccelerationReference(acceleration);

}
