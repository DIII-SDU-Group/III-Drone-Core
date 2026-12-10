// Cable latch confirmation and the cable hold check (flight review
// 2026-12-08, S1): the board reported CLOSED for one frame (15:23) and three
// frames (15:27) while the gripper touched the conductor without retaining
// it, and the stack commanded PX4 Land "on the cable". The frame sequences
// below are the recorded /payload/charger_gripper topics.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <vector>

#include <iii_drone_core/control/gripper_evidence.hpp>
#include <iii_drone_core/control/maneuver/cable_hold_check.hpp>
#include <iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp>

using namespace std::chrono_literals;
using iii_drone::control::GripperEvidence;
using iii_drone::control::LatchCriteria;
using iii_drone::control::maneuver::CableHoldCheck;

namespace {

using Clock = GripperEvidence::Clock;
const Clock::time_point t0{std::chrono::hours(1)};

Clock::time_point At(double seconds) {
    return t0 + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
}

LatchCriteria Criteria(int frames, double span_s, bool require_charging = false) {
    LatchCriteria criteria;
    criteria.min_frames = frames;
    criteria.min_span_s = span_s;
    criteria.require_charging = require_charging;
    criteria.min_charging_power_w = 5.0;
    criteria.charging_plateau_tolerance = 0.2;
    return criteria;
}

struct Frame {
    double t;
    bool closed;
    std::uint8_t charger = GripperEvidence::kChargerDisabled;
    double power = 0.0;
};

/** Feeds frames as the node publishes them (power, charger status, then gripper status). */
void Feed(GripperEvidence & evidence, const Frame & frame) {
    evidence.OnChargingPower(frame.power, At(frame.t) - 2ms);
    evidence.OnChargerStatus(frame.charger, At(frame.t) - 1ms);
    evidence.OnStatus(frame.closed, At(frame.t));
}

// 15:27:04.58 ... 15:27:11.58 (record 15-23-38Z), relative to 15:27:04.58.
const std::vector<Frame> kRun1 = {
    {0.0, false}, {1.0, false}, {2.0, false}, {3.0, true}, {4.0, false}, {5.0, true}, {6.0, false}, {7.0, false},
};
// 15:30:04.18 ... 15:30:10.28 (record 15-27-18Z), relative to 15:30:04.18.
const std::vector<Frame> kRun2 = {
    {0.0, false}, {1.0, true}, {2.0, true}, {3.0, true}, {4.0, false}, {5.1, false}, {6.1, false},
};
// 13:18:48.53 ... (record 13-13-04Z): a genuine latch; the charger starts one
// frame after the first CLOSED (published power is a 3-frame average).
const std::vector<Frame> kGenuine = {
    {0.0, false},
    {1.0, true},
    {1.84, true, GripperEvidence::kChargerCharging, 15.57},
    {2.84, true, GripperEvidence::kChargerCharging, 31.47},
    {3.84, true, GripperEvidence::kChargerCharging, 47.03},
    {4.84, true, GripperEvidence::kChargerCharging, 47.20},
    {5.84, true, GripperEvidence::kChargerCharging, 47.17},
};

}  // namespace

TEST(CableLatchConfirmation, CriteriaHaveFloors) {
    const auto criteria = Criteria(1, 0.2).Sanitized();
    EXPECT_EQ(criteria.min_frames, 2);
    EXPECT_DOUBLE_EQ(criteria.min_span_s, 1.5);
    const auto nan = Criteria(0, std::nan("")).Sanitized();
    EXPECT_EQ(nan.min_frames, 2);
    EXPECT_DOUBLE_EQ(nan.min_span_s, 1.5);
}

// A single CLOSED frame: never a latch, whatever the criteria (floors).
TEST(CableLatchConfirmation, ASingleFrameIsNeverALatch) {
    GripperEvidence evidence;
    evidence.SetLatchCriteria(Criteria(1, 0.0));
    Feed(evidence, {0.0, true});
    for (double t = 0.0; t <= 3.0; t += 0.1) {
        EXPECT_FALSE(evidence.Latched(At(t))) << t;
    }
}

// The 15:23 flicker (CLOSED, OPEN, CLOSED, OPEN): never a latch.
TEST(CableLatchConfirmation, TheFifteenTwentyThreeFlickerIsNeverALatch) {
    for (const auto & criteria : {Criteria(4, 2.5), Criteria(2, 1.5)}) {
        GripperEvidence evidence;
        evidence.SetLatchCriteria(criteria);
        for (const auto & frame : kRun1) {
            Feed(evidence, frame);
            for (double t = frame.t; t < frame.t + 1.0; t += 0.05) {
                EXPECT_FALSE(evidence.Latched(At(t))) << "t=" << t << " frames=" << criteria.min_frames;
            }
        }
    }
}

// The 15:27 run (three CLOSED frames over 2.0 s, then OPEN): not a latch with
// the defaults (4 over 2.5 s); with the floor criteria it is one, and the OPEN
// frame after it is a latch loss.
TEST(CableLatchConfirmation, TheFifteenTwentySevenRunAndItsLoss) {
    GripperEvidence defaults;
    defaults.SetLatchCriteria(Criteria(4, 2.5));
    GripperEvidence floors;
    floors.SetLatchCriteria(Criteria(2, 1.5));
    bool floors_latched = false;
    for (const auto & frame : kRun2) {
        Feed(defaults, frame);
        Feed(floors, frame);
        EXPECT_FALSE(defaults.Latched(At(frame.t))) << frame.t;
        if (frame.t == 3.0) {
            EXPECT_TRUE(floors.Latched(At(frame.t)));
            floors_latched = true;
        }
        if (frame.t > 3.0) {
            EXPECT_FALSE(floors.Latched(At(frame.t))) << frame.t;
        }
    }
    EXPECT_TRUE(floors_latched);
}

// Two frames 1.0 s apart: not yet 1.5 s; frames over 1.5 s: latched.
TEST(CableLatchConfirmation, NeedsBothFramesAndSpan) {
    GripperEvidence evidence;
    evidence.SetLatchCriteria(Criteria(2, 1.5));
    Feed(evidence, {0.0, true});
    Feed(evidence, {1.0, true});
    EXPECT_FALSE(evidence.Latched(At(1.0)));
    Feed(evidence, {2.0, true});
    EXPECT_TRUE(evidence.Latched(At(2.0)));
    EXPECT_EQ(evidence.ClosedRunFrames(), 3);
    EXPECT_NEAR(evidence.ClosedRunSpanS(), 2.0, 1e-6);
}

// A gap longer than the status age limit restarts the run; a stale last
// frame is no latch; after confirmation a stale status is a loss.
TEST(CableLatchConfirmation, StaleFramesAreNoLatch) {
    GripperEvidence evidence;
    evidence.SetLatchCriteria(Criteria(2, 1.5));
    Feed(evidence, {0.0, true});
    Feed(evidence, {3.0, true});  // 3 s gap: a frame may have been missed
    EXPECT_FALSE(evidence.Latched(At(3.0)));
    EXPECT_EQ(evidence.ClosedRunFrames(), 1);
    Feed(evidence, {4.0, true});
    Feed(evidence, {5.0, true});
    EXPECT_TRUE(evidence.Latched(At(5.0)));
    EXPECT_TRUE(evidence.Latched(At(7.5)));
    EXPECT_FALSE(evidence.Latched(At(7.6)));  // the board went silent: loss
    Feed(evidence, {8.0, true});              // after the gap: a new run
    EXPECT_FALSE(evidence.Latched(At(8.0)));
}

// After confirmation any OPEN frame is a latch loss, and the next CLOSED
// frames start a new run that needs the full confirmation again.
TEST(CableLatchConfirmation, AnOpenFrameAfterConfirmationIsALoss) {
    GripperEvidence evidence;
    evidence.SetLatchCriteria(Criteria(4, 2.5));
    for (int i = 0; i < 6; ++i) Feed(evidence, {static_cast<double>(i), true});
    EXPECT_TRUE(evidence.Latched(At(5.0)));
    Feed(evidence, {6.0, false});
    EXPECT_FALSE(evidence.Latched(At(6.0)));
    Feed(evidence, {7.0, true});
    Feed(evidence, {8.0, true});
    EXPECT_FALSE(evidence.Latched(At(8.0)));
}

// With require_charging the 13:18 latch is confirmed once the charger's power
// has reached its plateau, and not while it rises; both false latches never.
TEST(CableLatchConfirmation, ChargingPlateauConfirmsAGenuineLatch) {
    GripperEvidence evidence;
    evidence.SetLatchCriteria(Criteria(4, 2.5, true));
    std::vector<bool> latched;
    for (const auto & frame : kGenuine) {
        Feed(evidence, frame);
        latched.push_back(evidence.Latched(At(frame.t)));
    }
    // Frames 1.0 .. 3.84 are 4 CLOSED frames over 2.84 s, but the power
    // still rises (31.5 -> 47.0 W): not yet.
    EXPECT_FALSE(latched[4]);
    EXPECT_TRUE(latched[5]);   // 47.03 -> 47.20 W: plateau
    EXPECT_TRUE(latched[6]);

    for (const auto & run : {kRun1, kRun2}) {
        GripperEvidence false_latch;
        false_latch.SetLatchCriteria(Criteria(2, 1.5, true));
        for (const auto & frame : run) {
            Feed(false_latch, frame);
            EXPECT_FALSE(false_latch.Latched(At(frame.t))) << frame.t;
        }
    }
}

// CLOSED with the charger CHARGING but no power, or a power from before the
// CLOSED run, is not a latch; FULLY_CHARGED is accepted without power.
TEST(CableLatchConfirmation, ChargingEvidenceBelongsToTheRun) {
    GripperEvidence evidence;
    evidence.SetLatchCriteria(Criteria(2, 1.5, true));
    Feed(evidence, {0.0, false, GripperEvidence::kChargerCharging, 40.0});
    Feed(evidence, {1.0, true, GripperEvidence::kChargerCharging, 40.0});
    Feed(evidence, {2.0, true, GripperEvidence::kChargerCharging, 2.0});
    Feed(evidence, {3.0, true, GripperEvidence::kChargerCharging, 2.0});
    EXPECT_FALSE(evidence.Latched(At(3.0)));
    EXPECT_NE(evidence.ChargingRefusal(At(3.0)), "");

    GripperEvidence full;
    full.SetLatchCriteria(Criteria(2, 1.5, true));
    Feed(full, {0.0, true, GripperEvidence::kChargerFullyCharged, 0.0});
    Feed(full, {1.0, true, GripperEvidence::kChargerFullyCharged, 0.0});
    Feed(full, {2.0, true, GripperEvidence::kChargerFullyCharged, 0.0});
    EXPECT_TRUE(full.Latched(At(2.0)));
}

// A release is two consecutive fresh OPEN frames over a board period.
TEST(CableLatchConfirmation, ReleaseNeedsTwoOpenFrames) {
    GripperEvidence evidence;
    for (int i = 0; i < 5; ++i) Feed(evidence, {static_cast<double>(i), true});
    Feed(evidence, {5.0, false});
    EXPECT_TRUE(evidence.FreshOpen(At(5.0)));
    EXPECT_FALSE(evidence.ReleaseConfirmed(At(5.0)));
    Feed(evidence, {6.0, false});
    EXPECT_TRUE(evidence.ReleaseConfirmed(At(6.0)));
    EXPECT_FALSE(evidence.ReleaseConfirmed(At(8.6)));
    Feed(evidence, {7.0, true});
    EXPECT_FALSE(evidence.ReleaseConfirmed(At(7.0)));
}

/*****************************************************************************/
// Cable hold check
/*****************************************************************************/

namespace {

constexpr double kHover = 0.43;  // 2026-12-08 hover thrust (MPC_THR_HOVER 0.45)

CableHoldCheck::Config HoldConfig() {
    return CableHoldCheck::Config{};  // 4 stages to 0.8, 0.5 s, final 1.0 s, 5 cm, 0.15 m/s
}

/**
 * Runs the check against a simple vertical model: free = the aircraft's
 * weight is carried only by its thrust; held = the conductor carries the
 * rest (with a compliance of compliance_m per unit of hover weight).
 */
CableHoldCheck::Phase RunHoldCheck(bool held, double compliance_m = 0.0, bool px4_reduces = true,
                          double * sink_out = nullptr) {
    CableHoldCheck check;
    const double z_start = 18.3;
    check.Start(t0, HoldConfig(), kHover, z_start);
    double z = z_start;
    double vz = 0.0;
    const double dt = 0.02;
    for (double t = 0.0; t < 10.0; t += dt) {
        const double target = check.TargetThrust();
        const double thrust = px4_reduces ? target : kHover * 1.0;
        if (held) {
            z = z_start - compliance_m * (1.0 - thrust / kHover);
            vz = 0.0;
        } else {
            const double acceleration = 9.80665 * (thrust / kHover - 1.0);
            vz += acceleration * dt;
            z += vz * dt;
        }
        const auto phase = check.Update(At(t), z, vz, thrust);
        if (phase != CableHoldCheck::Phase::kRunning) {
            if (sink_out) *sink_out = check.max_sink_seen();
            return phase;
        }
    }
    return check.phase();
}

}  // namespace

TEST(CableHoldCheck, PassesWhenTheConductorCarriesTheAircraft) {
    EXPECT_EQ(RunHoldCheck(true), CableHoldCheck::Phase::kPassed);
    // A compliant conductor (2 cm at 20 % of the weight) still passes.
    EXPECT_EQ(RunHoldCheck(true, 0.10), CableHoldCheck::Phase::kPassed);
}

TEST(CableHoldCheck, FailsWithinCentimetresWhenNothingCarriesTheAircraft) {
    double sink = 0.0;
    EXPECT_EQ(RunHoldCheck(false, 0.0, true, &sink), CableHoldCheck::Phase::kFailed);
    EXPECT_LE(sink, 0.05);
}

TEST(CableHoldCheck, FailsWhenPx4DoesNotReduceThrust) {
    CableHoldCheck check;
    check.Start(t0, HoldConfig(), kHover, 18.3);
    CableHoldCheck::Phase phase = CableHoldCheck::Phase::kRunning;
    for (double t = 0.0; t < 5.0 && phase == CableHoldCheck::Phase::kRunning; t += 0.02) {
        phase = check.Update(At(t), 18.3, 0.0, kHover);  // PX4 stays at hover thrust
    }
    EXPECT_EQ(phase, CableHoldCheck::Phase::kFailed);
    EXPECT_NE(check.failure().find("thrust reduction was not applied"), std::string::npos);
}

TEST(CableHoldCheck, NeedsAMeasuredHoverThrust) {
    CableHoldCheck check;
    check.Start(t0, HoldConfig(), std::nan(""), 18.3);
    EXPECT_EQ(check.phase(), CableHoldCheck::Phase::kFailed);
    CableHoldCheck low;
    low.Start(t0, HoldConfig(), 0.01, 18.3);
    EXPECT_EQ(low.phase(), CableHoldCheck::Phase::kFailed);
}

TEST(CableHoldCheck, AFastSinkFailsBeforeTheDistanceLimit) {
    CableHoldCheck check;
    check.Start(t0, HoldConfig(), kHover, 18.3);
    // Settle (0.5 s) at hover, then a sink at 0.2 m/s with no distance yet.
    for (double t = 0.0; t <= 0.52; t += 0.02) check.Update(At(t), 18.3, 0.0, kHover);
    ASSERT_EQ(check.stage(), 1);
    EXPECT_EQ(check.Update(At(0.54), 18.3, -0.2, 0.41), CableHoldCheck::Phase::kRunning);
    EXPECT_EQ(check.Update(At(0.60), 18.3, -0.2, 0.41), CableHoldCheck::Phase::kRunning);
    EXPECT_EQ(check.Update(At(0.66), 18.3, -0.2, 0.41), CableHoldCheck::Phase::kFailed);
}

TEST(CableHoldCheck, StagesAndAcceleration) {
    CableHoldCheck check;
    check.Start(t0, HoldConfig(), kHover, 18.3);
    EXPECT_DOUBLE_EQ(check.StageFraction(), 1.0);
    for (double t = 0.0; t <= 0.52; t += 0.02) check.Update(At(t), 18.3, 0.0, kHover);
    EXPECT_NEAR(check.StageFraction(), 0.95, 1e-9);
    EXPECT_NEAR(check.TargetThrust(), 0.95 * kHover, 1e-9);
    // PX4 hovering at 0.45 (its own estimate): 0.8 x 0.43 needs a = g (0.344 / 0.45 - 1).
    EXPECT_NEAR(CableHoldCheck::AccelerationFor(0.344, 0.45, 0.0), 9.80665 * (0.344 / 0.45 - 1.0), 1e-9);
    // PX4 at thrust 0.5 with a = +1.0: its hover is 0.5 / (1 + 1/g).
    const double px4_hover = 0.5 / (1.0 + 1.0 / 9.80665);
    EXPECT_NEAR(CableHoldCheck::AccelerationFor(0.4, 0.5, 1.0), 9.80665 * (0.4 / px4_hover - 1.0), 1e-9);
    EXPECT_TRUE(std::isnan(CableHoldCheck::AccelerationFor(0.4, std::nan(""), 0.0)));
}

TEST(CableHoldCheck, ExternalFailEndsIt) {
    CableHoldCheck check;
    check.Start(t0, HoldConfig(), kHover, 18.3);
    check.Fail("latch lost");
    EXPECT_EQ(check.phase(), CableHoldCheck::Phase::kFailed);
    EXPECT_EQ(check.Update(At(0.1), 18.3, 0.0, kHover), CableHoldCheck::Phase::kFailed);
}

namespace {

using iii_drone::control::Reference;
using iii_drone::control::maneuver::ManeuverReferenceSafetyConfig;
using iii_drone::control::maneuver::ManeuverReferenceSafetyDecision;
using iii_drone::control::maneuver::ManeuverReferenceSafetyGuard;

/** The latch phases' reference: horizontal velocity zero, vertical acceleration a. */
Reference PushReference(double acceleration) {
    return Reference(
        {NAN, NAN, NAN}, NAN, {0.0, 0.0, NAN}, 0.0, {NAN, NAN, acceleration}, NAN);
}

}  // namespace

// 2026-12-10 (SIM, integration): the step from the latch push (2.94 m/s^2)
// to the hold check's settle stage in one reference violated the mission
// executor's reference continuity envelope; the executor began its bounded
// reference-loss stop and every landing aborted after "latch confirmed".
TEST(CableHoldCheck, AStepFromThePushViolatesTheContinuityEnvelope) {
    ManeuverReferenceSafetyGuard guard{ManeuverReferenceSafetyConfig{}};
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    ASSERT_EQ(guard.observeReference(PushReference(2.94), start).decision, ManeuverReferenceSafetyDecision::ACCEPT);
    EXPECT_NE(guard.observeReference(PushReference(-0.17), start + 50ms).decision,
        ManeuverReferenceSafetyDecision::ACCEPT);
}

TEST(CableHoldCheck, TheRampFromThePushStaysInsideTheContinuityEnvelope) {
    for (const auto period : {20ms, 50ms, 100ms, 250ms}) {
        ManeuverReferenceSafetyGuard guard{ManeuverReferenceSafetyConfig{}};
        const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
        CableHoldCheck::AccelerationRamp ramp;
        ASSERT_EQ(guard.observeReference(PushReference(2.94), start).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
        ramp.Reset(2.94, At(0.0));
        // Settle at hover (about -0.17 from PX4's drifted estimate), then the
        // four stages down to 0.8 x hover thrust (about -2.1 m/s^2).
        const std::vector<double> targets = {-0.17, -0.66, -1.15, -1.64, -2.13};
        auto received = start;
        double t = 0.0;
        for (const double target : targets) {
            for (int tick = 0; tick < 40; ++tick) {
                t += std::chrono::duration<double>(period).count();
                received += period;
                const double setpoint = ramp.Step(target, At(t));
                const auto evaluation = guard.observeReference(PushReference(setpoint), received);
                ASSERT_EQ(evaluation.decision, ManeuverReferenceSafetyDecision::ACCEPT)
                    << "period " << period.count() << " ms, setpoint " << setpoint << ": " << evaluation.reason;
            }
            EXPECT_TRUE(ramp.Reached(target));
        }
    }
}

TEST(CableHoldCheck, TheRampReachesHoverQuicklyAndPassesNanThrough) {
    CableHoldCheck::AccelerationRamp ramp;
    ramp.Reset(2.94, At(0.0));
    double t = 0.0;
    while (!ramp.Reached(-0.17) && t < 5.0) {
        t += 0.02;
        ramp.Step(-0.17, At(t));
    }
    EXPECT_LT(t, 1.0);
    EXPECT_TRUE(std::isnan(ramp.Step(std::nan(""), At(t + 0.02))));
    // Without a previous setpoint the ramp starts at the target.
    CableHoldCheck::AccelerationRamp fresh;
    EXPECT_DOUBLE_EQ(fresh.Step(-0.5, At(0.0)), -0.5);
}
