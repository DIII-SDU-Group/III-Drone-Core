// Cable latch confirmation and the cable hold check (flight review
// 2026-12-08, S1): the board reported CLOSED for one frame (15:23) and three
// frames (15:27) while the gripper touched the conductor without retaining
// it, and the stack commanded PX4 Land "on the cable". The frame sequences
// below are the recorded /payload/charger_gripper topics. Since the cable
// landing rework (2026-12-11) the latch is the board's CLOSED flag only: the
// first fresh CLOSED frame, or with cable_latch_use_closed_window a window;
// the landing keeps pushing and verifies the hold instead.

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

/** The CLOSED window (cable_latch_use_closed_window true). */
LatchCriteria Criteria(int frames, double span_s) {
    LatchCriteria criteria;
    criteria.use_window = true;
    criteria.min_frames = frames;
    criteria.min_span_s = span_s;
    return criteria;
}

/** The default rule: the first fresh CLOSED frame is a latch. */
LatchCriteria FirstClosed() {
    return LatchCriteria{};
}

struct Frame {
    double t;
    bool closed;
};

void Feed(GripperEvidence & evidence, const Frame & frame) {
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

// The default rule (cable_latch_use_closed_window false): the first fresh
// CLOSED frame confirms the latch; it lasts while the frames stay CLOSED and
// fresh.
TEST(CableLatchConfirmation, WithoutTheWindowTheFirstClosedFrameIsALatch) {
    GripperEvidence evidence;
    EXPECT_FALSE(evidence.latch_criteria().use_window) << "the default";
    Feed(evidence, {0.0, false});
    EXPECT_FALSE(evidence.Latched(At(0.0)));
    Feed(evidence, {1.0, true});
    EXPECT_TRUE(evidence.Latched(At(1.0)));
    EXPECT_FALSE(evidence.LatchPending(At(1.0)));
    EXPECT_TRUE(evidence.Latched(At(3.5)));
    EXPECT_FALSE(evidence.Latched(At(3.6))) << "stale: a loss";
    Feed(evidence, {4.0, true});
    EXPECT_TRUE(evidence.Latched(At(4.0))) << "a new run, again its first frame";
}

// The W9 SIM faults (fault_false_latch flicker:1010 and flicker:1110):
// without the window every CLOSED frame is a latch and every OPEN after it a
// loss; the landing's minimum push and hold check judge it. With the window
// neither pattern is ever a latch.
TEST(CableLatchConfirmation, TheFlickersWithAndWithoutTheWindow) {
    const std::vector<std::vector<bool>> patterns = {
        {true, false, true, false, true, false},
        {true, true, true, false, true, true, true, false},
    };
    for (const auto & pattern : patterns) {
        GripperEvidence first_closed;
        first_closed.SetLatchCriteria(FirstClosed());
        GripperEvidence window;
        window.SetLatchCriteria(Criteria(4, 2.5));
        for (std::size_t i = 0; i < pattern.size(); ++i) {
            const Frame frame{static_cast<double>(i), pattern[i]};
            Feed(first_closed, frame);
            Feed(window, frame);
            EXPECT_EQ(first_closed.Latched(At(frame.t)), pattern[i]) << i;
            EXPECT_FALSE(window.Latched(At(frame.t))) << i;
            EXPECT_EQ(window.LatchPending(At(frame.t)), pattern[i]) << i;
        }
    }
}

// The criteria are read from their source when a CLOSED run begins: a run
// keeps the rule it started with, the next run takes the current one
// (runtime-editable parameters, read at the start of each run).
TEST(CableLatchConfirmation, TheRuleIsReadWhenACLOSEDRunBegins) {
    GripperEvidence evidence;
    LatchCriteria current = FirstClosed();
    int reads = 0;
    evidence.SetLatchCriteriaSource([&current, &reads]() { ++reads; return current; });
    Feed(evidence, {0.0, true});
    EXPECT_EQ(reads, 1);
    EXPECT_TRUE(evidence.Latched(At(0.0)));
    current = Criteria(4, 2.5);  // the operator enables the window mid-run
    Feed(evidence, {1.0, true});
    EXPECT_EQ(reads, 1) << "read only when a run begins";
    EXPECT_TRUE(evidence.Latched(At(1.0))) << "the run keeps its rule";
    Feed(evidence, {2.0, false});
    Feed(evidence, {3.0, true});
    EXPECT_EQ(reads, 2);
    EXPECT_TRUE(evidence.latch_criteria().use_window);
    EXPECT_FALSE(evidence.Latched(At(3.0))) << "the next run needs the window";
    for (double t = 4.0; t <= 6.0; t += 1.0) Feed(evidence, {t, true});
    EXPECT_TRUE(evidence.Latched(At(6.0)));
}

// A release is two consecutive fresh OPEN frames over a board period.
TEST(CableLatchConfirmation, ReleaseNeedsTwoOpenFrames) {
    GripperEvidence evidence;
    for (int i = 0; i < 5; ++i) Feed(evidence, {static_cast<double>(i), true});
    Feed(evidence, {5.0, false});
    EXPECT_TRUE(evidence.FreshOpen(At(5.0)));
    // Field 2026-12-14: the first fresh OPEN frame confirms the release.
    EXPECT_TRUE(evidence.ReleaseConfirmed(At(5.0)));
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
                          double * sink_out = nullptr, const CableHoldCheck::Config & config = HoldConfig()) {
    CableHoldCheck check;
    const double z_start = 18.3;
    check.Start(t0, config, kHover, z_start);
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

// The reworked limits (2026-12-11): cable_hold_check_max_sink_m 0.15 m and
// cable_hold_check_max_sink_velocity_m_s 0.3 m/s, unfiltered. A compliant
// conductor that gives 10 cm at 20 % of the weight now passes (it failed at
// 5 cm); an aircraft nothing carries still fails, within the new 15 cm.
TEST(CableHoldCheck, TheReworkedLimits) {
    CableHoldCheck::Config reworked = HoldConfig();
    reworked.max_sink_m = 0.15;
    reworked.max_sink_velocity_m_s = 0.3;
    double sink = 0.0;
    EXPECT_EQ(RunHoldCheck(true, 0.5, true, &sink, HoldConfig()), CableHoldCheck::Phase::kFailed);
    EXPECT_EQ(RunHoldCheck(true, 0.5, true, &sink, reworked), CableHoldCheck::Phase::kPassed);
    EXPECT_NEAR(sink, 0.10, 0.005);
    EXPECT_EQ(RunHoldCheck(false, 0.0, true, &sink, reworked), CableHoldCheck::Phase::kFailed);
    EXPECT_LE(sink, 0.15);

    // A sink at 0.25 m/s passes the velocity limit; 0.35 m/s fails it after 0.1 s.
    CableHoldCheck check;
    check.Start(t0, reworked, kHover, 18.3);
    for (double t = 0.0; t <= 0.52; t += 0.02) check.Update(At(t), 18.3, 0.0, kHover);
    ASSERT_EQ(check.stage(), 1);
    for (double t = 0.54; t <= 0.80; t += 0.02) {
        EXPECT_EQ(check.Update(At(t), 18.3, -0.25, 0.41), CableHoldCheck::Phase::kRunning) << t;
    }
    EXPECT_EQ(check.Update(At(0.82), 18.3, -0.35, 0.41), CableHoldCheck::Phase::kRunning);
    EXPECT_EQ(check.Update(At(0.88), 18.3, -0.35, 0.41), CableHoldCheck::Phase::kRunning);
    EXPECT_EQ(check.Update(At(0.94), 18.3, -0.35, 0.41), CableHoldCheck::Phase::kFailed);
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
using iii_drone::control::maneuver::ReferenceContinuityRamp;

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
        ramp.Reset(2.94, At(0.0), ReferenceContinuityRamp::MaxAccelerationJerk(0.75, 1.0, 0.2));
        // Settle at hover (about -0.17 from PX4's drifted estimate), then the
        // four stages down to 0.8 x hover thrust (about -2.1 m/s^2).
        const std::vector<double> targets = {-0.17, -0.66, -1.15, -1.64, -2.13};
        auto received = start;
        double t = 0.0;
        for (const double target : targets) {
            // 2 s at the shortest period: the ramp from the push (3.11 m/s^2
            // at 1.92 m/s^3) takes 1.6 s.
            for (int tick = 0; tick < 100; ++tick) {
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
    const double jerk = ReferenceContinuityRamp::MaxAccelerationJerk(0.75, 1.0, 0.2);
    ramp.Reset(2.94, At(0.0), jerk);
    EXPECT_DOUBLE_EQ(ramp.jerk(), jerk);
    double t = 0.0;
    while (!ramp.Reached(-0.17) && t < 5.0) {
        t += 0.02;
        ramp.Step(-0.17, At(t));
    }
    // 3.11 m/s^2 at 1.92 m/s^3: about 1.6 s, well inside the hold check's
    // settle bound (the ramp's duration plus 1.5 s).
    EXPECT_LT(t, 1.7);
    EXPECT_NEAR(t, ramp.DurationS(2.94, -0.17), 0.05);
    EXPECT_TRUE(std::isnan(ramp.Step(std::nan(""), At(t + 0.02))));
    // Without a previous setpoint the ramp starts at the target.
    CableHoldCheck::AccelerationRamp fresh;
    EXPECT_DOUBLE_EQ(fresh.Step(-0.5, At(0.0)), -0.5);
}

namespace {

/**
 * The mission executor's view of a producer's acceleration ramp: the producer
 * (Core, 20 Hz) ramps from `from` to `to` at `jerk`; the executor ticks every
 * `consumer_period_s` and reads the latest reference, except that at the ticks
 * marked in `behind` it reads one `behind[k]` references older (it arrived just
 * after the tick, or was delayed). Returns the first evaluation the guard does
 * not accept (decision ACCEPT when all were).
 */
iii_drone::control::maneuver::ManeuverReferenceSafetyEvaluation SampledRamp(
    const ManeuverReferenceSafetyConfig & config, double jerk, double from, double to,
    double consumer_period_s, double phase_s, const std::vector<int> & behind) {
    constexpr double kProducerPeriodS = 0.05;
    CableHoldCheck::AccelerationRamp ramp;
    ramp.Reset(from, At(0.0), jerk);
    std::vector<double> produced{from};
    const double duration = std::abs(to - from) / jerk + 1.0;
    for (double t = kProducerPeriodS; t <= duration + 1.0; t += kProducerPeriodS) {
        produced.push_back(ramp.Step(to, At(t)));
    }
    ManeuverReferenceSafetyGuard guard{config};
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    iii_drone::control::maneuver::ManeuverReferenceSafetyEvaluation evaluation;
    evaluation.decision = ManeuverReferenceSafetyDecision::ACCEPT;
    int tick = 0;
    for (double t = phase_s; t <= duration; t += consumer_period_s, ++tick) {
        int index = static_cast<int>(std::floor(t / kProducerPeriodS + 1e-9));
        index -= behind.empty() ? 0 : behind[tick % behind.size()];
        index = std::clamp(index, 0, static_cast<int>(produced.size()) - 1);
        const auto received = start + std::chrono::duration_cast<ManeuverReferenceSafetyGuard::Clock::duration>(
            std::chrono::duration<double>(t));
        evaluation = guard.observeReference(PushReference(produced[index]), received);
        if (evaluation.decision != ManeuverReferenceSafetyDecision::ACCEPT) return evaluation;
    }
    return evaluation;
}

}  // namespace

// W7 6.4 (w7-wk8, 2026-12-11, flight 2026-12-11_23-30-47Z): after the 2 s
// minimum push with the gripper CLOSED, the hold check ramped the push
// (2.947 m/s^2) down at 4 m/s^3. The executor ticks at 5 Hz (/control/dt
// 0.2 s); at 634.728 s it read reference 179 (the coincident 180 arrived just
// after its tick), at 634.932 s reference 184: produced 0.248 s apart, 0.200 s
// apart by its clock, 2.947 -> 1.955 m/s^2. 0.992 against 0.75 + 1.0 x 0.2:
// the bounded reference-loss stop, REFERENCE_LOSS_ABORT, a retry. Twice in a
// row, with the gripper CLOSED and the conductor carrying the aircraft.
TEST(ReferenceContinuityRamp, TheW7RampAtFourMetresPerSecondCubedViolatedTheEnvelopeAtTheExecutorsSampling) {
    const auto evaluation = SampledRamp(ManeuverReferenceSafetyConfig{}, 4.0, 2.947, -0.26, 0.2, 0.0, {1, 0});
    ASSERT_EQ(evaluation.decision, ManeuverReferenceSafetyDecision::BEGIN_STOP);
    EXPECT_NEAR(evaluation.reference_age_s, 0.2, 1e-6);
    EXPECT_NEAR(evaluation.acceleration_limit_m_s2, 0.95, 1e-6);
    EXPECT_GT(evaluation.acceleration_error_m_s2, 0.95);
    // Seeing every reference, the same ramp was accepted (why the 12-10 test passed).
    EXPECT_EQ(SampledRamp(ManeuverReferenceSafetyConfig{}, 4.0, 2.947, -0.26, 0.05, 0.0, {}).decision,
        ManeuverReferenceSafetyDecision::ACCEPT);
}

TEST(ReferenceContinuityRamp, TheDefaultsGiveAboutTwoMetresPerSecondCubed) {
    EXPECT_NEAR(ReferenceContinuityRamp::MaxAccelerationJerk(0.75, 1.0, 0.2), 1.9167, 1e-3);
    // The real profile's 1.5 m/s^3 interpolation jerk.
    EXPECT_NEAR(ReferenceContinuityRamp::MaxAccelerationJerk(0.75, 1.5, 0.2), 2.25, 1e-9);
    // Bounded: a ramp always ends, and never outruns what a sampled step admits.
    EXPECT_DOUBLE_EQ(ReferenceContinuityRamp::MaxAccelerationJerk(0.0, 0.0, 0.2),
        ReferenceContinuityRamp::kMinJerkM_s3);
    EXPECT_DOUBLE_EQ(ReferenceContinuityRamp::MaxAccelerationJerk(5.0, 10.0, 0.01),
        ReferenceContinuityRamp::kMaxJerkM_s3);
    EXPECT_DOUBLE_EQ(ReferenceContinuityRamp::MaxAccelerationJerk(NAN, NAN, NAN),
        ReferenceContinuityRamp::kMinJerkM_s3);
}

// The rate holds the envelope however the executor's ticks fall against the
// producer's (every phase), whether it reads the latest reference or one or
// two older ones (up to kSamplingSlackS), for the envelopes the profiles use
// and tighter or looser ones, and for the push ramping up as well as down.
TEST(ReferenceContinuityRamp, TheRateHoldsTheEnvelopeAtEveryPhaseAndSlack) {
    struct Envelope {
        double tolerance;
        double jerk;
        double period;
    };
    const std::vector<Envelope> envelopes = {
        {0.75, 1.0, 0.2}, {0.75, 1.5, 0.2}, {0.3, 0.5, 0.2}, {0.75, 1.0, 0.1}, {1.5, 2.0, 0.5}, {0.75, 1.0, 0.05},
    };
    const std::vector<std::vector<int>> patterns = {{}, {1, 0}, {0, 1}, {2, 0}, {0, 2}, {2, 1, 0}, {1}};
    for (const auto & envelope : envelopes) {
        ManeuverReferenceSafetyConfig config;
        config.loss_timeout = std::chrono::milliseconds(1500);  // /mission/reference_loss_timeout_ms
        config.acceleration_tolerance_m_s2 = envelope.tolerance;
        config.max_jerk_m_s3 = envelope.jerk;
        const double jerk = ReferenceContinuityRamp::MaxAccelerationJerk(
            envelope.tolerance, envelope.jerk, envelope.period);
        for (int phase_ms = 0; phase_ms < 50; phase_ms += 2) {
            for (const auto & behind : patterns) {
                for (const auto & [from, to] : std::vector<std::pair<double, double>>{{2.947, -0.26}, {3.5, 0.0},
                         {0.2, 3.0}}) {
                    const auto evaluation = SampledRamp(config, jerk, from, to, envelope.period,
                        phase_ms / 1000.0, behind);
                    ASSERT_EQ(evaluation.decision, ManeuverReferenceSafetyDecision::ACCEPT)
                        << "tolerance " << envelope.tolerance << " jerk " << envelope.jerk << " period "
                        << envelope.period << " phase " << phase_ms << " ms, ramp " << from << " -> " << to
                        << ": " << evaluation.reason << " " << evaluation.acceleration_error_m_s2 << "/"
                        << evaluation.acceleration_limit_m_s2 << " after " << evaluation.reference_age_s << " s";
                }
            }
        }
    }
}
