// Cable landing gripper safety (2026-12-04 first real cable landings with the
// magnetic gripper): what counts as latched, the cable landing precondition,
// the landing's latch deadline and the push's rise guard.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include <iii_drone_core/control/gripper_evidence.hpp>
#include <iii_drone_core/control/maneuver/cable_landing_latch_deadline.hpp>
#include <iii_drone_core/control/maneuver/cable_push_profile.hpp>

using namespace std::chrono_literals;
using iii_drone::control::GripperEvidence;
using iii_drone::control::maneuver::CableLandingLatchDeadline;
using iii_drone::control::maneuver::CablePushRiseGuard;

namespace {

const GripperEvidence::Clock::time_point t0{std::chrono::hours(1)};

GripperEvidence CommandedClose(GripperEvidence::Clock::time_point at) {
    GripperEvidence evidence;
    evidence.OnCommanded(GripperEvidence::kCommandClose, at - 1s);
    evidence.OnCommanded(GripperEvidence::kCommandClose, at);
    return evidence;
}

}  // namespace

// With the CLOSED window one fresh CLOSED frame is not a latch (2026-12-08);
// a frame older than 2.5 s is unknown and never latched.
TEST(GripperEvidence, WithTheWindowOneClosedFrameIsNotALatch) {
    GripperEvidence evidence;
    iii_drone::control::LatchCriteria window;
    window.use_window = true;
    evidence.SetLatchCriteria(window);
    EXPECT_FALSE(evidence.Latched(t0));
    EXPECT_FALSE(evidence.StatusFresh(t0));
    EXPECT_DOUBLE_EQ(evidence.StatusAgeS(t0), -1.0);

    evidence.OnStatus(true, t0);
    EXPECT_FALSE(evidence.Latched(t0));
    EXPECT_TRUE(evidence.ClosedFrameFresh(t0 + 2500ms));
    EXPECT_TRUE(evidence.LatchPending(t0 + 2500ms));
    EXPECT_FALSE(evidence.ClosedFrameFresh(t0 + 2501ms));
    EXPECT_FALSE(evidence.FreshOpen(t0 + 2501ms));
    EXPECT_TRUE(evidence.LastStatusClosed());
    EXPECT_NEAR(evidence.StatusAgeS(t0 + 3s), 3.0, 1e-9);

    evidence.OnStatus(false, t0 + 3s);
    EXPECT_FALSE(evidence.Latched(t0 + 3s));
    EXPECT_TRUE(evidence.FreshOpen(t0 + 3s));
    EXPECT_FALSE(evidence.FreshOpen(t0 + 6s));
}

// Without the window (the default) the first fresh CLOSED frame is a latch;
// an OPEN frame or a stale status ends it.
TEST(GripperEvidence, WithoutTheWindowOneClosedFrameIsALatch) {
    GripperEvidence evidence;
    evidence.OnStatus(true, t0);
    EXPECT_TRUE(evidence.Latched(t0));
    EXPECT_TRUE(evidence.Latched(t0 + 2500ms));
    EXPECT_FALSE(evidence.Latched(t0 + 2501ms));
    evidence.OnStatus(false, t0 + 1s);
    EXPECT_FALSE(evidence.Latched(t0 + 1s));
}

// A cable landing needs the gripper armed (commanded CLOSE, fresh, not just
// one transient_local sample) and a fresh board frame.
TEST(GripperEvidence, CableLandingNeedsAFreshCommandedCloseAndAFreshBoardFrame) {
    GripperEvidence evidence;
    EXPECT_NE(evidence.CableLandingRefusal(t0), "");
    EXPECT_FALSE(evidence.CommandedClose(t0));

    // One sample only: may be a stale durable sample.
    evidence.OnCommanded(GripperEvidence::kCommandClose, t0);
    evidence.OnStatus(false, t0);
    EXPECT_FALSE(evidence.CommandedClose(t0));
    EXPECT_NE(evidence.CableLandingRefusal(t0).find("stale"), std::string::npos);

    evidence.OnCommanded(GripperEvidence::kCommandClose, t0 + 500ms);
    EXPECT_TRUE(evidence.CommandedClose(t0 + 500ms));
    EXPECT_EQ(evidence.CableLandingRefusal(t0 + 500ms), "");

    // The node stopped republishing.
    EXPECT_FALSE(evidence.CommandedClose(t0 + 3100ms));
    EXPECT_NE(evidence.CableLandingRefusal(t0 + 3100ms), "");

    // Commanded OPEN or UNKNOWN: refused, the close was not sent.
    GripperEvidence open = CommandedClose(t0);
    open.OnStatus(false, t0);
    open.OnCommanded(GripperEvidence::kCommandOpen, t0 + 100ms);
    EXPECT_FALSE(open.CommandedClose(t0 + 100ms));
    EXPECT_NE(open.CableLandingRefusal(t0 + 100ms).find("OPEN"), std::string::npos);
    open.OnCommanded(GripperEvidence::kCommandUnknown, t0 + 200ms);
    EXPECT_NE(open.CableLandingRefusal(t0 + 200ms).find("UNKNOWN"), std::string::npos);

    // Commanded CLOSE but the board is silent: a latch could not be seen.
    GripperEvidence silent = CommandedClose(t0);
    EXPECT_NE(silent.CableLandingRefusal(t0).find("no gripper status"), std::string::npos);
    silent.OnStatus(false, t0 - 3s);
    EXPECT_NE(silent.CableLandingRefusal(t0).find("old"), std::string::npos);
}

// The window counts from contact (capture height): SIM reports CLOSED up to
// 1.9 s after contact, the real gripper may need more push time; 8 s. A
// geometric on-cable test that keeps passing does not keep the landing alive.
TEST(CableLandingLatchDeadline, AbortsWithoutALatchEightSecondsAfterContact) {
    CableLandingLatchDeadline deadline;
    EXPECT_FALSE(deadline.Update(t0, true, true, false).has_value()) << "not started";

    deadline.Start(t0);
    EXPECT_FALSE(deadline.Update(t0 + 5s, false, false, false).has_value());
    EXPECT_FALSE(deadline.Update(t0 + 6s, true, true, false).has_value());
    // The SIM latch time and the real gripper's longer push are inside it.
    EXPECT_FALSE(deadline.Update(t0 + 6s + 1900ms, true, true, false).has_value());
    EXPECT_FALSE(deadline.Update(t0 + 14s, true, true, false).has_value());
    // Leaving capture height does not restart the window.
    EXPECT_FALSE(deadline.Update(t0 + 13s, false, false, false).has_value());
    const auto failure = deadline.Update(t0 + 14001ms, false, false, false);
    ASSERT_TRUE(failure.has_value());
    EXPECT_NE(failure->find("capture height"), std::string::npos);
}

TEST(CableLandingLatchDeadline, ALatchEndsTheDeadline) {
    CableLandingLatchDeadline deadline;
    deadline.Start(t0);
    EXPECT_FALSE(deadline.Update(t0 + 1s, true, true, false).has_value());
    EXPECT_FALSE(deadline.Update(t0 + 9s + 500ms, true, true, true).has_value());
}

// The conductor estimate may be off and capture height never seen: the
// near-conductor zone bounds the ascent too.
TEST(CableLandingLatchDeadline, BoundsTheAscentInTheConductorZoneWithoutCapture) {
    CableLandingLatchDeadline deadline;
    deadline.Start(t0);
    EXPECT_FALSE(deadline.Update(t0 + 4s, false, true, false).has_value());
    EXPECT_FALSE(deadline.Update(t0 + 19s, false, true, false).has_value());
    const auto failure = deadline.Update(t0 + 19001ms, false, false, false);
    ASSERT_TRUE(failure.has_value());
    EXPECT_NE(failure->find("conductor zone"), std::string::npos);
}

TEST(CableLandingLatchDeadline, BoundsALandingThatNeverReachesTheConductor) {
    CableLandingLatchDeadline deadline;
    deadline.Start(t0);
    EXPECT_FALSE(deadline.Update(t0 + 60s, false, false, false).has_value());
    const auto failure = deadline.Update(t0 + 60001ms, false, false, false);
    ASSERT_TRUE(failure.has_value());
    EXPECT_NE(failure->find("landing start"), std::string::npos);
}

// Only a fresh commanded OPEN/UNKNOWN ends a landing as "disarmed"; a stale
// commanded state is no evidence (the deadline still bounds it).
TEST(GripperEvidence, CommandedNotCloseNeedsAFreshSample) {
    GripperEvidence evidence = CommandedClose(t0);
    EXPECT_FALSE(evidence.CommandedNotClose(t0));
    EXPECT_FALSE(evidence.CommandedNotClose(t0 + 10s));
    evidence.OnCommanded(GripperEvidence::kCommandOpen, t0 + 1s);
    EXPECT_TRUE(evidence.CommandedNotClose(t0 + 1s));
    EXPECT_FALSE(evidence.CommandedNotClose(t0 + 10s));
}

// Pressed against the conductor the vehicle stays put; once nothing holds it
// the push must not accelerate it upward without bound.
TEST(CablePushRiseGuard, StaysOffWhilePressedAgainstTheConductor) {
    CablePushRiseGuard guard;
    for (int i = 0; i < 500; ++i) {
        const double noise = (i % 2 == 0 ? 0.05 : -0.05);
        EXPECT_FALSE(guard.Update(t0 + std::chrono::milliseconds(20 * i), 10.0 + noise, 0.2 * noise / 0.05));
    }
    // A single velocity spike is estimator noise.
    EXPECT_FALSE(guard.Update(t0 + 10s, 10.0, 0.6));
    EXPECT_FALSE(guard.Update(t0 + 10s + 20ms, 10.0, 0.0));
    EXPECT_FALSE(guard.tripped());
}

TEST(CablePushRiseGuard, TripsOnASustainedRiseAndStaysTripped) {
    CablePushRiseGuard guard;
    EXPECT_FALSE(guard.Update(t0, 10.0, 0.0));
    EXPECT_FALSE(guard.Update(t0 + 20ms, 10.01, 0.35));
    EXPECT_FALSE(guard.Update(t0 + 100ms, 10.03, 0.45));
    EXPECT_TRUE(guard.Update(t0 + 120ms, 10.04, 0.5));
    EXPECT_TRUE(guard.tripped());
    EXPECT_GT(guard.trip_vz(), 0.3);
    // Latched for the rest of the push, also at rest.
    EXPECT_TRUE(guard.Update(t0 + 1s, 10.0, 0.0));
}

TEST(CablePushRiseGuard, TripsOnRiseAboveThePushStart) {
    CablePushRiseGuard guard;
    EXPECT_FALSE(guard.Update(t0, 10.0, 0.0));
    EXPECT_FALSE(guard.Update(t0 + 1s, 10.25, 0.1));
    EXPECT_TRUE(guard.Update(t0 + 2s, 10.31, 0.1));
}

TEST(CablePushRiseGuard, IgnoresNonFiniteSamples) {
    CablePushRiseGuard guard;
    EXPECT_FALSE(guard.Update(t0, NAN, 5.0));
    EXPECT_FALSE(guard.Update(t0 + 1s, 10.0, NAN));
    EXPECT_FALSE(guard.tripped());
}

// 2026-12-10 (SIM): contact declared from the conductor estimate 5-13 cm
// below the conductor; the vehicle reached it rising at about 0.4 m/s and the
// speed criterion aborted genuine cable landings.
TEST(CablePushRiseGuard, TheLatchPushAllowsTheRiseToTheConductor) {
    using Clock = CablePushRiseGuard::Clock;
    const Clock::time_point start{std::chrono::seconds(10)};
    CablePushRiseGuard landing(CablePushRiseGuard::Limits{0.15});
    CablePushRiseGuard plain;
    bool landing_tripped = false;
    bool plain_tripped = false;
    // 0.2 m/s ascent plus the push: 0.10 m in 0.4 s, at up to 0.4 m/s.
    for (int i = 0; i <= 20; ++i) {
        const double t = 0.02 * i;
        const double vz = 0.2 + 0.5 * t;
        const double z = 3.865 + 0.2 * t + 0.25 * t * t;
        landing_tripped = landing.Update(start + std::chrono::milliseconds(20 * i), z, vz);
        plain_tripped = plain_tripped || plain.Update(start + std::chrono::milliseconds(20 * i), z, vz);
    }
    EXPECT_FALSE(landing_tripped);
    EXPECT_TRUE(plain_tripped);
    // Past the allowance with nothing to stop it, the speed criterion trips.
    bool tripped = false;
    for (int i = 1; i <= 40 && !tripped; ++i) {
        const double dt = 0.02 * i;  // from 0.4 s: 0.12 m risen, at 0.4 m/s, 2 m/s^2
        tripped = landing.Update(start + std::chrono::milliseconds(400 + 20 * i),
            3.985 + 0.4 * dt + dt * dt, 0.4 + 2.0 * dt);
    }
    EXPECT_TRUE(tripped);
    EXPECT_GT(landing.trip_rise(), 0.15);
    EXPECT_LT(landing.trip_rise(), CablePushRiseGuard::kMaxRise);
}

// The cable landing reads the rise guard's limits from
// cable_push_rise_guard_*: a lower climb rate or rise trips earlier, the
// allowance never exceeds the rise limit, and invalid values fall back to the
// defaults.
TEST(CablePushRiseGuard, TheLandingsLimitsAreParameters) {
    CablePushRiseGuard::Limits limits;
    limits.max_rise_velocity_m_s = 0.15;
    limits.max_rise_m = 0.10;
    CablePushRiseGuard slow(limits);
    EXPECT_FALSE(slow.Update(t0, 10.0, 0.0));
    EXPECT_FALSE(slow.Update(t0 + 20ms, 10.01, 0.2));
    EXPECT_TRUE(slow.Update(t0 + 120ms, 10.03, 0.2)) << "0.2 m/s over 0.15 m/s for 0.1 s";

    CablePushRiseGuard low(limits);
    EXPECT_FALSE(low.Update(t0, 10.0, 0.0));
    EXPECT_TRUE(low.Update(t0 + 1s, 10.11, 0.05)) << "0.11 m above the start, limit 0.10 m";

    CablePushRiseGuard::Limits allowance;
    allowance.contact_allowance_m = 0.5;
    allowance.max_rise_m = 0.2;
    EXPECT_DOUBLE_EQ(CablePushRiseGuard(allowance).limits().contact_allowance_m, 0.2);

    CablePushRiseGuard::Limits invalid;
    invalid.max_rise_velocity_m_s = std::nan("");
    invalid.max_rise_m = -1.0;
    const CablePushRiseGuard fallback(invalid);
    EXPECT_DOUBLE_EQ(fallback.limits().max_rise_velocity_m_s, CablePushRiseGuard::kMaxRiseVelocity);
    EXPECT_DOUBLE_EQ(fallback.limits().max_rise_m, CablePushRiseGuard::kMaxRise);
}
