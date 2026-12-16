// The cable landing's end after the rework agreed on 2026-12-11: the climb's
// floor and stall, the latch push (minimum push after the first CLOSED, the
// rise guard only ending the push), the pre-failure CLOSED re-check with its
// re-entry cap, and FlyToObject back to the staging position after every
// kind of failure.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

#include <iii_drone_core/control/gripper_evidence.hpp>
#include <iii_drone_core/control/maneuver/cable_landing_latch_sequence.hpp>
#include <iii_drone_core/control/maneuver/cable_push_profile.hpp>
#include <iii_drone_core/control/maneuver/fly_to_object_maneuver_server.hpp>

using namespace std::chrono_literals;
using iii_drone::control::GripperEvidence;
using iii_drone::control::LatchCriteria;
using iii_drone::control::maneuver::CableHoldCheckReentries;
using iii_drone::control::maneuver::CableLandingStall;
using iii_drone::control::maneuver::CableLatchPush;
using iii_drone::control::maneuver::CablePushRiseGuard;
namespace detail = iii_drone::control::maneuver::detail;

namespace {

using Clock = std::chrono::steady_clock;
const Clock::time_point t0{std::chrono::hours(1)};
using Decision = CableLatchPush::Decision;

Clock::time_point At(double seconds) {
    return t0 + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
}

CableLatchPush::Config PushConfig(double grace_s = 0.0) {
    CableLatchPush::Config config;
    config.push_timeout_s = 6.0;
    config.min_push_s = 2.0;
    config.confirmation_grace_s = grace_s;
    return config;
}

/** One board frame per second from frame_offset_s, sampled by the push every 50 ms. */
struct Board {
    GripperEvidence evidence;
    std::vector<bool> frames;
    double offset_s = 0.0;
    std::size_t next = 0;

    explicit Board(std::vector<bool> pattern, double offset = 0.5, bool window = false)
    : frames(std::move(pattern)), offset_s(offset) {
        LatchCriteria criteria;
        criteria.use_window = window;
        evidence.SetLatchCriteria(criteria);
    }

    void Advance(double t) {
        while (next < frames.size() && offset_s + static_cast<double>(next) <= t + 1e-9) {
            evidence.OnStatus(frames[next], At(offset_s + static_cast<double>(next)));
            ++next;
        }
    }
};

/** Runs the push to its first decision other than kPush; returns it and when. */
Decision RunPush(Board & board, CableLatchPush & push, double * at_s,
                 double rise_trip_at_s = -1.0, double px4_lost_at_s = -1.0, double until_s = 20.0) {
    // Whole milliseconds: the frames and the samples share exact times.
    for (int ms = 0; ms <= static_cast<int>(until_s * 1000.0); ms += 50) {
        const double t = ms / 1000.0;
        board.Advance(t);
        const bool closed = board.evidence.ClosedFrameFresh(At(t));
        const bool latched = board.evidence.Latched(At(t));
        const bool rise = rise_trip_at_s >= 0.0 && t >= rise_trip_at_s;
        const bool lost = px4_lost_at_s >= 0.0 && t >= px4_lost_at_s;
        const auto decision = push.Update(At(t), closed, latched, rise, lost);
        if (decision != Decision::kPush) {
            if (at_s) *at_s = t;
            return decision;
        }
    }
    if (at_s) *at_s = until_s;
    return Decision::kPush;
}

}  // namespace

/*****************************************************************************/
// B: approach
/*****************************************************************************/

// The climb never drops below cable_landing_stall_min_commanded_ascent: off
// centre it slows to the floor instead of stopping.
TEST(CableLandingApproach, TheClimbIsFlooredAtTheStallMinimum) {
    EXPECT_DOUBLE_EQ(detail::LinePidAscentVelocity(true, 0.2, 0.05), 0.2);
    EXPECT_DOUBLE_EQ(detail::LinePidAscentVelocity(false, 0.2, 0.05), 0.05);
    EXPECT_DOUBLE_EQ(detail::LinePidAscentVelocity(true, 0.03, 0.05), 0.05);
    EXPECT_DOUBLE_EQ(detail::LinePidAscentVelocity(true, std::nan(""), 0.05), 0.05);
    EXPECT_DOUBLE_EQ(detail::LinePidAscentVelocity(false, 0.2, std::nan("")), 0.0);
}

// The stall: measured climb below cable_landing_stall_velocity_fraction x
// commanded, for cable_landing_stall_hold_s, at a commanded climb of at least
// cable_landing_stall_min_commanded_ascent, near the conductor.
TEST(CableLandingApproach, TheStallUsesItsParameters) {
    CableLandingStall::Config config;  // 0.5, 0.05 m/s, 0.3 s
    CableLandingStall stall;
    EXPECT_FALSE(stall.Update(At(0.0), config, 0.2, 0.05, true));
    EXPECT_FALSE(stall.Update(At(0.25), config, 0.2, 0.05, true));
    EXPECT_TRUE(stall.Update(At(0.30), config, 0.2, 0.05, true));

    // A climb at 60 % of the command is no stall at 0.5, but is at 0.7.
    CableLandingStall moving;
    EXPECT_FALSE(moving.Update(At(0.0), config, 0.2, 0.12, true));
    EXPECT_FALSE(moving.Update(At(1.0), config, 0.2, 0.12, true));
    CableLandingStall::Config strict = config;
    strict.velocity_fraction = 0.7;
    CableLandingStall strict_stall;
    EXPECT_FALSE(strict_stall.Update(At(0.0), strict, 0.2, 0.12, true));
    EXPECT_TRUE(strict_stall.Update(At(0.3), strict, 0.2, 0.12, true));

    // The hold is a parameter.
    CableLandingStall::Config long_hold = config;
    long_hold.hold_s = 1.0;
    CableLandingStall slow;
    EXPECT_FALSE(slow.Update(At(0.0), long_hold, 0.2, 0.0, true));
    EXPECT_FALSE(slow.Update(At(0.9), long_hold, 0.2, 0.0, true));
    EXPECT_TRUE(slow.Update(At(1.0), long_hold, 0.2, 0.0, true));

    // Below the minimum commanded climb, away from the conductor, or with a
    // recovered climb in between: no stall.
    CableLandingStall below;
    EXPECT_FALSE(below.Update(At(0.0), config, 0.04, 0.0, true));
    EXPECT_FALSE(below.Update(At(1.0), config, 0.04, 0.0, true));
    CableLandingStall::Config low_floor = config;
    low_floor.min_commanded_ascent = 0.03;
    CableLandingStall floor_stall;
    EXPECT_FALSE(floor_stall.Update(At(0.0), low_floor, 0.04, 0.0, true));
    EXPECT_TRUE(floor_stall.Update(At(0.3), low_floor, 0.04, 0.0, true));
    CableLandingStall far;
    EXPECT_FALSE(far.Update(At(0.0), config, 0.2, 0.0, false));
    EXPECT_FALSE(far.Update(At(1.0), config, 0.2, 0.0, false));
    CableLandingStall interrupted;
    EXPECT_FALSE(interrupted.Update(At(0.0), config, 0.2, 0.0, true));
    EXPECT_FALSE(interrupted.Update(At(0.2), config, 0.2, 0.2, true));
    EXPECT_FALSE(interrupted.Update(At(0.4), config, 0.2, 0.0, true));
    EXPECT_TRUE(interrupted.Update(At(0.7), config, 0.2, 0.0, true));
}

/*****************************************************************************/
// C: the latch push
/*****************************************************************************/

// Without the window: the first CLOSED frame is the latch, the push goes on
// for cable_latch_min_push_s after it, then the hold check.
TEST(CableLatchPush, TheMinimumPushAfterTheFirstClosed) {
    Board board({false, true, true, true, true, true});  // first CLOSED at 1.5 s
    CableLatchPush push;
    push.Start(At(0.0), PushConfig());
    double at = 0.0;
    EXPECT_EQ(RunPush(board, push, &at), Decision::kHoldCheck);
    EXPECT_NEAR(at, 3.5, 0.051);
    EXPECT_TRUE(push.latched());

    // The minimum push is a parameter.
    Board board2({false, true, true, true, true, true, true});
    CableLatchPush longer;
    auto config = PushConfig();
    config.min_push_s = 3.5;
    longer.Start(At(0.0), config);
    EXPECT_EQ(RunPush(board2, longer, &at), Decision::kHoldCheck);
    EXPECT_NEAR(at, 5.0, 0.051);
}

// Any OPEN after the latch aborts the minimum push: re-check (the 1010 and
// 1110 flickers of the W9 SIM fault).
TEST(CableLatchPush, AnOpenDuringTheMinimumPushAbortsIt) {
    for (const auto & pattern : {std::vector<bool>{true, false, true, false},
                                 std::vector<bool>{true, true, true, false}}) {
        Board board(pattern);
        CableLatchPush push;
        auto config = PushConfig();
        config.min_push_s = 5.0;
        push.Start(At(0.0), config);
        double at = 0.0;
        EXPECT_EQ(RunPush(board, push, &at), Decision::kRecheck);
        const double first_open = 0.5 + static_cast<double>(
            std::find(pattern.begin(), pattern.end(), false) - pattern.begin());
        EXPECT_NEAR(at, first_open, 0.051);
        EXPECT_NE(push.reason().find("no longer reports CLOSED"), std::string::npos);
    }
    // A silent board after the latch aborts too.
    Board silent({true});
    CableLatchPush push;
    auto config = PushConfig();
    config.min_push_s = 5.0;
    push.Start(At(0.0), config);
    double at = 0.0;
    EXPECT_EQ(RunPush(silent, push, &at), Decision::kRecheck);
    EXPECT_NEAR(at, 0.5 + 2.5, 0.051);
}

// A rise-guard trip during the minimum push while CLOSED goes straight to the
// hold check; without a latch it stops the push and re-checks. The guard
// never fails the attempt by itself.
TEST(CableLatchPush, ARiseGuardTripWithAndWithoutClosed) {
    Board closed({true, true, true});
    CableLatchPush with_latch;
    with_latch.Start(At(0.0), PushConfig());
    double at = 0.0;
    EXPECT_EQ(RunPush(closed, with_latch, &at, 1.0), Decision::kHoldCheck);
    EXPECT_NEAR(at, 1.0, 0.051);
    EXPECT_NE(with_latch.reason().find("rise guard"), std::string::npos);

    Board open({false, false, false});
    CableLatchPush without_latch;
    without_latch.Start(At(0.0), PushConfig());
    EXPECT_EQ(RunPush(open, without_latch, &at, 1.0), Decision::kRecheck);
    EXPECT_NEAR(at, 1.0, 0.051);
    EXPECT_NE(without_latch.reason().find("without a latch"), std::string::npos);
}

// The real guard, from the landing's parameters, against a vehicle that
// rises freely: it trips and the push ends (CLOSED: hold check).
TEST(CableLatchPush, TheRiseGuardFromItsParametersEndsThePush) {
    CablePushRiseGuard::Limits limits;
    limits.contact_allowance_m = 0.15;
    limits.max_rise_velocity_m_s = 0.3;
    limits.max_rise_m = 0.3;
    CablePushRiseGuard guard(limits);
    Board board({true, true, true, true});
    CableLatchPush push;
    push.Start(At(0.0), PushConfig());
    Decision decision = Decision::kPush;
    double z = 4.0;
    double vz = 0.0;
    double t = 0.0;
    for (int ms = 0; ms < 3000 && decision == Decision::kPush; ms += 50) {
        t = ms / 1000.0;
        board.Advance(t);
        if (t >= 0.8) {  // released at 0.8 s: 1.5 m/s^2 above hover
            vz += 1.5 * 0.05;
            z += vz * 0.05;
        }
        const bool tripped = guard.Update(At(t), z, vz);
        decision = push.Update(At(t), board.evidence.ClosedFrameFresh(At(t)), board.evidence.Latched(At(t)),
            tripped, false);
    }
    EXPECT_EQ(decision, Decision::kHoldCheck);
    EXPECT_TRUE(guard.tripped());
    EXPECT_LT(t, 2.5) << "before the minimum push ends";
}

// Leave Cable's push (HoverOnCable), field 2026-12-16 12:03: armed on the
// cable the vehicle rose 0.13 m at 0.43 m/s through the latch's play before
// the gripper took the push. With the 0.2 m contact allowance that does not
// trip the guard; without it (the old fixed guard) it does; a vehicle that is
// really free still trips at max_rise.
TEST(CablePushRiseGuard, TheLatchPlayPassesTheContactAllowance) {
    const auto rise_through_play = [](CablePushRiseGuard & guard) {
        double z = 18.0;
        for (int ms = 0; ms <= 600; ms += 20) {
            const double vz = ms <= 300 ? 0.43 : 0.0;
            if (ms <= 300) z += vz * 0.02;  // 0.13 m in 0.3 s
            if (guard.Update(At(ms / 1000.0), z, vz)) return true;
        }
        return false;
    };
    CablePushRiseGuard::Limits field;
    field.contact_allowance_m = 0.2;
    field.max_rise_velocity_m_s = 0.3;
    field.max_rise_m = 0.3;
    CablePushRiseGuard with_allowance(field);
    EXPECT_FALSE(rise_through_play(with_allowance));
    CablePushRiseGuard old_fixed;
    EXPECT_TRUE(rise_through_play(old_fixed));

    CablePushRiseGuard free_vehicle(field);
    double z = 18.0;
    bool tripped = false;
    for (int ms = 0; ms <= 2000 && !tripped; ms += 20) {
        z += 0.43 * 0.02;
        tripped = free_vehicle.Update(At(ms / 1000.0), z, 0.43);
    }
    EXPECT_TRUE(tripped);
    EXPECT_LE(z - 18.0, 0.31);
}

// No CLOSED within cable_landing_latch_push_timeout_s: re-check.
TEST(CableLatchPush, NoClosedWithinTheTimeout) {
    Board board(std::vector<bool>(10, false));
    CableLatchPush push;
    push.Start(At(0.0), PushConfig());
    double at = 0.0;
    EXPECT_EQ(RunPush(board, push, &at), Decision::kRecheck);
    EXPECT_NEAR(at, 6.0, 0.051);
    EXPECT_NE(push.reason().find("no CLOSED frame"), std::string::npos);
}

// PX4 no longer applying the push (landed, ground contact, no thrust): re-check.
TEST(CableLatchPush, Px4StoppingThePushRechecks) {
    Board board({false, false, false});
    CableLatchPush push;
    push.Start(At(0.0), PushConfig());
    double at = 0.0;
    EXPECT_EQ(RunPush(board, push, &at, -1.0, 1.2), Decision::kRecheck);
    EXPECT_NEAR(at, 1.2, 0.051);
}

// With the window: a CLOSED run being confirmed gets the grace past the
// timeout; the minimum push counts from the first CLOSED of the latched run;
// a flicker before it is no latch and does not abort.
TEST(CableLatchPush, WithTheWindow) {
    // CLOSED from 5.5 s: confirmed at 8.5 s (4 over 3 s), inside the grace
    // (timeout 6 s + 2.5 s + 3 s); then the push ends 2 s after 5.5 s,
    // i.e. at once at the confirmation.
    Board late({false, false, false, false, false, true, true, true, true, true}, 0.5, true);
    CableLatchPush push;
    push.Start(At(0.0), PushConfig(2.5 + 3.0));
    double at = 0.0;
    EXPECT_EQ(RunPush(late, push, &at), Decision::kHoldCheck);
    EXPECT_NEAR(at, 8.5, 0.051);

    // A flicker (CLOSED, OPEN) then a run: no abort; the minimum push counts
    // from 2.5 s, the run's first CLOSED, and the latch comes at 5.5 s.
    Board flicker({true, false, true, true, true, true, true, true}, 0.5, true);
    CableLatchPush push2;
    auto config = PushConfig(5.5);
    config.min_push_s = 4.0;
    push2.Start(At(0.0), config);
    EXPECT_EQ(RunPush(flicker, push2, &at), Decision::kHoldCheck);
    EXPECT_NEAR(at, 6.5, 0.051);

    // A rise-guard trip while CLOSED but not yet confirmed: no latch, re-check
    // (the re-check finds CLOSED and restarts from the hold check).
    Board pending({true, true, true, true}, 0.5, true);
    CableLatchPush push3;
    push3.Start(At(0.0), PushConfig(5.5));
    EXPECT_EQ(RunPush(pending, push3, &at, 1.0), Decision::kRecheck);
    EXPECT_FALSE(push3.latched());
    EXPECT_TRUE(push3.closed_seen());

    // Flickering CLOSED runs never confirmed: re-check at the first OPEN
    // frame after the timeout.
    Board flickers({true, false, true, false, true, false, true, false}, 0.5, true);
    CableLatchPush push4;
    push4.Start(At(0.0), PushConfig(5.5));
    EXPECT_EQ(RunPush(flickers, push4, &at), Decision::kRecheck);
    EXPECT_NEAR(at, 6.0, 0.051) << "the 5.5 s frame is OPEN";
    EXPECT_NE(push4.reason().find("no latch"), std::string::npos);

    // A CLOSED run that the window does not confirm in time: re-check after
    // the timeout and the grace (6 s + 5.5 s).
    Board slow(std::vector<bool>(30, true), 0.5, true);
    LatchCriteria strict;
    strict.use_window = true;
    strict.min_frames = 20;
    strict.min_span_s = 19.0;
    slow.evidence.SetLatchCriteria(strict);
    CableLatchPush push5;
    push5.Start(At(0.0), PushConfig(5.5));
    EXPECT_EQ(RunPush(slow, push5, &at), Decision::kRecheck);
    EXPECT_NEAR(at, 11.5, 0.051);
    EXPECT_NE(push5.reason().find("grace"), std::string::npos);
}

/*****************************************************************************/
// E: the pre-failure CLOSED re-check
/*****************************************************************************/

// CLOSED restarts from the hold check at most cable_hold_check_max_reentries
// times per landing; not CLOSED fails at once.
TEST(CableHoldCheckReentries, TheCapAndTheClosedCondition) {
    CableHoldCheckReentries reentries;
    reentries.Reset(2);
    EXPECT_FALSE(reentries.TryReenter(false)) << "not CLOSED: the attempt fails";
    EXPECT_EQ(reentries.used(), 0);
    EXPECT_TRUE(reentries.TryReenter(true));
    EXPECT_TRUE(reentries.TryReenter(true));
    EXPECT_TRUE(reentries.exhausted());
    EXPECT_FALSE(reentries.TryReenter(true)) << "the cap is reached: the attempt fails";
    EXPECT_EQ(reentries.used(), 2);

    reentries.Reset(0);
    EXPECT_FALSE(reentries.TryReenter(true));
    reentries.Reset(-3);
    EXPECT_EQ(reentries.max(), 0);
    reentries.Reset(1);
    EXPECT_EQ(reentries.used(), 0) << "a new landing starts over";
    EXPECT_TRUE(reentries.TryReenter(true));
}

// The held fault of the W9 SIM (the board reports CLOSED throughout, the
// conductor does not carry the aircraft): a latch, the minimum push, then
// every hold check fails; the gripper still reports CLOSED, so the hold
// check runs 1 + cap times before the attempt fails.
TEST(CableHoldCheckReentries, TheHeldFaultRunsTheHoldCheckOnePlusCapTimes) {
    Board board(std::vector<bool>(40, true));
    CableLatchPush push;
    push.Start(At(0.0), PushConfig());
    double at = 0.0;
    ASSERT_EQ(RunPush(board, push, &at), Decision::kHoldCheck);
    CableHoldCheckReentries reentries;
    reentries.Reset(2);
    int hold_checks = 1;
    double t = at;
    while (true) {
        t += 4.0;  // each hold check fails by sinking
        board.Advance(t);
        if (!reentries.TryReenter(board.evidence.ClosedFrameFresh(At(t)))) break;
        ++hold_checks;
    }
    EXPECT_EQ(hold_checks, 3);
}

/*****************************************************************************/
// G: FlyToObject to the staging position after any failure
/*****************************************************************************/

// After each kind of failed attempt the vehicle hovers next to the conductor
// on its own thrust (Core's failure hold). Where Core places it then:
// - push timeout or rise guard without a latch (board OPEN): in flight, or on
//   the cable by the gripper's geometry, possibly under another line id;
// - a failed hold check after the re-entries with the board CLOSED: on the
//   cable by the latch, under the landing's (possibly re-acquired) id;
// - after the release decision (OPEN commanded): as in the first case.
// FlyToObject to the staging position under the target cable is accepted in
// every one of them.
TEST(FlyToObjectAfterAFailedCableLanding, AcceptedAfterEveryFailureKind) {
    const int target = 3;
    struct Case {
        const char * kind;
        bool in_flight;
        bool on_cable;
        int on_cable_id;
    };
    const std::vector<Case> cases = {
        {"push timeout, in flight", true, false, -1},
        {"push timeout, gripper at the target conductor", false, true, target},
        {"rise guard without a latch, at another detected line", false, true, 7},
        {"hold check failed, board CLOSED (latched, target id)", false, true, target},
        {"hold check failed, board CLOSED (latched, re-acquired id)", false, true, 5},
        {"OPEN after the latch, geometry", false, true, 6},
    };
    for (const auto & c : cases) {
        EXPECT_TRUE(detail::FlyToObjectStartLocationAllowed(
            c.in_flight, c.on_cable, c.on_cable_id, target, true, true)) << c.kind;
    }
}

// Not without the vehicle flying on its own thrust (perched after a Land, or
// PX4's land detector), except on the target cable as before.
TEST(FlyToObjectAfterAFailedCableLanding, NotFromAnotherCableWithoutOwnThrust) {
    EXPECT_FALSE(detail::FlyToObjectStartLocationAllowed(false, true, 5, 3, true, false));
    EXPECT_TRUE(detail::FlyToObjectStartLocationAllowed(false, true, 3, 3, true, false));
    EXPECT_FALSE(detail::FlyToObjectStartLocationAllowed(false, false, -1, 3, true, true)) << "on the ground";
    EXPECT_FALSE(detail::FlyToObjectStartLocationAllowed(false, true, 3, 3, false, true)) << "not a cable target";
}

// HoverByObject, which continues FlyToObject's arrival, takes the vehicle
// beside a cable on its own thrust as in flight; perched (no own thrust) or
// on the ground it does not.
TEST(FlyToObjectAfterAFailedCableLanding, TheObjectHoverContinuationAgrees) {
    using Handler = iii_drone::control::CombinedDroneAwarenessHandler;
    EXPECT_TRUE(Handler::InFlightOrBesideACableOnOwnThrust(true, false, false));
    EXPECT_TRUE(Handler::InFlightOrBesideACableOnOwnThrust(false, true, true));
    EXPECT_FALSE(Handler::InFlightOrBesideACableOnOwnThrust(false, true, false));
    EXPECT_FALSE(Handler::InFlightOrBesideACableOnOwnThrust(false, false, true));
}
