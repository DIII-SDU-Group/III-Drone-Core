#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <string>
#include <vector>

#include <iii_drone_core/control/waypoint_path_planner.hpp>
#include <iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp>
#include <iii_drone_core/control/terminal_position_tracking_controller.hpp>

using iii_drone::control::Reference;
using iii_drone::control::WaypointPathConstraints;
using iii_drone::control::WaypointPathPlanner;
using iii_drone::control::WaypointPathWaypoint;
using iii_drone::control::WaypointTransition;
using iii_drone::types::point_t;

namespace {

WaypointPathConstraints constraints() {
    return WaypointPathConstraints{1.5, 0.8, 1.5, 0.02};
}

WaypointPathWaypoint blend(double x, double y, double z, double radius = 1.0) {
    return {point_t(x, y, z), 0.0, WaypointTransition::Blend, radius, 0.0};
}

}  // namespace

TEST(WaypointPathPlannerTest, CornerBlendStaysInsideConfiguredEnvelope) {
    const point_t corner(5.0, 0.0, 5.0);
    const auto plan = WaypointPathPlanner().plan(
        Reference(point_t(0.0, 0.0, 5.0), 0.0),
        {
            blend(corner.x(), corner.y(), corner.z()),
            {point_t(5.0, 8.0, 5.0), 0.0, WaypointTransition::Stop, 0.0, 0.0},
        },
        false,
        0,
        constraints()
    );

    bool observed_blend = false;
    for (std::size_t index = 0; index < plan.prefix.references.size(); ++index) {
        if (plan.prefix.primitive_indices[index] != 1) {
            continue;
        }
        observed_blend = true;
        EXPECT_LE((plan.prefix.references[index].position() - corner).norm(), 1.0 + 1.0e-6);
    }
    EXPECT_TRUE(observed_blend);
}

TEST(WaypointPathPlannerTest, LongSuccessorDoesNotChangeLocalBlendGeometry) {
    const Reference start(point_t(0.0, 0.0, 5.0), 0.0);
    const WaypointPathWaypoint corner = blend(5.0, 0.0, 5.0);
    const auto short_plan = WaypointPathPlanner().plan(
        start,
        {corner, {point_t(5.0, 8.0, 5.0), 0.0, WaypointTransition::Stop, 0.0, 0.0}},
        false,
        0,
        constraints()
    );
    const auto long_plan = WaypointPathPlanner().plan(
        start,
        {corner, {point_t(5.0, 80.0, 5.0), 0.0, WaypointTransition::Stop, 0.0, 0.0}},
        false,
        0,
        constraints()
    );

    std::vector<point_t> short_blend;
    std::vector<point_t> long_blend;
    for (std::size_t index = 0; index < short_plan.prefix.references.size(); ++index) {
        if (short_plan.prefix.primitive_indices[index] == 1) {
            short_blend.push_back(short_plan.prefix.references[index].position());
        }
    }
    for (std::size_t index = 0; index < long_plan.prefix.references.size(); ++index) {
        if (long_plan.prefix.primitive_indices[index] == 1) {
            long_blend.push_back(long_plan.prefix.references[index].position());
        }
    }
    ASSERT_EQ(short_blend.size(), long_blend.size());
    for (std::size_t index = 0; index < short_blend.size(); ++index) {
        EXPECT_NEAR((short_blend[index] - long_blend[index]).norm(), 0.0, 1.0e-9);
    }
}

TEST(WaypointPathPlannerTest, RepeatingPathHasContinuousLoopSeamAndBoundedDynamics) {
    const auto limits = constraints();
    const auto plan = WaypointPathPlanner().plan(
        Reference(point_t(-2.0, -2.0, 5.0), 0.0),
        {
            {point_t(0.0, 0.0, 5.0), 0.0, WaypointTransition::Stop, 0.0, 0.0},
            blend(4.0, 0.0, 5.0),
            blend(4.0, 4.0, 5.0),
            blend(0.0, 4.0, 5.0),
            blend(0.0, 0.0, 5.0),
        },
        true,
        1,
        limits
    );

    ASSERT_FALSE(plan.loop.empty());
    EXPECT_LT(plan.loopDurationS(), 32.0);
    EXPECT_NEAR(
        (plan.loop.references.front().position() - plan.loop.references.back().position()).norm(),
        0.0,
        1.0e-6
    );
    EXPECT_NEAR(
        (plan.loop.references.front().velocity() - plan.loop.references.back().velocity()).norm(),
        0.0,
        0.05
    );

    for (const auto & reference : plan.previewReferences()) {
        EXPECT_LE(reference.velocity().norm(), limits.nominal_speed_m_s + 1.0e-6);
        EXPECT_LE(reference.acceleration().norm(), limits.max_acceleration_m_s2 + 1.0e-6);
        EXPECT_NEAR(reference.position().z(), 5.0, 1.0e-6);
    }
    for (std::size_t index = 1; index < plan.loop.references.size(); ++index) {
        const double interval = plan.loop.times_s[index] - plan.loop.times_s[index - 1];
        const double jerk = (
            (plan.loop.references[index].acceleration() -
                plan.loop.references[index - 1].acceleration()) /
            interval
        ).norm();
        EXPECT_LE(jerk, limits.max_jerk_m_s3 + 1.0e-5);
    }

    const auto before = plan.sample(plan.prefixDurationS() + plan.loopDurationS() - 1.0e-4);
    const auto after = plan.sample(plan.prefixDurationS() + plan.loopDurationS() + 1.0e-4);
    EXPECT_LT((before.reference.position() - after.reference.position()).norm(), 0.01);
}

TEST(WaypointPathPlannerTest, RepeatingLoopReportsOriginalGoalWaypointIndices) {
    const auto plan = WaypointPathPlanner().plan(
        Reference(point_t(-2.0, -2.0, 5.0), 0.0),
        {
            {point_t(0.0, 0.0, 5.0), 0.0, WaypointTransition::Stop, 0.0, 0.0},
            blend(4.0, 0.0, 5.0),
            blend(4.0, 4.0, 5.0),
            blend(0.0, 4.0, 5.0),
            blend(0.0, 0.0, 5.0),
        },
        true,
        1,
        constraints()
    );

    ASSERT_FALSE(plan.loop.waypoint_indices.empty());
    EXPECT_EQ(plan.loop.waypoint_indices.front(), 2U);
    EXPECT_EQ(plan.loop.waypoint_indices.back(), 1U);
    for (const uint32_t index : plan.loop.waypoint_indices) {
        EXPECT_GE(index, 1U);
        EXPECT_LT(index, 5U);
    }
}

TEST(WaypointPathPlannerTest, RepeatingPrefixReportsOnlyOriginalGoalWaypointIndices) {
    constexpr uint32_t repeat_from_index = 1;
    constexpr uint32_t waypoint_count = 5;
    const auto plan = WaypointPathPlanner().plan(
        Reference(point_t(-2.0, -2.0, 5.0), 0.0),
        {
            {point_t(0.0, 0.0, 5.0), 0.0, WaypointTransition::Stop, 0.0, 0.0},
            blend(4.0, 0.0, 5.0),
            blend(4.0, 4.0, 5.0),
            blend(0.0, 4.0, 5.0),
            blend(0.0, 0.0, 5.0),
        },
        true,
        repeat_from_index,
        constraints()
    );

    ASSERT_FALSE(plan.prefix.waypoint_indices.empty());
    EXPECT_EQ(plan.prefix.waypoint_indices.back(), repeat_from_index);
    for (const uint32_t index : plan.prefix.waypoint_indices) {
        EXPECT_LT(index, waypoint_count);
    }
}

TEST(WaypointPathPlannerTest, ShortStoppedPathPreservesFiniteRestAtBothBoundaries) {
    const WaypointPathConstraints limits{0.5, 0.5, 0.5, 0.02};
    const Reference seed(point_t::Zero(), 0.0,
        iii_drone::types::vector_t::Zero(), 0.0,
        iii_drone::types::vector_t::Zero(), 0.0);
    const point_t target(0.07F, 0.0F, 0.0F);
    const auto plan = WaypointPathPlanner().plan(
        seed, {{target, 0.0, WaypointTransition::Stop, 0.0, 0.0}},
        false, 0, limits);
    ASSERT_GE(plan.prefix.references.size(), 2U);
    const auto first = plan.sample(0.0).reference;
    const auto last = plan.sample(plan.prefixDurationS()).reference;
    EXPECT_LE((first.position() - seed.position()).norm(), 1.0e-6);
    EXPECT_LE(first.velocity().norm(), 1.0e-6);
    EXPECT_LE(first.acceleration().norm(), 1.0e-6);
    EXPECT_LE(std::abs(first.yaw_rate()), 1.0e-6);
    EXPECT_LE(std::abs(first.yaw_acceleration()), 1.0e-6);
    EXPECT_LE((last.position() - target).norm(), 1.0e-6);
    EXPECT_LE(last.velocity().norm(), 1.0e-6);
    EXPECT_LE(last.acceleration().norm(), 1.0e-6);
    EXPECT_LE(std::abs(last.yaw_rate()), 1.0e-6);
    EXPECT_LE(std::abs(last.yaw_acceleration()), 1.0e-6);
    for (std::size_t index = 1; index < plan.prefix.references.size(); ++index) {
        const double interval = plan.prefix.times_s[index] - plan.prefix.times_s[index - 1];
        const double jerk = (
            (plan.prefix.references[index].acceleration() -
                plan.prefix.references[index - 1].acceleration()) / interval).norm();
        EXPECT_LE(jerk, limits.max_jerk_m_s3 + 1.0e-4);
    }

    iii_drone::control::maneuver::ManeuverReferenceSafetyConfig guard_config;
    guard_config.max_jerk_m_s3 = limits.max_jerk_m_s3;
    iii_drone::control::maneuver::ManeuverReferenceSafetyGuard guard(guard_config);
    using GuardClock = iii_drone::control::maneuver::ManeuverReferenceSafetyGuard::Clock;
    const auto guard_start = GuardClock::time_point{};
    const int plan_ticks = static_cast<int>(std::ceil(plan.prefixDurationS() / 0.05));
    for (int tick = 0; tick <= plan_ticks; ++tick) {
        const auto sample = plan.sample(std::min(tick * 0.05, plan.prefixDurationS())).reference;
        const auto decision = guard.observeReference(
            sample, guard_start + std::chrono::milliseconds(tick * 50));
        EXPECT_EQ(decision.decision,
            iii_drone::control::maneuver::ManeuverReferenceSafetyDecision::ACCEPT)
            << "planned sample " << tick << ": " << decision.reason;
    }
    iii_drone::control::TerminalPositionTrackingController hold(last);
    for (int tick = 1; tick <= 10; ++tick) {
        const auto emission = rclcpp::Time(
            1'000'000'000LL + static_cast<int64_t>(tick) * 50'000'000LL, RCL_ROS_TIME);
        iii_drone::control::Reference held;
        std::string reason;
        const iii_drone::control::State biased_stationary(
            target, iii_drone::types::vector_t(0.24F, 0.0F, 0.0F),
            0.0, iii_drone::types::vector_t::Zero(), emission);
        ASSERT_TRUE(hold.Update(biased_stationary, emission, 0, emission, 0.4, held, reason))
            << reason;
        const auto decision = guard.observeReference(
            held, guard_start + std::chrono::milliseconds((plan_ticks + tick) * 50));
        EXPECT_EQ(decision.decision,
            iii_drone::control::maneuver::ManeuverReferenceSafetyDecision::ACCEPT)
            << "terminal hold sample " << tick << ": " << decision.reason;
    }
}

TEST(WaypointPathPlannerTest, FinalBlendWithoutSuccessorIsStillAStationaryEndpoint) {
    const auto plan = WaypointPathPlanner().plan(
        Reference(point_t(-1.0F, 0.0F, 0.0F), 0.0),
        {blend(0.0, 0.0, 0.0)}, false, 0, constraints());
    const auto end = plan.sample(plan.prefixDurationS()).reference;
    EXPECT_LE(end.position().norm(), 1.0e-6);
    EXPECT_LE(end.velocity().norm(), 1.0e-6);
    EXPECT_LE(end.acceleration().norm(), 1.0e-6);
    EXPECT_LE(std::abs(end.yaw_rate()), 1.0e-6);
    EXPECT_LE(std::abs(end.yaw_acceleration()), 1.0e-6);
}

TEST(WaypointPathPlannerTest, FinalYawIsFlownAlongTheLastSegmentWithinTheYawRateLimit) {
    // Corridor entry: blend through the boundary, turn 90 degrees to the
    // cable axis along the last 3 m segment and stop at the sensing point.
    auto limits = constraints();
    limits.max_yaw_rate_rad_s = 0.5;
    const double final_yaw = M_PI / 2.0;
    const auto plan = WaypointPathPlanner().plan(
        Reference(point_t(-6.0, 0.0, 5.0), 0.0),
        {
            blend(0.0, 0.0, 5.0),
            {point_t(0.0, 3.0, 5.0), final_yaw, WaypointTransition::Stop, 0.0, 0.0},
        },
        false,
        0,
        limits
    );
    ASSERT_FALSE(plan.prefix.references.empty());
    const auto & end = plan.prefix.references.back();
    EXPECT_NEAR(end.yaw(), final_yaw, 1.0e-9);
    EXPECT_LE(end.velocity().norm(), 1.0e-5);

    double max_yaw_rate = 0.0;
    bool turned_before_last_segment = false;
    for (std::size_t index = 0; index < plan.prefix.references.size(); ++index) {
        const auto & reference = plan.prefix.references[index];
        max_yaw_rate = std::max(max_yaw_rate, std::abs(reference.yaw_rate()));
        // Before and through the blended boundary corner the transit yaw holds.
        if (plan.prefix.primitive_indices[index] < 2 && std::abs(reference.yaw()) > 1.0e-6) {
            turned_before_last_segment = true;
        }
    }
    EXPECT_FALSE(turned_before_last_segment);
    EXPECT_LE(max_yaw_rate, 0.5 * 1.01 + 1.0e-6);
    EXPECT_GT(max_yaw_rate, 0.05);

    // The turn begins and ends without a yaw-rate step: the planned yaw rate
    // is continuous in time across the whole path.
    for (double t = 0.0; t + 0.05 <= plan.prefixDurationS(); t += 0.05) {
        const double before = plan.sample(t).reference.yaw_rate();
        const double after = plan.sample(t + 0.05).reference.yaw_rate();
        EXPECT_LE(std::abs(after - before), 0.15) << t;
    }
}

TEST(WaypointPathPlannerTest, YawRateLimitSlowsOnlyTheTurningSegment) {
    auto limits = constraints();
    limits.max_yaw_rate_rad_s = 0.3;
    const auto straight = WaypointPathPlanner().plan(
        Reference(point_t(0.0, 0.0, 5.0), 0.0),
        {{point_t(10.0, 0.0, 5.0), 0.0, WaypointTransition::Stop, 0.0, 0.0}},
        false, 0, limits);
    const auto turning = WaypointPathPlanner().plan(
        Reference(point_t(0.0, 0.0, 5.0), 0.0),
        {{point_t(10.0, 0.0, 5.0), 1.5, WaypointTransition::Stop, 0.0, 0.0}},
        false, 0, limits);
    EXPECT_GT(turning.prefixDurationS(), straight.prefixDurationS());
    double max_speed = 0.0;
    for (const auto & reference : straight.prefix.references) {
        max_speed = std::max(max_speed, static_cast<double>(reference.velocity().norm()));
    }
    // A path without a turn still reaches the configured speed.
    EXPECT_GT(max_speed, 0.9 * limits.nominal_speed_m_s);
}

TEST(WaypointPathPlannerTest, ClimbAndDescentLimitsSlowOnlyTheVerticalLegs) {
    auto limits = constraints();
    limits.nominal_speed_m_s = 2.1;
    limits.max_acceleration_m_s2 = 1.2;
    limits.max_up_velocity_m_s = 1.5;
    limits.max_down_velocity_m_s = 1.0;
    const auto plan = WaypointPathPlanner().plan(
        Reference(point_t(0.0, 0.0, 5.0), 0.0),
        {
            blend(0.0, 0.0, 12.0),   // climb 7 m
            blend(15.0, 0.0, 12.0),  // 15 m level
            {point_t(15.0, 0.0, 4.0), 0.0, WaypointTransition::Stop, 0.0, 0.0},  // descend 8 m
        },
        false, 0, limits);
    double peak_up = 0.0;
    double peak_down = 0.0;
    double peak_level = 0.0;
    for (std::size_t index = 0; index < plan.prefix.references.size(); ++index) {
        const auto & velocity = plan.prefix.references[index].velocity();
        peak_up = std::max(peak_up, static_cast<double>(velocity.z()));
        peak_down = std::max(peak_down, static_cast<double>(-velocity.z()));
        if (std::abs(velocity.z()) < 1.0e-3) {
            peak_level = std::max(peak_level, static_cast<double>(velocity.norm()));
        }
    }
    EXPECT_LE(peak_up, 1.5 * 1.01 + 1.0e-6);
    EXPECT_LE(peak_down, 1.0 * 1.01 + 1.0e-6);
    EXPECT_GT(peak_up, 1.2);
    EXPECT_GT(peak_level, 1.8);  // The level leg still flies near 2.1 m/s.
}

namespace {

using iii_drone::control::WaypointPathPlan;
using iii_drone::control::WaypointPathPrePlan;

// Leave Cable's return route (field 2026-12-14 10:37): waypoint 0 below the
// conductor where the take-off ends (a Stop), then out of the corridor and
// back to the initial position.
std::vector<WaypointPathWaypoint> returnRoute() {
    return {
        {point_t(0.0, 0.0, 17.4), 0.0, WaypointTransition::Stop, 1.0, 0.0},
        {point_t(6.0, 0.0, 17.4), 0.0, WaypointTransition::Blend, 1.0, 0.0},
        {point_t(6.0, 0.0, 10.0), 0.0, WaypointTransition::Stop, 1.0, 0.0},
    };
}

WaypointPathConstraints returnConstraints(double skip_m) {
    WaypointPathConstraints value{1.5, 0.8, 1.5, 0.02};
    value.start_stop_skip_distance_m = skip_m;
    return value;
}

bool restsBeforeEnd(const WaypointPathPlan & plan) {
    // A reference at rest strictly between the start and the end.
    const auto & refs = plan.prefix.references;
    for (std::size_t index = 1; index + 1 < refs.size(); ++index) {
        if (refs[index].velocity().norm() < 1.0e-4 &&
            (refs[index].position() - refs.front().position()).norm() > 0.05 &&
            (refs[index].position() - refs.back().position()).norm() > 0.05) {
            return true;
        }
    }
    return false;
}

std::shared_future<WaypointPathPlan> ready(WaypointPathPlan plan) {
    std::promise<WaypointPathPlan> promise;
    promise.set_value(std::move(plan));
    return promise.get_future().share();
}

}  // namespace

// Item 6 (field 2026-12-14): a path that starts within the tolerance of its
// first waypoint, a Stop, does not stop there; the indices stay the goal's.
TEST(WaypointPathPlannerTest, ReturnRouteStartingAtWaypointZeroDoesNotRestThere) {
    const Reference start(point_t(0.12, 0.05, 17.35), 0.0);
    const auto skipped = WaypointPathPlanner().plan(start, returnRoute(), false, 0, returnConstraints(0.3));
    const auto stopped = WaypointPathPlanner().plan(start, returnRoute(), false, 0, returnConstraints(0.0));

    EXPECT_TRUE(skipped.start_waypoint_skipped);
    EXPECT_FALSE(stopped.start_waypoint_skipped);
    EXPECT_FALSE(restsBeforeEnd(skipped));
    EXPECT_TRUE(restsBeforeEnd(stopped));
    EXPECT_LT(skipped.prefixDurationS(), stopped.prefixDurationS());
    // Feedback indices are the caller's: the first is waypoint 1.
    EXPECT_EQ(skipped.prefix.waypoint_indices.front(), 1U);
    EXPECT_EQ(skipped.prefix.waypoint_indices.back(), 2U);
    EXPECT_LT((skipped.prefix.references.back().position() - point_t(6.0, 0.0, 10.0)).norm(), 1.0e-6);
}

// Farther than the tolerance, waypoint 0 is a real stop; and a Stop later on
// the route (a corridor stop) always stays.
TEST(WaypointPathPlannerTest, StopsAwayFromTheStartStay) {
    const auto far = WaypointPathPlanner().plan(
        Reference(point_t(0.5, 0.0, 17.4), 0.0), returnRoute(), false, 0, returnConstraints(0.3));
    EXPECT_FALSE(far.start_waypoint_skipped);
    EXPECT_TRUE(restsBeforeEnd(far));

    auto route = returnRoute();
    route[1].transition = WaypointTransition::Stop;  // a corridor stop
    const auto corridor = WaypointPathPlanner().plan(
        Reference(point_t(0.1, 0.0, 17.4), 0.0), route, false, 0, returnConstraints(0.3));
    EXPECT_TRUE(corridor.start_waypoint_skipped);
    EXPECT_TRUE(restsBeforeEnd(corridor));
    EXPECT_FALSE(iii_drone::control::SkipsStartStop(point_t(0.1, 0.0, 17.4), route, true, 0.3));
}

// The route pre-planned from the take-off's frozen target is used when the
// path starts near it at rest: the start offset is blended out continuously.
TEST(WaypointPathPlannerTest, PrePlannedRouteIsUsedNearItsStart) {
    const Reference frozen(point_t(0.0, 0.0, 17.4), 0.1);
    const auto constraints = returnConstraints(0.3);
    const auto planned = WaypointPathPlanner().plan(frozen, returnRoute(), false, 0, constraints);
    WaypointPathPrePlan pre_plan;
    const auto now = WaypointPathPrePlan::Clock::now();
    pre_plan.Offer(frozen, returnRoute(), constraints, ready(planned), now);

    // The terminal hold's last command, 0.2 m off the frozen target.
    const Reference start(point_t(0.12, -0.16, 17.4), 0.12);
    std::string note;
    const auto used = pre_plan.Take(start, returnRoute(), false, constraints, 0.3, now, note);
    ASSERT_TRUE(used.has_value()) << note;
    EXPECT_NE(note.find("pre-planned during the take-off (start offset 0.20 m)"), std::string::npos) << note;
    EXPECT_FALSE(pre_plan.Pending());  // taken once

    // Starts where the vehicle's command is, continuous to the planned path.
    const auto first = used->sample(0.0).reference;
    EXPECT_LT((first.position() - start.position()).norm(), 1.0e-9);
    EXPECT_NEAR(first.yaw(), start.yaw(), 1.0e-9);
    EXPECT_LT(first.velocity().norm(), 1.0e-9);
    const double blend_s = std::min(WaypointPathPrePlan::kStartOffsetBlendS, planned.prefixDurationS());
    for (double t = 0.0; t < blend_s; t += 0.01) {
        const auto a = used->sample(t).reference;
        const auto b = used->sample(t + 0.01).reference;
        EXPECT_LT((b.position() - a.position()).norm(), 0.03) << t;
    }
    const double after = blend_s + 0.5;
    EXPECT_LT((used->sample(after).reference.position() - planned.sample(after).reference.position()).norm(), 1.0e-9);
    EXPECT_DOUBLE_EQ(used->prefixDurationS(), planned.prefixDurationS());
}

// Too far off the frozen target, another route, other limits, moving, or no
// pre-plan: plan again (and say why).
TEST(WaypointPathPlannerTest, PrePlannedRouteIsReplannedWhenItDoesNotFit) {
    const Reference frozen(point_t(0.0, 0.0, 17.4), 0.0);
    const auto constraints = returnConstraints(0.3);
    const auto planned = WaypointPathPlanner().plan(frozen, returnRoute(), false, 0, constraints);
    const auto now = WaypointPathPrePlan::Clock::now();
    WaypointPathPrePlan pre_plan;
    std::string note;

    EXPECT_FALSE(pre_plan.Take(frozen, returnRoute(), false, constraints, 0.3, now, note).has_value());
    EXPECT_TRUE(note.empty());

    pre_plan.Offer(frozen, returnRoute(), constraints, ready(planned), now);
    EXPECT_FALSE(pre_plan.Take(Reference(point_t(0.4, 0.0, 17.4), 0.0), returnRoute(), false, constraints, 0.3, now, note));
    EXPECT_NE(note.find("starts 0.40 m from the pre-planned start"), std::string::npos) << note;

    auto other = returnRoute();
    other[2].position.z() = 11.0;
    pre_plan.Offer(frozen, returnRoute(), constraints, ready(planned), now);
    EXPECT_FALSE(pre_plan.Take(frozen, other, false, constraints, 0.3, now, note));
    EXPECT_NE(note.find("differ"), std::string::npos) << note;

    auto faster = constraints;
    faster.nominal_speed_m_s = 2.0;
    pre_plan.Offer(frozen, returnRoute(), constraints, ready(planned), now);
    EXPECT_FALSE(pre_plan.Take(frozen, returnRoute(), false, faster, 0.3, now, note));

    const Reference moving(point_t(0.0, 0.0, 17.4), 0.0, iii_drone::types::vector_t(0.3, 0.0, 0.0), 0.0,
        iii_drone::types::vector_t::Zero(), 0.0);
    pre_plan.Offer(frozen, returnRoute(), constraints, ready(planned), now);
    EXPECT_FALSE(pre_plan.Take(moving, returnRoute(), false, constraints, 0.3, now, note));
    EXPECT_NE(note.find("rest"), std::string::npos) << note;

    pre_plan.Offer(frozen, returnRoute(), constraints, ready(planned), now);
    EXPECT_FALSE(pre_plan.Take(frozen, returnRoute(), false, constraints, 0.3,
        now + WaypointPathPrePlan::kMaxAge + std::chrono::seconds(1), note));
    EXPECT_NE(note.find("expired"), std::string::npos) << note;
}
