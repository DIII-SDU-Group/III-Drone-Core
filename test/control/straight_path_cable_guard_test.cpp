#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <iii_drone_core/control/straight_path_cable_guard.hpp>

using iii_drone::control::ConductorLine;
using iii_drone::control::DescribeStraightPathCableViolation;
using iii_drone::control::DistanceToConductor;
using iii_drone::control::FindStraightPathCableViolation;
using iii_drone::types::point_t;
using iii_drone::types::vector_t;

namespace {

// The SIM's stored powerline overview (world frame) as the soak's flights
// recorded it (/mission/powerline_overview_provider/stored_powerline_points
// and _pose, yaw 1.3305 rad): four conductors, the lowest (3) at 2.41 m.
std::vector<ConductorLine> simOverview() {
    const vector_t direction(0.238028F, 0.971258F, 0.0F);
    return {
        {0, point_t(-0.051421F, -1.577052F, 9.193628F), direction},
        {1, point_t(-1.619686F, -1.192670F, 6.203537F), direction},
        {2, point_t(1.452248F, -1.945537F, 4.300957F), direction},
        {3, point_t(-1.614980F, -1.193522F, 2.413962F), direction},
    };
}

constexpr double kGuard = 1.0;

}  // namespace

// Soak-2 S006 (2026-12-12, flight 2026-12-12_08-40-45Z, activation 5): the
// vehicle took off where activation 4 had landed, 2.06 m beside the lowest
// conductor, and the Custom Operation flew FlyToPosition straight to the
// low_entry_side staging target on the far side of it. The straight path
// passed 0.16 m from conductor 3; in SIM the vehicle hit it and hung on it.
TEST(StraightPathCableGuard, RejectsTheActivationFiveStagingThroughTheLowestConductor) {
    const point_t start(-3.00F, 1.82F, 2.44F);
    const point_t low_entry_side(4.860939F, -4.326929F, 1.593522F);
    const auto violation = FindStraightPathCableViolation(start, low_entry_side, simOverview(), kGuard);
    ASSERT_TRUE(violation.has_value());
    EXPECT_EQ(violation->conductor_id, 3);
    EXPECT_LT(violation->path_distance_m, 0.25);
    EXPECT_NEAR(violation->start_distance_m, 2.06, 0.05);
    EXPECT_NEAR(violation->end_distance_m, 7.08, 0.05);
    EXPECT_DOUBLE_EQ(violation->allowed_distance_m, kGuard);
    EXPECT_GT(violation->along_fraction, 0.1);
    EXPECT_LT(violation->along_fraction, 0.4);
    const auto text = DescribeStraightPathCableViolation(*violation, kGuard);
    EXPECT_NE(text.find("conductor 3"), std::string::npos) << text;
    EXPECT_NE(text.find("cable_aware_fly_to_position"), std::string::npos) << text;
}

// Activation 4's staging (flight 2026-12-12_08-12-37Z) started on the
// low_entry_side of the corridor and stays clear.
TEST(StraightPathCableGuard, AcceptsAStagingThatStaysOnItsSideOfTheCorridor) {
    const point_t start(1.89F, -8.76F, 2.48F);
    const point_t low_entry_side(4.837F, -4.339F, 1.742F);
    EXPECT_FALSE(FindStraightPathCableViolation(start, low_entry_side, simOverview(), kGuard).has_value());
}

// The mission's own short legs: Reach Cable's FlyToPosition to its initial
// position 2.0 m under conductor 2, and an approach that ends there.
TEST(StraightPathCableGuard, AcceptsAnApproachThatEndsNearAConductor) {
    const point_t under_conductor_2(1.423F, -1.945F, 2.293F);
    const point_t from_the_side(4.0F, -2.6F, 2.3F);
    EXPECT_FALSE(FindStraightPathCableViolation(from_the_side, under_conductor_2, simOverview(), kGuard).has_value());
    const point_t close_below(1.452F, -1.946F, 3.80F);  // 0.5 m under conductor 2
    EXPECT_FALSE(FindStraightPathCableViolation(from_the_side, close_below, simOverview(), kGuard).has_value());
}

// Leaving a conductor (after Leave Cable) starts inside the guard: allowed as
// long as the leg does not come closer than where it started.
TEST(StraightPathCableGuard, AcceptsADepartureFromAConductor) {
    const point_t on_conductor_2(1.452F, -1.946F, 4.10F);  // 0.2 m below it
    const point_t away(4.5F, -2.7F, 4.10F);
    EXPECT_FALSE(FindStraightPathCableViolation(on_conductor_2, away, simOverview(), kGuard).has_value());
    // From the same start, a leg that first closes in on the conductor is refused.
    const point_t through(1.452F, -1.946F, 4.60F);  // 0.3 m above it
    const auto violation = FindStraightPathCableViolation(on_conductor_2, through, simOverview(), kGuard);
    ASSERT_TRUE(violation.has_value());
    EXPECT_EQ(violation->conductor_id, 2);
    EXPECT_NEAR(violation->allowed_distance_m, 0.2, 1.0e-3);
}

TEST(StraightPathCableGuard, RejectsACrossingBetweenTwoPointsOutsideTheGuard) {
    // 1.5 m either side of conductor 3, the leg dipping under it at 0.5 m.
    const vector_t across(0.971258F, -0.238028F, 0.0F);
    const point_t c3(-1.614980F, -1.193522F, 2.413962F);
    const point_t left = c3 - 1.4F * across - point_t(0.0F, 0.0F, 0.5F);
    const point_t right = c3 + 1.4F * across - point_t(0.0F, 0.0F, 0.5F);
    const auto violation = FindStraightPathCableViolation(left, right, simOverview(), kGuard);
    ASSERT_TRUE(violation.has_value());
    EXPECT_EQ(violation->conductor_id, 3);
    EXPECT_NEAR(violation->path_distance_m, 0.5, 1.0e-3);
    EXPECT_NEAR(violation->along_fraction, 0.5, 1.0e-3);
}

TEST(StraightPathCableGuard, DisabledGuardOrNoConductorsAcceptsEverything) {
    const point_t start(-3.00F, 1.82F, 2.44F);
    const point_t target(4.860939F, -4.326929F, 1.593522F);
    EXPECT_FALSE(FindStraightPathCableViolation(start, target, simOverview(), 0.0).has_value());
    EXPECT_FALSE(FindStraightPathCableViolation(start, target, {}, kGuard).has_value());
    EXPECT_FALSE(FindStraightPathCableViolation(start, start, simOverview(), kGuard).has_value());
}

TEST(StraightPathCableGuard, DistanceIgnoresTheAlongConductorOffset) {
    const auto lines = simOverview();
    const point_t below(-1.614980F, -1.193522F, 0.413962F);
    EXPECT_NEAR(DistanceToConductor(below, lines[3]), 2.0, 1.0e-4);
    const point_t further_along = below + 10.0F * lines[3].direction;
    EXPECT_NEAR(DistanceToConductor(further_along, lines[3]), 2.0, 1.0e-4);
}
