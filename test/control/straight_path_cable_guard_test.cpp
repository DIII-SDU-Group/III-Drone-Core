#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <iii_drone_core/control/cable_clearance.hpp>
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

// The shared clearance geometry: the exact closest approach of a segment
// (where samples 0.25 m apart reported up to 4 mm more at a 2 m clearance)
// and the part of it inside a threshold.
TEST(CableClearanceGeometry, ClosestApproachIsExactBetweenSamples) {
    namespace cc = iii_drone::control::cable_clearance;
    const Eigen::Vector3d line_point(0.0, 0.0, 0.0);
    const Eigen::Vector3d direction(1.0, 0.0, 0.0);
    // A segment passing 2.0 m above the line, closest at its 40 % point.
    const Eigen::Vector3d a(0.0, -2.0, 2.0);
    const Eigen::Vector3d b(0.0, 3.0, 2.0);
    const auto approach = cc::ClosestApproach(a, b, line_point, direction);
    EXPECT_NEAR(approach.distance_m, 2.0, 1.0e-12);
    EXPECT_NEAR(approach.fraction, 0.4, 1.0e-12);
    // Samples 0.25 m apart straddle the closest point when offset by half.
    const Eigen::Vector3d shifted_a(0.0, -2.125, 2.0);
    double sampled = std::numeric_limits<double>::infinity();
    for (int i = 0; i <= 20; ++i) {
        const Eigen::Vector3d p = shifted_a + 0.25 * i * Eigen::Vector3d::UnitY();
        sampled = std::min(sampled, cc::DistanceToLine(p, line_point, direction));
    }
    EXPECT_GT(sampled, 2.003);
    EXPECT_NEAR(cc::ClosestApproach(shifted_a, shifted_a + 5.0 * Eigen::Vector3d::UnitY(),
        line_point, direction).distance_m, 2.0, 1.0e-12);

    const auto part = cc::PartCloserThan(a, b, line_point, direction, 2.5);
    ASSERT_TRUE(part);
    // |y| < 1.5 at z 2: y from -1.5 to 1.5 is fractions 0.1 to 0.7.
    EXPECT_NEAR(part->first, 0.1, 1.0e-12);
    EXPECT_NEAR(part->second, 0.7, 1.0e-12);
    EXPECT_FALSE(cc::PartCloserThan(a, b, line_point, direction, 2.0));
    // Along the line the distance does not change.
    EXPECT_NEAR(cc::ClosestApproach(Eigen::Vector3d(-5.0, 0.0, 2.0), Eigen::Vector3d(5.0, 0.0, 2.0),
        line_point, direction).distance_m, 2.0, 1.0e-12);
}

// A float32 value equal to a configured double limit is at the limit (a
// cable take-off distance of 1.2 m with a 1.2 m maximum was refused).
TEST(CableClearanceGeometry, SinglePrecisionValuesAtALimitAreAtTheLimit) {
    namespace cc = iii_drone::control::cable_clearance;
    const float requested = 1.2F;
    ASSERT_GT(static_cast<double>(requested), 1.2);
    EXPECT_TRUE(cc::AtMostLimit(requested, 1.2));
    const float low = 0.3F;
    ASSERT_LT(static_cast<double>(low), 0.3 + 1.0e-7);
    EXPECT_TRUE(cc::AtLeastLimit(static_cast<float>(0.3), 0.3));
    EXPECT_FALSE(cc::AtMostLimit(1.2001, 1.2));
    EXPECT_FALSE(cc::AtLeastLimit(0.4999, 0.5));
}
