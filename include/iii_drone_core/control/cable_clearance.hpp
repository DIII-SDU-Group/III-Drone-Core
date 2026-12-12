#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

#include <eigen3/Eigen/Core>

/**
 * Cable clearance geometry shared by the planners that keep a clearance to
 * the stored conductors and by the checks that validate their output.
 *
 * A conductor is modelled as an infinite line through its stored point along
 * the powerline's horizontal direction (sag is not modelled). Every distance
 * is computed in double precision from the single-precision positions
 * (point_t is Eigen::Vector3f), and a straight piece of path is measured by
 * its exact closest approach, never by samples: a check that samples a
 * segment misses the closest point between two samples, so a planner that
 * sampled its edges produced paths that a validator sampling elsewhere
 * found a few millimetres inside the clearance (SIM int2 2026-12-12, the
 * cable-aware staging fly-to: "reference 21 of 77 ... is 2.00 m from line 3
 * (clearance 2.00 m)").
 *
 * The numeric allowances below are fixed, in metres, and far below any
 * physical clearance or position accuracy; they are not parameters.
 */
namespace iii_drone::control::cable_clearance {

/**
 * A planner plans its path this much farther from every conductor than the
 * clearance it was given (1 mm). Positions are single precision: a point
 * interpolated along a planned edge rounds by up to ~1e-5 m within a few
 * hundred metres of the origin, so a path planned exactly on the clearance
 * could measure a hair inside it once sampled. The margin keeps the planned
 * path, and every reference interpolated along it, outside the clearance.
 * The terminal hold keeps the same margin between its commanded position
 * and the clearance; a cable-aware target must therefore lie at least the
 * clearance plus this margin from every conductor.
 */
constexpr double kPlanningMarginM = 1.0e-3;

/**
 * A check of planned geometry against the clearance (the planner's own
 * validation of the trajectory it streams) treats a distance at most this
 * much below the clearance (0.1 mm) as single-precision rounding of a path
 * planned on it. Ten times smaller than kPlanningMarginM, so a path planned
 * with the margin never comes near it; it only matters where a path must
 * end at a terminal (start or target) that itself lies within the margin.
 */
constexpr double kValidationToleranceM = 1.0e-4;

/**
 * A single-precision value (a float32 action field, a float position)
 * compared with a configured double limit it is meant to equal: 1.2 as a
 * float32 is 1.20000005 m, above a 1.2 m limit. Values within 10 um of the
 * limit are at the limit. Far above float rounding of values below 100 m,
 * far below anything physical.
 */
constexpr double kSinglePrecisionLimitToleranceM = 1.0e-5;

/** value <= limit, allowing kSinglePrecisionLimitToleranceM of rounding. */
inline bool AtMostLimit(double value, double limit) {
    return value <= limit + kSinglePrecisionLimitToleranceM;
}

/** value >= limit, allowing kSinglePrecisionLimitToleranceM of rounding. */
inline bool AtLeastLimit(double value, double limit) {
    return value >= limit - kSinglePrecisionLimitToleranceM;
}

/** The unit horizontal conductor direction from a (float) projection-plane normal. */
template<typename Vector>
inline std::optional<Eigen::Vector3d> HorizontalUnitDirection(const Vector & direction) {
    Eigen::Vector3d horizontal(
        static_cast<double>(direction.x()), static_cast<double>(direction.y()), 0.0);
    const double norm = horizontal.norm();
    if (!(norm > 1.0e-6)) return std::nullopt;
    return Eigen::Vector3d(horizontal / norm);
}

/** Distance from a point to the line through line_point along unit_direction. */
inline double DistanceToLine(
    const Eigen::Vector3d & point,
    const Eigen::Vector3d & line_point,
    const Eigen::Vector3d & unit_direction
) {
    const Eigen::Vector3d delta = point - line_point;
    return (delta - delta.dot(unit_direction) * unit_direction).norm();
}

/** The closest approach of segment a-b to a line. */
struct LineApproach {
    /** Smallest distance along the segment. */
    double distance_m = 0.0;
    /** Where it occurs: 0 at a, 1 at b. */
    double fraction = 0.0;
    /** The point of closest approach. */
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
};

inline LineApproach ClosestApproach(
    const Eigen::Vector3d & a,
    const Eigen::Vector3d & b,
    const Eigen::Vector3d & line_point,
    const Eigen::Vector3d & unit_direction
) {
    const auto perpendicular = [&](const Eigen::Vector3d & value) {
        return Eigen::Vector3d(value - value.dot(unit_direction) * unit_direction);
    };
    // The perpendicular offset along the segment is w + s u, s in [0, 1].
    const Eigen::Vector3d u = perpendicular(b - a);
    const Eigen::Vector3d w = perpendicular(a - line_point);
    const double uu = u.dot(u);
    const double s = uu > 1.0e-18 ? std::clamp(-u.dot(w) / uu, 0.0, 1.0) : 0.0;
    LineApproach approach;
    approach.distance_m = (w + s * u).norm();
    approach.fraction = s;
    approach.point = a + s * (b - a);
    return approach;
}

/**
 * The part of segment a-b closer than threshold_m to a line, as the
 * fractions [enter, exit] (0 at a, 1 at b), or nothing when no point of the
 * segment is that close. The distance along a segment is convex, so the
 * part is one interval.
 */
inline std::optional<std::pair<double, double>> PartCloserThan(
    const Eigen::Vector3d & a,
    const Eigen::Vector3d & b,
    const Eigen::Vector3d & line_point,
    const Eigen::Vector3d & unit_direction,
    double threshold_m
) {
    const auto perpendicular = [&](const Eigen::Vector3d & value) {
        return Eigen::Vector3d(value - value.dot(unit_direction) * unit_direction);
    };
    const Eigen::Vector3d u = perpendicular(b - a);
    const Eigen::Vector3d w = perpendicular(a - line_point);
    // |w + s u|^2 < t^2  <=>  uu s^2 + 2 uw s + (ww - t^2) < 0.
    const double uu = u.dot(u);
    const double uw = u.dot(w);
    const double c = w.dot(w) - threshold_m * threshold_m;
    if (uu <= 1.0e-18) {
        if (c < 0.0) return std::make_pair(0.0, 1.0);
        return std::nullopt;
    }
    const double discriminant = uw * uw - uu * c;
    if (discriminant <= 0.0) return std::nullopt;
    const double root = std::sqrt(discriminant);
    const double enter = std::max(0.0, (-uw - root) / uu);
    const double exit = std::min(1.0, (-uw + root) / uu);
    if (!(enter < exit)) return std::nullopt;
    return std::make_pair(enter, exit);
}

}  // namespace iii_drone::control::cable_clearance
