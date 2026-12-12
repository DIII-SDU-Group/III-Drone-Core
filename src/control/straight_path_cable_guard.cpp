#include <iii_drone_core/control/straight_path_cable_guard.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <Eigen/Dense>

#include <iii_drone_core/control/cable_clearance.hpp>
#include <iii_drone_core/utils/math.hpp>

namespace iii_drone::control {

namespace {

using Vector3 = Eigen::Vector3d;

// A leg whose closest approach equals its nearer endpoint (the closest point
// IS that endpoint) must pass; numeric noise in the projection must not fail it.
constexpr double kGuardToleranceM = 1.0e-3;

Vector3 toDouble(const iii_drone::types::point_t & point) {
    return point.cast<double>();
}

Vector3 perpendicular(const Vector3 & value, const Vector3 & direction) {
    return value - value.dot(direction) * direction;
}

}  // namespace

std::vector<ConductorLine> ConductorLinesFromPowerline(
    const iii_drone::adapters::PowerlineAdapter & powerline
) {
    std::vector<ConductorLine> lines;
    for (const auto & line : powerline.single_line_adapters()) {
        // As CableAwareFlyToPositionManeuverServer::cableDirection(): the
        // projection plane's normal is the powerline direction.
        iii_drone::types::vector_t direction = powerline.projection_plane().normal;
        direction.z() = 0.0F;
        if (direction.norm() <= 1.0e-6F) {
            direction = iii_drone::math::quatToMat(line.quaternion()).col(0);
        }
        if (direction.norm() <= 1.0e-6F) {
            direction = iii_drone::types::vector_t(1.0F, 0.0F, 0.0F);
        }
        lines.push_back(ConductorLine{line.id(), line.position(), direction.normalized()});
    }
    return lines;
}

double DistanceToConductor(
    const iii_drone::types::point_t & point,
    const ConductorLine & line
) {
    const Vector3 direction = toDouble(line.direction).normalized();
    return perpendicular(toDouble(point) - toDouble(line.point), direction).norm();
}

std::optional<StraightPathCableViolation> FindStraightPathCableViolation(
    const iii_drone::types::point_t & start,
    const iii_drone::types::point_t & end,
    const std::vector<ConductorLine> & conductors,
    double minimum_distance_m
) {
    if (!std::isfinite(minimum_distance_m) || minimum_distance_m <= 0.0 ||
        !start.allFinite() || !end.allFinite()) {
        return std::nullopt;
    }
    std::optional<StraightPathCableViolation> worst;
    double worst_margin = 0.0;
    for (const auto & line : conductors) {
        if (!line.point.allFinite() || !line.direction.allFinite() ||
            line.direction.norm() <= 1.0e-6F) {
            continue;
        }
        const Vector3 direction = toDouble(line.direction).normalized();
        // The exact closest approach of the leg (as the cable-aware planner
        // measures its own edges).
        const auto approach = cable_clearance::ClosestApproach(
            toDouble(start), toDouble(end), toDouble(line.point), direction);
        const double path_distance = approach.distance_m;
        const double u = approach.fraction;
        const double start_distance =
            cable_clearance::DistanceToLine(toDouble(start), toDouble(line.point), direction);
        const double end_distance =
            cable_clearance::DistanceToLine(toDouble(end), toDouble(line.point), direction);
        const double allowed = std::min({minimum_distance_m, start_distance, end_distance});
        const double margin = path_distance - allowed;
        if (margin >= -kGuardToleranceM) continue;
        if (!worst || margin < worst_margin) {
            worst_margin = margin;
            worst = StraightPathCableViolation{
                line.id, path_distance, start_distance, end_distance, allowed, u};
        }
    }
    return worst;
}

std::string DescribeStraightPathCableViolation(
    const StraightPathCableViolation & violation,
    double minimum_distance_m
) {
    char buffer[512];
    std::snprintf(buffer, sizeof(buffer),
        "the straight path passes %.3f m from stored conductor %d (%.0f%% along it), "
        "closer than %.3f m (the %.2f m straight-path guard, or the nearer end: start %.3f m, "
        "target %.3f m); fly it with cable_aware_fly_to_position, which plans around the conductors",
        violation.path_distance_m, violation.conductor_id, 100.0 * violation.along_fraction,
        violation.allowed_distance_m, minimum_distance_m,
        violation.start_distance_m, violation.end_distance_m);
    return buffer;
}

}  // namespace iii_drone::control
