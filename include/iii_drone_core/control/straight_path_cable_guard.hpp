#pragma once

#include <optional>
#include <string>
#include <vector>

#include <iii_drone_core/adapters/powerline_adapter.hpp>
#include <iii_drone_core/utils/types.hpp>

namespace iii_drone::control {

/**
 * One stored conductor as the cable-aware planner models it: an infinite
 * line through the conductor's stored point, along the powerline's
 * horizontal direction (the same model as CableAwareFlyToPosition's
 * target clearance check). Sag is not modelled.
 */
struct ConductorLine {
    int id = -1;
    iii_drone::types::point_t point = iii_drone::types::point_t::Zero();
    iii_drone::types::vector_t direction = iii_drone::types::vector_t(1.0F, 0.0F, 0.0F);
};

/** The closest approach of a straight leg to one stored conductor. */
struct StraightPathCableViolation {
    int conductor_id = -1;
    /** Closest distance of the leg to the conductor. */
    double path_distance_m = 0.0;
    /** Distances of the leg's start and end to the conductor. */
    double start_distance_m = 0.0;
    double end_distance_m = 0.0;
    /** The smallest distance the leg may come to it: min(guard, start, end). */
    double allowed_distance_m = 0.0;
    /** Fraction of the leg (0 = start, 1 = end) at the closest approach. */
    double along_fraction = 0.0;
};

/** The stored powerline's conductors in the guard's line model. */
std::vector<ConductorLine> ConductorLinesFromPowerline(
    const iii_drone::adapters::PowerlineAdapter & powerline);

/** Distance from a point to a conductor line. */
double DistanceToConductor(
    const iii_drone::types::point_t & point,
    const ConductorLine & line);

/**
 * The straight-leg conductor guard. A straight leg (FlyToPosition, or a
 * waypoint path's entry leg from wherever the vehicle is) may not pass a
 * stored conductor closer than minimum_distance_m, unless the leg starts or
 * ends that close to it: then it may not pass closer than its nearer
 * endpoint. A departure from a conductor and an approach that ends near one
 * are allowed; a leg that crosses a conductor on its way is not.
 *
 * Returns the conductor the leg violates most (smallest path distance
 * relative to its allowed distance), or nothing when the leg is clear or the
 * guard is disabled (minimum_distance_m <= 0, or no conductors).
 */
std::optional<StraightPathCableViolation> FindStraightPathCableViolation(
    const iii_drone::types::point_t & start,
    const iii_drone::types::point_t & end,
    const std::vector<ConductorLine> & conductors,
    double minimum_distance_m);

/** One sentence for a goal rejection: the conductor, the distances, the remedy. */
std::string DescribeStraightPathCableViolation(
    const StraightPathCableViolation & violation,
    double minimum_distance_m);

}  // namespace iii_drone::control
