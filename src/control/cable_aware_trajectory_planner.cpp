#include <iii_drone_core/control/cable_aware_trajectory_planner.hpp>
#include <iii_drone_core/control/cable_clearance.hpp>

#include <iii_drone_core/utils/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <optional>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/QR>

using namespace iii_drone::adapters;
using namespace iii_drone::configuration;
using namespace iii_drone::control;
using namespace iii_drone::types;

namespace {

struct GridIndex {
    int x;
    int y;
    int z;

    bool operator==(const GridIndex & other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct GridIndexHash {
    std::size_t operator()(const GridIndex & index) const {
        std::size_t seed = 0;
        seed ^= std::hash<int>{}(index.x) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        seed ^= std::hash<int>{}(index.y) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        seed ^= std::hash<int>{}(index.z) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        return seed;
    }
};

struct QueueEntry {
    GridIndex index;
    double f_score;

    bool operator<(const QueueEntry & other) const {
        return f_score > other.f_score;
    }
};

double getDouble(const Configuration::SharedPtr & configuration, const std::string & name, double fallback) {
    if (!configuration) {
        return fallback;
    }
    if (configuration->HasParameter(name)) {
        return configuration->GetParameter(name).as_double();
    }
    return fallback;
}

// One planning call reads the clearance and the grid resolution once: the
// point and segment checks run hundreds of thousands of times per A* search,
// and a configuration lookup in each made one search take seconds (W7
// 2026-12-10: 10.4 s). Per thread, so concurrent planners do not share it.
struct PlanningParameters {
    double clearance_m;
    double resolution_m;
};
thread_local const PlanningParameters * t_planning_parameters = nullptr;

class PlanningParameterScope {
public:
    explicit PlanningParameterScope(const PlanningParameters & parameters)
    : previous_(t_planning_parameters) {
        t_planning_parameters = &parameters;
    }
    ~PlanningParameterScope() { t_planning_parameters = previous_; }
    PlanningParameterScope(const PlanningParameterScope &) = delete;
    PlanningParameterScope & operator=(const PlanningParameterScope &) = delete;

private:
    const PlanningParameters * previous_;
};

double gridResolution(const Configuration::SharedPtr & configuration) {
    if (t_planning_parameters) return t_planning_parameters->resolution_m;
    return getDouble(configuration, "/control/trajectory_generator/cable_aware_grid_resolution_m", 0.5);
}

int getInt(const Configuration::SharedPtr & configuration, const std::string & name, int fallback) {
    if (!configuration) {
        return fallback;
    }
    if (configuration->HasParameter(name)) {
        return configuration->GetParameter(name).as_int();
    }
    return fallback;
}

// The speed, climb and descent limits under the profile's PX4 caps; a
// missing configuration (unit tests) leaves the configured ones unbounded.
FlightSpeedLimits plannerSpeedLimits(
    const Configuration::SharedPtr & configuration, const std::string & runtime_profile
) {
    constexpr double unbounded = std::numeric_limits<double>::infinity();
    FlightSpeedLimits limits;
    limits.max_speed_m_s = getDouble(configuration,
        "/control/trajectory_interpolator/interpolation_max_velocity_m_s", unbounded);
    limits.max_up_m_s = getDouble(configuration,
        "/control/trajectory_interpolator/interpolation_max_up_velocity_m_s", unbounded);
    limits.max_down_m_s = getDouble(configuration,
        "/control/trajectory_interpolator/interpolation_max_down_velocity_m_s", unbounded);
    return CapFlightSpeedLimits(limits, ProfileSpeedCaps(runtime_profile));
}

point_t minPoint(const point_t & a, const point_t & b) {
    return point_t(std::min(a.x(), b.x()), std::min(a.y(), b.y()), std::min(a.z(), b.z()));
}

point_t maxPoint(const point_t & a, const point_t & b) {
    return point_t(std::max(a.x(), b.x()), std::max(a.y(), b.y()), std::max(a.z(), b.z()));
}

// Rounding allowance for an escape that runs parallel to a conductor.
constexpr double kEscapeDepthToleranceM = 0.05;

double yawLerp(double yaw0, double yaw1, double alpha) {
    const double delta = std::atan2(std::sin(yaw1 - yaw0), std::cos(yaw1 - yaw0));
    return yaw0 + alpha * delta;
}

} // namespace

CableAwareTrajectoryPlanner::CableAwareTrajectoryPlanner(
    Configuration::SharedPtr configuration,
    rclcpp_lifecycle::LifecycleNode * node
) : configuration_(configuration), runtime_profile_(ProcessRuntimeProfile()), node_(node) { }

ReferenceTrajectory CableAwareTrajectoryPlanner::ComputeReferenceTrajectory(
    const State & start_state,
    const Reference & goal_reference,
    const PowerlineAdapter & powerline,
    bool reset
) {
    if (!has_active_trajectory_ || reset || (goal_reference.position() - goal_reference_.position()).norm() > 1.0e-3) {
        if (!pointIsSafe(goal_reference.position(), powerline)) {
            throw std::runtime_error("CableAwareTrajectoryPlanner: goal position violates cable clearance.");
        }
        const auto waypoints = planAStarPath(start_state.position(), goal_reference.position(), powerline);
        active_trajectory_ = smoothPathLeastSquares(waypoints, start_state, goal_reference);
        trajectory_kind_ = "LLS-smoothed";
        const bool start_requires_terminal_exception = !pointIsSafe(start_state.position(), powerline);
        const bool goal_requires_terminal_exception = false;
        // The smoothed polynomial is not speed-certified: it must stay within
        // the speed, climb and descent limits (below the profile's PX4
        // limits), or the piecewise trajectory, built within them, flies.
        const FlightSpeedLimits speed_limits =
            plannerSpeedLimits(configuration_, runtime_profile_);
        bool smoothing_within_speed_limits = true;
        for (const auto & reference : active_trajectory_.references()) {
            if (!(VelocityLimitRatio(speed_limits, reference.velocity()) <= 1.0 + 1.0e-6)) {
                smoothing_within_speed_limits = false;
                break;
            }
        }
        const bool smoothing_boundary_valid = smoothing_within_speed_limits &&
            trajectoryMeetsBoundaryContract(active_trajectory_, start_state, goal_reference);
        if (!smoothing_boundary_valid || !trajectoryIsSafe(
                active_trajectory_,
                powerline,
                start_state.position(),
                goal_reference.position(),
                start_requires_terminal_exception,
                goal_requires_terminal_exception
            )) {
            RCLCPP_INFO(
                node_->get_logger(),
                "CableAwareTrajectoryPlanner::ComputeReferenceTrajectory(): LLS-smoothed trajectory violates cable clearance or terminal constraints; using piecewise-linear A* trajectory."
            );
            active_trajectory_ = buildPiecewiseLinearTrajectory(waypoints, start_state, goal_reference);
            trajectory_kind_ = "piecewise-linear";
        }
        if (!trajectoryIsSafe(
                active_trajectory_,
                powerline,
                start_state.position(),
                goal_reference.position(),
                start_requires_terminal_exception,
                goal_requires_terminal_exception
            )) {
            throw std::runtime_error(
                "CableAwareTrajectoryPlanner: generated trajectory violates cable clearance: " +
                describeFirstUnsafeReference(
                    active_trajectory_,
                    powerline,
                    start_state.position(),
                    goal_reference.position(),
                    start_requires_terminal_exception,
                    goal_requires_terminal_exception
                ));
        }
        goal_reference_ = goal_reference;
        start_time_ = start_state.stamp();
        has_active_trajectory_ = true;
        active_trajectory_stream_started_ = false;
    } else if (!active_trajectory_stream_started_) {
        start_time_ = start_state.stamp();
        active_trajectory_stream_started_ = true;
        RCLCPP_DEBUG(
            node_->get_logger(),
            "CableAwareTrajectoryPlanner::ComputeReferenceTrajectory(): Starting active cable-aware trajectory stream from current state timestamp."
        );
    }

    const double elapsed_s = std::max(0.0, (start_state.stamp() - start_time_).seconds());
    return sampleActiveTrajectory(elapsed_s);
}

std::vector<point_t> CableAwareTrajectoryPlanner::planAStarPath(
    const point_t & start,
    const point_t & goal,
    const PowerlineAdapter & powerline
) const {
    if (powerline.single_line_adapters().empty()) {
        throw std::runtime_error("CableAwareTrajectoryPlanner: no powerline map available.");
    }
    const bool start_requires_terminal_exception = !pointIsSafe(start, powerline);
    const bool goal_requires_terminal_exception = false;
    if (!pointIsSafe(goal, powerline)) {
        throw std::runtime_error("CableAwareTrajectoryPlanner: goal position violates cable clearance.");
    }
    if (start_requires_terminal_exception) {
        RCLCPP_INFO(
            node_->get_logger(),
            "CableAwareTrajectoryPlanner::planAStarPath(): Start position violates cable clearance; allowing bounded terminal exception while planning escape path."
        );
    }

    const double resolution = gridResolution(configuration_);
    // One search plans with one clearance and grid; the next search reads them again.
    const PlanningParameters planning_parameters{clearance(), resolution};
    const PlanningParameterScope planning_scope(planning_parameters);
    const double margin = getDouble(configuration_, "/control/trajectory_generator/cable_aware_grid_margin_m", 3.0);
    const int max_expansions = getInt(configuration_, "/control/trajectory_generator/cable_aware_max_astar_expansions", 50000);

    point_t bounds_min = minPoint(start, goal);
    point_t bounds_max = maxPoint(start, goal);
    double max_line_z = -std::numeric_limits<double>::infinity();
    double min_cross_corridor_coordinate = std::numeric_limits<double>::infinity();
    double max_cross_corridor_coordinate = -std::numeric_limits<double>::infinity();

    vector_t powerline_direction = powerline.projection_plane().normal;
    powerline_direction.z() = 0.0;
    if (powerline_direction.norm() < 1.0e-6) {
        const vector_t first_direction = iii_drone::math::quatToMat(powerline.single_line_adapters().front().quaternion()).col(0);
        powerline_direction = first_direction;
        powerline_direction.z() = 0.0;
    }
    if (powerline_direction.norm() < 1.0e-6) {
        powerline_direction = vector_t(1.0, 0.0, 0.0);
    }
    powerline_direction.normalize();
    const vector_t cross_corridor_direction(-powerline_direction.y(), powerline_direction.x(), 0.0);

    for (const auto & line : powerline.single_line_adapters()) {
        bounds_min = minPoint(bounds_min, line.position());
        bounds_max = maxPoint(bounds_max, line.position());
        max_line_z = std::max(max_line_z, static_cast<double>(line.position().z()));
        const double cross_corridor_coordinate = line.position().dot(cross_corridor_direction);
        min_cross_corridor_coordinate = std::min(min_cross_corridor_coordinate, cross_corridor_coordinate);
        max_cross_corridor_coordinate = std::max(max_cross_corridor_coordinate, cross_corridor_coordinate);
    }
    bounds_min -= point_t(margin, margin, margin);
    bounds_max += point_t(margin, margin, margin);

    auto toIndex = [&](const point_t & point) {
        return GridIndex{
            static_cast<int>(std::round((point.x() - bounds_min.x()) / resolution)),
            static_cast<int>(std::round((point.y() - bounds_min.y()) / resolution)),
            static_cast<int>(std::round((point.z() - bounds_min.z()) / resolution)),
        };
    };

    auto toPoint = [&](const GridIndex & index) {
        return point_t(
            bounds_min.x() + index.x * resolution,
            bounds_min.y() + index.y * resolution,
            bounds_min.z() + index.z * resolution
        );
    };

    auto inBounds = [&](const GridIndex & index) {
        const point_t point = toPoint(index);
        return point.x() >= bounds_min.x() && point.y() >= bounds_min.y() && point.z() >= bounds_min.z()
            && point.x() <= bounds_max.x() && point.y() <= bounds_max.y() && point.z() <= bounds_max.z();
    };

    auto heuristic = [&](const GridIndex & index) {
        return (toPoint(index) - goal).norm();
    };

    const GridIndex start_index = toIndex(start);
    const GridIndex goal_index = toIndex(goal);

    if (start_index == goal_index) {
        if (!segmentIsSafeForPlanning(
                start,
                goal,
                powerline,
                start,
                goal,
                start_requires_terminal_exception,
                goal_requires_terminal_exception
            )) {
            throw std::runtime_error("CableAwareTrajectoryPlanner: direct path within one grid cell violates cable clearance.");
        }
        path_description_ = "direct 2-waypoint path (start and target in one grid cell)";
        return {start, goal};
    }

    if (segmentIsSafeForPlanning(
            start,
            goal,
            powerline,
            start,
            goal,
            start_requires_terminal_exception,
            goal_requires_terminal_exception
        )) {
        path_description_ = "direct 2-waypoint path";
        return {start, goal};
    }

    std::priority_queue<QueueEntry> open_set;
    std::unordered_map<GridIndex, GridIndex, GridIndexHash> came_from;
    std::unordered_map<GridIndex, double, GridIndexHash> g_score;
    std::unordered_set<GridIndex, GridIndexHash> closed;

    open_set.push({start_index, heuristic(start_index)});
    g_score[start_index] = 0.0;

    const std::array<GridIndex, 26> neighbors = []() {
        std::array<GridIndex, 26> result{};
        int idx = 0;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    if (dx == 0 && dy == 0 && dz == 0) {
                        continue;
                    }
                    result[idx++] = GridIndex{dx, dy, dz};
                }
            }
        }
        return result;
    }();

    // The search runs from the exact start, not its cell's grid point. A
    // start inside the clearance (below a conductor after a take-off) may
    // escape no deeper than it is; its cell's point, up to 0.43 m away, can
    // be deeper, and checked as the start it ended the search at its first
    // expansion: "A* failed to find a cable-safe path" 0.2 s in, depending
    // only on where the grid fell (W7 env3 2026-12-12, N76).
    auto nodePoint = [&](const GridIndex & index) {
        return index == start_index ? start : toPoint(index);
    };

    // Each cell is a neighbour of up to 26 others: check its point once.
    // A segment between two checked cells needs only its interior samples.
    std::unordered_map<GridIndex, bool, GridIndexHash> cell_safe;
    auto cellIsSafe = [&](const GridIndex & index, const point_t & point) {
        const auto found = cell_safe.find(index);
        if (found != cell_safe.end()) {
            return found->second;
        }
        const bool safe = pointIsSafeForPlanning(
            point, powerline, start, goal, start_requires_terminal_exception, goal_requires_terminal_exception);
        cell_safe.emplace(index, safe);
        return safe;
    };
    // An edge is checked by its exact closest approach to every conductor
    // (not by samples, which miss the closest point between two of them).
    auto edgeIsSafe = [&](const point_t & a, const point_t & b) {
        return segmentIsSafeForPlanning(
            a, b, powerline, start, goal, start_requires_terminal_exception, goal_requires_terminal_exception);
    };

    // A* reaches the goal only through its grid cell. When that cell's point
    // lies inside the clearance although the goal does not (a goal within
    // half a cell of the clearance), the search can only exhaust its grid:
    // W7 2026-12-10, the deploy workflow's over-the-top staging goal 2.0 m
    // above the top conductor snapped 0.12 m lower, and every search took
    // 10-11 s before the deterministic detour. Go to the detour at once.
    const bool goal_cell_reachable = cellIsSafe(goal_index, toPoint(goal_index));

    int expansions = 0;
    while (goal_cell_reachable && !open_set.empty() && expansions < max_expansions) {
        const GridIndex current = open_set.top().index;
        open_set.pop();

        if (closed.contains(current)) {
            continue;
        }
        closed.insert(current);
        ++expansions;

        if (current == goal_index) {
            std::vector<point_t> path;
            GridIndex cursor = current;
            path.push_back(goal);
            while (!(cursor == start_index)) {
                cursor = came_from.at(cursor);
                path.push_back(toPoint(cursor));
            }
            path.back() = start;
            std::reverse(path.begin(), path.end());
            if (path.size() >= 2 && !segmentIsSafeForPlanning(
                    start,
                    path[1],
                    powerline,
                    start,
                    goal,
                    start_requires_terminal_exception,
                    goal_requires_terminal_exception
                )) {
                throw std::runtime_error("CableAwareTrajectoryPlanner: exact initial segment violates cable clearance.");
            }
            if (path.size() >= 2 && !segmentIsSafeForPlanning(
                    path[path.size() - 2],
                    goal,
                    powerline,
                    start,
                    goal,
                    start_requires_terminal_exception,
                    goal_requires_terminal_exception
                )) {
                throw std::runtime_error("CableAwareTrajectoryPlanner: exact final segment violates cable clearance.");
            }
            path_description_ = std::to_string(path.size()) + "-waypoint A* path (" +
                std::to_string(expansions) + " expansions)";
            return path;
        }

        const point_t current_point = nodePoint(current);
        if (!cellIsSafe(current, current_point)) {
            continue;
        }
        for (const auto & delta : neighbors) {
            const GridIndex next{current.x + delta.x, current.y + delta.y, current.z + delta.z};
            if (!inBounds(next) || closed.contains(next)) {
                continue;
            }

            const point_t next_point = nodePoint(next);
            // The samples of segmentIsSafeForPlanning, both ends cached.
            if (!cellIsSafe(next, next_point) || !edgeIsSafe(current_point, next_point)) {
                continue;
            }

            const double tentative_g = g_score[current] + (next_point - current_point).norm();
            const auto known_g = g_score.find(next);
            if (known_g == g_score.end() || tentative_g < known_g->second) {
                came_from[next] = current;
                g_score[next] = tentative_g;
                open_set.push({next, tentative_g + heuristic(next)});
            }
        }
    }

    std::map<std::pair<double, bool>, std::string> detour_refusals;
    auto deterministicDetour = [&](double side_sign, bool use_top_detour) -> std::optional<std::vector<point_t>> {
        const double side_coordinate = side_sign < 0.0
            ? min_cross_corridor_coordinate - clearance() - margin
            : max_cross_corridor_coordinate + clearance() + margin;
        auto moveToSide = [&](const point_t & point) {
            const double delta = side_coordinate - point.dot(cross_corridor_direction);
            return point + delta * cross_corridor_direction;
        };

        std::vector<point_t> candidate;
        candidate.push_back(start);
        candidate.push_back(moveToSide(start));

        if (use_top_detour) {
            const double top_z = max_line_z + clearance() + margin;
            point_t start_side_top = candidate.back();
            start_side_top.z() = static_cast<float>(std::max(static_cast<double>(start_side_top.z()), top_z));
            point_t goal_side_top = moveToSide(goal);
            goal_side_top.z() = static_cast<float>(std::max(static_cast<double>(goal_side_top.z()), top_z));
            point_t goal_side = moveToSide(goal);
            candidate.push_back(start_side_top);
            candidate.push_back(goal_side_top);
            candidate.push_back(goal_side);
        } else {
            candidate.push_back(moveToSide(goal));
        }

        candidate.push_back(goal);

        std::vector<point_t> compact;
        compact.reserve(candidate.size());
        for (const point_t & point : candidate) {
            if (compact.empty() || (point - compact.back()).norm() > std::max(0.05, resolution * 0.25)) {
                compact.push_back(point);
            }
        }

        for (std::size_t i = 0; i < compact.size(); ++i) {
            const point_t & from = i == 0 ? compact[0] : compact[i - 1];
            for (const auto & line : powerline.single_line_adapters()) {
                const LineClearance check = checkSegmentAgainstLine(
                    from, compact[i], powerline, line, start, goal,
                    start_requires_terminal_exception, goal_requires_terminal_exception,
                    ClearanceRule::planning);
                if (check.ok) continue;
                char reason[200];
                std::snprintf(reason, sizeof(reason),
                    "leg %zu passes %.4f m from line %d at [%.4f, %.4f, %.4f] (required %.4f m)",
                    i, check.distance_m, line.id(),
                    check.point.x(), check.point.y(), check.point.z(), check.required_m);
                detour_refusals[{side_sign, use_top_detour}] = reason;
                return std::nullopt;
            }
        }
        return compact;
    };

    for (const double side_sign : {-1.0, 1.0}) {
        for (const bool use_top_detour : {false, true}) {
            std::optional<std::vector<point_t>> detour = deterministicDetour(side_sign, use_top_detour);
            if (detour.has_value()) {
                if (!goal_cell_reachable) {
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "CableAwareTrajectoryPlanner::planAStarPath(): the goal lies within half a grid cell of the cable clearance (its cell is inside it); using validated deterministic %s-side %sdetour with %zu waypoint(s).",
                        side_sign < 0.0 ? "negative" : "positive",
                        use_top_detour ? "top " : "",
                        detour->size()
                    );
                } else {
                    RCLCPP_WARN(
                        node_->get_logger(),
                        "CableAwareTrajectoryPlanner::planAStarPath(): A* failed after %d expansions; using validated deterministic %s-side %sdetour with %zu waypoint(s).",
                        expansions,
                        side_sign < 0.0 ? "negative" : "positive",
                        use_top_detour ? "top " : "",
                        detour->size()
                    );
                }
                path_description_ = std::to_string(detour->size()) + "-waypoint deterministic " +
                    (side_sign < 0.0 ? "negative" : "positive") + "-side " +
                    (use_top_detour ? "top " : "") + "detour";
                return detour.value();
            }
        }
    }

    // Enough to replay the geometry from the record: the terminals, their
    // nearest conductors, the search and why each detour was refused.
    const auto nearest = [&](const point_t & point) {
        double best = std::numeric_limits<double>::infinity();
        int best_id = -1;
        for (const auto & line : powerline.single_line_adapters()) {
            const double distance = distanceToCable(point, powerline, line);
            if (distance < best) {
                best = distance;
                best_id = line.id();
            }
        }
        char buffer[160];
        std::snprintf(buffer, sizeof(buffer), "[%.4f, %.4f, %.4f] (%.4f m from line %d)",
            point.x(), point.y(), point.z(), best, best_id);
        return std::string(buffer);
    };
    char buffer[400];
    std::snprintf(buffer, sizeof(buffer),
        "CableAwareTrajectoryPlanner: A* failed to find a cable-safe path from %s to %s "
        "(clearance %.3f m, start escape: %s, %d expansions of at most %d, grid %.2f m, goal cell %s)",
        nearest(start).c_str(), nearest(goal).c_str(), clearance(),
        start_requires_terminal_exception ? "yes" : "no", expansions, max_expansions, resolution,
        goal_cell_reachable ? "clear" : "inside the clearance");
    std::string message = buffer;
    for (const auto & [side_sign, use_top_detour] : std::vector<std::pair<double, bool>>{
             {-1.0, false}, {-1.0, true}, {1.0, false}, {1.0, true}}) {
        message += std::string("; ") + (side_sign < 0.0 ? "negative" : "positive") + "-side " +
            (use_top_detour ? "top " : "") + "detour: " + detour_refusals[{side_sign, use_top_detour}];
    }
    throw std::runtime_error(message);
}

ReferenceTrajectory CableAwareTrajectoryPlanner::smoothPathLeastSquares(
    const std::vector<point_t> & waypoints,
    const State & start_state,
    const Reference & goal_reference
) {
    if (waypoints.size() < 2) {
        return ReferenceTrajectory({goal_reference.CopyWithNewStamp(start_state.stamp())});
    }

    const double avg_velocity = getDouble(configuration_, "/control/trajectory_interpolator/interpolation_avg_velocity_m_s", 0.5);
    const int horizon_count = getInt(configuration_, "/control/trajectory_interpolator/reference_trajectory_length_N", 10);
    const double dt = getDouble(configuration_, "/control/dt", 0.2);

    double path_length = 0.0;
    std::vector<double> cumulative{0.0};
    for (std::size_t i = 1; i < waypoints.size(); ++i) {
        path_length += (waypoints[i] - waypoints[i - 1]).norm();
        cumulative.push_back(path_length);
    }

    duration_s_ = std::max(path_length / std::max(avg_velocity, 1.0e-3), dt * (horizon_count - 1));
    const int sample_count = std::max(horizon_count, static_cast<int>(std::ceil(duration_s_ / dt)) + horizon_count);

    const int degree = std::min<int>(5, static_cast<int>(waypoints.size()) - 1);
    Eigen::MatrixXd A(waypoints.size() + 4, degree + 1);
    Eigen::MatrixXd bx(waypoints.size() + 4, 3);
    A.setZero();
    bx.setZero();

    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        const double t = path_length > 1.0e-6 ? (cumulative[i] / path_length) * duration_s_ : 0.0;
        double pow_t = 1.0;
        for (int j = 0; j <= degree; ++j) {
            A(i, j) = pow_t;
            pow_t *= t;
        }
        bx(i, 0) = waypoints[i].x();
        bx(i, 1) = waypoints[i].y();
        bx(i, 2) = waypoints[i].z();
    }

    const std::size_t velocity_start_row = waypoints.size();
    const std::size_t acceleration_start_row = waypoints.size() + 1;
    const std::size_t velocity_end_row = waypoints.size() + 2;
    const std::size_t acceleration_end_row = waypoints.size() + 3;

    for (int j = 1; j <= degree; ++j) {
        A(velocity_start_row, j) = j;
        A(acceleration_start_row, j) = j >= 2 ? j * (j - 1) : 0.0;
        A(velocity_end_row, j) = j * std::pow(duration_s_, j - 1);
        A(acceleration_end_row, j) = j >= 2 ? j * (j - 1) * std::pow(duration_s_, j - 2) : 0.0;
    }

    bx(velocity_start_row, 0) = start_state.velocity().x();
    bx(velocity_start_row, 1) = start_state.velocity().y();
    bx(velocity_start_row, 2) = start_state.velocity().z();
    bx(velocity_end_row, 0) = goal_reference.velocity().x();
    bx(velocity_end_row, 1) = goal_reference.velocity().y();
    bx(velocity_end_row, 2) = goal_reference.velocity().z();

    const Eigen::MatrixXd coeff = A.colPivHouseholderQr().solve(bx);

    std::vector<Reference> references;
    references.reserve(sample_count);
    for (int i = 0; i < sample_count; ++i) {
        const double t = std::min(duration_s_, i * dt);
        Eigen::RowVectorXd basis(degree + 1);
        Eigen::RowVectorXd dbasis(degree + 1);
        Eigen::RowVectorXd ddbasis(degree + 1);
        for (int j = 0; j <= degree; ++j) {
            basis(j) = std::pow(t, j);
            dbasis(j) = j == 0 ? 0.0 : j * std::pow(t, j - 1);
            ddbasis(j) = j < 2 ? 0.0 : j * (j - 1) * std::pow(t, j - 2);
        }
        const Eigen::RowVector3d p = basis * coeff;
        const Eigen::RowVector3d v = dbasis * coeff;
        const Eigen::RowVector3d a = ddbasis * coeff;
        const double alpha = duration_s_ > 1.0e-6 ? std::clamp(t / duration_s_, 0.0, 1.0) : 1.0;
        references.emplace_back(
            point_t(p.x(), p.y(), p.z()),
            yawLerp(start_state.yaw(), goal_reference.yaw(), alpha),
            vector_t(v.x(), v.y(), v.z()),
            0.0,
            vector_t(a.x(), a.y(), a.z()),
            0.0,
            start_state.stamp() + rclcpp::Duration::from_seconds(t)
        );
    }

    return ReferenceTrajectory(references);
}

ReferenceTrajectory CableAwareTrajectoryPlanner::buildPiecewiseLinearTrajectory(
    const std::vector<point_t> & waypoints,
    const State & start_state,
    const Reference & goal_reference
) {
    if (waypoints.size() < 2) {
        return ReferenceTrajectory({goal_reference.CopyWithNewStamp(start_state.stamp())});
    }

    const double avg_velocity = getDouble(configuration_, "/control/trajectory_interpolator/interpolation_avg_velocity_m_s", 0.5);
    const int horizon_count = getInt(configuration_, "/control/trajectory_interpolator/reference_trajectory_length_N", 10);
    const double dt = getDouble(configuration_, "/control/dt", 0.2);

    double path_length = 0.0;
    for (std::size_t i = 1; i < waypoints.size(); ++i) {
        path_length += (waypoints[i] - waypoints[i - 1]).norm();
    }

    // Sample every validated A* edge independently.  Sampling uniformly over
    // total arc length can place one reference before a waypoint and the next
    // after it; the segment joining those references then cuts the corner and
    // may cross a conductor clearance volume even though both A* edges are
    // safe.  Every step therefore ends on the current edge or exactly on its
    // end waypoint.
    //
    // The speed along the path is rate limited from the start state's
    // along-path speed, through each corner and down to rest at the goal.  A
    // cruise-speed step directly after the (measured) start velocity is a
    // velocity discontinuity that the consumer's continuity guard rejects.
    std::vector<Reference> references;
    references.emplace_back(
        start_state.position(),
        start_state.yaw(),
        start_state.velocity(),
        0.0,
        vector_t::Zero(),
        0.0,
        start_state.stamp()
    );

    const double max_acceleration = std::max(getDouble(configuration_,
        "/control/trajectory_interpolator/interpolation_max_acceleration_m_s2", 0.5), 1.0e-3);
    const FlightSpeedLimits speed_limits =
        plannerSpeedLimits(configuration_, runtime_profile_);
    const double cruise_speed = std::max(std::min(avg_velocity, speed_limits.max_speed_m_s), 1.0e-3);
    // Each edge flies at most its own limit: a climbing or descending edge is
    // slowed to the climb or descent limit (below the profile's PX4 limits).
    const auto edge_cruise_speed = [&](std::size_t end_index) {
        const vector_t edge = waypoints[end_index] - waypoints[end_index - 1];
        return std::max(std::min(cruise_speed, DirectionalSpeedLimit(speed_limits, edge)), 1.0e-3);
    };
    const double speed_step = max_acceleration * dt;

    // Admissible speed at each waypoint: a corner may change the velocity
    // direction by at most one acceleration step; the goal is reached at rest.
    std::vector<double> waypoint_speed(waypoints.size(), cruise_speed);
    for (std::size_t i = 1; i + 1 < waypoints.size(); ++i) {
        waypoint_speed[i] = std::min(edge_cruise_speed(i), edge_cruise_speed(i + 1));
    }
    waypoint_speed.back() = 0.0;
    for (std::size_t i = 1; i + 1 < waypoints.size(); ++i) {
        const vector_t in = waypoints[i] - waypoints[i - 1];
        const vector_t out = waypoints[i + 1] - waypoints[i];
        if (in.norm() < 1.0e-6 || out.norm() < 1.0e-6) continue;
        const double cos_turn = std::clamp(
            static_cast<double>(in.normalized().dot(out.normalized())), -1.0, 1.0);
        const double half_turn_sin = std::sin(0.5 * std::acos(cos_turn));
        if (half_turn_sin > 1.0e-6) {
            waypoint_speed[i] = std::min(waypoint_speed[i], speed_step / (2.0 * half_turn_sin));
        }
    }
    for (std::size_t i = waypoints.size() - 1; i-- > 1;) {
        const double edge = (waypoints[i + 1] - waypoints[i]).norm();
        waypoint_speed[i] = std::min(waypoint_speed[i],
            std::sqrt(waypoint_speed[i + 1] * waypoint_speed[i + 1] +
                2.0 * max_acceleration * edge));
    }

    double speed = 0.0;
    {
        const vector_t first_edge = waypoints[1] - waypoints[0];
        if (first_edge.norm() > 1.0e-6) {
            speed = std::clamp(
                static_cast<double>(start_state.velocity().dot(first_edge.normalized())),
                0.0, edge_cruise_speed(1));
        }
    }

    double distance_travelled = 0.0;
    std::size_t max_steps = 100000;
    for (std::size_t segment = 1; segment < waypoints.size(); ++segment) {
        const vector_t segment_delta = waypoints[segment] - waypoints[segment - 1];
        const double segment_length = segment_delta.norm();
        if (segment_length <= 1.0e-6) continue;
        const vector_t direction = segment_delta / segment_length;
        const double segment_cruise_speed = edge_cruise_speed(segment);
        double along = 0.0;
        while (along < segment_length) {
            if (max_steps-- == 0) {
                throw std::runtime_error(
                    "CableAwareTrajectoryPlanner: piecewise-linear speed profile did not converge.");
            }
            const double remaining = segment_length - along;
            double step_speed = std::min({segment_cruise_speed, speed + speed_step,
                std::sqrt(waypoint_speed[segment] * waypoint_speed[segment] +
                    2.0 * max_acceleration * remaining)});
            step_speed = std::max(step_speed, 1.0e-3);
            const double step_length = std::min(step_speed * dt, remaining);
            along = step_length >= remaining ? segment_length : along + step_length;
            // A shortened step that lands on a waypoint keeps the planned
            // speed; its position lag (< one step) stays within tolerance.
            speed = step_speed;

            const double global_alpha = path_length > 1.0e-6
                ? std::clamp((distance_travelled + along) / path_length, 0.0, 1.0)
                : 1.0;
            const double t = references.size() * dt;
            // A step that ends on the waypoint takes it exactly: the float
            // interpolation would round off the validated path.
            references.emplace_back(
                along >= segment_length
                    ? waypoints[segment]
                    : point_t(waypoints[segment - 1] + along * direction),
                yawLerp(start_state.yaw(), goal_reference.yaw(), global_alpha),
                direction * speed,
                0.0,
                vector_t::Zero(),
                0.0,
                start_state.stamp() + rclcpp::Duration::from_seconds(t)
            );
        }
        distance_travelled += segment_length;
    }

    while (static_cast<int>(references.size()) < horizon_count) {
        const double t = references.size() * dt;
        references.push_back(goal_reference.CopyWithNewStamp(
            start_state.stamp() + rclcpp::Duration::from_seconds(t)));
    }

    duration_s_ = (references.size() - 1) * dt;
    references.back() = goal_reference.CopyWithNewStamp(
        start_state.stamp() + rclcpp::Duration::from_seconds(duration_s_));

    return ReferenceTrajectory(references);
}

bool CableAwareTrajectoryPlanner::trajectoryMeetsBoundaryContract(
    const ReferenceTrajectory & trajectory,
    const State & start_state,
    const Reference & goal_reference
) const {
    constexpr double tolerance = 1.0e-3;
    const auto & references = trajectory.references();
    return !references.empty()
        && (references.front().position() - start_state.position()).norm() <= tolerance
        && (references.front().velocity() - start_state.velocity()).norm() <= tolerance
        && references.front().acceleration().norm() <= tolerance
        && (references.back().position() - goal_reference.position()).norm() <= tolerance
        && (references.back().velocity() - goal_reference.velocity()).norm() <= tolerance
        && (references.back().acceleration() - goal_reference.acceleration()).norm() <= tolerance;
}

bool CableAwareTrajectoryPlanner::trajectoryIsSafe(
    const ReferenceTrajectory & trajectory,
    const PowerlineAdapter & powerline,
    const point_t & start,
    const point_t & goal,
    bool start_requires_terminal_exception,
    bool goal_requires_terminal_exception
) const {
    const auto & references = trajectory.references();
    for (std::size_t i = 0; i < references.size(); ++i) {
        const point_t & from = i == 0 ? references[0].position() : references[i - 1].position();
        if (!segmentKeepsClearance(
                from, references[i].position(), powerline, start, goal,
                start_requires_terminal_exception, goal_requires_terminal_exception,
                ClearanceRule::validation)) {
            return false;
        }
    }
    return true;
}

std::string CableAwareTrajectoryPlanner::describeFirstUnsafeReference(
    const ReferenceTrajectory & trajectory,
    const PowerlineAdapter & powerline,
    const point_t & start,
    const point_t & goal,
    bool start_requires_terminal_exception,
    bool goal_requires_terminal_exception
) const {
    const double clearance_m = clearance();
    const auto & references = trajectory.references();
    const double dt = getDouble(configuration_, "/control/dt", 0.2);
    for (std::size_t i = 0; i < references.size(); ++i) {
        const point_t & from = i == 0 ? references[0].position() : references[i - 1].position();
        for (const auto & line : powerline.single_line_adapters()) {
            const LineClearance check = checkSegmentAgainstLine(
                from, references[i].position(), powerline, line, start, goal,
                start_requires_terminal_exception, goal_requires_terminal_exception,
                ClearanceRule::validation);
            if (check.ok) {
                continue;
            }
            const Eigen::Vector3d direction = lineDirection(powerline, line);
            const Eigen::Vector3d start_d = start.cast<double>();
            const double start_distance = cable_clearance::DistanceToLine(
                start_d, line.position().cast<double>(), direction);
            const bool escape = start_requires_terminal_exception &&
                start_distance < clearance_m + gridResolution(configuration_);
            // Five decimals: a shortfall of a few millimetres must be
            // visible in the record (2026-12-12: "2.00 m ... (clearance 2.00 m)").
            char buffer[900];
            std::snprintf(
                buffer, sizeof(buffer),
                "%s %zu of %zu (t %.1f s) at [%.4f, %.4f, %.4f] is %.5f m from line %d "
                "(required %.5f m: clearance %.3f m %s; short by %.2f mm); "
                "line %d passes [%.4f, %.4f, %.4f] along [%.4f, %.4f, 0]; "
                "start [%.4f, %.4f, %.4f] is %.5f m from it (start escape: %s); "
                "%s trajectory of %zu references over a %s",
                i == 0 ? "reference" : "segment to reference",
                i, references.size(), static_cast<double>(i) * dt,
                check.point.x(), check.point.y(), check.point.z(),
                check.distance_m, line.id(), check.required_m, clearance_m,
                check.required_m < clearance_m ? "less the 0.1 mm validation tolerance" : "",
                1000.0 * (check.required_m - check.distance_m),
                line.id(), line.position().x(), line.position().y(), line.position().z(),
                direction.x(), direction.y(),
                start_d.x(), start_d.y(), start_d.z(), start_distance, escape ? "yes" : "no",
                trajectory_kind_.c_str(), references.size(), path_description_.c_str());
            return buffer;
        }
    }
    return "no unsafe reference found";
}

CableAwareTrajectoryPlanner::LineClearance CableAwareTrajectoryPlanner::checkSegmentAgainstLine(
    const point_t & a,
    const point_t & b,
    const PowerlineAdapter & powerline,
    const SingleLineAdapter & line,
    const point_t & start,
    const point_t & goal,
    bool start_requires_terminal_exception,
    bool goal_requires_terminal_exception,
    ClearanceRule rule
) const {
    const double clearance_m = clearance();
    const Eigen::Vector3d direction = lineDirection(powerline, line);
    const Eigen::Vector3d line_point = line.position().cast<double>();
    const Eigen::Vector3d ad = a.cast<double>();
    const Eigen::Vector3d bd = b.cast<double>();

    double required_m = clearance_m - cable_clearance::kValidationToleranceM;
    if (rule == ClearanceRule::planning) {
        // Planned geometry keeps the planning margin, except up to a
        // terminal (start or target) that itself lies inside the margin:
        // there it may come as close as that terminal, never closer than the
        // clearance. (A point inside the clearance is the escape below.)
        required_m = clearance_m + cable_clearance::kPlanningMarginM;
        for (const point_t * endpoint : {&a, &b}) {
            if (*endpoint != start && *endpoint != goal) continue;
            const double endpoint_distance = cable_clearance::DistanceToLine(
                endpoint->cast<double>(), line_point, direction);
            if (endpoint_distance >= clearance_m) {
                // 1 nm: the closest approach at an endpoint is computed
                // differently from the endpoint's own distance.
                required_m = std::min(required_m, endpoint_distance - 1.0e-9);
            }
        }
    }

    LineClearance result;
    const cable_clearance::LineApproach approach =
        cable_clearance::ClosestApproach(ad, bd, line_point, direction);
    result.distance_m = approach.distance_m;
    result.required_m = required_m;
    result.point = approach.point;
    result.ok = approach.distance_m >= required_m;
    if (result.ok) {
        return result;
    }
    const auto escapes = [&](const point_t & terminal) {
        return segmentAllowedByTerminalException(ad, bd, approach.distance_m, terminal.cast<double>(),
            line_point, direction, required_m,
            rule == ClearanceRule::validation ? cable_clearance::kValidationToleranceM : 0.0);
    };
    result.ok = (start_requires_terminal_exception && escapes(start)) ||
        (goal_requires_terminal_exception && escapes(goal));
    return result;
}

bool CableAwareTrajectoryPlanner::segmentAllowedByTerminalException(
    const Eigen::Vector3d & a,
    const Eigen::Vector3d & b,
    double closest_distance_m,
    const Eigen::Vector3d & terminal,
    const Eigen::Vector3d & line_point,
    const Eigen::Vector3d & direction,
    double required_m,
    double tolerance_m
) const {
    const double resolution = gridResolution(configuration_);
    const double clearance_m = clearance();
    const double terminal_distance = cable_clearance::DistanceToLine(terminal, line_point, direction);
    if (terminal_distance >= clearance_m + resolution) {
        return false;
    }
    // Inside the clearance an escape may stay as deep as it started but
    // never get closer to this conductor. (A fixed 3 m radius around the
    // start refused a trajectory still settling from a take-off, 0.01 m
    // inside the clearance but farther out than its start, and would have
    // allowed one moving towards the conductor.)
    if (closest_distance_m < terminal_distance - kEscapeDepthToleranceM - tolerance_m) {
        return false;
    }
    // ... and stays near the terminal along the conductor. The along offset
    // is linear along the segment: the ends of the part that is closer than
    // required bound it.
    const auto part = cable_clearance::PartCloserThan(a, b, line_point, direction, required_m);
    if (!part) {
        return true;
    }
    const double along_exception_radius = 2.0 * clearance_m + resolution + tolerance_m;
    for (const double fraction : {part->first, part->second}) {
        const Eigen::Vector3d point = a + fraction * (b - a);
        if (std::abs((point - terminal).dot(direction)) > along_exception_radius) {
            return false;
        }
    }
    return true;
}

bool CableAwareTrajectoryPlanner::segmentKeepsClearance(
    const point_t & a,
    const point_t & b,
    const PowerlineAdapter & powerline,
    const point_t & start,
    const point_t & goal,
    bool start_requires_terminal_exception,
    bool goal_requires_terminal_exception,
    ClearanceRule rule
) const {
    for (const auto & line : powerline.single_line_adapters()) {
        if (!checkSegmentAgainstLine(
                a, b, powerline, line, start, goal,
                start_requires_terminal_exception, goal_requires_terminal_exception, rule).ok) {
            return false;
        }
    }
    return true;
}

bool CableAwareTrajectoryPlanner::segmentIsSafe(
    const point_t & a,
    const point_t & b,
    const PowerlineAdapter & powerline
) const {
    return segmentKeepsClearance(a, b, powerline, a, b, false, false, ClearanceRule::validation);
}

bool CableAwareTrajectoryPlanner::segmentIsSafeForPlanning(
    const point_t & a,
    const point_t & b,
    const PowerlineAdapter & powerline,
    const point_t & start,
    const point_t & goal,
    bool start_requires_terminal_exception,
    bool goal_requires_terminal_exception
) const {
    return segmentKeepsClearance(
        a, b, powerline, start, goal,
        start_requires_terminal_exception, goal_requires_terminal_exception,
        ClearanceRule::planning);
}

bool CableAwareTrajectoryPlanner::pointIsSafe(
    const point_t & point,
    const PowerlineAdapter & powerline
) const {
    const double clearance_m = clearance();
    for (const auto & line : powerline.single_line_adapters()) {
        if (distanceToCable(point, powerline, line) < clearance_m) {
            return false;
        }
    }
    return true;
}

bool CableAwareTrajectoryPlanner::pointIsSafeForPlanning(
    const point_t & point,
    const PowerlineAdapter & powerline,
    const point_t & start,
    const point_t & goal,
    bool start_requires_terminal_exception,
    bool goal_requires_terminal_exception
) const {
    return segmentKeepsClearance(
        point, point, powerline, start, goal,
        start_requires_terminal_exception, goal_requires_terminal_exception,
        ClearanceRule::planning);
}

bool CableAwareTrajectoryPlanner::pointIsAllowedByTerminalException(
    const point_t & point,
    const point_t & terminal,
    const PowerlineAdapter & powerline,
    const SingleLineAdapter & line
) const {
    const Eigen::Vector3d p = point.cast<double>();
    const Eigen::Vector3d line_point = line.position().cast<double>();
    const Eigen::Vector3d direction = lineDirection(powerline, line);
    return segmentAllowedByTerminalException(
        p, p, cable_clearance::DistanceToLine(p, line_point, direction), terminal.cast<double>(),
        line_point, direction, clearance(), 0.0);
}

Eigen::Vector3d CableAwareTrajectoryPlanner::lineDirection(
    const PowerlineAdapter & powerline,
    const SingleLineAdapter & line
) const {
    if (const auto direction = cable_clearance::HorizontalUnitDirection(powerline.projection_plane().normal)) {
        return *direction;
    }
    const vector_t line_x = iii_drone::math::quatToMat(line.quaternion()).col(0);
    const double norm = line_x.cast<double>().norm();
    if (!(norm > 1.0e-6)) {
        return Eigen::Vector3d::UnitX();
    }
    return line_x.cast<double>() / norm;
}

double CableAwareTrajectoryPlanner::clearance() const {
    if (t_planning_parameters) return t_planning_parameters->clearance_m;
    return getDouble(configuration_, "/control/trajectory_generator/cable_aware_clearance_m", 1.0);
}

double CableAwareTrajectoryPlanner::distanceToCable(
    const point_t & point,
    const PowerlineAdapter & powerline,
    const SingleLineAdapter & line
) const {
    return cable_clearance::DistanceToLine(
        point.cast<double>(), line.position().cast<double>(), lineDirection(powerline, line));
}

ReferenceTrajectory CableAwareTrajectoryPlanner::sampleActiveTrajectory(double elapsed_s) const {
    if (active_trajectory_.references().empty()) {
        return active_trajectory_;
    }

    const int N = getInt(configuration_, "/control/trajectory_interpolator/reference_trajectory_length_N", 10);
    const double dt = getDouble(configuration_, "/control/dt", 0.2);
    const auto & base = active_trajectory_.references();
    std::vector<Reference> sampled;
    sampled.reserve(N);

    for (int i = 0; i < N; ++i) {
        const double t = std::min(duration_s_, elapsed_s + i * dt);
        if (t >= duration_s_ - 1.0e-9) {
            sampled.push_back(base.back().CopyWithNewStamp(
                rclcpp::Clock().now() + rclcpp::Duration::from_seconds(i * dt)));
            continue;
        }
        const std::size_t index = std::min<std::size_t>(
            base.size() - 1,
            static_cast<std::size_t>(std::round(t / dt))
        );
        sampled.push_back(base[index].CopyWithNewStamp(rclcpp::Clock().now() + rclcpp::Duration::from_seconds(i * dt)));
    }

    return ReferenceTrajectory(sampled);
}
