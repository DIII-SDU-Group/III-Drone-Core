#include <iii_drone_core/control/cable_aware_trajectory_planner.hpp>
#include <iii_drone_core/control/maneuver/goal_rejection_reason.hpp>
#include <iii_drone_core/control/cable_clearance.hpp>

#include <iii_drone_core/utils/math.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <limits>
#include <map>
#include <optional>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <vector>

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

// One A* node: its cost from the start, where it came from and what the
// search knows about it. Stored in flat arrays over the bounded grid (or a
// hash map for a grid too large to allocate), so that a neighbour costs one
// array access instead of four hash-map lookups.
constexpr std::uint8_t kNodeClosed = 1U;
constexpr std::uint8_t kNodeSafetyKnown = 2U;
constexpr std::uint8_t kNodeSafe = 4U;

// A flat grid up to this many cells (9 bytes each: 36 MB); a larger one
// (a very long diagonal flight) keeps the touched cells in a hash map.
constexpr std::int64_t kMaxFlatGridCells = 4000000;

class FlatNodeStore {
public:
    explicit FlatNodeStore(std::int64_t cells)
    : g_(static_cast<std::size_t>(cells), std::numeric_limits<float>::infinity()),
      parent_(static_cast<std::size_t>(cells), -1),
      flags_(static_cast<std::size_t>(cells), 0U) {}

    float g(std::int64_t key) const { return g_[static_cast<std::size_t>(key)]; }
    void setG(std::int64_t key, float value) { g_[static_cast<std::size_t>(key)] = value; }
    std::int64_t parent(std::int64_t key) const { return parent_[static_cast<std::size_t>(key)]; }
    void setParent(std::int64_t key, std::int64_t value) {
        parent_[static_cast<std::size_t>(key)] = static_cast<std::int32_t>(value);
    }
    std::uint8_t flags(std::int64_t key) const { return flags_[static_cast<std::size_t>(key)]; }
    void setFlags(std::int64_t key, std::uint8_t value) { flags_[static_cast<std::size_t>(key)] = value; }

private:
    std::vector<float> g_;
    std::vector<std::int32_t> parent_;
    std::vector<std::uint8_t> flags_;
};

class HashNodeStore {
public:
    explicit HashNodeStore(std::size_t expected) { nodes_.reserve(expected); }

    float g(std::int64_t key) const {
        const auto found = nodes_.find(key);
        return found == nodes_.end() ? std::numeric_limits<float>::infinity() : found->second.g;
    }
    void setG(std::int64_t key, float value) { nodes_[key].g = value; }
    std::int64_t parent(std::int64_t key) const {
        const auto found = nodes_.find(key);
        return found == nodes_.end() ? -1 : found->second.parent;
    }
    void setParent(std::int64_t key, std::int64_t value) { nodes_[key].parent = value; }
    std::uint8_t flags(std::int64_t key) const {
        const auto found = nodes_.find(key);
        return found == nodes_.end() ? 0U : found->second.flags;
    }
    void setFlags(std::int64_t key, std::uint8_t value) { nodes_[key].flags = value; }

private:
    struct Node {
        float g = std::numeric_limits<float>::infinity();
        std::int64_t parent = -1;
        std::uint8_t flags = 0U;
    };
    std::unordered_map<std::int64_t, Node> nodes_;
};

struct QueueEntry {
    float f_score;
    float g_score;
    std::int64_t key;

    // A min-heap on f; among equal f the deeper node (larger g) first, so
    // that a search in open space runs straight at the goal instead of
    // expanding every node of equal cost.
    bool operator<(const QueueEntry & other) const {
        if (f_score != other.f_score) return f_score > other.f_score;
        return g_score < other.g_score;
    }
};

// The length of the shortest 26-connected grid path between two cells in
// free space (3D octile distance): never longer than the shortest path
// around obstacles, so A* stays optimal, and much tighter than the straight
// line, so it expands far fewer nodes.
double octileDistance(int dx, int dy, int dz, double resolution) {
    std::array<int, 3> d{std::abs(dx), std::abs(dy), std::abs(dz)};
    std::sort(d.begin(), d.end());  // d[0] <= d[1] <= d[2]
    constexpr double kSqrt2 = 1.4142135623730951;
    constexpr double kSqrt3 = 1.7320508075688772;
    return resolution * (kSqrt3 * d[0] + kSqrt2 * (d[1] - d[0]) + (d[2] - d[1]));
}

double threadCpuSeconds() {
    timespec now{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &now) != 0) return 0.0;
    return static_cast<double>(now.tv_sec) + 1.0e-9 * static_cast<double>(now.tv_nsec);
}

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
    // The conductors' common horizontal direction (from the projection
    // plane), computed once per plan; empty when the plane gives none.
    std::optional<Eigen::Vector3d> plane_direction;
    // The planning deadline (none: no limit) and its limit.
    std::optional<std::chrono::steady_clock::time_point> deadline;
    double time_limit_s = 0.0;
    std::chrono::steady_clock::time_point started{};
    // The clock of the planner's time limit (empty: steady_clock).
    const std::function<std::chrono::steady_clock::time_point()> * clock = nullptr;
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

std::string CableAwarePlanSummary::Describe() const {
    char buffer[640];
    if (grid_x > 0) {
        std::snprintf(buffer, sizeof(buffer),
            "%s: %s, %d of at most %d A* expansions, grid %dx%dx%d cells of %.2f m "
            "(%d cells checked, floor z %.2f m), path %.1f m with %zu waypoints, %s trajectory of %zu "
            "references (%.1f s), clearance %.2f m; planned in %.3f s (CPU %.3f s, limit %.1f s)",
            succeeded ? "planned" : "failed", path_description.c_str(), expansions, max_expansions,
            grid_x, grid_y, grid_z, grid_resolution_m, cells_checked, floor_z_m, path_length_m, waypoints,
            trajectory_kind.c_str(), references, trajectory_duration_s, clearance_m,
            wall_s, cpu_s, time_limit_s);
    } else {
        std::snprintf(buffer, sizeof(buffer),
            "%s: %s, no A* search, path %.1f m with %zu waypoints, %s trajectory of %zu "
            "references (%.1f s), clearance %.2f m; planned in %.3f s (CPU %.3f s, limit %.1f s)",
            succeeded ? "planned" : "failed", path_description.c_str(), path_length_m, waypoints,
            trajectory_kind.c_str(), references, trajectory_duration_s, clearance_m,
            wall_s, cpu_s, time_limit_s);
    }
    return buffer;
}

bool CableAwareTrajectoryPlanner::NeedsPlan(const Reference & goal_reference, bool reset) const {
    return !has_active_trajectory_ || reset ||
        (goal_reference.position() - goal_reference_.position()).norm() > 1.0e-3;
}

namespace {

// The planning time limit (0 or less: none). Read once per plan.
double planningTimeLimit(const Configuration::SharedPtr & configuration) {
    return getDouble(configuration, "/control/trajectory_generator/cable_aware_planning_time_limit_s", 0.0);
}

std::chrono::steady_clock::time_point planningNow(
    const std::function<std::chrono::steady_clock::time_point()> * clock
) {
    return clock && *clock ? (*clock)() : std::chrono::steady_clock::now();
}

PlanningParameters makePlanningParameters(
    const Configuration::SharedPtr & configuration,
    const PowerlineAdapter & powerline,
    double clearance_m,
    const std::function<std::chrono::steady_clock::time_point()> * clock,
    std::chrono::steady_clock::time_point started
) {
    PlanningParameters parameters{
        clearance_m, gridResolution(configuration),
        cable_clearance::HorizontalUnitDirection(powerline.projection_plane().normal),
        std::nullopt, planningTimeLimit(configuration), started, clock};
    if (parameters.time_limit_s > 0.0) {
        parameters.deadline = parameters.started + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(parameters.time_limit_s));
    }
    return parameters;
}

// Throws once the active plan has used up its time limit: a plan that
// cannot finish in time fails clearly with its duration instead of holding
// the vehicle indefinitely. Checked inside every search (every 256
// expansions), at each stage boundary (after each search, the lift, the
// detours, trajectory generation and validation) and at the end of the plan,
// so a plan that exceeded its limit never succeeds.
void enforcePlanningDeadline(const char * phase) {
    if (!t_planning_parameters || !t_planning_parameters->deadline) return;
    const auto now = planningNow(t_planning_parameters->clock);
    if (now < *t_planning_parameters->deadline) return;
    char buffer[320];
    std::snprintf(buffer, sizeof(buffer),
        "CableAwareTrajectoryPlanner: planning exceeded its %g s time limit "
        "(/control/trajectory_generator/cable_aware_planning_time_limit_s) after %.3f s, during %s",
        t_planning_parameters->time_limit_s,
        std::chrono::duration<double>(now - t_planning_parameters->started).count(), phase);
    throw iii_drone::control::maneuver::CodedFailure(
        iii_drone::control::maneuver::ReasonCode::PLANNING_TIME_LIMIT, buffer);
}

double pathLength(const std::vector<point_t> & waypoints) {
    double length = 0.0;
    for (std::size_t i = 1; i < waypoints.size(); ++i) {
        length += (waypoints[i] - waypoints[i - 1]).cast<double>().norm();
    }
    return length;
}

}  // namespace

ReferenceTrajectory CableAwareTrajectoryPlanner::ComputeReferenceTrajectory(
    const State & start_state,
    const Reference & goal_reference,
    const PowerlineAdapter & powerline,
    bool reset,
    std::optional<double> altitude_floor_m
) {
    if (NeedsPlan(goal_reference, reset)) {
        const double cpu_started = threadCpuSeconds();
        const PlanningClock * clock = planning_clock_ ? &planning_clock_ : nullptr;
        const auto plan_started = planningNow(clock);
        // One plan reads its parameters once (clearance, grid, time limit)
        // and the conductors' direction once, for the search and the
        // validation of its trajectory alike.
        const PlanningParameters planning_parameters =
            makePlanningParameters(configuration_, powerline, clearance(), clock, plan_started);
        const PlanningParameterScope planning_scope(planning_parameters);
        summary_ = CableAwarePlanSummary{};
        summary_.planned = true;
        // iii-parameter-snapshot: /control/trajectory_generator/cable_aware_* this plan's own values, recorded in its summary; the next plan reads them again
        summary_.clearance_m = planning_parameters.clearance_m;
        // iii-parameter-snapshot: /control/trajectory_generator/cable_aware_* this plan's limit, recorded in its summary
        summary_.time_limit_s = std::max(0.0, planning_parameters.time_limit_s);
        const auto finishSummary = [&](bool succeeded) {
            summary_.succeeded = succeeded;
            summary_.wall_s = std::chrono::duration<double>(planningNow(clock) - plan_started).count();
            summary_.cpu_s = std::max(0.0, threadCpuSeconds() - cpu_started);
        };
        try {
            if (!pointIsSafe(goal_reference.position(), powerline)) {
                throw std::runtime_error("CableAwareTrajectoryPlanner: goal position violates cable clearance.");
            }
            const auto waypoints = planAStarPath(
                start_state.position(), goal_reference.position(), powerline, altitude_floor_m);
            summary_.waypoints = waypoints.size();
            summary_.path_length_m = pathLength(waypoints);
            summary_.path_description = path_description_;
            enforcePlanningDeadline("trajectory generation");
            const bool start_requires_terminal_exception = !pointIsSafe(start_state.position(), powerline);
            const bool goal_requires_terminal_exception = false;
            const auto isSafe = [&](const ReferenceTrajectory & trajectory) {
                return trajectoryIsSafe(
                    trajectory, powerline, start_state.position(), goal_reference.position(),
                    start_requires_terminal_exception, goal_requires_terminal_exception);
            };
            active_trajectory_ = smoothPathLeastSquares(waypoints, start_state, goal_reference);
            trajectory_kind_ = "LLS-smoothed";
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
            // Each candidate is validated once: the smoothed one, or else
            // the piecewise-linear one that replaces it.
            const bool smoothing_valid = smoothing_within_speed_limits &&
                trajectoryMeetsBoundaryContract(active_trajectory_, start_state, goal_reference) &&
                isSafe(active_trajectory_);
            if (!smoothing_valid) {
                RCLCPP_DEBUG(
                    node_->get_logger(),
                    "CableAwareTrajectoryPlanner::ComputeReferenceTrajectory(): LLS-smoothed trajectory violates cable clearance or terminal constraints; using piecewise-linear A* trajectory."
                );
                active_trajectory_ = buildPiecewiseLinearTrajectory(waypoints, start_state, goal_reference);
                trajectory_kind_ = "piecewise-linear";
                enforcePlanningDeadline("trajectory validation");
                if (!isSafe(active_trajectory_)) {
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
            }
            summary_.trajectory_kind = trajectory_kind_;
            summary_.references = active_trajectory_.references().size();
            summary_.trajectory_duration_s = duration_s_;
            // A plan that finished past its limit fails too.
            enforcePlanningDeadline("the end of planning");
        } catch (const std::exception & error) {
            // A failed plan leaves no active trajectory: the next request
            // plans again instead of streaming a stale one.
            has_active_trajectory_ = false;
            summary_.path_description = path_description_;
            finishSummary(false);
            // The failure keeps its stable code (time limit, no path) for the
            // maneuver's result; any other planner failure is PLANNER_FAILED.
            const auto * coded = dynamic_cast<const iii_drone::control::maneuver::CodedFailure *>(&error);
            throw iii_drone::control::maneuver::CodedFailure(
                coded ? coded->code() : iii_drone::control::maneuver::ReasonCode::PLANNER_FAILED,
                std::string(error.what()) + " [" + summary_.Describe() + "]");
        }
        finishSummary(true);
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
    const PowerlineAdapter & powerline,
    std::optional<double> altitude_floor_m
) const {
    if (powerline.single_line_adapters().empty()) {
        throw std::runtime_error("CableAwareTrajectoryPlanner: no powerline map available.");
    }
    // Called on its own (tests), the search reads its parameters here.
    std::optional<PlanningParameters> own_parameters;
    std::optional<PlanningParameterScope> own_scope;
    if (!t_planning_parameters) {
        const PlanningClock * clock = planning_clock_ ? &planning_clock_ : nullptr;
        own_parameters.emplace(makePlanningParameters(configuration_, powerline, clearance(), clock, planningNow(clock)));
        own_scope.emplace(*own_parameters);
    }
    path_description_ = "no path";
    summary_.expansions = 0;
    summary_.grid_x = summary_.grid_y = summary_.grid_z = 0;
    summary_.cells_checked = 0;
    summary_.path_kind = "none";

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
    const double margin = getDouble(configuration_, "/control/trajectory_generator/cable_aware_grid_margin_m", 3.0);
    const int max_expansions = getInt(configuration_, "/control/trajectory_generator/cable_aware_max_astar_expansions", 50000);
    // iii-parameter-snapshot: /control/trajectory_generator/cable_aware_max_astar_expansions this search's limit, recorded in its summary
    summary_.max_expansions = max_expansions;
    // iii-parameter-snapshot: /control/trajectory_generator/cable_aware_grid_resolution_m this search's grid, recorded in its summary
    summary_.grid_resolution_m = resolution;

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
    // The path never descends below its altitude floor: the ground estimate
    // plus the minimum target altitude (from the maneuver), or the lower of
    // its start and target when that is lower or no floor was given. The
    // grid's bottom is the floor. The planner knows nothing of the ground
    // otherwise: with its bottom 3 m below the lowest terminal it found the
    // shortest way under the lowest conductor at ground level (SIM int2
    // 2026-12-12_14-42-34Z, N79's crossing to the low side: planned down to
    // z -0.06 m, flown to z 0.00 m under conductor 4, which hangs 2.44 m up).
    {
        const double lower_terminal_z = std::min(start.z(), goal.z());
        const double floor_z = altitude_floor_m && std::isfinite(*altitude_floor_m)
            ? std::min(*altitude_floor_m, lower_terminal_z)
            : lower_terminal_z;
        bounds_min.z() = static_cast<float>(std::max(static_cast<double>(bounds_min.z()), floor_z));
        summary_.floor_z_m = bounds_min.z();
    }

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
        summary_.path_kind = "direct";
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
        summary_.path_kind = "direct";
        return {start, goal};
    }

    if (section_search_enabled_ && t_planning_parameters && t_planning_parameters->plane_direction) {
        // iii-parameter-snapshot: /control/trajectory_generator/cable_aware_* this search's grid, margin and budget, read at the start of each plan
        if (auto section = planSectionPath(start, goal, powerline, bounds_min.z(), margin, max_expansions,
                start_requires_terminal_exception)) {
            return *section;
        }
    }

    // The grid: every node whose point lies within the bounds (the start's
    // and goal's cells always do, the bounds hold them with the margin).
    const auto cellsAlong = [&](float low, float high, int terminal_a, int terminal_b) {
        const int cells = static_cast<int>(std::floor((static_cast<double>(high) - low) / resolution + 1.0e-6)) + 1;
        return std::max({cells, terminal_a + 1, terminal_b + 1});
    };
    const int nx = cellsAlong(bounds_min.x(), bounds_max.x(), start_index.x, goal_index.x);
    const int ny = cellsAlong(bounds_min.y(), bounds_max.y(), start_index.y, goal_index.y);
    const int nz = cellsAlong(bounds_min.z(), bounds_max.z(), start_index.z, goal_index.z);
    summary_.grid_x = nx;
    summary_.grid_y = ny;
    summary_.grid_z = nz;
    const std::int64_t cell_count = static_cast<std::int64_t>(nx) * ny * nz;
    const auto keyOf = [&](const GridIndex & index) {
        return static_cast<std::int64_t>(index.x) +
            static_cast<std::int64_t>(nx) * (static_cast<std::int64_t>(index.y) +
                static_cast<std::int64_t>(ny) * index.z);
    };
    const auto indexOf = [&](std::int64_t key) {
        const int x = static_cast<int>(key % nx);
        const std::int64_t rest = key / nx;
        return GridIndex{x, static_cast<int>(rest % ny), static_cast<int>(rest / ny)};
    };
    const auto inBounds = [&](const GridIndex & index) {
        return index.x >= 0 && index.y >= 0 && index.z >= 0 &&
            index.x < nx && index.y < ny && index.z < nz;
    };
    const std::int64_t start_key = keyOf(start_index);
    const std::int64_t goal_key = keyOf(goal_index);

    struct Neighbor {
        GridIndex delta;
        float length;
    };
    const std::array<Neighbor, 26> neighbors = [resolution]() {
        std::array<Neighbor, 26> result{};
        int idx = 0;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    if (dx == 0 && dy == 0 && dz == 0) {
                        continue;
                    }
                    result[idx++] = Neighbor{GridIndex{dx, dy, dz}, static_cast<float>(
                        resolution * std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz)))};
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

    const auto heuristic = [&](const GridIndex & index) {
        return static_cast<float>(octileDistance(
            goal_index.x - index.x, goal_index.y - index.y, goal_index.z - index.z, resolution));
    };

    // An edge is checked by its exact closest approach to every conductor
    // (not by samples, which miss the closest point between two of them).
    auto edgeIsSafe = [&](const point_t & a, const point_t & b) {
        return segmentIsSafeForPlanning(
            a, b, powerline, start, goal, start_requires_terminal_exception, goal_requires_terminal_exception);
    };

    int expansions = 0;
    int cells_checked = 0;
    std::optional<std::vector<point_t>> searched_path;
    bool goal_cell_reachable = true;

    const auto search = [&](auto & store) {
        // Each cell is a neighbour of up to 26 others: check its point once.
        auto cellIsSafe = [&](std::int64_t key, const point_t & point) {
            const std::uint8_t flags = store.flags(key);
            if (flags & kNodeSafetyKnown) {
                return (flags & kNodeSafe) != 0U;
            }
            ++cells_checked;
            const bool safe = pointIsSafeForPlanning(
                point, powerline, start, goal, start_requires_terminal_exception, goal_requires_terminal_exception);
            store.setFlags(key, static_cast<std::uint8_t>(flags | kNodeSafetyKnown | (safe ? kNodeSafe : 0U)));
            return safe;
        };

        // A* reaches the goal only through its grid cell. When that cell's point
        // lies inside the clearance although the goal does not (a goal within
        // half a cell of the clearance), the search can only exhaust its grid:
        // W7 2026-12-10, the deploy workflow's over-the-top staging goal 2.0 m
        // above the top conductor snapped 0.12 m lower, and every search took
        // 10-11 s before the deterministic detour. Go to the detour at once.
        goal_cell_reachable = cellIsSafe(goal_key, toPoint(goal_index));
        if (!goal_cell_reachable) return;

        std::priority_queue<QueueEntry> open_set;
        store.setG(start_key, 0.0F);
        open_set.push({heuristic(start_index), 0.0F, start_key});

        while (!open_set.empty() && expansions < max_expansions) {
            const QueueEntry entry = open_set.top();
            open_set.pop();
            const std::int64_t current_key = entry.key;
            const std::uint8_t current_flags = store.flags(current_key);
            if (current_flags & kNodeClosed) {
                continue;
            }
            store.setFlags(current_key, static_cast<std::uint8_t>(current_flags | kNodeClosed));
            ++expansions;
            if ((expansions & 255) == 0) {
                enforcePlanningDeadline("the A* search");
            }

            const GridIndex current = indexOf(current_key);
            if (current_key == goal_key) {
                std::vector<point_t> path;
                path.push_back(goal);
                std::int64_t cursor = current_key;
                while (cursor != start_key) {
                    cursor = store.parent(cursor);
                    path.push_back(toPoint(indexOf(cursor)));
                }
                path.back() = start;
                std::reverse(path.begin(), path.end());
                searched_path = std::move(path);
                return;
            }

            const point_t current_point = nodePoint(current);
            if (!cellIsSafe(current_key, current_point)) {
                continue;
            }
            const float current_g = store.g(current_key);
            const bool current_is_start = current_key == start_key;
            for (const auto & neighbor : neighbors) {
                const GridIndex next{
                    current.x + neighbor.delta.x, current.y + neighbor.delta.y, current.z + neighbor.delta.z};
                if (!inBounds(next)) {
                    continue;
                }
                const std::int64_t next_key = keyOf(next);
                if (store.flags(next_key) & kNodeClosed) {
                    continue;
                }
                const point_t next_point = nodePoint(next);
                if (!cellIsSafe(next_key, next_point) || !edgeIsSafe(current_point, next_point)) {
                    continue;
                }
                // Grid steps have their fixed lengths; only the exact start is off the grid.
                const float step = current_is_start || next_key == start_key
                    ? static_cast<float>((next_point - current_point).cast<double>().norm())
                    : neighbor.length;
                const float tentative_g = current_g + step;
                if (tentative_g < store.g(next_key)) {
                    store.setParent(next_key, current_key);
                    store.setG(next_key, tentative_g);
                    open_set.push({tentative_g + heuristic(next), tentative_g, next_key});
                }
            }
        }
    };
    if (cell_count <= kMaxFlatGridCells) {
        FlatNodeStore store(cell_count);
        search(store);
    } else {
        HashNodeStore store(static_cast<std::size_t>(std::min<std::int64_t>(
            cell_count, static_cast<std::int64_t>(max_expansions) * 8)));
        search(store);
    }
    summary_.expansions = expansions;
    summary_.cells_checked = cells_checked;
    enforcePlanningDeadline("the A* search");

    if (searched_path) {
        const std::vector<point_t> & path = *searched_path;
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
        summary_.path_kind = "A*";
        return path;
    }
    enforcePlanningDeadline("the deterministic detours");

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
                summary_.path_kind = "detour";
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
    throw iii_drone::control::maneuver::CodedFailure(
        iii_drone::control::maneuver::ReasonCode::PLANNER_NO_PATH, message);
}

std::optional<std::vector<point_t>> CableAwareTrajectoryPlanner::planSectionPath(
    const point_t & start,
    const point_t & goal,
    const PowerlineAdapter & powerline,
    double floor_z,
    double margin,
    int max_expansions,
    bool start_requires_terminal_exception
) const {
    constexpr bool goal_requires_terminal_exception = false;
    const Eigen::Vector3d along_axis = *t_planning_parameters->plane_direction;
    const Eigen::Vector3d cross_axis(-along_axis.y(), along_axis.x(), 0.0);
    const double resolution = gridResolution(configuration_);
    const Eigen::Vector3d start_d = start.cast<double>();
    const Eigen::Vector3d goal_d = goal.cast<double>();
    const double start_along = start_d.dot(along_axis);
    const double goal_along = goal_d.dot(along_axis);
    const Eigen::Vector2d start_section(start_d.dot(cross_axis), start_d.z());
    const Eigen::Vector2d goal_section(goal_d.dot(cross_axis), goal_d.z());

    // Section bounds: the terminals and conductors with the margin; the
    // altitude floor at the bottom.
    double c_min = std::min(start_section.x(), goal_section.x());
    double c_max = std::max(start_section.x(), goal_section.x());
    double z_max = std::max(start_section.y(), goal_section.y());
    for (const auto & line : powerline.single_line_adapters()) {
        const Eigen::Vector3d p = line.position().cast<double>();
        c_min = std::min(c_min, p.dot(cross_axis));
        c_max = std::max(c_max, p.dot(cross_axis));
        z_max = std::max(z_max, p.z());
    }
    c_min -= margin;
    c_max += margin;
    z_max += margin;
    const double z_min = floor_z;
    const auto cellsAlong = [&](double low, double high) {
        return static_cast<int>(std::floor((high - low) / resolution + 1.0e-6)) + 1;
    };
    const int nc = cellsAlong(c_min, c_max);
    const int nz = cellsAlong(z_min, z_max);
    const std::int64_t cell_count = static_cast<std::int64_t>(nc) * nz;
    if (nc < 2 || nz < 1 || cell_count > kMaxFlatGridCells) return std::nullopt;
    // The section grid does not grow with the along-corridor distance; its
    // search may expand every cell (the planning time limit bounds it).
    max_expansions = static_cast<int>(std::max<std::int64_t>(max_expansions, cell_count));
    summary_.max_expansions = max_expansions;

    struct Cell { int c; int z; };
    const auto toCell = [&](const Eigen::Vector2d & section) {
        return Cell{static_cast<int>(std::round((section.x() - c_min) / resolution)),
                    static_cast<int>(std::round((section.y() - z_min) / resolution))};
    };
    const auto inBounds = [&](const Cell & cell) {
        return cell.c >= 0 && cell.z >= 0 && cell.c < nc && cell.z < nz;
    };
    const auto keyOf = [&](const Cell & cell) {
        return static_cast<std::int64_t>(cell.c) + static_cast<std::int64_t>(nc) * cell.z;
    };
    const auto cellOf = [&](std::int64_t key) {
        return Cell{static_cast<int>(key % nc), static_cast<int>(key / nc)};
    };
    const Cell start_cell = toCell(start_section);
    const Cell goal_cell = toCell(goal_section);
    if (!inBounds(start_cell) || !inBounds(goal_cell)) return std::nullopt;
    const std::int64_t start_key = keyOf(start_cell);
    const std::int64_t goal_key = keyOf(goal_cell);
    if (start_key == goal_key) return std::nullopt;

    // A section point as a 3D point at the start's along-corridor position:
    // its clearance to every conductor is that of the section point.
    const auto toPoint = [&](const Cell & cell) {
        const Eigen::Vector3d p = start_along * along_axis +
            (c_min + cell.c * resolution) * cross_axis +
            Eigen::Vector3d(0.0, 0.0, z_min + cell.z * resolution);
        return point_t(p.cast<float>());
    };
    const auto nodePoint = [&](std::int64_t key) {
        return key == start_key ? start : toPoint(cellOf(key));
    };
    auto edgeIsSafe = [&](const point_t & a, const point_t & b) {
        return segmentIsSafeForPlanning(
            a, b, powerline, start, goal, start_requires_terminal_exception, goal_requires_terminal_exception);
    };
    const auto heuristic = [&](const Cell & cell) {
        const int dc = std::abs(goal_cell.c - cell.c);
        const int dz = std::abs(goal_cell.z - cell.z);
        constexpr double kSqrt2 = 1.4142135623730951;
        return static_cast<float>(resolution * (kSqrt2 * std::min(dc, dz) + std::abs(dc - dz)));
    };

    FlatNodeStore store(cell_count);
    int expansions = 0;
    int cells_checked = 0;
    const auto cellIsSafe = [&](std::int64_t key) {
        const std::uint8_t flags = store.flags(key);
        if (flags & kNodeSafetyKnown) return (flags & kNodeSafe) != 0U;
        ++cells_checked;
        const bool safe = pointIsSafeForPlanning(
            nodePoint(key), powerline, start, goal, start_requires_terminal_exception, goal_requires_terminal_exception);
        store.setFlags(key, static_cast<std::uint8_t>(flags | kNodeSafetyKnown | (safe ? kNodeSafe : 0U)));
        return safe;
    };
    if (!cellIsSafe(goal_key)) return std::nullopt;

    std::priority_queue<QueueEntry> open_set;
    store.setG(start_key, 0.0F);
    open_set.push({heuristic(start_cell), 0.0F, start_key});
    bool found = false;
    while (!open_set.empty() && expansions < max_expansions) {
        const QueueEntry entry = open_set.top();
        open_set.pop();
        const std::int64_t current_key = entry.key;
        const std::uint8_t current_flags = store.flags(current_key);
        if (current_flags & kNodeClosed) continue;
        store.setFlags(current_key, static_cast<std::uint8_t>(current_flags | kNodeClosed));
        ++expansions;
        if ((expansions & 255) == 0) enforcePlanningDeadline("the cross-section A* search");
        if (current_key == goal_key) {
            found = true;
            break;
        }
        const point_t current_point = nodePoint(current_key);
        if (!cellIsSafe(current_key)) continue;
        const Cell current = cellOf(current_key);
        const float current_g = store.g(current_key);
        for (int dc = -1; dc <= 1; ++dc) {
            for (int dz = -1; dz <= 1; ++dz) {
                if (dc == 0 && dz == 0) continue;
                const Cell next{current.c + dc, current.z + dz};
                if (!inBounds(next)) continue;
                const std::int64_t next_key = keyOf(next);
                if (store.flags(next_key) & kNodeClosed) continue;
                if (!cellIsSafe(next_key)) continue;
                const point_t next_point = nodePoint(next_key);
                if (!edgeIsSafe(current_point, next_point)) continue;
                const float step = current_key == start_key
                    ? static_cast<float>((next_point - current_point).cast<double>().norm())
                    : static_cast<float>(resolution * ((dc != 0 && dz != 0) ? 1.4142135623730951 : 1.0));
                const float tentative_g = current_g + step;
                if (tentative_g < store.g(next_key)) {
                    store.setParent(next_key, current_key);
                    store.setG(next_key, tentative_g);
                    open_set.push({tentative_g + heuristic(next), tentative_g, next_key});
                }
            }
        }
    }
    summary_.expansions = expansions;
    summary_.cells_checked = cells_checked;
    summary_.grid_x = nc;
    summary_.grid_y = 1;
    summary_.grid_z = nz;
    enforcePlanningDeadline("the cross-section A* search");
    if (!found) return std::nullopt;

    // The section path: the start, the grid nodes (a straight run of equal
    // steps kept by its ends only: the lifted path is the same), the goal.
    std::vector<std::int64_t> keys;
    for (std::int64_t cursor = goal_key; ; cursor = store.parent(cursor)) {
        keys.push_back(cursor);
        if (cursor == start_key) break;
    }
    std::reverse(keys.begin(), keys.end());
    std::vector<Eigen::Vector2d> section{start_section};
    for (std::size_t i = 1; i < keys.size(); ++i) {
        const Cell cell = cellOf(keys[i]);
        const Eigen::Vector2d point(c_min + cell.c * resolution, z_min + cell.z * resolution);
        if (i + 1 < keys.size() && i >= 2) {
            const Cell previous = cellOf(keys[i - 1]);
            const Cell before = cellOf(keys[i - 2]);
            const Cell after = cellOf(keys[i + 1]);
            const bool straight =
                previous.c - before.c == cell.c - previous.c && previous.z - before.z == cell.z - previous.z &&
                after.c - cell.c == cell.c - previous.c && after.z - cell.z == cell.z - previous.z;
            if (straight) continue;
        }
        section.push_back(point);
    }
    // The goal's cell is replaced by the exact goal.
    section.back() = goal_section;
    if (section.size() < 2) return std::nullopt;

    // Lift: inside the start's clearance (an escape) the path stays in the
    // start's cross-section; from its first point outside every clearance the
    // along-corridor travel is spread over the remaining section length.
    std::vector<double> arc(section.size(), 0.0);
    for (std::size_t i = 1; i < section.size(); ++i) {
        arc[i] = arc[i - 1] + (section[i] - section[i - 1]).norm();
    }
    const auto sectionPoint = [&](const Eigen::Vector2d & p, double along) {
        return point_t(Eigen::Vector3d(along * along_axis + p.x() * cross_axis +
            Eigen::Vector3d(0.0, 0.0, p.y())).cast<float>());
    };
    std::size_t lift_from = 0;
    if (start_requires_terminal_exception) {
        while (lift_from + 1 < section.size() &&
               !pointIsSafe(sectionPoint(section[lift_from], start_along), powerline)) {
            ++lift_from;
        }
    }
    const double lift_length = arc.back() - arc[lift_from];
    std::vector<point_t> path;
    path.reserve(section.size());
    path.push_back(start);
    for (std::size_t i = 1; i + 1 < section.size(); ++i) {
        const double fraction = i <= lift_from || lift_length <= 1.0e-9
            ? 0.0 : (arc[i] - arc[lift_from]) / lift_length;
        path.push_back(sectionPoint(section[i], start_along + fraction * (goal_along - start_along)));
    }
    path.push_back(goal);

    // Every lifted piece passes the exact planning check, or the 3D search runs.
    for (std::size_t i = 1; i < path.size(); ++i) {
        if (!edgeIsSafe(path[i - 1], path[i])) {
            RCLCPP_DEBUG(node_->get_logger(),
                "CableAwareTrajectoryPlanner::planSectionPath(): lifted piece %zu does not keep the clearance; using the 3D search.", i);
            return std::nullopt;
        }
    }
    enforcePlanningDeadline("the cross-section path's lift and check");
    path_description_ = std::to_string(path.size()) + "-waypoint cross-section A* path (" +
        std::to_string(expansions) + " expansions)";
    summary_.path_kind = "section A*";
    return path;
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
    // Within a plan, the direction computed once from its overview.
    if (t_planning_parameters && t_planning_parameters->plane_direction) {
        return *t_planning_parameters->plane_direction;
    }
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
