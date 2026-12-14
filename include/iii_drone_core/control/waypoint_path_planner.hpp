#pragma once

#include <chrono>
#include <cstdint>
#include <future>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <iii_drone_core/control/reference.hpp>
#include <iii_drone_core/utils/types.hpp>

namespace iii_drone::control {

enum class WaypointTransition : uint8_t {
    Stop = 0,
    Blend = 1,
};

struct WaypointPathWaypoint {
    iii_drone::types::point_t position;
    double yaw = 0.0;
    WaypointTransition transition = WaypointTransition::Stop;
    double blend_radius_m = 0.0;
    double speed_limit_m_s = 0.0;
};

struct WaypointPathConstraints {
    double nominal_speed_m_s = 1.0;
    double max_acceleration_m_s2 = 0.5;
    double max_jerk_m_s3 = 0.5;
    double geometry_sample_spacing_m = 0.03;
    // Upper bound on the planned yaw rate; non-positive leaves yaw unbounded.
    // A yaw change along a segment slows the path locally to stay within it.
    double max_yaw_rate_rad_s = 0.0;
    // Upper bounds on the climb and descent speed (z up); non-positive leaves
    // them to the speed limit. A climbing or descending segment is slowed
    // so its vertical speed stays within them.
    double max_up_velocity_m_s = 0.0;
    double max_down_velocity_m_s = 0.0;
    // A non-repeating path that starts within this distance of its first
    // waypoint, a Stop with a successor, does not stop there: a zero-length
    // stop costs a rest (Leave Cable's return route starts at its waypoint 0,
    // field 2026-12-14). It flies on from its start to the next waypoint.
    // Non-positive: always stop.
    double start_stop_skip_distance_m = 0.0;
};

/// Whether a path from `start` skips its first waypoint's stop
/// (WaypointPathConstraints::start_stop_skip_distance_m).
bool SkipsStartStop(
    const iii_drone::types::point_t & start,
    const std::vector<WaypointPathWaypoint> & waypoints,
    bool repeat,
    double skip_distance_m
);

struct TimedWaypointPath {
    std::vector<double> times_s;
    std::vector<Reference> references;
    std::vector<uint32_t> waypoint_indices;
    std::vector<uint32_t> primitive_indices;

    double duration_s() const;
    bool empty() const;
};

struct WaypointPathSample {
    Reference reference;
    uint32_t waypoint_index = 0;
    uint32_t primitive_index = 0;
    double progress = 0.0;
};

class WaypointPathPlan {
public:
    TimedWaypointPath prefix;
    TimedWaypointPath loop;
    bool repeating = false;

    // The first waypoint's stop was skipped (SkipsStartStop): the path flies
    // from its start straight on to waypoint 1.
    bool start_waypoint_skipped = false;

    double prefixDurationS() const;
    double loopDurationS() const;
    WaypointPathSample sample(double elapsed_s) const;
    std::vector<Reference> previewReferences() const;

    /**
     * Start this plan (made from another start at rest) at a start up to a
     * few decimetres away: the offset is added at time 0 and blended out
     * with a quintic smoothstep over `duration_s`, so the reference starts at
     * the actual start and is continuous in position, velocity and
     * acceleration.
     */
    void BlendStartOffset(const iii_drone::types::vector_t & position_offset, double yaw_offset, double duration_s);

private:
    iii_drone::types::vector_t start_offset_ = iii_drone::types::vector_t::Zero();
    double start_yaw_offset_ = 0.0;
    double start_offset_duration_s_ = 0.0;
};

class WaypointPathPlanner {
public:
    WaypointPathPlan plan(
        const Reference & start_reference,
        const std::vector<WaypointPathWaypoint> & waypoints,
        bool repeat,
        uint32_t repeat_from_index,
        const WaypointPathConstraints & constraints
    ) const;
};

/**
 * A path planned ahead of its goal (CableTakeoff plans Leave Cable's return
 * route from its frozen target while it descends; field 2026-12-14: planning
 * it at the start took 1.2 s on the aircraft). One slot, taken once: the next
 * path start either uses it or plans again.
 */
class WaypointPathPrePlan {
public:
    using Clock = std::chrono::steady_clock;
    // A pre-plan older than this is not used.
    static constexpr std::chrono::seconds kMaxAge{120};
    // The start offset is blended out over at most this long (s).
    static constexpr double kStartOffsetBlendS = 3.0;
    // A start moving faster than this is not "at rest" (m/s).
    static constexpr double kMaxStartSpeedMS = 0.1;

    void Offer(
        const Reference & start,
        std::vector<WaypointPathWaypoint> waypoints,
        const WaypointPathConstraints & constraints,
        std::shared_future<WaypointPathPlan> plan,
        Clock::time_point now
    );

    /**
     * The pre-planned path for this route and limits when `start` lies within
     * `tolerance_m` of its planned start and is at rest, its start offset
     * blended out (BlendStartOffset); else nullopt. `note` says which and
     * why. Waits for a pre-plan still being planned. Always empties the slot.
     */
    std::optional<WaypointPathPlan> Take(
        const Reference & start,
        const std::vector<WaypointPathWaypoint> & waypoints,
        bool repeat,
        const WaypointPathConstraints & constraints,
        double tolerance_m,
        Clock::time_point now,
        std::string & note
    );

    bool Pending() const;
    void Clear();

private:
    struct Entry {
        Reference start;
        std::vector<WaypointPathWaypoint> waypoints;
        WaypointPathConstraints constraints;
        std::shared_future<WaypointPathPlan> plan;
        Clock::time_point offered_at;
    };
    mutable std::mutex mutex_;
    std::optional<Entry> entry_;
};

}  // namespace iii_drone::control
