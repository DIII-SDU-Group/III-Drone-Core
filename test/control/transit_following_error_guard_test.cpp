// The in-transit following-error guard (docs/maneuver-action-lifecycle-contract.md,
// "Transit Following Error"): the pure guard, and its integration in the maneuver
// server base through a FollowWaypointPath whose vehicle snags while its reference
// runs on (soak-2 S006, 2026-12-12).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rcl/time.h>

#define private public
#define protected public
#include <iii_drone_core/control/maneuver/follow_waypoint_path_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/hover_maneuver_server.hpp>
#include <iii_drone_core/control/maneuver/transit_following_error_guard.hpp>
#include "../ros_test_isolation.hpp"
#undef protected
#undef private

using iii_drone::control::Reference;
using iii_drone::control::State;
using iii_drone::control::maneuver::TransitFollowingErrorGuard;
using iii_drone::control::maneuver::TransitFollowingErrorLimits;
using iii_drone::control::maneuver::TransitFollowingErrorSample;
using iii_drone::control::maneuver::TransitFollowingErrorTrip;
using iii_drone::types::point_t;
using iii_drone::types::vector_t;

namespace {

constexpr double kTickS = 0.05;  // the reference stream's 20 Hz
constexpr double kLimitM = 2.5;
constexpr double kDurationS = 2.0;
constexpr char kLimitParameter[] = "/control/maneuver_controller/transit_following_error_limit_m";
constexpr char kDurationParameter[] = "/control/maneuver_controller/transit_following_error_duration_s";

TransitFollowingErrorSample sampleAt(
    double t, double reference_x, double reference_speed, double vehicle_x, double vehicle_speed)
{
    TransitFollowingErrorSample sample;
    sample.time_s = t;
    sample.reference_position = point_t(static_cast<float>(reference_x), 0.0F, 2.0F);
    sample.reference_velocity = vector_t(static_cast<float>(reference_speed), 0.0F, 0.0F);
    sample.vehicle_position = point_t(static_cast<float>(vehicle_x), 0.0F, 2.0F);
    sample.vehicle_velocity = vector_t(static_cast<float>(vehicle_speed), 0.0F, 0.0F);
    return sample;
}

// S006's straight leg: the reference runs on at 0.45 m/s, the vehicle stops at
// snag_s. Returns the trip time (empty: none within horizon_s).
std::optional<double> flySnag(
    TransitFollowingErrorGuard & guard, double snag_s, double horizon_s,
    const TransitFollowingErrorLimits & limits, std::optional<TransitFollowingErrorTrip> * trip_out = nullptr)
{
    constexpr double kSpeed = 0.45;
    double vehicle_x = 0.0;
    for (double t = 0.0; t <= horizon_s; t += kTickS) {
        const double reference_x = kSpeed * t;
        const bool snagged = t >= snag_s;
        if (!snagged) vehicle_x = reference_x - 0.1;
        const auto trip = guard.Observe(
            sampleAt(t, reference_x, kSpeed, vehicle_x, snagged ? 0.02 : kSpeed), limits);
        if (trip) {
            if (trip_out) *trip_out = trip;
            return t;
        }
    }
    return std::nullopt;
}

}  // namespace

// ---------------------------------------------------------------------------
// The pure guard
// ---------------------------------------------------------------------------

TEST(TransitFollowingErrorGuard, SnagTripsWithinLimitPlusDurationAndNamesTheObstacle) {
    TransitFollowingErrorGuard guard;
    const TransitFollowingErrorLimits limits{kLimitM, kDurationS};
    std::optional<TransitFollowingErrorTrip> trip;
    const auto tripped_at = flySnag(guard, 14.0, 60.0, limits, &trip);
    ASSERT_TRUE(tripped_at.has_value());
    ASSERT_TRUE(trip.has_value());
    // The error passes 2.5 m once the reference is 2.4 m past the snag point
    // (it lags 0.1 m before): 14 + 2.4/0.45 = 19.33 s, then 2.0 s above it.
    const double crossing_s = 14.0 + (kLimitM - 0.1) / 0.45;
    EXPECT_GE(*tripped_at, crossing_s + kDurationS - kTickS);
    EXPECT_LE(*tripped_at, crossing_s + kDurationS + 2 * kTickS);
    // Before 2026-12-12 the maneuver failed 51 s in; the guard fails ~21 s in.
    EXPECT_LT(*tripped_at, 22.0);
    EXPECT_GE(trip->above_limit_s, kDurationS);
    EXPECT_GT(trip->error_m, kLimitM);
    EXPECT_LT(trip->vehicle_speed_m_s, TransitFollowingErrorGuard::kStoppedSpeedM_s);
    EXPECT_TRUE(guard.tripped());

    trip->vehicle_roll_rad = 0.35;
    trip->vehicle_pitch_rad = -0.1;
    trip->vehicle_yaw_rad = 1.81;
    const std::string text = TransitFollowingErrorGuard::Describe(
        *trip, "fly_to_position", "mri1-test-request", "straight leg", 21.4, point_t(10.0F, 0.0F, 2.0F),
        "the maneuver fails (TRANSIT_FOLLOWING_ERROR) and the vehicle holds its measured position");
    EXPECT_NE(text.find("fly_to_position (request mri1-test-request) stopped following its reference (straight leg)"),
        std::string::npos) << text;
    EXPECT_NE(text.find("vehicle velocity [0.02, 0.00, 0.00] m/s, attitude roll 20.1 deg pitch -5.7 deg yaw 103.7 deg"),
        std::string::npos) << text;
    EXPECT_NE(text.find("more than the 2.50 m transit following-error limit for 2.0 s"), std::string::npos) << text;
    EXPECT_NE(text.find("the vehicle at [6.1"), std::string::npos) << text;
    EXPECT_NE(text.find("m from its target [10.00, 0.00, 2.00] m, the reference at [9."), std::string::npos) << text;
    EXPECT_NE(text.find("held by an obstacle"), std::string::npos) << text;
    EXPECT_NE(text.find("21.4 s into the maneuver"), std::string::npos) << text;
    EXPECT_NE(text.find("Action: the maneuver fails (TRANSIT_FOLLOWING_ERROR) and the vehicle holds its measured position"),
        std::string::npos) << text;

    // Latched: no second trip until Reset.
    EXPECT_FALSE(guard.Observe(sampleAt(30.0, 13.5, 0.45, 6.2, 0.0), limits));
    guard.Reset();
    EXPECT_FALSE(guard.tripped());
}

TEST(TransitFollowingErrorGuard, MovingVehicleThatFallsBehindNamesWindOrThrust) {
    TransitFollowingErrorTrip trip;
    trip.error_m = 2.7;
    trip.peak_error_m = 2.8;
    trip.above_limit_s = 2.0;
    trip.limits = {kLimitM, kDurationS};
    trip.reference_speed_m_s = 1.2;
    trip.vehicle_speed_m_s = 0.8;
    const std::string text = TransitFollowingErrorGuard::Describe(
        trip, "follow_waypoint_path", "r", "waypoint path", 12.0, std::nullopt, "hold");
    EXPECT_NE(text.find("likely wind or too little thrust"), std::string::npos) << text;
    EXPECT_EQ(text.find("from its target"), std::string::npos) << text;
}

TEST(TransitFollowingErrorGuard, NormalAccelerationLagAndGustsDoNotTrip) {
    // A trapezoid at the field's fastest configured speed (1.2 m/s, 1 m/s^2)
    // followed with a 0.35 s lag, the largest normal error in SIM and real
    // flights (0.39 m at 1.14 m/s, 2026-12-08), plus a 1.0 m gust for 1.5 s.
    TransitFollowingErrorGuard guard;
    const TransitFollowingErrorLimits limits{kLimitM, kDurationS};
    constexpr double kLagS = 0.35;
    double x = 0.0;
    double v = 0.0;
    double vehicle_x = 0.0;
    double max_error = 0.0;
    for (double t = 0.0; t <= 60.0; t += kTickS) {
        const double a = t < 1.2 ? 1.0 : (t > 40.0 && v > 0.0 ? -1.0 : 0.0);
        v = std::max(0.0, v + a * kTickS);
        x += v * kTickS;
        vehicle_x += (x - vehicle_x) * (kTickS / kLagS);
        const double gust = (t > 20.0 && t < 21.5) ? 1.0 : 0.0;
        const auto sample = sampleAt(t, x, v, vehicle_x - gust, v);
        max_error = std::max(max_error, std::abs(x - (vehicle_x - gust)));
        EXPECT_FALSE(guard.Observe(sample, limits)) << "t=" << t;
    }
    EXPECT_GT(max_error, 1.3);
    EXPECT_FALSE(guard.tripped());
}

TEST(TransitFollowingErrorGuard, ExcursionShorterThanTheDurationDoesNotTrip) {
    // A conductor contact that knocks the vehicle 3.2 m off and it recovers
    // within 1.5 s (SIM 2026-12-11_20-17-06Z: above 2.5 m for 1.2 s).
    TransitFollowingErrorGuard guard;
    const TransitFollowingErrorLimits limits{kLimitM, kDurationS};
    for (double t = 0.0; t <= 20.0; t += kTickS) {
        const double offset = (t > 10.0 && t < 11.5) ? 3.2 : 0.1;
        EXPECT_FALSE(guard.Observe(sampleAt(t, 0.4 * t, 0.4, 0.4 * t - offset, 2.0), limits));
    }
}

TEST(TransitFollowingErrorGuard, ZeroLimitOrZeroDurationDisablesIt) {
    for (const auto & limits : {TransitFollowingErrorLimits{0.0, kDurationS},
                                TransitFollowingErrorLimits{kLimitM, 0.0},
                                TransitFollowingErrorLimits{0.0, 0.0}}) {
        EXPECT_FALSE(limits.enabled());
        TransitFollowingErrorGuard guard;
        EXPECT_FALSE(flySnag(guard, 1.0, 120.0, limits).has_value());
    }
}

TEST(TransitFollowingErrorGuard, LimitsAreTakenAtEachObservation) {
    // A 2.0 m standing error does not trip at 2.5 m; lowered to 1.5 m it trips
    // after the duration; a longer duration set while above delays the trip.
    TransitFollowingErrorGuard guard;
    double t = 0.0;
    for (; t < 10.0; t += kTickS) {
        ASSERT_FALSE(guard.Observe(sampleAt(t, 2.0, 0.4, 0.0, 0.0), {kLimitM, kDurationS}));
    }
    const double lowered_at = t;
    std::optional<double> tripped_at;
    for (; t < 30.0 && !tripped_at; t += kTickS) {
        const double duration = t < lowered_at + 1.0 ? kDurationS : 4.0;
        if (guard.Observe(sampleAt(t, 2.0, 0.4, 0.0, 0.0), {1.5, duration})) tripped_at = t;
    }
    ASSERT_TRUE(tripped_at.has_value());
    EXPECT_NEAR(*tripped_at, lowered_at + 4.0, 2 * kTickS);

    // Disabling while above the limit resets the time above it.
    TransitFollowingErrorGuard second;
    t = 0.0;
    for (; t < 1.5; t += kTickS) ASSERT_FALSE(second.Observe(sampleAt(t, 3.0, 0.4, 0.0, 0.0), {kLimitM, kDurationS}));
    ASSERT_FALSE(second.Observe(sampleAt(t, 3.0, 0.4, 0.0, 0.0), {0.0, kDurationS}));
    t += kTickS;
    const double reenabled_at = t;
    for (; t < 10.0; t += kTickS) {
        if (second.Observe(sampleAt(t, 3.0, 0.4, 0.0, 0.0), {kLimitM, kDurationS})) break;
    }
    EXPECT_NEAR(t, reenabled_at + kDurationS, 2 * kTickS);
}

TEST(TransitFollowingErrorGuard, ObservationGapRestartsTheTimeAboveTheLimit) {
    TransitFollowingErrorGuard guard;
    const TransitFollowingErrorLimits limits{kLimitM, kDurationS};
    double t = 0.0;
    for (; t < 1.5; t += kTickS) ASSERT_FALSE(guard.Observe(sampleAt(t, 3.0, 0.4, 0.0, 0.0), limits));
    t += 2.0;  // the stream was paused (not observed)
    const double resumed_at = t;
    for (; t < 10.0; t += kTickS) {
        if (guard.Observe(sampleAt(t, 3.0, 0.4, 0.0, 0.0), limits)) break;
    }
    EXPECT_NEAR(t, resumed_at + kDurationS, 2 * kTickS);
    // Non-finite samples never trip.
    TransitFollowingErrorGuard nan_guard;
    auto sample = sampleAt(0.0, 3.0, 0.4, 0.0, 0.0);
    sample.vehicle_position.x() = std::nanf("");
    for (int i = 0; i < 100; ++i) {
        sample.time_s = i * kTickS;
        EXPECT_FALSE(nan_guard.Observe(sample, limits));
    }
}

// ---------------------------------------------------------------------------
// The maneuver server base, through a FollowWaypointPath
// ---------------------------------------------------------------------------

namespace {

constexpr char kPathRequest[] = "mri1-00000000000000010000000000000001-0000000000000077";

struct SnagFixture {
    bool initialized_here = !rclcpp::ok();
    std::unique_ptr<rclcpp_lifecycle::LifecycleNode> node;
    std::shared_ptr<std::mutex> values_mutex = std::make_shared<std::mutex>();
    std::shared_ptr<std::map<std::string, double>> values =
        std::make_shared<std::map<std::string, double>>();
    iii_drone::configuration::Configuration::SharedPtr config;
    iii_drone::control::CombinedDroneAwarenessHandler::SharedPtr awareness;
    std::shared_ptr<iii_drone::control::maneuver::HoverManeuverServer> hover;
    std::shared_ptr<iii_drone::control::maneuver::FollowWaypointPathManeuverServer> path;
    int64_t clock_ns = 1'000'000'000'000LL;

    SnagFixture() {
        if (initialized_here) iii_drone_test::IsolatedInit();
        node = std::make_unique<rclcpp_lifecycle::LifecycleNode>("transit_following_error_test");
        // The vehicle's time is set by the test (as sim time is in SIM).
        rcl_clock_t * clock = node->get_clock()->get_clock_handle();
        EXPECT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
        setTime(0.0);
        (*values)[kLimitParameter] = kLimitM;
        (*values)[kDurationParameter] = kDurationS;
        using Type = rclcpp::ParameterType;
        std::vector<iii_drone::configuration::configuration_entry_t> entries{
            {"/control/maneuver_controller/reached_position_euclidean_distance_threshold", Type::PARAMETER_DOUBLE},
            {"/control/maneuver_controller/reached_yaw_error_threshold", Type::PARAMETER_DOUBLE},
            {"/control/maneuver_controller/fly_to_position_blend_radius", Type::PARAMETER_DOUBLE},
            {kLimitParameter, Type::PARAMETER_DOUBLE},
            {kDurationParameter, Type::PARAMETER_DOUBLE},
            {"/tf/world_frame_id", Type::PARAMETER_STRING},
        };
        auto shared_values = values;
        auto shared_mutex = values_mutex;
        config = std::make_shared<iii_drone::configuration::Configuration>(
            "transit-following-error-test", entries,
            [shared_values, shared_mutex](const std::string & name) {
                if (name == "/tf/world_frame_id") return rclcpp::Parameter(name, std::string("world"));
                std::lock_guard<std::mutex> lock(*shared_mutex);
                const auto found = shared_values->find(name);
                if (found != shared_values->end()) return rclcpp::Parameter(name, found->second);
                if (name.find("reached_position") != std::string::npos) return rclcpp::Parameter(name, 0.1);
                return rclcpp::Parameter(name, 1.0);
            });
        awareness = std::make_shared<iii_drone::control::CombinedDroneAwarenessHandler>(
            config, std::make_shared<tf2_ros::Buffer>(node->get_clock()), node.get());
        awareness->vehicle_status_adapter_history_ = std::make_shared<
            iii_drone::utils::History<iii_drone::adapters::px4::VehicleStatusAdapter>>(1);
        awareness->vehicle_odometry_adapter_history_ = std::make_shared<
            iii_drone::utils::History<iii_drone::adapters::px4::VehicleOdometryAdapter>>(1);
        awareness->vehicle_status_adapter_history_->Store(
            iii_drone::adapters::px4::VehicleStatusAdapter(px4_msgs::msg::VehicleStatus{}));
        px4_msgs::msg::VehicleOdometry odometry;
        odometry.pose_frame = iii_drone::adapters::px4::POSE_FRAME_LOCAL_NED;
        odometry.velocity_frame = iii_drone::adapters::px4::VELOCITY_FRAME_LOCAL_NED;
        odometry.q[0] = 1.0F;
        awareness->vehicle_odometry_adapter_history_->Store(
            iii_drone::adapters::px4::VehicleOdometryAdapter(odometry));
        awareness->combined_drone_awareness_adapter_ = std::make_shared<
            iii_drone::utils::Atomic<iii_drone::adapters::CombinedDroneAwarenessAdapter>>();
        setLocation(iii_drone::adapters::DRONE_LOCATION_IN_FLIGHT);

        hover = std::make_shared<iii_drone::control::maneuver::HoverManeuverServer>(
            node.get(), awareness, "hover", 1, 1, false);
        path = std::make_shared<iii_drone::control::maneuver::FollowWaypointPathManeuverServer>(
            node.get(), awareness, "follow_waypoint_path", 1, 1, config);
        path->registered_maneuvers_[iii_drone::control::maneuver::MANEUVER_TYPE_HOVER] = hover;
        iii_drone::control::maneuver::Maneuver maneuver(
            iii_drone::control::maneuver::MANEUVER_TYPE_FOLLOW_WAYPOINT_PATH, {});
        maneuver.request_identity_ = kPathRequest;
        maneuver.maneuver_params_ =
            std::make_shared<iii_drone::control::maneuver::follow_waypoint_path_maneuver_params_t>();
        path->current_maneuver_.Store(maneuver);
    }

    ~SnagFixture() {
        path.reset();
        hover.reset();
        awareness.reset();
        node.reset();
        if (initialized_here) rclcpp::shutdown();
    }

    void setTime(double t_s) {
        rcl_clock_t * clock = node->get_clock()->get_clock_handle();
        EXPECT_EQ(rcl_set_ros_time_override(clock, clock_ns + static_cast<int64_t>(t_s * 1e9)), RCL_RET_OK);
    }

    void setParameter(const std::string & name, double value) {
        std::lock_guard<std::mutex> lock(*values_mutex);
        (*values)[name] = value;
    }

    void setLocation(iii_drone::adapters::drone_location_t location) {
        iii_drone::adapters::CombinedDroneAwarenessAdapter adapter;
        adapter.armed() = true;
        adapter.offboard() = true;
        adapter.drone_location() = location;
        *awareness->combined_drone_awareness_adapter_ = adapter;
    }

    // A straight 12 m path along x at 1 m/s (0.5 m/s^2, 0.5 m/s^3), started now.
    void startPath() {
        iii_drone::control::WaypointPathWaypoint destination;
        destination.position = point_t(12.0F, 0.0F, 2.0F);
        destination.transition = iii_drone::control::WaypointTransition::Stop;
        path->plan_ = path->planner_.plan(
            Reference(point_t(0.0F, 0.0F, 2.0F), 0.0), {destination}, false, 0,
            iii_drone::control::WaypointPathConstraints{});
        ASSERT_FALSE(path->plan_.prefix.empty());
        path->execution_start_time_ = node->now();
        path->active_repeat_ = false;
        path->has_failed_ = false;
        path->terminal_hold_.reset();
        path->beginTransitFollowingErrorWatch();
    }

    struct Run {
        std::optional<double> tripped_at;
        std::optional<std::string> failure;
        double max_error_m = 0.0;
    };

    // Streams the path at 20 Hz; the vehicle follows 0.1 s behind until
    // snag_s, then stays where it is.
    Run fly(std::optional<double> snag_s, double horizon_s,
            const std::function<void(double)> & each_tick = {}) {
        Run run;
        point_t vehicle(0.0F, 0.0F, 2.0F);
        point_t previous_reference = vehicle;
        for (double t = 0.0; t <= horizon_s; t += kTickS) {
            setTime(t);
            if (each_tick) each_tick(t);
            const bool snagged = snag_s && t >= *snag_s;
            if (!snagged) vehicle = previous_reference;
            const State state(vehicle, vector_t::Zero(), 0.0, vector_t::Zero());
            const Reference reference = path->computeManagedReference(state);
            if (reference.position().allFinite()) {
                run.max_error_m = std::max(run.max_error_m,
                    static_cast<double>((reference.position() - vehicle).norm()));
                previous_reference = reference.position();
            }
            if (!run.tripped_at && path->transitFollowingErrorFailure()) {
                run.tripped_at = t;
                run.failure = path->transitFollowingErrorFailure();
            }
        }
        return run;
    }
};

}  // namespace

TEST(TransitFollowingErrorManeuver, SnaggedWaypointPathFailsWithinLimitPlusDuration) {
    SnagFixture fixture;
    fixture.startPath();
    const auto run = fixture.fly(4.0, 20.0);
    ASSERT_TRUE(run.tripped_at.has_value());
    // The 1 m/s path is at cruise by 4 s: 2.5 m more takes ~2.5 s, then 2.0 s.
    EXPECT_GT(*run.tripped_at, 4.0 + kDurationS);
    EXPECT_LT(*run.tripped_at, 4.0 + 2.5 + kDurationS + 0.5);
    ASSERT_TRUE(run.failure.has_value());
    EXPECT_NE(run.failure->find(
        "follow_waypoint_path (request mri1-00000000000000010000000000000001-0000000000000077) stopped "
        "following its reference (waypoint path)"), std::string::npos) << *run.failure;
    EXPECT_NE(run.failure->find("attitude roll 0.0 deg pitch 0.0 deg yaw 0.0 deg"), std::string::npos)
        << *run.failure;
    EXPECT_NE(run.failure->find("Action: the maneuver fails (TRANSIT_FOLLOWING_ERROR)"), std::string::npos)
        << *run.failure;
    EXPECT_NE(run.failure->find("held by an obstacle"), std::string::npos) << *run.failure;
    EXPECT_NE(run.failure->find("from its target [12.00, 0.00, 2.00] m"), std::string::npos) << *run.failure;
    // The failure stays for the worker (TRANSIT_FOLLOWING_ERROR); the end of
    // the execution clears the watch.
    EXPECT_TRUE(fixture.path->transitFollowingErrorFailure());
    fixture.path->endTransitFollowingErrorWatch();
    fixture.path->beginTransitFollowingErrorWatch();
    EXPECT_FALSE(fixture.path->transitFollowingErrorFailure());
}

TEST(TransitFollowingErrorManeuver, SnagNearTheEndDefersTerminalTrackingAndStillFails) {
    // Stuck 3 m short of the endpoint: the terminal hold (0.4 m authority)
    // must not take over; the transit guard fails the maneuver.
    SnagFixture fixture;
    fixture.startPath();
    const double duration = fixture.path->plan_.prefixDurationS();
    const auto run = fixture.fly(duration - 4.5, duration + 10.0);
    ASSERT_TRUE(run.tripped_at.has_value());
    EXPECT_FALSE(fixture.path->terminal_hold_);
    EXPECT_LT(*run.tripped_at, duration + 3.0);
}

TEST(TransitFollowingErrorManeuver, FollowedPathDoesNotTripAndReachesTerminalTracking) {
    SnagFixture fixture;
    fixture.startPath();
    const double duration = fixture.path->plan_.prefixDurationS();
    const auto run = fixture.fly(std::nullopt, duration + 2.0);
    EXPECT_FALSE(run.tripped_at.has_value());
    EXPECT_LT(run.max_error_m, 0.2);
    EXPECT_TRUE(fixture.path->terminal_hold_);
}

TEST(TransitFollowingErrorManeuver, ExcludedPhasesDoNotTrip) {
    {
        // On a cable (latching, charging, hover on cable) the guard never watches.
        SnagFixture fixture;
        fixture.setLocation(iii_drone::adapters::DRONE_LOCATION_ON_CABLE);
        fixture.startPath();
        EXPECT_FALSE(fixture.fly(1.0, 20.0).tripped_at.has_value());
        // Nor does it hold terminal tracking back there.
        EXPECT_TRUE(fixture.path->terminal_hold_);
    }
    {
        // On the ground (takeoff, landing) neither.
        SnagFixture fixture;
        fixture.setLocation(iii_drone::adapters::DRONE_LOCATION_ON_GROUND);
        fixture.startPath();
        EXPECT_FALSE(fixture.fly(1.0, 20.0).tripped_at.has_value());
    }
    {
        // A paused stream (the consumer's reference-loss stop owns the vehicle).
        SnagFixture fixture;
        fixture.startPath();
        fixture.path->PauseReferenceStream();
        EXPECT_FALSE(fixture.fly(1.0, 20.0).tripped_at.has_value());
        EXPECT_TRUE(fixture.path->terminal_hold_);
    }
    {
        // Outside an execution (no watch).
        SnagFixture fixture;
        fixture.startPath();
        fixture.path->endTransitFollowingErrorWatch();
        EXPECT_FALSE(fixture.fly(1.0, 20.0).tripped_at.has_value());
    }
    {
        // A server that does not enable the guard (cable landing, cable
        // takeoff, hover on cable, hover) has no phase: the base default.
        SnagFixture fixture;
        EXPECT_FALSE(fixture.hover->transitFollowingErrorPhase().has_value());
    }
    {
        // Terminal tracking has its own authority checks: no phase.
        SnagFixture fixture;
        fixture.startPath();
        const double duration = fixture.path->plan_.prefixDurationS();
        (void)fixture.fly(std::nullopt, duration + 1.0);
        ASSERT_TRUE(fixture.path->terminal_hold_);
        EXPECT_FALSE(fixture.path->transitFollowingErrorPhase().has_value());
    }
}

TEST(TransitFollowingErrorManeuver, ZeroLimitOrDurationDisablesTheGuard) {
    for (const char * parameter : {kLimitParameter, kDurationParameter}) {
        SCOPED_TRACE(parameter);
        SnagFixture fixture;
        fixture.setParameter(parameter, 0.0);
        fixture.startPath();
        const auto run = fixture.fly(2.0, 20.0);
        EXPECT_FALSE(run.tripped_at.has_value());
        EXPECT_GT(run.max_error_m, 5.0);
    }
}

TEST(TransitFollowingErrorManeuver, ParameterChangesTakeEffectAtUse) {
    // Disabled at the snag; enabled 6 s later from the operator's apply: it
    // trips within the duration of the change (the error is already large).
    SnagFixture fixture;
    fixture.setParameter(kLimitParameter, 0.0);
    fixture.startPath();
    const auto run = fixture.fly(2.0, 20.0, [&fixture](double t) {
        if (std::abs(t - 8.0) < kTickS / 2) fixture.setParameter(kLimitParameter, kLimitM);
    });
    ASSERT_TRUE(run.tripped_at.has_value());
    EXPECT_NEAR(*run.tripped_at, 8.0 + kDurationS, 2 * kTickS);

    // A longer duration applied while the error is above the limit delays it.
    SnagFixture second;
    second.startPath();
    const auto delayed = second.fly(2.0, 30.0, [&second](double t) {
        if (std::abs(t - 5.0) < kTickS / 2) second.setParameter(kDurationParameter, 6.0);
    });
    ASSERT_TRUE(delayed.tripped_at.has_value());
    EXPECT_GT(*delayed.tripped_at, 2.0 + 2.5 + 6.0 - 1.0);
}

TEST(TransitFollowingErrorManeuver, ViewWithoutTheParametersLeavesTheGuardOff) {
    SnagFixture fixture;
    auto partial = std::make_shared<iii_drone::configuration::Configuration>(
        "partial", std::vector<iii_drone::configuration::configuration_entry_t>{},
        [](const std::string & name) { return rclcpp::Parameter(name, 1.0); });
    fixture.path->EnableTransitFollowingErrorGuard(partial);
    fixture.startPath();
    EXPECT_FALSE(fixture.fly(1.0, 20.0).tripped_at.has_value());
}
