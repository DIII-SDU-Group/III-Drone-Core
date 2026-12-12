#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

#include <gtest/gtest.h>

#include <iii_drone_core/control/maneuver/maneuver_reference_safety_guard.hpp>

using iii_drone::control::Reference;
using iii_drone::control::maneuver::ManeuverReferenceSafetyConfig;
using iii_drone::control::maneuver::ManeuverReferenceSafetyDecision;
using iii_drone::control::maneuver::ManeuverReferenceSafetyGuard;
using iii_drone::types::point_t;
using iii_drone::types::vector_t;

namespace {

Reference makeReference(
    const point_t & position,
    const vector_t & velocity = vector_t::Zero(),
    const vector_t & acceleration = vector_t::Zero()
) {
    return Reference(position, 0.0, velocity, 0.0, acceleration, 0.0);
}

}  // namespace

TEST(ManeuverReferenceSafetyGuard, LatchesAfterReferenceDeadlineAndRejectsLateRecovery) {
    ManeuverReferenceSafetyConfig config;
    config.loss_timeout = std::chrono::milliseconds(500);
    ManeuverReferenceSafetyGuard guard(config);
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};

    EXPECT_EQ(
        guard.observeReference(makeReference(point_t::Zero()), start).decision,
        ManeuverReferenceSafetyDecision::ACCEPT
    );
    EXPECT_EQ(
        guard.observeMiss(start + std::chrono::milliseconds(200)).decision,
        ManeuverReferenceSafetyDecision::HOLD_LAST
    );
    EXPECT_EQ(
        guard.observeMiss(start + std::chrono::milliseconds(400)).decision,
        ManeuverReferenceSafetyDecision::HOLD_LAST
    );
    EXPECT_EQ(
        guard.observeMiss(start + std::chrono::milliseconds(600)).decision,
        ManeuverReferenceSafetyDecision::BEGIN_STOP
    );

    const auto recovery = guard.observeReference(
        makeReference(point_t(4.5, 0.0, 0.0)),
        start + std::chrono::milliseconds(620)
    );
    EXPECT_EQ(recovery.decision, ManeuverReferenceSafetyDecision::REJECT_LATCHED);
    EXPECT_TRUE(guard.faultLatched());
}

TEST(ManeuverReferenceSafetyGuard, RejectsAReferenceOutsideTheKinematicEnvelope) {
    ManeuverReferenceSafetyConfig config;
    config.loss_timeout = std::chrono::milliseconds(500);
    config.position_tolerance_m = 0.1;
    ManeuverReferenceSafetyGuard guard(config);
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};

    EXPECT_EQ(
        guard.observeReference(
            makeReference(point_t::Zero(), vector_t(1.0, 0.0, 0.0)),
            start
        ).decision,
        ManeuverReferenceSafetyDecision::ACCEPT
    );

    const auto discontinuity = guard.observeReference(
        makeReference(point_t(4.5, 0.0, 0.0), vector_t(1.0, 0.0, 0.0)),
        start + std::chrono::milliseconds(200)
    );
    EXPECT_EQ(discontinuity.decision, ManeuverReferenceSafetyDecision::BEGIN_STOP);
    EXPECT_GT(discontinuity.position_error_m, discontinuity.position_limit_m);
}

TEST(ManeuverReferenceSafetyGuard, AcceptsSmoothBoundedMotionAndResetClearsFault) {
    ManeuverReferenceSafetyConfig config;
    config.loss_timeout = std::chrono::milliseconds(500);
    config.position_tolerance_m = 0.01;
    config.velocity_tolerance_m_s = 0.01;
    config.acceleration_tolerance_m_s2 = 0.01;
    config.max_jerk_m_s3 = 1.0;
    ManeuverReferenceSafetyGuard guard(config);
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    const Reference initial = makeReference(
        point_t::Zero(),
        vector_t(1.0, 0.0, 0.0),
        vector_t(0.2, 0.0, 0.0)
    );
    EXPECT_EQ(
        guard.observeReference(initial, start).decision,
        ManeuverReferenceSafetyDecision::ACCEPT
    );

    const double dt = 0.2;
    const Reference smooth = makeReference(
        point_t(1.0 * dt + 0.5 * 0.2 * dt * dt, 0.0, 0.0),
        vector_t(1.0 + 0.2 * dt, 0.0, 0.0),
        vector_t(0.2, 0.0, 0.0)
    );
    const auto accepted = guard.observeReference(
        smooth,
        start + std::chrono::milliseconds(200)
    );
    EXPECT_EQ(accepted.decision, ManeuverReferenceSafetyDecision::ACCEPT)
        << accepted.reason
        << " position=" << accepted.position_error_m << "/" << accepted.position_limit_m
        << " velocity=" << accepted.velocity_error_m_s << "/" << accepted.velocity_limit_m_s
        << " acceleration=" << accepted.acceleration_error_m_s2 << "/"
        << accepted.acceleration_limit_m_s2
        << " yaw=" << accepted.yaw_error_rad << "/" << accepted.yaw_limit_rad
        << " yaw_rate=" << accepted.yaw_rate_error_rad_s << "/"
        << accepted.yaw_rate_limit_rad_s
        << " yaw_acceleration=" << accepted.yaw_acceleration_error_rad_s2 << "/"
        << accepted.yaw_acceleration_limit_rad_s2;

    EXPECT_EQ(
        guard.observeMiss(start + std::chrono::milliseconds(800)).decision,
        ManeuverReferenceSafetyDecision::BEGIN_STOP
    );
    guard.reset();
    EXPECT_FALSE(guard.faultLatched());
    EXPECT_EQ(
        guard.observeReference(initial, start + std::chrono::seconds(1)).decision,
        ManeuverReferenceSafetyDecision::ACCEPT
    );
}

TEST(ManeuverReferenceSafetyGuard, AcceptsPx4PerAxisControlSelection) {
    ManeuverReferenceSafetyConfig config;
    ManeuverReferenceSafetyGuard guard(config);
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Reference line_pid_reference(
        point_t(1.0, 2.0, nan),
        0.2,
        vector_t(nan, nan, 0.1),
        0.0,
        vector_t(nan, nan, nan),
        nan
    );
    EXPECT_EQ(
        guard.observeReference(line_pid_reference, start).decision,
        ManeuverReferenceSafetyDecision::ACCEPT
    );
    EXPECT_EQ(
        guard.observeReference(line_pid_reference, start + std::chrono::milliseconds(50)).decision,
        ManeuverReferenceSafetyDecision::ACCEPT
    );
}

TEST(ManeuverReferenceSafetyGuard, RejectsInfiniteOrUncontrolledAxes) {
    ManeuverReferenceSafetyConfig config;
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    const double nan = std::numeric_limits<double>::quiet_NaN();

    ManeuverReferenceSafetyGuard infinite_guard(config);
    EXPECT_EQ(
        infinite_guard.observeReference(
            Reference(
                point_t(std::numeric_limits<double>::infinity(), 0.0, 0.0), 0.0
            ),
            start
        ).decision,
        ManeuverReferenceSafetyDecision::BEGIN_STOP
    );

    ManeuverReferenceSafetyGuard uncontrolled_guard(config);
    EXPECT_EQ(
        uncontrolled_guard.observeReference(
            Reference(
                point_t(nan, 0.0, 0.0), 0.0,
                vector_t(nan, 0.0, 0.0), 0.0,
                vector_t(nan, 0.0, 0.0), 0.0
            ),
            start
        ).decision,
        ManeuverReferenceSafetyDecision::BEGIN_STOP
    );
}

// HoverOnCable's pre-release push commands the vertical axis as an
// acceleration (vertical velocity NaN). Its jerk-bounded ramp, sampled at the
// reference period with the mission's continuity limits, stays accepted.
TEST(ManeuverReferenceSafetyGuard, AcceptsTheCablePushRampWithVerticalAccelerationOnly) {
    ManeuverReferenceSafetyConfig config;
    config.loss_timeout = std::chrono::milliseconds(500);
    config.max_jerk_m_s3 = 1.0;
    config.acceleration_tolerance_m_s2 = 0.75;
    config.velocity_tolerance_m_s = 0.5;
    config.position_tolerance_m = 0.25;
    ManeuverReferenceSafetyGuard guard(config);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    double acceleration = 0.2;
    for (int i = 0; i <= 200; ++i) {
        if (i > 20) acceleration = std::min(3.0, acceleration + 1.0 * 0.02);
        const Reference push(
            point_t::Constant(nan), nan, vector_t(0.0, 0.0, nan), 0.0,
            vector_t(nan, nan, acceleration), nan);
        ASSERT_EQ(
            guard.observeReference(push, start + std::chrono::milliseconds(20 * i)).decision,
            ManeuverReferenceSafetyDecision::ACCEPT) << "sample " << i;
    }
    EXPECT_DOUBLE_EQ(acceleration, 3.0);
}

TEST(ManeuverReferenceSafetyGuard, HandoverChecksTheVelocityStepNotTheAbsoluteSpeed) {
    // Real flies 2.1 m/s against a 0.5 m/s continuity tolerance: a handover
    // that continues the predecessor's velocity is accepted at any speed; a
    // velocity step at the handover latches the bounded stop.
    ManeuverReferenceSafetyConfig config;
    config.loss_timeout = std::chrono::milliseconds(1500);
    config.velocity_tolerance_m_s = 0.5;
    config.max_jerk_m_s3 = 1.5;
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    const vector_t cruise(2.1, 0.0, 0.0);
    const vector_t accelerating(0.3, 0.0, 0.0);

    {
        ManeuverReferenceSafetyGuard guard(config);
        ASSERT_EQ(guard.observeReference(
            makeReference(point_t::Zero(), cruise, accelerating), start).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
        // Continuous: the successor starts from the predecessor's reference
        // propagated by 0.2 s.
        const auto successor = makeReference(
            point_t(0.426, 0.0, 0.0), cruise + 0.2 * accelerating, accelerating);
        EXPECT_EQ(guard.observeHandoverBaseline(
            successor, start + std::chrono::milliseconds(200)).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
        // The successor is the new baseline for its own stream.
        EXPECT_EQ(guard.observeReference(makeReference(
            point_t(0.86, 0.0, 0.0), cruise + 0.4 * accelerating, accelerating),
            start + std::chrono::milliseconds(400)).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
    }
    {
        ManeuverReferenceSafetyGuard guard(config);
        ASSERT_EQ(guard.observeReference(
            makeReference(point_t::Zero(), cruise), start).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
        // A successor planned from rest while the predecessor flies 2.1 m/s.
        const auto evaluation = guard.observeHandoverBaseline(
            makeReference(point_t(0.42, 0.0, 0.0)), start + std::chrono::milliseconds(200));
        EXPECT_EQ(evaluation.decision, ManeuverReferenceSafetyDecision::BEGIN_STOP);
        EXPECT_NEAR(evaluation.velocity_error_m_s, 2.1, 1.0e-5);
        EXPECT_TRUE(guard.faultLatched());
    }
    {
        // A pose-only initialization hold between the two keeps the
        // predecessor's planned velocity as the handover reference.
        ManeuverReferenceSafetyGuard guard(config);
        const double nan = std::numeric_limits<double>::quiet_NaN();
        ASSERT_EQ(guard.observeReference(
            makeReference(point_t::Zero(), cruise), start).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
        ASSERT_EQ(guard.observeReference(Reference(
            point_t(0.21, 0.0, 0.0), 0.0, vector_t::Constant(nan), nan,
            vector_t::Constant(nan), nan), start + std::chrono::milliseconds(100)).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
        EXPECT_EQ(guard.observeHandoverBaseline(
            makeReference(point_t(0.42, 0.0, 0.0)), start + std::chrono::milliseconds(200)).decision,
            ManeuverReferenceSafetyDecision::BEGIN_STOP);
    }
}

TEST(ManeuverReferenceSafetyGuard, HandoverWithoutAPlannedPredecessorIsABaseline) {
    ManeuverReferenceSafetyConfig config;
    config.loss_timeout = std::chrono::milliseconds(500);
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    {
        // First maneuver, or after a hover/reset: nothing to continue.
        ManeuverReferenceSafetyGuard guard(config);
        EXPECT_EQ(guard.observeHandoverBaseline(
            makeReference(point_t(5.0, 0.0, 0.0), vector_t(1.0, 0.0, 0.0)), start).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
    }
    {
        // HoverOnCable's velocity-only push shape is not planned flight.
        ManeuverReferenceSafetyGuard guard(config);
        const double nan = std::numeric_limits<double>::quiet_NaN();
        ASSERT_EQ(guard.observeReference(Reference(
            point_t::Constant(nan), nan, vector_t(0.0, 0.0, 2.0), 0.0,
            vector_t::Constant(nan), nan), start).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
        EXPECT_EQ(guard.observeHandoverBaseline(
            makeReference(point_t(1.0, 2.0, 3.0), vector_t(0.0, 0.0, -0.4)),
            start + std::chrono::milliseconds(100)).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
    }
    {
        // A predecessor older than the delivery deadline no longer binds.
        ManeuverReferenceSafetyGuard guard(config);
        ASSERT_EQ(guard.observeReference(
            makeReference(point_t::Zero(), vector_t(2.0, 0.0, 0.0)), start).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
        EXPECT_EQ(guard.observeHandoverBaseline(
            makeReference(point_t::Zero()), start + std::chrono::milliseconds(600)).decision,
            ManeuverReferenceSafetyDecision::ACCEPT);
    }
}

// int-fix3g: the delivery deadline and the continuity extrapolation run in
// the stream's time (the consumer's ROS clock). At 0.3x SIM speed, 1 s of wall
// time is 0.3 s of stream time.
TEST(ManeuverReferenceSafetyGuard, DeliveryAndContinuityUseTheStreamTimeSource) {
    ManeuverReferenceSafetyConfig config;
    config.loss_timeout = std::chrono::milliseconds(500);
    auto stream_time = ManeuverReferenceSafetyGuard::Clock::time_point{} + std::chrono::seconds(100);
    ManeuverReferenceSafetyGuard guard(
        ManeuverReferenceSafetyGuard::ConfigSource([config] { return config; }),
        ManeuverReferenceSafetyGuard::TimeSource([&stream_time] { return stream_time; }));
    EXPECT_EQ(
        guard.observeReference(makeReference(point_t::Zero(), vector_t(1.0, 0.0, 0.0))).decision,
        ManeuverReferenceSafetyDecision::ACCEPT);

    // Past the deadline in wall time; the slowed stream advanced 0.3 s and its
    // next sample is 0.3 m further, as its 1 m/s plan says.
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    stream_time += std::chrono::milliseconds(300);
    EXPECT_EQ(guard.observeMiss().decision, ManeuverReferenceSafetyDecision::HOLD_LAST);
    EXPECT_EQ(
        guard.observeReference(makeReference(point_t(0.3, 0.0, 0.0), vector_t(1.0, 0.0, 0.0))).decision,
        ManeuverReferenceSafetyDecision::ACCEPT);

    // A real gap in stream time still expires the deadline.
    stream_time += std::chrono::milliseconds(600);
    EXPECT_EQ(guard.observeMiss().decision, ManeuverReferenceSafetyDecision::BEGIN_STOP);
}

// The flight record must show a consumer that compared non-adjacent
// references (W7 6.4, 2026-12-11: the executor's continuity line said "after
// 0.200 s"; that the producer had stamped the two references 0.248 s apart
// took a bag reconstruction). The evaluation carries the producer's gap.
TEST(ManeuverReferenceSafetyGuard, ARejectionNamesTheProducersGapBetweenTheTwoReferences) {
    ManeuverReferenceSafetyConfig config;
    ManeuverReferenceSafetyGuard guard(config);
    const auto start = ManeuverReferenceSafetyGuard::Clock::time_point{};
    const rclcpp::Time produced(1797031953, 100000000, RCL_ROS_TIME);
    // The cable push: vertical acceleration only (CableLanding's push reference).
    const auto push = [](double acceleration, const rclcpp::Time & stamp) {
        return Reference({NAN, NAN, NAN}, NAN, {0.0, 0.0, NAN}, 0.0, {NAN, NAN, static_cast<float>(acceleration)}, NAN, stamp);
    };
    const auto pushing = push(2.947, produced);
    const auto later = push(1.955, produced + rclcpp::Duration::from_seconds(0.248));

    ASSERT_EQ(guard.observeReference(pushing, start).decision, ManeuverReferenceSafetyDecision::ACCEPT);
    const auto evaluation = guard.observeReference(later, start + std::chrono::milliseconds(200));
    ASSERT_EQ(evaluation.decision, ManeuverReferenceSafetyDecision::BEGIN_STOP);
    EXPECT_NEAR(evaluation.reference_age_s, 0.200, 1e-9);
    EXPECT_NEAR(evaluation.producer_gap_s, 0.248, 1e-9);
    EXPECT_NEAR(evaluation.acceleration_error_m_s2, 0.992, 1e-6);

    // References without a stamp leave the gap unknown.
    ManeuverReferenceSafetyGuard unstamped(config);
    const rclcpp::Time zero(0, 0, RCL_ROS_TIME);
    ASSERT_EQ(unstamped.observeReference(
        Reference(point_t::Zero(), 0.0, vector_t::Zero(), 0.0, vector_t::Zero(), 0.0, zero), start).decision,
        ManeuverReferenceSafetyDecision::ACCEPT);
    const auto unknown = unstamped.observeReference(
        Reference(point_t::Zero(), 0.0, vector_t::Zero(), 0.0, vector_t::Zero(), 0.0, zero),
        start + std::chrono::milliseconds(200));
    EXPECT_TRUE(std::isnan(unknown.producer_gap_s));
}
