#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <random>

#include <Eigen/Dense>

#include <iii_drone_core/utils/opti_track_body_alignment.hpp>

using namespace iii_drone::utils::opti_track_body_alignment;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

Eigen::Quaterniond toEigen(const Quaternion & q) {
    return Eigen::Quaterniond(q[0], q[1], q[2], q[3]);
}

Quaternion fromEigen(const Eigen::Quaterniond & q) {
    return {q.w(), q.x(), q.y(), q.z()};
}

double angleDeg(const Quaternion & a, const Quaternion & b) {
    return toEigen(a).angularDistance(toEigen(b)) / kDeg;
}

/** Rates of hand-held motion about the flight controller's axes. */
struct Motion {
    double roll_amplitude = 0.9;
    double pitch_amplitude = 0.8;
    double yaw_amplitude = 1.2;

    Eigen::Vector3d rate(double t) const {
        return {
            roll_amplitude * std::sin(1.3 * t) * std::sin(0.21 * t + 0.4),
            pitch_amplitude * std::sin(0.9 * t + 1.0) * std::cos(0.17 * t),
            yaw_amplitude * std::sin(0.6 * t + 2.0),
        };
    }
};

struct Scenario {
    Quaternion fc_from_body;
    double duration_s = 90.0;
    double lag_s = 0.03;
    double body_noise_deg = 0.1;
    double gyro_noise_rad_s = 0.01;
    Motion motion;
};

/**
 * Feeds a calibrator: the flight controller's attitude integrates the motion,
 * its gyro measures it, and OptiTrack sees the rigid body (rotated by the
 * alignment, in a world yawed arbitrarily) lag_s later.
 */
void feed(BodyAlignmentCalibrator & calibrator, const Scenario & scenario, uint32_t seed = 7) {
    std::mt19937 random(seed);
    std::normal_distribution<double> unit(0.0, 1.0);
    const double gyro_dt = 0.005;   // 200 Hz
    const double body_dt = 1.0 / 120.0;
    const Eigen::Quaterniond world(Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond fc_from_body = toEigen(scenario.fc_from_body).normalized();
    Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();  // NED from flight controller
    double next_body = 0.0;
    for (double t = 0.0; t < scenario.duration_s; t += gyro_dt) {
        const Eigen::Vector3d rate = scenario.motion.rate(t);
        Eigen::Vector3d measured = rate;
        for (int i = 0; i < 3; ++i) {
            measured[i] += scenario.gyro_noise_rad_s * unit(random);
        }
        calibrator.AddGyro(static_cast<int64_t>(t * 1e9), {measured[0], measured[1], measured[2]});
        while (next_body <= t) {
            // NED from body = NED from flight controller * flight controller from body.
            Eigen::Quaterniond body = world * attitude * fc_from_body;
            const Eigen::Vector3d noise(unit(random), unit(random), unit(random));
            body = body * Eigen::Quaterniond(Eigen::AngleAxisd(
                scenario.body_noise_deg * kDeg * noise.norm(), noise.normalized()));
            calibrator.AddBodyOrientation(
                static_cast<int64_t>((next_body + scenario.lag_s) * 1e9), fromEigen(body.normalized()));
            next_body += body_dt;
        }
        const Eigen::Vector3d increment = rate * gyro_dt;
        if (increment.norm() > 0.0) {
            attitude = (attitude * Eigen::Quaterniond(Eigen::AngleAxisd(increment.norm(), increment.normalized())))
                .normalized();
        }
    }
}

}  // namespace

TEST(OptiTrackBodyAlignment, EulerAnglesRoundTrip) {
    const BodyAlignment alignment{3.0, -2.0, 90.0};
    const BodyAlignment back = AlignmentFromQuaternion(AlignmentQuaternion(alignment));
    EXPECT_NEAR(back.roll_deg, 3.0, 1e-9);
    EXPECT_NEAR(back.pitch_deg, -2.0, 1e-9);
    EXPECT_NEAR(back.yaw_deg, 90.0, 1e-9);
    const Quaternion identity = AlignmentQuaternion(BodyAlignment{});
    EXPECT_NEAR(identity[0], 1.0, 1e-12);
}

TEST(OptiTrackBodyAlignment, AppliedAlignmentTurnsTheRigidBodyHeadingIntoTheNoseHeading) {
    // Nose along the rigid body's -y (its right is the lab's left): yaw 90.
    const Quaternion fc_from_body = AlignmentQuaternion({0.0, 0.0, 90.0});
    const Quaternion body_heading_zero{1.0, 0.0, 0.0, 0.0};
    const Quaternion fc = ApplyAlignment(body_heading_zero, fc_from_body);
    const Eigen::Vector3d nose = toEigen(fc) * Eigen::Vector3d::UnitX();
    EXPECT_NEAR(nose.x(), 0.0, 1e-9);
    EXPECT_NEAR(nose.y(), -1.0, 1e-9);  // west: heading -90
}

TEST(OptiTrackBodyAlignment, RecoversA90DegreeYawWithTiltFromHandMotion) {
    Scenario scenario;
    scenario.fc_from_body = AlignmentQuaternion({2.0, -1.5, 90.0});
    BodyAlignmentCalibrator calibrator;
    feed(calibrator, scenario);
    const CalibrationEstimate estimate = calibrator.Fit();
    ASSERT_TRUE(estimate.valid);
    EXPECT_TRUE(estimate.converged) << estimate.hint;
    EXPECT_LT(angleDeg(estimate.fc_from_body, scenario.fc_from_body), 0.5);
    EXPECT_NEAR(estimate.alignment.yaw_deg, 90.0, 0.5);
    EXPECT_NEAR(estimate.alignment.roll_deg, 2.0, 0.5);
    EXPECT_NEAR(estimate.alignment.pitch_deg, -1.5, 0.5);
    EXPECT_NEAR(estimate.lag_s, 0.03, 0.011);
    EXPECT_LT(estimate.residual_deg, 3.0);
    EXPECT_LE(estimate.uncertainty_deg, 0.5);
    EXPECT_DOUBLE_EQ(estimate.progress, 1.0);
}

TEST(OptiTrackBodyAlignment, RecoversAnAlignedBodyAsIdentity) {
    Scenario scenario;
    scenario.fc_from_body = AlignmentQuaternion({});
    BodyAlignmentCalibrator calibrator;
    feed(calibrator, scenario, 11);
    const CalibrationEstimate estimate = calibrator.Fit();
    ASSERT_TRUE(estimate.converged) << estimate.hint;
    EXPECT_LT(angleDeg(estimate.fc_from_body, scenario.fc_from_body), 0.5);
}

TEST(OptiTrackBodyAlignment, TurningOnlyAboutTheVerticalDoesNotConvergeAndAsksForTilt) {
    Scenario scenario;
    scenario.fc_from_body = AlignmentQuaternion({0.0, 0.0, 90.0});
    scenario.motion.roll_amplitude = 0.0;
    scenario.motion.pitch_amplitude = 0.0;
    BodyAlignmentCalibrator calibrator;
    feed(calibrator, scenario);
    const CalibrationEstimate estimate = calibrator.Fit();
    EXPECT_FALSE(estimate.converged);
    EXPECT_LT(estimate.axis_spread, 0.15);
    EXPECT_NE(estimate.hint.find("rotate about more axes"), std::string::npos) << estimate.hint;
    EXPECT_LT(estimate.progress, 1.0);
}

TEST(OptiTrackBodyAlignment, TooLittleMotionIsNotEnough) {
    Scenario scenario;
    scenario.fc_from_body = AlignmentQuaternion({0.0, 0.0, 90.0});
    scenario.duration_s = 8.0;
    BodyAlignmentCalibrator calibrator;
    feed(calibrator, scenario);
    const CalibrationEstimate estimate = calibrator.Fit();
    EXPECT_FALSE(estimate.converged);
    EXPECT_LT(estimate.progress, 1.0);
}

TEST(OptiTrackBodyAlignment, AStillAircraftGivesNoEstimate) {
    Scenario scenario;
    scenario.fc_from_body = AlignmentQuaternion({0.0, 0.0, 90.0});
    scenario.motion.roll_amplitude = 0.0;
    scenario.motion.pitch_amplitude = 0.0;
    scenario.motion.yaw_amplitude = 0.0;
    BodyAlignmentCalibrator calibrator;
    feed(calibrator, scenario);
    const CalibrationEstimate estimate = calibrator.Fit();
    EXPECT_FALSE(estimate.valid);
    EXPECT_FALSE(estimate.converged);
    EXPECT_DOUBLE_EQ(estimate.progress, 0.0);
}

TEST(OptiTrackBodyAlignment, WaitsForBothStreams) {
    BodyAlignmentCalibrator calibrator;
    EXPECT_NE(calibrator.Fit().hint.find("gyro"), std::string::npos);
    for (int i = 0; i < 20; ++i) {
        calibrator.AddGyro(i * 5'000'000, {0.0, 0.0, 0.0});
    }
    EXPECT_NE(calibrator.Fit().hint.find("OptiTrack"), std::string::npos);
    calibrator.Reset();
    EXPECT_EQ(calibrator.gyro_samples(), 0u);
}
