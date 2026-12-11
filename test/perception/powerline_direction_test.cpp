#include <memory>

#include <gtest/gtest.h>

#include "iii_drone_core/perception/powerline_direction.hpp"

using iii_drone::perception::PowerlineDirection;

TEST(PowerlineDirectionTest, IdentityFallbackDoesNotClaimMeasuredEstimate)
{
  PowerlineDirection direction(nullptr);

  const auto message = direction.ToQuaternionStampedMsg("drone");

  EXPECT_FALSE(direction.HasEstimate());
  EXPECT_DOUBLE_EQ(message.quaternion.x, 0.0);
  EXPECT_DOUBLE_EQ(message.quaternion.y, 0.0);
  EXPECT_DOUBLE_EQ(message.quaternion.z, 0.0);
  EXPECT_DOUBLE_EQ(message.quaternion.w, 1.0);
}

TEST(PowerlineDirectionTest, ResetLeavesEstimateUnavailable)
{
  PowerlineDirection direction(nullptr);

  direction.Reset();

  EXPECT_FALSE(direction.HasEstimate());
}

// ---------------------------------------------------------------------------
// The camera direction is fused without the stored overview (user decision
// 2026-12-11: the 2026-12-09 corridor-axis validation is removed; Mission's
// GetGripperAlignmentYaw keeps its own corridor check).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "iii_drone_core/perception/camera_direction_evidence.hpp"
#include "iii_drone_core/utils/math.hpp"

namespace {

constexpr double kDeg = M_PI / 180.0;

iii_drone::configuration::Configuration::SharedPtr DirectionConfiguration()
{
  auto parameters = std::make_shared<std::map<std::string, rclcpp::Parameter>>();
  (*parameters)["/perception/pl_dir_computer/kf_r"] =
    rclcpp::Parameter("/perception/pl_dir_computer/kf_r", 0.999);
  (*parameters)["/perception/pl_dir_computer/kf_q"] =
    rclcpp::Parameter("/perception/pl_dir_computer/kf_q", 0.001);
  return std::make_shared<iii_drone::configuration::Configuration>(
    "powerline_direction",
    std::vector<iii_drone::configuration::configuration_entry_t>{
      {"/perception/pl_dir_computer/kf_r", rclcpp::ParameterType::PARAMETER_DOUBLE},
      {"/perception/pl_dir_computer/kf_q", rclcpp::ParameterType::PARAMETER_DOUBLE},
    },
    [parameters](const std::string & name) { return parameters->at(name); });
}

// The drone <- world attitude for a world yaw, as the pl_dir_computer reads
// it from TF (lookupTransform(drone, world)).
iii_drone::types::quaternion_t DroneQuat(double world_yaw)
{
  return iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0, 0, -world_yaw));
}

// The line axis of an estimate (its x axis); a line has no direction.
double AxisAngleBetween(
  const iii_drone::types::quaternion_t & a, const iii_drone::types::quaternion_t & b)
{
  const iii_drone::types::vector_t unit_x(1, 0, 0);
  // Concrete vectors, not Eigen expressions over temporaries.
  const iii_drone::types::vector_t va = iii_drone::math::quatToMat(a) * unit_x;
  const iii_drone::types::vector_t vb = iii_drone::math::quatToMat(b) * unit_x;
  const double cosine = std::abs(static_cast<double>(va.normalized().dot(vb.normalized())));
  return std::acos(std::min(1.0, cosine));
}

// The estimate one camera angle gives on its own, at an attitude.
iii_drone::types::quaternion_t SingleMeasurementEstimate(double world_yaw, float camera_angle)
{
  PowerlineDirection reference(DirectionConfiguration());
  reference.Predict(DroneQuat(world_yaw));
  reference.Predict(DroneQuat(world_yaw));
  EXPECT_EQ(reference.Update(camera_angle), PowerlineDirection::UpdateResult::initialized);
  return reference.quaternion();
}

}  // namespace

// 12-08 15:30 geometry: a camera direction 90 deg off the stored corridor was
// rejected by the corridor check. Without it, it initializes the estimate.
TEST(PowerlineDirectionFusionTest, AnyFiniteCameraDirectionIsFusedWithoutAnOverview)
{
  const double heading = 165.6 * kDeg;
  PowerlineDirection direction(DirectionConfiguration());
  direction.Predict(DroneQuat(heading));
  direction.Predict(DroneQuat(heading));

  EXPECT_EQ(direction.Update(0.0F), PowerlineDirection::UpdateResult::initialized);
  ASSERT_TRUE(direction.HasEstimate());
  EXPECT_TRUE(direction.FusedDirectionFinite());
  EXPECT_LT(AxisAngleBetween(direction.quaternion(), SingleMeasurementEstimate(heading, 0.0F)),
    0.1 * kDeg);

  direction.Predict(DroneQuat(heading));
  EXPECT_EQ(direction.Update(static_cast<float>(M_PI_2)), PowerlineDirection::UpdateResult::accepted);
}

// The cable direction changes as the drone gets closer to the line: the
// estimate follows the camera to the new direction.
TEST(PowerlineDirectionFusionTest, TheEstimateFollowsAChangedCameraDirection)
{
  const double heading = 40.0 * kDeg;
  const float start_angle = static_cast<float>(30.0 * kDeg);
  const float new_angle = static_cast<float>(90.0 * kDeg);

  PowerlineDirection direction(DirectionConfiguration());
  direction.Predict(DroneQuat(heading));
  direction.Predict(DroneQuat(heading));
  ASSERT_EQ(direction.Update(start_angle), PowerlineDirection::UpdateResult::initialized);

  const auto target = SingleMeasurementEstimate(heading, new_angle);
  EXPECT_GT(AxisAngleBetween(direction.quaternion(), target), 55.0 * kDeg);
  for (int i = 0; i < 250; ++i) {
    direction.Predict(DroneQuat(heading));
    EXPECT_EQ(direction.Update(new_angle), PowerlineDirection::UpdateResult::accepted);
  }
  EXPECT_LT(AxisAngleBetween(direction.quaternion(), target), 2.0 * kDeg);
}

TEST(PowerlineDirectionFusionTest, NonFiniteInputIsRejected)
{
  PowerlineDirection direction(DirectionConfiguration());
  direction.Predict(DroneQuat(0.0));
  EXPECT_EQ(direction.Update(std::nanf("")), PowerlineDirection::UpdateResult::rejected_non_finite);
  EXPECT_FALSE(direction.HasEstimate());

  // A non-finite attitude never enters the history.
  iii_drone::types::quaternion_t bad = DroneQuat(0.0);
  bad(0) = std::nanf("");
  direction.Predict(bad);
  EXPECT_EQ(direction.Update(0.3F), PowerlineDirection::UpdateResult::initialized);
}

TEST(PowerlineDirectionFusionTest, NoAttitudeSkips)
{
  PowerlineDirection direction(DirectionConfiguration());
  EXPECT_EQ(direction.Update(0.3F), PowerlineDirection::UpdateResult::skipped);
  EXPECT_TRUE(direction.FusedDirectionFinite());
}

// camera_direction_status: the plain availability report, from the number of
// camera line directions in the window. It names no corridor and needs no
// overview.
TEST(CameraDirectionEvidenceTest, AvailabilityComesFromTheDetectionsInTheWindow)
{
  using Clock = iii_drone::perception::CameraDirectionEvidence::Clock;
  iii_drone::perception::CameraDirectionEvidence evidence;
  const auto t0 = Clock::now();

  const auto none = evidence.Assess(t0);
  EXPECT_FALSE(none.available);
  EXPECT_NE(none.reason.find("no camera line detected in the last 3.0 s"), std::string::npos)
    << none.reason;

  evidence.Add(t0);
  const auto sparse = evidence.Assess(t0 + std::chrono::milliseconds(100));
  EXPECT_FALSE(sparse.available);
  EXPECT_NE(sparse.reason.find("only 1 camera line detection(s)"), std::string::npos) << sparse.reason;
  EXPECT_NE(sparse.reason.find("3 needed"), std::string::npos) << sparse.reason;

  evidence.Add(t0 + std::chrono::milliseconds(400));
  evidence.Add(t0 + std::chrono::milliseconds(800));
  const auto available = evidence.Assess(t0 + std::chrono::milliseconds(900));
  EXPECT_TRUE(available.available);
  EXPECT_EQ(available.detections, 3U);
  EXPECT_TRUE(available.reason.empty());

  // Nothing new for longer than the window: unavailable again.
  const auto stale = evidence.Assess(t0 + std::chrono::seconds(10));
  EXPECT_FALSE(stale.available);
  EXPECT_NE(stale.reason.find("no camera line detected"), std::string::npos);

  for (const auto & reason : {none.reason, sparse.reason, stale.reason}) {
    EXPECT_EQ(reason.find("corridor"), std::string::npos) << reason;
    EXPECT_EQ(reason.find("agree"), std::string::npos) << reason;
  }

  evidence.Reset();
  EXPECT_FALSE(evidence.Assess(t0 + std::chrono::milliseconds(900)).available);
}
