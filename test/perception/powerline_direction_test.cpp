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
// Corridor-axis validation of the camera and fused directions (2026-12-08
// 15-30-16Z: image-vertical detections 90 deg off the cable were fused and the
// direction wandered by about 90 deg).

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "iii_drone_core/perception/camera_direction_evidence.hpp"
#include "iii_drone_core/perception/corridor_axis.hpp"
#include "iii_drone_core/utils/math.hpp"

namespace {

constexpr double kDeg = M_PI / 180.0;

iii_drone::configuration::Configuration::SharedPtr DirectionConfiguration(double tolerance_rad)
{
  auto parameters = std::make_shared<std::map<std::string, rclcpp::Parameter>>();
  (*parameters)["/perception/pl_dir_computer/kf_r"] =
    rclcpp::Parameter("/perception/pl_dir_computer/kf_r", 0.999);
  (*parameters)["/perception/pl_dir_computer/kf_q"] =
    rclcpp::Parameter("/perception/pl_dir_computer/kf_q", 0.001);
  (*parameters)["/perception/pl_dir_computer/corridor_axis_tolerance_rad"] =
    rclcpp::Parameter("/perception/pl_dir_computer/corridor_axis_tolerance_rad", tolerance_rad);
  return std::make_shared<iii_drone::configuration::Configuration>(
    "powerline_direction",
    std::vector<iii_drone::configuration::configuration_entry_t>{
      {"/perception/pl_dir_computer/kf_r", rclcpp::ParameterType::PARAMETER_DOUBLE},
      {"/perception/pl_dir_computer/kf_q", rclcpp::ParameterType::PARAMETER_DOUBLE},
      {"/perception/pl_dir_computer/corridor_axis_tolerance_rad", rclcpp::ParameterType::PARAMETER_DOUBLE},
    },
    [parameters](const std::string & name) { return parameters->at(name); });
}

// The drone <- world attitude for a world yaw, as the pl_dir_computer reads
// it from TF (lookupTransform(drone, world)).
iii_drone::types::quaternion_t DroneQuat(double world_yaw)
{
  return iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0, 0, -world_yaw));
}

}  // namespace

TEST(PowerlineDirectionValidationTest, AxisDeviationFoldsAcrossPi)
{
  EXPECT_NEAR(PowerlineDirection::AxisDeviationRad(0.1, 0.1 + M_PI), 0.0, 1e-9);
  EXPECT_NEAR(PowerlineDirection::AxisDeviationRad(0.0, 80.0 * kDeg), 80.0 * kDeg, 1e-9);
  EXPECT_NEAR(PowerlineDirection::AxisDeviationRad(0.0, 100.0 * kDeg), 80.0 * kDeg, 1e-9);
  EXPECT_NEAR(PowerlineDirection::AxisDeviationRad(3.1, -3.1), 2.0 * M_PI - 6.2, 1e-9);
}

TEST(PowerlineDirectionValidationTest, MeasurementWorldYawFollowsTheAttitude)
{
  PowerlineDirection direction(DirectionConfiguration(0.35));
  const double world_yaw = 165.6 * kDeg;
  direction.Predict(DroneQuat(world_yaw));

  // Hough 90 deg is the drone's y axis: world yaw + 90 deg.
  const auto measured = direction.MeasurementWorldYaw(static_cast<float>(M_PI_2));
  ASSERT_TRUE(measured.has_value());
  EXPECT_LT(PowerlineDirection::AxisDeviationRad(*measured, world_yaw + M_PI_2), 1e-4);
}

TEST(PowerlineDirectionValidationTest, RejectsCameraDirectionsOffTheCorridor)
{
  // The 15:30 geometry: corridor 75.8 deg, heading 165.6 deg (world). The
  // cable is image-horizontal (90 deg); the image-vertical 0.0 outputs are
  // 90 deg off the corridor.
  const double corridor = 75.85 * kDeg;
  const double heading = 165.6 * kDeg;

  PowerlineDirection direction(DirectionConfiguration(0.35));
  direction.SetCorridorAxis(corridor);
  direction.Predict(DroneQuat(heading));
  direction.Predict(DroneQuat(heading));

  EXPECT_EQ(direction.Update(0.0F), PowerlineDirection::UpdateResult::rejected_outside_corridor);
  EXPECT_FALSE(direction.HasEstimate());

  EXPECT_EQ(direction.Update(static_cast<float>(M_PI_2)), PowerlineDirection::UpdateResult::initialized);
  ASSERT_TRUE(direction.HasEstimate());

  for (int i = 0; i < 50; ++i) {
    direction.Predict(DroneQuat(heading));
    const float angle = (i % 2 == 0) ? 0.0F : static_cast<float>(88.0 * kDeg);
    const auto result = direction.Update(angle);
    if (i % 2 == 0) {
      EXPECT_EQ(result, PowerlineDirection::UpdateResult::rejected_outside_corridor);
    } else {
      EXPECT_EQ(result, PowerlineDirection::UpdateResult::accepted);
    }
    double deviation = -1.0;
    EXPECT_TRUE(direction.FusedDirectionConsistent(&deviation));
    EXPECT_LT(deviation, 5.0 * kDeg);
  }
}

TEST(PowerlineDirectionValidationTest, WithoutACorridorTheOldFusionWanders)
{
  // The same alternating input without a corridor axis: the fused direction
  // is dragged towards the 0.0 outputs (the 12-08 behaviour), which the
  // corridor check then reports as inconsistent.
  const double heading = 165.6 * kDeg;
  PowerlineDirection direction(DirectionConfiguration(0.35));
  direction.Predict(DroneQuat(heading));
  direction.Predict(DroneQuat(heading));
  ASSERT_EQ(direction.Update(static_cast<float>(M_PI_2)), PowerlineDirection::UpdateResult::initialized);
  for (int i = 0; i < 60; ++i) {
    direction.Predict(DroneQuat(heading));
    direction.Update(i % 3 == 2 ? static_cast<float>(M_PI_2) : 0.0F);
  }
  const auto fused = direction.FusedWorldYaw();
  ASSERT_TRUE(fused.has_value());
  EXPECT_GT(PowerlineDirection::AxisDeviationRad(*fused, 75.85 * kDeg), 20.0 * kDeg);

  direction.SetCorridorAxis(75.85 * kDeg);
  EXPECT_FALSE(direction.FusedDirectionConsistent());
}

TEST(PowerlineDirectionValidationTest, NonFiniteInputIsRejected)
{
  PowerlineDirection direction(DirectionConfiguration(0.35));
  direction.Predict(DroneQuat(0.0));
  EXPECT_EQ(direction.Update(std::nanf("")), PowerlineDirection::UpdateResult::rejected_non_finite);
  EXPECT_FALSE(direction.HasEstimate());

  // A non-finite attitude never enters the history.
  iii_drone::types::quaternion_t bad = DroneQuat(0.0);
  bad(0) = std::nanf("");
  direction.Predict(bad);
  EXPECT_EQ(direction.Update(0.3F), PowerlineDirection::UpdateResult::initialized);
}

TEST(PowerlineDirectionValidationTest, NoAttitudeSkips)
{
  PowerlineDirection direction(DirectionConfiguration(0.35));
  EXPECT_EQ(direction.Update(0.3F), PowerlineDirection::UpdateResult::skipped);
}

TEST(CorridorAxisTest, PrefersThePylonSpanOverTheOverviewPlane)
{
  iii_drone_interfaces::msg::PowerlineOverviewStatus powerline;
  powerline.valid = true;
  powerline.overview_in_frame = true;
  powerline.line_count = 4;
  powerline.overview.projection_plane.normal.x = 0.24011567234992981;
  powerline.overview.projection_plane.normal.y = 0.97074425220489502;

  const auto from_plane = iii_drone::perception::CorridorAxisWorldYaw(&powerline, nullptr);
  ASSERT_TRUE(from_plane.has_value());
  EXPECT_NEAR(*from_plane, std::atan2(0.97074425220489502, 0.24011567234992981), 1e-9);

  iii_drone_interfaces::msg::PylonOverviewStatus pylons;
  pylons.valid = true;
  pylons.overview_in_frame = true;
  pylons.overview.pylons.resize(2);
  pylons.overview.pylons[0].x = 0.0;
  pylons.overview.pylons[0].y = 0.0;
  pylons.overview.pylons[1].x = 10.0;
  pylons.overview.pylons[1].y = 10.0;
  const auto from_pylons = iii_drone::perception::CorridorAxisWorldYaw(&powerline, &pylons);
  ASSERT_TRUE(from_pylons.has_value());
  EXPECT_NEAR(*from_pylons, M_PI_4, 1e-9);

  pylons.overview_in_frame = false;
  EXPECT_NEAR(*iii_drone::perception::CorridorAxisWorldYaw(&powerline, &pylons), *from_plane, 1e-12);

  powerline.valid = false;
  EXPECT_FALSE(iii_drone::perception::CorridorAxisWorldYaw(&powerline, &pylons).has_value());
  EXPECT_FALSE(iii_drone::perception::CorridorAxisWorldYaw(nullptr, nullptr).has_value());
}

// W7 2026-12-11: one detection in the window, along the axis, was reported
// as "only 1 of 1 ... agree with the corridor axis ... (low light?)". Too few
// detections are named as such; disagreement keeps its own reason.
TEST(CameraDirectionEvidenceTest, TooFewDetectionsAreNotReportedAsDisagreement)
{
  using Clock = iii_drone::perception::CameraDirectionEvidence::Clock;
  iii_drone::perception::CameraDirectionEvidence evidence;
  const auto t0 = Clock::now();
  evidence.Add(true, t0);
  const auto sparse = evidence.Assess(t0 + std::chrono::milliseconds(100));
  EXPECT_FALSE(sparse.available);
  EXPECT_NE(sparse.reason.find("only 1 camera line detection(s)"), std::string::npos) << sparse.reason;
  EXPECT_NE(sparse.reason.find("3 needed"), std::string::npos) << sparse.reason;
  EXPECT_EQ(sparse.reason.find("agree with the corridor axis"), std::string::npos) << sparse.reason;

  // 29 of 69 agree (the cross-arm case): disagreement.
  evidence.Reset();
  for (int i = 0; i < 69; ++i) {
    evidence.Add(i < 29, t0 + std::chrono::milliseconds(40 * i));
  }
  const auto crossed = evidence.Assess(t0 + std::chrono::milliseconds(2800));
  EXPECT_FALSE(crossed.available);
  EXPECT_NE(crossed.reason.find("only 29 of 69 camera line directions"), std::string::npos) << crossed.reason;
}

TEST(CameraDirectionEvidenceTest, LowAcceptanceMakesTheDirectionUnavailable)
{
  using Clock = iii_drone::perception::CameraDirectionEvidence::Clock;
  iii_drone::perception::CameraDirectionEvidence evidence;
  const auto t0 = Clock::now();

  EXPECT_FALSE(evidence.Assess(t0).available);
  EXPECT_NE(evidence.Assess(t0).reason.find("no camera line"), std::string::npos);

  // 15:27: almost every output agrees with the corridor.
  for (int i = 0; i < 12; ++i) {
    evidence.Add(i != 5, t0 + std::chrono::milliseconds(250 * i));
  }
  EXPECT_TRUE(evidence.Assess(t0 + std::chrono::milliseconds(2900)).available);

  // 15:30: 2 of 5 agree; then nothing at all.
  evidence.Reset();
  for (int i = 0; i < 15; ++i) {
    evidence.Add(i % 5 < 2, t0 + std::chrono::milliseconds(200 * i));
  }
  const auto low = evidence.Assess(t0 + std::chrono::milliseconds(2900));
  EXPECT_FALSE(low.available);
  EXPECT_NE(low.reason.find("low light"), std::string::npos);
  EXPECT_FALSE(evidence.Assess(t0 + std::chrono::seconds(10)).available);
}
