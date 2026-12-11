// Object targets (fly-to-object, hover-by-object, cable landing): the drone's
// target pose never depends on the drone's own pose. Until 2026-12-11 a target
// in the "world" frame was composed with the drone's current world pose (the
// body-frame formula applied to every frame); a SIM custom fly-to-object then
// climbed in a spiral to about 40 m.

#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "iii_drone_core/control/object_target_frame.hpp"
#include "iii_drone_core/utils/math.hpp"

using iii_drone::control::ClassifyObjectTargetFrame;
using iii_drone::control::ObjectTargetDroneTransform;
using iii_drone::control::ObjectTargetFrameKind;
using iii_drone::types::transform_matrix_t;

namespace {

constexpr double kDeg = M_PI / 180.0;

transform_matrix_t Pose(float x, float y, float z, double yaw)
{
  transform_matrix_t pose = transform_matrix_t::Identity();
  pose.block<3, 3>(0, 0) = iii_drone::math::eulToMat(iii_drone::types::euler_angles_t(0, 0, static_cast<float>(yaw)));
  pose(0, 3) = x;
  pose(1, 3) = y;
  pose(2, 3) = z;
  return pose;
}

double Yaw(const transform_matrix_t & pose)
{
  return std::atan2(pose(1, 0), pose(0, 0));
}

// The cable 1.5 m above the target, as the trees' TargetProvider asks.
transform_matrix_t BelowCable()
{
  return Pose(0.0F, 0.0F, 1.5F, 0.0);
}

}  // namespace

TEST(ObjectTargetFrameTest, OnlyTheWorldFrameAndFramesAttachedToTheDroneAreAccepted)
{
  EXPECT_EQ(ClassifyObjectTargetFrame("drone", {"world"}, "drone", "world"), ObjectTargetFrameKind::DroneAttached);
  EXPECT_EQ(ClassifyObjectTargetFrame("cable_gripper", {"drone", "world"}, "drone", "world"),
    ObjectTargetFrameKind::DroneAttached);
  EXPECT_EQ(ClassifyObjectTargetFrame("world", {}, "drone", "world"), ObjectTargetFrameKind::World);
  // A frame that is neither: refused (it could move on its own).
  EXPECT_FALSE(ClassifyObjectTargetFrame("map", {"world"}, "drone", "world").has_value());
  EXPECT_FALSE(ClassifyObjectTargetFrame("ground", {"world"}, "drone", "world").has_value());
  EXPECT_FALSE(ClassifyObjectTargetFrame("unknown_frame", {}, "drone", "world").has_value());
}

TEST(ObjectTargetFrameTest, ADroneFrameTargetStandsOffBelowTheCableAlongItsAxis)
{
  const transform_matrix_t cable = Pose(10.0F, -2.0F, 4.3F, 76.6 * kDeg);
  const transform_matrix_t target = ObjectTargetDroneTransform(
    cable, BelowCable(), ObjectTargetFrameKind::DroneAttached, transform_matrix_t::Identity());
  EXPECT_NEAR(target(0, 3), 10.0, 1e-5);
  EXPECT_NEAR(target(1, 3), -2.0, 1e-5);
  EXPECT_NEAR(target(2, 3), 2.8, 1e-5);
  EXPECT_NEAR(Yaw(target), 76.6 * kDeg, 1e-5);
}

TEST(ObjectTargetFrameTest, AWorldFrameTargetIsAFixedPointRelativeToTheCable)
{
  const transform_matrix_t cable = Pose(10.0F, -2.0F, 4.3F, 76.6 * kDeg);
  transform_matrix_t world_offset = Pose(0.5F, 0.0F, 1.5F, 0.0);
  const transform_matrix_t target = ObjectTargetDroneTransform(
    cable, world_offset, ObjectTargetFrameKind::World, transform_matrix_t::Identity());
  // The offset is along the world axes, whatever the cable's yaw.
  EXPECT_NEAR(target(0, 3), 9.5, 1e-5);
  EXPECT_NEAR(target(1, 3), -2.0, 1e-5);
  EXPECT_NEAR(target(2, 3), 2.8, 1e-5);
  EXPECT_NEAR(Yaw(target), 76.6 * kDeg, 1e-5);
}

TEST(ObjectTargetFrameTest, ABodyFrameOffsetIsAppliedOnce)
{
  // A frame 0.2 m above the drone (a gripper): the drone is 0.2 m lower than
  // the frame's target, wherever the drone is.
  const transform_matrix_t cable = Pose(0.0F, 0.0F, 4.0F, 0.0);
  const transform_matrix_t gripper_T_drone = Pose(0.0F, 0.0F, -0.2F, 0.0);
  const transform_matrix_t target = ObjectTargetDroneTransform(
    cable, BelowCable(), ObjectTargetFrameKind::DroneAttached, gripper_T_drone);
  EXPECT_NEAR(target(2, 3), 2.3, 1e-5);
}

// The 2026-12-11 SIM run in a loop: the drone flies to its target every
// update. With the former composition for a world-frame target (the drone's
// world pose as the frame offset) the target recedes by the offset every
// update and turns with the drone; with the fix it stays put.
TEST(ObjectTargetFrameTest, AWorldFrameTargetDoesNotMoveWithTheDrone)
{
  const transform_matrix_t cable = Pose(1.5F, -2.0F, 4.3F, 76.6 * kDeg);
  const transform_matrix_t offset = BelowCable();

  transform_matrix_t drone_former = Pose(-1.0F, -1.4F, 0.7F, 111.6 * kDeg);
  transform_matrix_t drone_fixed = drone_former;
  transform_matrix_t first_fixed_target = transform_matrix_t::Zero();
  for (int update = 0; update < 20; ++update) {
    // Former: w_T_c * ref_T_c^-1 * ref_T_drone with ref = world, so
    // ref_T_drone is the drone's world pose.
    drone_former = cable * offset.inverse() * drone_former;
    const transform_matrix_t target = ObjectTargetDroneTransform(
      cable, offset, ObjectTargetFrameKind::World, drone_fixed /* ignored */);
    if (update == 0) {
      first_fixed_target = target;
    }
    EXPECT_TRUE(target.isApprox(first_fixed_target, 1e-6F)) << "update " << update;
    drone_fixed = target;
  }
  EXPECT_GT(drone_former(2, 3), 20.0F);   // the former target climbed by the offset every update
  EXPECT_NEAR(drone_fixed(2, 3), 2.8, 1e-5);
  EXPECT_NEAR(drone_fixed(0, 3), 1.5, 1e-5);
  EXPECT_NEAR(drone_fixed(1, 3), -2.0, 1e-5);
}
