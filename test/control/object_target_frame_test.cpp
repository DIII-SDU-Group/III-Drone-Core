// Object targets (fly-to-object, hover-by-object, cable landing) are given in
// a frame fixed to the drone; any other frame is refused (user decision
// 2026-12-11). Until then a target in the "world" frame was composed with the
// drone's current world pose, and a SIM custom fly-to-object climbed in a
// spiral to about 40 m. The minimum stand-off refuses a target on the object.

#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "iii_drone_core/control/object_target_frame.hpp"
#include "iii_drone_core/utils/math.hpp"

using iii_drone::control::ObjectTargetDroneTransform;
using iii_drone::control::ObjectTargetFrameRefusal;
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

TEST(ObjectTargetFrameTest, OnlyTheDroneFrameAndFramesFixedToItAreAccepted)
{
  EXPECT_FALSE(ObjectTargetFrameRefusal("drone", {"world"}, "drone").has_value());
  EXPECT_FALSE(ObjectTargetFrameRefusal("cable_gripper", {"drone", "world"}, "drone").has_value());
  // The world frame and frames not fixed to the drone: refused with the reason.
  for (const auto & [frame, chain] : std::vector<std::pair<std::string, std::vector<std::string>>>{
         {"world", {}}, {"map", {"world"}}, {"ground", {"world"}}, {"unknown_frame", {}}}) {
    const auto refusal = ObjectTargetFrameRefusal(frame, chain, "drone");
    ASSERT_TRUE(refusal.has_value()) << frame;
    EXPECT_NE(refusal->find("'" + frame + "' is not fixed to the drone"), std::string::npos) << *refusal;
    EXPECT_NE(refusal->find("only the drone frame 'drone'"), std::string::npos) << *refusal;
  }
}

TEST(ObjectTargetFrameTest, ADroneFrameTargetStandsOffBelowTheCableAlongItsAxis)
{
  const transform_matrix_t cable = Pose(10.0F, -2.0F, 4.3F, 76.6 * kDeg);
  const transform_matrix_t target = ObjectTargetDroneTransform(cable, BelowCable(), transform_matrix_t::Identity());
  EXPECT_NEAR(target(0, 3), 10.0, 1e-5);
  EXPECT_NEAR(target(1, 3), -2.0, 1e-5);
  EXPECT_NEAR(target(2, 3), 2.8, 1e-5);
  EXPECT_NEAR(Yaw(target), 76.6 * kDeg, 1e-5);
}

TEST(ObjectTargetFrameTest, ABodyFrameOffsetIsAppliedOnce)
{
  // A frame 0.2 m above the drone (a gripper): the drone is 0.2 m lower than
  // the frame's target.
  const transform_matrix_t cable = Pose(0.0F, 0.0F, 4.0F, 0.0);
  const transform_matrix_t gripper_T_drone = Pose(0.0F, 0.0F, -0.2F, 0.0);
  const transform_matrix_t target = ObjectTargetDroneTransform(cable, BelowCable(), gripper_T_drone);
  EXPECT_NEAR(target(2, 3), 2.3, 1e-5);
}

// Why the world frame is refused: composed the same way, a world-frame target
// takes the drone's world pose as its offset and recedes as the drone follows
// it (2.8 m per update here); a drone-frame target stays put.
TEST(ObjectTargetFrameTest, TheWorldFrameCompositionFollowsTheDrone)
{
  const transform_matrix_t cable = Pose(1.5F, -2.0F, 4.3F, 76.6 * kDeg);
  const transform_matrix_t offset = BelowCable();
  transform_matrix_t drone_world_frame = Pose(-1.0F, -1.4F, 0.7F, 111.6 * kDeg);
  for (int update = 0; update < 20; ++update) {
    drone_world_frame = ObjectTargetDroneTransform(cable, offset, drone_world_frame);
  }
  EXPECT_GT(drone_world_frame(2, 3), 20.0F);
  const transform_matrix_t drone_frame_target =
    ObjectTargetDroneTransform(cable, offset, transform_matrix_t::Identity());
  EXPECT_NEAR(drone_frame_target(2, 3), 2.8, 1e-5);
}

TEST(ObjectTargetFrameTest, AStandOffBelowTheMinimumIsRefusedWithTheReason)
{
  using iii_drone::control::ObjectStandoffRefusal;
  // The trees' 1.5 m below the cable passes the default 0.5 m.
  EXPECT_FALSE(ObjectStandoffRefusal(BelowCable(), 0.5).has_value());
  EXPECT_FALSE(ObjectStandoffRefusal(Pose(0.0F, 0.0F, 0.5F, 0.0), 0.5).has_value());  // 0.5 m exactly
  EXPECT_FALSE(ObjectStandoffRefusal(Pose(0.6F, 0.0F, 0.8F, 0.0), 0.5).has_value());  // 1 m, not along z
  const auto zero = ObjectStandoffRefusal(transform_matrix_t::Identity(), 0.5);
  ASSERT_TRUE(zero.has_value());
  EXPECT_NE(zero->find("0.00 m from the object"), std::string::npos) << *zero;
  EXPECT_NE(zero->find("object_min_standoff_m"), std::string::npos) << *zero;
  EXPECT_TRUE(ObjectStandoffRefusal(BelowCable(), 2.0).has_value());
}
