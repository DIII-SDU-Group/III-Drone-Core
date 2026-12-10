#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <tuple>
#include <vector>

#include <iii_drone_core/control/maneuver/cable_landing_maneuver_server.hpp>

namespace {

double shortestYawDelta(double from, double to)
{
  return std::atan2(std::sin(to - from), std::cos(to - from));
}

}  // namespace

TEST(CableLandingHeadingLockTest, KeepsCapturedWorldHeadingAcrossLiveInputChanges)
{
  iii_drone::control::maneuver::detail::CableLandingHeadingLock lock;
  ASSERT_TRUE(lock.capture(3.12, -3.13));
  ASSERT_TRUE(lock.locked());

  const double captured_yaw = lock.yawWorld();
  const auto captured_direction = lock.directionWorld();
  for (const double changed_live_yaw : {-2.8, -1.2, 0.4, 2.7}) {
    ASSERT_TRUE(lock.capture(changed_live_yaw, 0.0));
    EXPECT_NEAR(shortestYawDelta(captured_yaw, lock.yawWorld()), 0.0, 1e-12);
    EXPECT_NEAR((captured_direction - lock.directionWorld()).norm(), 0.0, 1e-12);
  }
}

TEST(CableLandingHeadingLockTest, ChoosesNearestPiEquivalentAndResetsForNextExecution)
{
  iii_drone::control::maneuver::detail::CableLandingHeadingLock lock;
  const double pi = std::acos(-1.0);
  ASSERT_TRUE(lock.capture(pi - 0.1, 0.05));
  EXPECT_NEAR(shortestYawDelta(0.05, lock.yawWorld()), -0.15, 1e-7);

  lock.reset();
  EXPECT_FALSE(lock.locked());
  ASSERT_TRUE(lock.capture(0.8, 0.7));
  EXPECT_NEAR(shortestYawDelta(0.7, lock.yawWorld()), 0.1, 2e-8);
}

TEST(CableLandingHeadingLockTest, RejectsNonFiniteInitialHeading)
{
  iii_drone::control::maneuver::detail::CableLandingHeadingLock lock;
  EXPECT_FALSE(lock.capture(std::numeric_limits<double>::quiet_NaN(), 0.0));
  EXPECT_FALSE(lock.locked());
}

// The landing freezes its conductor estimate once the estimate reaches the
// gripper (freeze height), where the offset sensor stops seeing the conductor.
// HIL: holding ascent only at the full V-gate opening let the vehicle reach
// the funnel lip 7 cm off-centre; the gate then failed the landing.
TEST(AscentHoldCrossErrorThresholdTest, HoldsWithAMarginInsideTheGateOpening)
{
  using iii_drone::control::maneuver::detail::AscentHoldCrossErrorThreshold;

  EXPECT_NEAR(AscentHoldCrossErrorThreshold(0.0581), 0.0407, 1.0e-4);
  EXPECT_LT(AscentHoldCrossErrorThreshold(0.046), 0.046);
  EXPECT_DOUBLE_EQ(AscentHoldCrossErrorThreshold(-0.01), 0.0);
}

// HIL: the conductor left the sensor's view 2 cm above the freeze height and
// its mapped estimate jumped ~10 cm before the freeze captured it.
TEST(HoldLastSeenConductorTest, HoldsOnlyNearTheConductorWhenTheSensorLostIt)
{
  using iii_drone::control::maneuver::detail::HoldLastSeenConductor;

  EXPECT_TRUE(HoldLastSeenConductor(true, true, false));
  EXPECT_FALSE(HoldLastSeenConductor(true, true, true));
  EXPECT_FALSE(HoldLastSeenConductor(false, true, false));
  EXPECT_FALSE(HoldLastSeenConductor(true, false, false));
}

// HIL soak run 20: after the loss of view near the gripper the mapper flagged
// the conductor in view again for 50 ms with an 8 cm jump; the estimate must
// stay frozen at the last one seen instead of resuming from that detection.
TEST(FreezeConductorEstimateOnLossOfViewTest, StaysFrozenWhenTheSensorReportsTheConductorAgain)
{
  using iii_drone::control::maneuver::detail::FreezeConductorEstimateOnLossOfView;

  // Approach: in view, or out of view away from the conductor, is not frozen.
  EXPECT_FALSE(FreezeConductorEstimateOnLossOfView(false, true, true, true));
  EXPECT_FALSE(FreezeConductorEstimateOnLossOfView(false, false, true, false));
  EXPECT_FALSE(FreezeConductorEstimateOnLossOfView(false, true, false, false));
  // First loss of view near the conductor freezes.
  EXPECT_TRUE(FreezeConductorEstimateOnLossOfView(false, true, true, false));
  // A later in-view sample does not unfreeze it.
  EXPECT_TRUE(FreezeConductorEstimateOnLossOfView(true, true, true, true));
}

// HIL soak run 22: the estimate froze at the loss of view ~8 cm above the
// gripper, 2.8 cm off a conductor the gripper captured and centred; the gate
// then narrowed to its capture-height width (4.6 cm) and failed the landing.
TEST(VGateHeightTest, HoldsTheWidthWhereTheEstimateFroze)
{
  using iii_drone::control::maneuver::detail::VGateHeight;
  const double nan = std::numeric_limits<double>::quiet_NaN();

  // Not frozen: the gate follows the estimate down.
  EXPECT_DOUBLE_EQ(VGateHeight(-0.01, false, 0.08, 0.03), -0.01);
  // Frozen: the width at the freeze height, not lower.
  EXPECT_DOUBLE_EQ(VGateHeight(-0.01, true, 0.08, 0.03), 0.08);
  EXPECT_DOUBLE_EQ(VGateHeight(0.10, true, 0.08, 0.03), 0.10);
  // Freeze height unknown: the capture height, as before.
  EXPECT_DOUBLE_EQ(VGateHeight(-0.01, true, nan, 0.03), 0.03);
}

// The approach's above-target bound (0.10 m) does not apply once the latch
// push has begun: the push rises up to its 0.15 m contact allowance against
// the conductor and bounds that rise itself (W7 2026-12-10).
TEST(AboveTargetBoundTest, TheApproachBoundEndsAtContact)
{
  using iii_drone::control::maneuver::detail::AboveTargetBoundViolated;
  EXPECT_TRUE(AboveTargetBoundViolated(0.105, 0.10, false));
  EXPECT_FALSE(AboveTargetBoundViolated(0.095, 0.10, false));
  EXPECT_FALSE(AboveTargetBoundViolated(0.105, 0.10, true));
  EXPECT_FALSE(AboveTargetBoundViolated(-0.5, 0.10, false));
}

// W7 final 2026-12-10, soak cycle 3: contact at z 3.867 (the latch phase
// begins there: startLatchPush), the board reported the latch 0.4 s later,
// and the push raised the vehicle to 0.100 m above the target, 0.127 m
// above contact; the approach bound failed the landing 0.8 s before the latch
// was confirmed. Exactly at the bound is no violation; during the push the
// rise guard (0.15 m contact allowance, 0.30 m in all) bounds the rise.
TEST(AboveTargetBoundTest, TheSoakPushRiseBeforeTheLatchConfirmationIsNotAViolation)
{
  using iii_drone::control::maneuver::detail::AboveTargetBoundViolated;
  EXPECT_FALSE(AboveTargetBoundViolated(0.10, 0.10, false));
  EXPECT_TRUE(AboveTargetBoundViolated(0.1001, 0.10, false));
  EXPECT_FALSE(AboveTargetBoundViolated(0.1001, 0.10, true));
  EXPECT_FALSE(AboveTargetBoundViolated(0.127, 0.10, true));
}

TEST(ConductorEstimateShouldFreezeTest, FreezesAtOrBelowTheFreezeHeightOnly)
{
  using iii_drone::control::maneuver::detail::ConductorEstimateShouldFreeze;
  using iii_drone::types::vector_t;
  EXPECT_TRUE(ConductorEstimateShouldFreeze(vector_t(0.0, 0.0, 0.03), 0.03));
  EXPECT_TRUE(ConductorEstimateShouldFreeze(vector_t(0.0, 0.087, -0.01), 0.03));
  EXPECT_FALSE(ConductorEstimateShouldFreeze(vector_t(0.0, 0.0, 0.031), 0.03));
  EXPECT_FALSE(ConductorEstimateShouldFreeze(vector_t(0.0, 0.0, std::nan("")), 0.03));
}

// The line PID's cross velocity integrates into a position reference that
// PX4 tracks with a lag: its error must be the reference's remaining error,
// which reaches zero when the reference is on the conductor line even though
// the lagging vehicle still is not.
TEST(ReferenceCrossErrorTest, ZeroOnceTheReferenceIsOnTheLine)
{
  using iii_drone::control::maneuver::detail::ReferenceCrossError;
  using iii_drone::types::point_t;
  using iii_drone::types::vector_t;
  const vector_t cross_axis(0.0, 1.0, 0.0);
  // Vehicle 8 cm short of the line; reference still at the vehicle.
  EXPECT_NEAR(ReferenceCrossError(0.08, point_t(0, 0, 3), point_t(0, 0, NAN), cross_axis), 0.08, 1e-6);
  // Reference already 8 cm ahead: nothing left for it to move.
  EXPECT_NEAR(ReferenceCrossError(0.08, point_t(0, 0, 3), point_t(0, 0.08, NAN), cross_axis), 0.0, 1e-6);
  // Reference past the line: move it back.
  EXPECT_NEAR(ReferenceCrossError(0.08, point_t(0, 0, 3), point_t(0, 0.11, NAN), cross_axis), -0.03, 1e-6);
  // Along-line lead does not count.
  EXPECT_NEAR(ReferenceCrossError(0.08, point_t(0, 0, 3), point_t(0.5, 0, NAN), cross_axis), 0.08, 1e-6);
}

namespace {

using iii_drone::types::quaternion_t;

quaternion_t Q(double w, double x, double y, double z)
{
  return quaternion_t(
    static_cast<float>(w), static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
}

quaternion_t YawQ(double yaw)
{
  return Q(std::cos(yaw / 2.0), 0.0, 0.0, std::sin(yaw / 2.0));
}

constexpr double kMaxInitialYawError = 0.314159265;  // real and sim parameter sets

geometry_msgs::msg::TransformStamped DroneToGripper(double yaw, double pitch, double roll)
{
  // static_transform_publisher --yaw --pitch --roll, as tf.launch.py and
  // tf_sim.launch.py start it from /tf[/sim]/drone_to_cable_gripper.
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "drone";
  transform.child_frame_id = "cable_gripper";
  transform.transform.rotation = tf2::toMsg(q);
  return transform;
}

// The target orientation CableLanding checks, built the way the mission
// builds it: TargetProvider transforms the gripper identity into the drone
// frame and keeps its yaw only (FlyToObject / HoverByObject target), Core
// stores it as a transform matrix, and CanExecuteManeuver transforms that
// rotation back into the cable gripper frame.
quaternion_t MissionTargetInGripperFrame(const geometry_msgs::msg::TransformStamped & drone_T_gripper)
{
  using namespace iii_drone::math;
  using namespace iii_drone::types;

  geometry_msgs::msg::QuaternionStamped gripper_identity;
  gripper_identity.header.frame_id = "cable_gripper";
  gripper_identity.quaternion = quaternionMsgFromQuaternion(Q(1, 0, 0, 0));
  geometry_msgs::msg::QuaternionStamped in_drone;
  tf2::doTransform(gripper_identity, in_drone, drone_T_gripper);

  euler_angles_t eul = quatToEul(quaternionFromQuaternionMsg(in_drone.quaternion));
  eul[0] = 0.0;
  eul[1] = 0.0;
  const quaternion_t planar = eulToQuat(eul);
  const quaternion_t stored = matToQuat(quatToMat(planar));

  tf2::Transform forward;
  tf2::fromMsg(drone_T_gripper.transform, forward);
  geometry_msgs::msg::TransformStamped gripper_T_drone;
  gripper_T_drone.header.frame_id = "cable_gripper";
  gripper_T_drone.child_frame_id = "drone";
  gripper_T_drone.transform = tf2::toMsg(forward.inverse());

  geometry_msgs::msg::QuaternionStamped target_in_drone;
  target_in_drone.header.frame_id = "drone";
  target_in_drone.quaternion = quaternionMsgFromQuaternion(stored);
  geometry_msgs::msg::QuaternionStamped target_in_gripper;
  tf2::doTransform(target_in_drone, target_in_gripper, gripper_T_drone);
  return quaternionFromQuaternionMsg(target_in_gripper.quaternion);
}

}  // namespace

// The cable landing's target-orientation check compared a quaternion norm
// with 1e3 and could never reject. It must accept every target the mission
// builds, and reject one that puts the gripper across the conductor.
TEST(CableTargetAlignedWithGripperTest, AcceptsAlignedTargetsInAnySignScaleOrPiEquivalent)
{
  using iii_drone::control::maneuver::detail::CableTargetAlignedWithGripper;
  constexpr double pi = 3.14159265358979323846;
  double yaw = std::numeric_limits<double>::quiet_NaN();

  EXPECT_TRUE(CableTargetAlignedWithGripper(Q(1, 0, 0, 0), kMaxInitialYawError, &yaw));
  EXPECT_NEAR(yaw, 0.0, 1e-9);
  EXPECT_TRUE(CableTargetAlignedWithGripper(Q(-1, 0, 0, 0), kMaxInitialYawError));
  EXPECT_TRUE(CableTargetAlignedWithGripper(Q(2, 0, 0, 0), kMaxInitialYawError));
  // A cable axis is the same under a pi turn.
  EXPECT_TRUE(CableTargetAlignedWithGripper(YawQ(pi), kMaxInitialYawError, &yaw));
  EXPECT_NEAR(yaw, 0.0, 1e-6);
  EXPECT_TRUE(CableTargetAlignedWithGripper(YawQ(0.3), kMaxInitialYawError, &yaw));
  EXPECT_NEAR(yaw, 0.3, 1e-6);
  EXPECT_TRUE(CableTargetAlignedWithGripper(YawQ(pi - 0.3), kMaxInitialYawError, &yaw));
  EXPECT_NEAR(yaw, -0.3, 1e-6);
  // A pure tilt of the target about the gripper's axes is not a yaw error.
  EXPECT_TRUE(CableTargetAlignedWithGripper(Q(std::cos(0.2), std::sin(0.2), 0, 0), kMaxInitialYawError, &yaw));
  EXPECT_NEAR(yaw, 0.0, 1e-6);
  EXPECT_TRUE(CableTargetAlignedWithGripper(Q(std::cos(0.2), 0, std::sin(0.2), 0), kMaxInitialYawError, &yaw));
  EXPECT_NEAR(yaw, 0.0, 1e-6);
}

TEST(CableTargetAlignedWithGripperTest, RejectsCrossedOrInvalidTargets)
{
  using iii_drone::control::maneuver::detail::CableTargetAlignedWithGripper;
  constexpr double pi = 3.14159265358979323846;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  double yaw = 0.0;

  EXPECT_FALSE(CableTargetAlignedWithGripper(YawQ(pi / 2.0), kMaxInitialYawError, &yaw));
  EXPECT_NEAR(std::abs(yaw), pi / 2.0, 1e-6);
  EXPECT_FALSE(CableTargetAlignedWithGripper(YawQ(-pi / 2.0), kMaxInitialYawError));
  EXPECT_FALSE(CableTargetAlignedWithGripper(YawQ(0.4), kMaxInitialYawError));
  EXPECT_FALSE(CableTargetAlignedWithGripper(YawQ(0.3), 0.1));
  EXPECT_FALSE(CableTargetAlignedWithGripper(Q(0, 0, 0, 0), kMaxInitialYawError, &yaw));
  EXPECT_TRUE(std::isnan(yaw));
  EXPECT_FALSE(CableTargetAlignedWithGripper(Q(nan, 0, 0, 0), kMaxInitialYawError));
  // Target axis vertical: no axis to compare.
  EXPECT_FALSE(CableTargetAlignedWithGripper(Q(std::cos(pi / 4.0), 0, std::sin(pi / 4.0), 0), kMaxInitialYawError));
  EXPECT_FALSE(CableTargetAlignedWithGripper(Q(1, 0, 0, 0), nan));
}

TEST(CableTargetAlignedWithGripperTest, AcceptsTheMissionTargetForTheConfiguredAndTiltedGripperMounts)
{
  using iii_drone::control::maneuver::detail::CableTargetAlignedWithGripper;
  constexpr double pi = 3.14159265358979323846;
  double yaw = std::numeric_limits<double>::quiet_NaN();

  // /tf/drone_to_cable_gripper (real) and /tf/sim/drone_to_cable_gripper
  // (SIM, HIL): yaw 1.57079632679, pitch 0, roll 0.
  ASSERT_TRUE(CableTargetAlignedWithGripper(
    MissionTargetInGripperFrame(DroneToGripper(1.57079632679, 0.0, 0.0)), kMaxInitialYawError, &yaw));
  EXPECT_NEAR(yaw, 0.0, 1e-5);

  // A measured mount tilt (gate L2) or a flipped mount must not reject it.
  for (const auto & [mount_yaw, pitch, roll] : std::vector<std::tuple<double, double, double>>{
         {1.57079632679, 0.05, -0.08}, {1.57079632679, -0.15, 0.15}, {1.57079632679, 0.0, pi},
         {-1.57079632679, 0.1, 0.0}, {0.0, 0.0, 0.0}, {0.3, 0.02, 0.02}}) {
    SCOPED_TRACE(::testing::Message() << "yaw=" << mount_yaw << " pitch=" << pitch << " roll=" << roll);
    EXPECT_TRUE(CableTargetAlignedWithGripper(
      MissionTargetInGripperFrame(DroneToGripper(mount_yaw, pitch, roll)), kMaxInitialYawError, &yaw));
    EXPECT_LT(std::abs(yaw), 0.05);
  }
}

TEST(CableTargetAlignedWithGripperTest, RejectsATargetThatIgnoresTheGripperYaw)
{
  using namespace iii_drone::math;
  using iii_drone::control::maneuver::detail::CableTargetAlignedWithGripper;

  // A drone-frame identity target (e.g. a custom-operation default) aligns
  // the airframe, not the gripper, with the conductor.
  tf2::Transform forward;
  tf2::fromMsg(DroneToGripper(1.57079632679, 0.0, 0.0).transform, forward);
  geometry_msgs::msg::TransformStamped gripper_T_drone;
  gripper_T_drone.transform = tf2::toMsg(forward.inverse());
  geometry_msgs::msg::QuaternionStamped target_in_drone;
  target_in_drone.quaternion = iii_drone::types::quaternionMsgFromQuaternion(Q(1, 0, 0, 0));
  geometry_msgs::msg::QuaternionStamped target_in_gripper;
  tf2::doTransform(target_in_drone, target_in_gripper, gripper_T_drone);

  EXPECT_FALSE(CableTargetAlignedWithGripper(
    iii_drone::types::quaternionFromQuaternionMsg(target_in_gripper.quaternion), kMaxInitialYawError));
}
