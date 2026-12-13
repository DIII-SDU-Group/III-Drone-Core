#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <string>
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

// Soak-4b cycle 105 (S018, 2026-12-13): the abort line's own numbers. The
// conductor's world yaw -0.2427 (cable_dir_xy [0.9707, -0.2403]) and the
// vehicle's velocity [0.2029, 0.4674, -0.0416] give 0.5025 m/s across the
// conductor and 0.0846 m/s along it.
TEST(ApproachMotionMarginsTest, PerpendicularVelocityIsTheVelocityAcrossTheConductor)
{
  using iii_drone::control::maneuver::detail::PerpendicularVelocity;
  using iii_drone::types::vector_t;
  const double yaw = std::atan2(-0.2403, 0.9707);
  EXPECT_NEAR(PerpendicularVelocity(vector_t(0.2029, 0.4674, -0.0416), yaw), 0.5025, 5e-4);
  // Along the conductor, vertical: none across it; the sign does not matter.
  EXPECT_NEAR(PerpendicularVelocity(vector_t(0.9707, -0.2403, 0.0), yaw), 0.0, 1e-6);
  EXPECT_NEAR(PerpendicularVelocity(vector_t(0.0, 0.0, 0.8), yaw), 0.0, 1e-9);
  EXPECT_NEAR(PerpendicularVelocity(vector_t(-0.2029, -0.4674, 0.0), yaw), 0.5025, 5e-4);
  // A cable axis is the same under a half turn.
  EXPECT_NEAR(PerpendicularVelocity(vector_t(0.2029, 0.4674, 0.0), yaw + M_PI), 0.5025, 5e-4);
}

// S018: the gripper latched 0.25 s after contact (the gripper at capture
// height); the aircraft then swung on the conductor under the push, 0.50 m/s
// across it, and the approach's 0.5 m/s margin failed the landing 0.24 s
// before the board's CLOSED frame arrived. 402 SIM landings: at most
// 0.042 m/s across the conductor before the latch (the approach and contact),
// up to 0.57 m/s between the latch and its first CLOSED frame.
TEST(ApproachMotionMarginsTest, TheMotionMarginsJudgeTheApproachOnly)
{
  using iii_drone::control::maneuver::detail::ApproachMotionLimits;
  using iii_drone::control::maneuver::detail::ApproachMotionMarginViolated;
  using iii_drone::control::maneuver::detail::ApproachMotionViolation;
  const ApproachMotionLimits limits{0.5, 0.314159265, 1.570796327};

  // The S018 sample: a violation in the approach, none from contact on.
  EXPECT_EQ(ApproachMotionMarginViolated(0.5025, 0.01, 0.02, limits, false),
            ApproachMotionViolation::kPerpendicularVelocity);
  EXPECT_EQ(ApproachMotionMarginViolated(0.5025, 0.01, 0.02, limits, true), ApproachMotionViolation::kNone);
  // The largest swing seen before a CLOSED frame (a W7 run, 2026-12-11).
  EXPECT_EQ(ApproachMotionMarginViolated(0.57, 0.0, 0.0, limits, true), ApproachMotionViolation::kNone);

  // The yaw margins: the same rule.
  EXPECT_EQ(ApproachMotionMarginViolated(0.0, -0.40, 0.0, limits, false), ApproachMotionViolation::kYawError);
  EXPECT_EQ(ApproachMotionMarginViolated(0.0, -0.40, 0.0, limits, true), ApproachMotionViolation::kNone);
  EXPECT_EQ(ApproachMotionMarginViolated(0.0, 0.0, -1.6, limits, false), ApproachMotionViolation::kYawRate);
  EXPECT_EQ(ApproachMotionMarginViolated(0.0, 0.0, -1.6, limits, true), ApproachMotionViolation::kNone);

  // At a limit is no violation; the approach's largest SIM sample and the
  // windy 12-08 field approaches (at most 0.18 m/s) are well inside it.
  EXPECT_EQ(ApproachMotionMarginViolated(0.5, 0.314159265, 1.570796327, limits, false),
            ApproachMotionViolation::kNone);
  EXPECT_EQ(ApproachMotionMarginViolated(0.042, 0.0, 0.0, limits, false), ApproachMotionViolation::kNone);
  EXPECT_EQ(ApproachMotionMarginViolated(0.18, 0.0, 0.0, limits, false), ApproachMotionViolation::kNone);
}

TEST(LandingContextTest, ConductorEstimateJumpIsAcrossTheConductor)
{
  using iii_drone::control::maneuver::detail::ConductorEstimateJump;
  using iii_drone::types::vector_t;
  const vector_t axis(1.0, 0.0, 0.0);
  // Along the conductor a line's point is arbitrary: no jump.
  EXPECT_NEAR(ConductorEstimateJump(vector_t(0.30, 0.0, 0.0), axis), 0.0, 1e-9);
  EXPECT_NEAR(ConductorEstimateJump(vector_t(0.30, 0.03, -0.04), axis), 0.05, 1e-6);
  // Unknown direction: the full distance.
  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_NEAR(ConductorEstimateJump(vector_t(0.30, 0.0, 0.40), vector_t(nan, nan, nan)), 0.5, 1e-6);
  EXPECT_NEAR(ConductorEstimateJump(vector_t(0.30, 0.0, 0.40), vector_t(0.0, 0.0, 0.0)), 0.5, 1e-6);
  EXPECT_TRUE(std::isnan(ConductorEstimateJump(vector_t(nan, 0.0, 0.0), axis)));
}

// The margin failure lines state the phase, the conductor estimate and the
// reference, so a record alone tells a contact's motion from an estimate jump
// or a reference kink (S018 needed the board log and the bag to place the
// abort 0.61 s into the push).
TEST(LandingContextTest, DescribesThePhaseTheEstimateAndTheReference)
{
  using iii_drone::control::maneuver::detail::DescribeLandingContext;
  using iii_drone::control::maneuver::detail::LandingContext;
  using iii_drone::types::vector_t;

  LandingContext approach;
  approach.board = "reports OPEN (5 consecutive frame(s)), last frame 0.4 s old";
  approach.estimate_known = true;
  approach.estimate_age_s = 0.05;
  approach.estimate_last_jump_m = 0.012;
  approach.estimate_largest_jump_m = 0.031;
  approach.reference_velocity = vector_t(0.003, -0.010, 0.200);
  const std::string a = DescribeLandingContext(approach);
  EXPECT_NE(a.find("phase approach"), std::string::npos) << a;
  EXPECT_NE(a.find("board reports OPEN"), std::string::npos) << a;
  EXPECT_NE(a.find("conductor estimate live, updated 0.05 s ago, last update moved it 0.012 m"), std::string::npos) << a;
  EXPECT_NE(a.find("largest 0.031 m"), std::string::npos) << a;
  EXPECT_NE(a.find("reference velocity [0.003, -0.010, 0.200] m/s"), std::string::npos) << a;

  LandingContext push = approach;
  push.contact = true;
  push.since_contact_s = 0.61;
  push.contact_cause = "the gripper reached capture height";
  push.estimate_frozen = true;
  push.frozen_for_s = 0.80;
  push.estimate_age_s = 0.85;
  push.reference_acceleration_z = 0.74;
  const std::string p = DescribeLandingContext(push);
  EXPECT_NE(p.find("phase push, 0.61 s after contact (the gripper reached capture height), no latch confirmed yet"),
            std::string::npos) << p;
  EXPECT_NE(p.find("conductor estimate frozen, updated 0.85 s ago"), std::string::npos) << p;
  EXPECT_NE(p.find("frozen 0.80 s ago"), std::string::npos) << p;
  EXPECT_NE(p.find("reference: horizontal velocity 0, vertical acceleration 0.74 m/s^2"), std::string::npos) << p;

  LandingContext none;
  EXPECT_NE(DescribeLandingContext(none).find("conductor estimate none"), std::string::npos);
}

// The pre-failure CLOSED re-check judges the gripper only on a board frame
// received after contact (cable-release-fresh-frame). S018's frame timing,
// replayed on GripperEvidence (receive times, s, relative to the abort at
// 532.667): an OPEN frame at -0.761, contact at -0.605, the physical latch
// at -0.36, the failure at 0, the board's CLOSED frame at +0.239.
TEST(CableLandingRecheck, S018FrameTimingWaitsForTheFrameAfterContactAndReentersTheHoldCheck)
{
  using iii_drone::control::GripperEvidence;
  using iii_drone::control::maneuver::detail::RecheckAwaitsFreshFrame;
  using iii_drone::control::maneuver::detail::RecheckWait;
  using iii_drone::control::maneuver::detail::RecheckWaitDecision;
  constexpr double kRecheckFreshFrameWaitS = 1.5;  // cable_landing_board_fresh_frame_wait_s, the tracked default
  using Clock = GripperEvidence::Clock;
  const Clock::time_point t0{std::chrono::hours(1)};
  const auto at = [&t0](double s) {
    return t0 + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
  };

  GripperEvidence evidence;
  for (double t = -10.761; t < -0.7; t += 1.0) evidence.OnStatus(false, at(t));
  const auto contact = at(-0.605);
  const auto since_contact = [&]() { return *evidence.LastStatusAt() > contact; };

  // At the failure: the last frame (OPEN, 0.76 s old, fresh) predates contact.
  ASSERT_TRUE(evidence.FreshOpen(at(0.0)));
  EXPECT_FALSE(since_contact());
  EXPECT_TRUE(RecheckAwaitsFreshFrame(since_contact(), evidence.ClosedFrameFresh(at(0.0))));
  EXPECT_EQ(RecheckWaitDecision(since_contact(), 0.0, kRecheckFreshFrameWaitS), RecheckWait::kWait);
  EXPECT_EQ(RecheckWaitDecision(since_contact(), 0.2, kRecheckFreshFrameWaitS), RecheckWait::kWait);

  // The CLOSED frame 0.239 s later decides: CLOSED, re-enter the hold check.
  evidence.OnStatus(true, at(0.239));
  EXPECT_TRUE(since_contact());
  EXPECT_EQ(RecheckWaitDecision(since_contact(), 0.239, kRecheckFreshFrameWaitS), RecheckWait::kDecide);
  EXPECT_TRUE(evidence.ClosedFrameFresh(at(0.239)));
}

TEST(CableLandingRecheck, ASilentBoardIsNotKnownClosedAfterTheWait)
{
  using iii_drone::control::maneuver::detail::RecheckAwaitsFreshFrame;
  using iii_drone::control::maneuver::detail::RecheckWait;
  using iii_drone::control::maneuver::detail::RecheckWaitDecision;
  // cable_landing_board_fresh_frame_wait_s: the tracked default 1.5 s, and a runtime edit to 2.5 s.
  EXPECT_EQ(RecheckWaitDecision(false, 1.49, 1.5), RecheckWait::kWait);
  EXPECT_EQ(RecheckWaitDecision(false, 1.5, 1.5), RecheckWait::kBoardSilent);
  EXPECT_EQ(RecheckWaitDecision(false, 2.0, 2.5), RecheckWait::kWait);
  EXPECT_EQ(RecheckWaitDecision(false, 2.5, 2.5), RecheckWait::kBoardSilent);
  // A frame since contact, or a fresh CLOSED frame (the push began on it):
  // no wait, the re-check decides at once.
  EXPECT_FALSE(RecheckAwaitsFreshFrame(true, false));
  EXPECT_FALSE(RecheckAwaitsFreshFrame(false, true));
  EXPECT_TRUE(RecheckAwaitsFreshFrame(false, false));
}

// A V gate failure in the middle of the push (or any failure hasFailed
// finds from contact on) goes through the push's ramp-down and the CLOSED
// re-check, never a direct failure with the push still commanded.
TEST(CableLandingRecheck, AFailureFromContactOnIsRoutedThroughTheLatchPhase)
{
  using iii_drone::control::maneuver::detail::LandingFailureRoute;
  using iii_drone::control::maneuver::detail::RouteLandingFailure;
  // The approach: fails at once.
  EXPECT_EQ(RouteLandingFailure(false, false, 0.0, 1.0), LandingFailureRoute::kFailNow);
  // The V gate mid-push: routed; while the reference loop takes it up, still routed.
  EXPECT_EQ(RouteLandingFailure(true, false, 0.0, 1.0), LandingFailureRoute::kRoute);
  EXPECT_EQ(RouteLandingFailure(true, false, 0.9, 1.0), LandingFailureRoute::kRoute);
  // A re-check (or the failure ramp) is already under way: it decides.
  EXPECT_EQ(RouteLandingFailure(true, true, 0.0, 1.0), LandingFailureRoute::kAlreadyHandled);
  // Nobody took it up within the limit (no reference computed): fail now.
  EXPECT_EQ(RouteLandingFailure(true, false, 1.1, 1.0), LandingFailureRoute::kFailNow);
}
