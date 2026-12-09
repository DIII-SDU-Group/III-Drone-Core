// ObjectYawGuard: the frozen, bounded yaw of fly-to-object and hover-by-object.

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "iii_drone_core/control/maneuver/object_yaw_guard.hpp"

using iii_drone::control::maneuver::CameraDirectionAvailability;
using iii_drone::control::maneuver::ObjectYawGuard;

namespace {

constexpr double kDeg = M_PI / 180.0;

ObjectYawGuard::Limits TestLimits()
{
  ObjectYawGuard::Limits limits;
  limits.max_correction_rad = 10.0 * kDeg;
  limits.max_correction_rate_rad_s = 2.0 * kDeg;
  limits.consistency_tolerance_rad = 20.0 * kDeg;
  limits.persistent_inconsistency_s = 1.0;
  return limits;
}

double WrapPi(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace

TEST(ObjectYawGuardTest, FreezesTheHeadingAndCorrectsSlowlyWithinTheLimit)
{
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(1.0, TestLimits()));

  // The perceived axis sits 15 deg off: within the tolerance, so it is
  // followed, but only up to 10 deg and at 2 deg/s.
  double now = 0.0;
  auto result = guard.Update(1.0 + 15.0 * kDeg, now);
  EXPECT_TRUE(result.consistent);
  EXPECT_NEAR(result.yaw, 1.0, 1e-12);

  now = 0.5;
  result = guard.Update(1.0 + 15.0 * kDeg, now);
  now = 1.0;
  result = guard.Update(1.0 + 15.0 * kDeg, now);
  EXPECT_NEAR(result.yaw, 1.0 + 2.0 * kDeg, 1e-9);

  for (int i = 0; i < 100; ++i) {
    now += 0.1;
    result = guard.Update(1.0 + 15.0 * kDeg, now);
    EXPECT_LE(std::abs(result.yaw - 1.0), 10.0 * kDeg + 1e-12);
  }
  EXPECT_NEAR(result.yaw, 1.0 + 10.0 * kDeg, 1e-9);
}

TEST(ObjectYawGuardTest, RepeatedCallsAtOneTimeDoNotMoveTheCommandTwice)
{
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(0.0, TestLimits()));
  guard.Update(5.0 * kDeg, 0.0);
  const double first = guard.Update(5.0 * kDeg, 0.5).yaw;
  const double second = guard.Update(5.0 * kDeg, 0.5).yaw;
  EXPECT_DOUBLE_EQ(first, second);
  EXPECT_NEAR(first, 1.0 * kDeg, 1e-9);
}

TEST(ObjectYawGuardTest, NeverChasesAnAxisBeyondTheTolerance)
{
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(0.3, TestLimits()));

  // 83 deg off, as at 15:33:09 on 2026-12-08: never followed.
  ObjectYawGuard::Result result;
  for (int i = 0; i <= 30; ++i) {
    result = guard.Update(0.3 + 83.0 * kDeg, 0.1 * i);
    EXPECT_FALSE(result.consistent);
    EXPECT_DOUBLE_EQ(result.yaw, 0.3);
  }
  EXPECT_TRUE(result.persistent_inconsistency);
  EXPECT_NEAR(result.inconsistent_for_s, 3.0, 1e-9);
  EXPECT_NEAR(result.deviation_rad, 83.0 * kDeg, 1e-9);

  // Back within the tolerance: the inconsistency clears.
  result = guard.Update(0.3 + 1.0 * kDeg, 3.1);
  EXPECT_TRUE(result.consistent);
  EXPECT_FALSE(result.persistent_inconsistency);
}

TEST(ObjectYawGuardTest, InconsistencyHoldsTheCorrectionAlreadyMade)
{
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(0.0, TestLimits()));
  double corrected = 0.0;
  for (int i = 0; i <= 4; ++i) {
    corrected = guard.Update(8.0 * kDeg, 0.5 * i).yaw;
  }
  EXPECT_NEAR(corrected, 4.0 * kDeg, 1e-9);

  for (int i = 1; i <= 20; ++i) {
    EXPECT_DOUBLE_EQ(guard.Update(-70.0 * kDeg, 2.0 + 0.1 * i).yaw, corrected);
  }
}

TEST(ObjectYawGuardTest, CableAxisIsFoldedAcrossPi)
{
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(3.1, TestLimits()));

  // The same axis seen as -pi + 3.1 + 2 deg (the other direction) is
  // consistent and only 2 deg away.
  guard.Update(WrapPi(3.1 + M_PI + 2.0 * kDeg), 0.0);
  const auto result = guard.Update(WrapPi(3.1 + M_PI + 2.0 * kDeg), 0.5);
  EXPECT_TRUE(result.consistent);
  EXPECT_NEAR(result.deviation_rad, 2.0 * kDeg, 1e-9);
  EXPECT_NEAR(result.yaw, 3.1 + 1.0 * kDeg, 1e-9);
}

TEST(ObjectYawGuardTest, NonFinitePerceptionHolds)
{
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(-2.0, TestLimits()));
  const auto result = guard.Update(std::numeric_limits<double>::quiet_NaN(), 0.0);
  EXPECT_FALSE(result.consistent);
  EXPECT_DOUBLE_EQ(result.yaw, -2.0);

  EXPECT_FALSE(guard.Engage(std::numeric_limits<double>::infinity(), TestLimits()));
  EXPECT_FALSE(guard.engaged());
}

TEST(ObjectYawGuardTest, CameraUnavailableHoldsEvenAConsistentAxis)
{
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(0.5, TestLimits()));
  ObjectYawGuard::Result result;
  for (int i = 0; i <= 20; ++i) {
    result = guard.Update(0.5 + 5.0 * kDeg, 0.1 * i, true);
    EXPECT_DOUBLE_EQ(result.yaw, 0.5);
    EXPECT_TRUE(result.held_without_camera);
  }
  EXPECT_TRUE(result.persistent_inconsistency);
}

TEST(ObjectYawGuardTest, SeededCorrectionContinuesWithinTheLimit)
{
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(1.0, TestLimits(), 30.0 * kDeg));
  EXPECT_NEAR(guard.correction_rad(), 10.0 * kDeg, 1e-12);
  EXPECT_NEAR(guard.CommandYaw(), 1.0 + 10.0 * kDeg, 1e-12);
}

TEST(ObjectYawGuardTest, AGapNeverTurnsMoreThanHalfASecondOfRate)
{
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(0.0, TestLimits()));
  guard.Update(8.0 * kDeg, 0.0);
  EXPECT_NEAR(guard.Update(8.0 * kDeg, 30.0).yaw, 1.0 * kDeg, 1e-9);
}

TEST(ObjectYawGuardTest, LimitsAreSanitized)
{
  ObjectYawGuard::Limits limits;
  limits.max_correction_rad = 5.0;
  limits.consistency_tolerance_rad = std::numeric_limits<double>::quiet_NaN();
  limits.max_correction_rate_rad_s = -1.0;
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(0.0, limits));
  EXPECT_DOUBLE_EQ(guard.limits().max_correction_rad, M_PI_2);
  EXPECT_DOUBLE_EQ(guard.limits().consistency_tolerance_rad,
    ObjectYawGuard::Limits().consistency_tolerance_rad);
  EXPECT_DOUBLE_EQ(guard.limits().max_correction_rate_rad_s,
    ObjectYawGuard::Limits().max_correction_rate_rad_s);
}

TEST(ObjectYawGuardTest, LimitsChangedDuringTheManeuverApplyAtTheNextUpdate)
{
  // The limits are runtime-editable: the servers pass the values read at
  // each update, and a reduced bound holds at once.
  ObjectYawGuard guard;
  ASSERT_TRUE(guard.Engage(0.0, TestLimits()));
  double now = 0.0;
  guard.Update(15.0 * kDeg, now);
  for (int i = 0; i < 100; ++i) {
    now += 0.1;
    guard.Update(15.0 * kDeg, now);
  }
  ASSERT_NEAR(guard.correction_rad(), 10.0 * kDeg, 1e-9);

  ObjectYawGuard::Limits reduced = TestLimits();
  reduced.max_correction_rad = 4.0 * kDeg;
  guard.SetLimits(reduced);
  EXPECT_NEAR(guard.correction_rad(), 4.0 * kDeg, 1e-12);
  now += 0.1;
  EXPECT_NEAR(guard.Update(15.0 * kDeg, now).yaw, 4.0 * kDeg, 1e-12);

  // A wider tolerance takes an axis the former one rejected.
  ObjectYawGuard::Limits wider = reduced;
  wider.consistency_tolerance_rad = 40.0 * kDeg;
  guard.SetLimits(wider);
  now += 0.1;
  EXPECT_TRUE(guard.Update(30.0 * kDeg, now).consistent);
  EXPECT_LE(std::abs(guard.CommandYaw()), 4.0 * kDeg + 1e-12);
  EXPECT_TRUE(guard.engaged());
  EXPECT_DOUBLE_EQ(guard.frozen_yaw(), 0.0);
}

TEST(CameraDirectionAvailabilityTest, OnlyAFreshUnavailableReportHolds)
{
  CameraDirectionAvailability availability;
  const auto t0 = CameraDirectionAvailability::Clock::now();
  EXPECT_FALSE(availability.Unavailable(t0).has_value());

  availability.Report("unavailable: no camera line detected", t0);
  const auto reason = availability.Unavailable(t0 + std::chrono::seconds(1));
  ASSERT_TRUE(reason.has_value());
  EXPECT_NE(reason->find("no camera line"), std::string::npos);

  // Stale: no longer holds.
  EXPECT_FALSE(availability.Unavailable(t0 + std::chrono::seconds(4)).has_value());

  availability.Report("available", t0 + std::chrono::seconds(2));
  EXPECT_FALSE(availability.Unavailable(t0 + std::chrono::seconds(2)).has_value());
}
