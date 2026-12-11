// The yaw command of fly-to-object and hover-by-object: the perceived cable
// axis, every update (user decision 2026-12-11). The 2026-12-09 frozen
// heading (ObjectYawGuard: a 10 degree total correction at 2 degrees per
// second, a 20 degree consistency hold and a hold while the camera direction
// is unavailable) is gone: the cable direction changes as the drone gets
// closer to the line, and the maneuvers keep adjusting to it.

#include <algorithm>
#include <cmath>

#include <gtest/gtest.h>

#include "iii_drone_core/control/maneuver/cable_axis_yaw.hpp"

using iii_drone::control::maneuver::CableAxisYawClosestTo;
using iii_drone::control::maneuver::ShortestCableAxisYawError;

namespace {

constexpr double kDeg = M_PI / 180.0;

double WrapPi(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace

TEST(CableAxisYawTest, TakesThePerceivedAxisAtItsDirectionNearestTheHeading)
{
  // The axis itself, however far it is from the heading (no correction bound).
  EXPECT_NEAR(CableAxisYawClosestTo(0.0, 40.0 * kDeg), 40.0 * kDeg, 1e-12);
  EXPECT_NEAR(CableAxisYawClosestTo(0.0, -85.0 * kDeg), -85.0 * kDeg, 1e-12);
  // A cable has no direction: the axis 150 deg away is 30 deg the other way.
  EXPECT_NEAR(CableAxisYawClosestTo(0.0, 150.0 * kDeg), -30.0 * kDeg, 1e-12);
  EXPECT_NEAR(CableAxisYawClosestTo(10.0 * kDeg, 10.0 * kDeg + M_PI), 10.0 * kDeg, 1e-12);
  // Expressed next to the current heading, also across +-pi.
  EXPECT_NEAR(CableAxisYawClosestTo(179.0 * kDeg, -179.0 * kDeg), 181.0 * kDeg, 1e-12);
  // Never more than a quarter turn.
  for (double heading = -M_PI; heading <= M_PI; heading += 7.0 * kDeg) {
    for (double axis = -M_PI; axis <= M_PI; axis += 11.0 * kDeg) {
      EXPECT_LE(std::abs(ShortestCableAxisYawError(heading, axis)), M_PI_2 + 1e-12);
    }
  }
}

// The approach: the perceived axis turns by 35 deg as the drone closes in on
// the line. Every update re-reads it; the heading (a first-order lag behind
// the command) ends on the final axis. The removed guard held it within
// 10 deg of the start heading.
TEST(CableAxisYawTest, TheCommandFollowsAnAxisThatChangesDuringTheApproach)
{
  constexpr double dt = 0.04;
  constexpr double lag_s = 0.4;
  constexpr double duration_s = 12.0;
  const double start_axis = 20.0 * kDeg;
  const double end_axis = 55.0 * kDeg;

  double heading = start_axis;
  double max_command_lag = 0.0;
  for (double t = 0.0; t <= duration_s + 1e-9; t += dt) {
    const double progress = std::min(1.0, t / 8.0);
    const double world_axis = start_axis + progress * (end_axis - start_axis);
    const double command = CableAxisYawClosestTo(heading, world_axis);
    // The command is the perceived axis at every update, never a bounded
    // correction of the start heading.
    EXPECT_NEAR(WrapPi(command - world_axis), 0.0, 1e-9) << "t " << t;
    max_command_lag = std::max(max_command_lag, std::abs(WrapPi(command - heading)));
    heading += WrapPi(command - heading) * std::min(1.0, dt / lag_s);
  }
  EXPECT_NEAR(WrapPi(heading - end_axis), 0.0, 0.5 * kDeg);
  EXPECT_GT(std::abs(WrapPi(heading - start_axis)), 30.0 * kDeg);
  // The heading only ever lags the axis by a few degrees (35 deg over 8 s).
  EXPECT_LT(max_command_lag, 3.0 * kDeg);
}

// Nothing holds the heading: a perceived axis that jumps (a new line in view)
// is taken at the next update, folded to at most a quarter turn.
TEST(CableAxisYawTest, ANewAxisIsTakenAtTheNextUpdate)
{
  const double heading = 100.0 * kDeg;
  EXPECT_NEAR(CableAxisYawClosestTo(heading, 160.0 * kDeg), 160.0 * kDeg, 1e-12);
  EXPECT_NEAR(CableAxisYawClosestTo(heading, 30.0 * kDeg + M_PI), 30.0 * kDeg, 1e-12);
  EXPECT_NEAR(CableAxisYawClosestTo(heading, 20.0 * kDeg), 20.0 * kDeg, 1e-12);
}
