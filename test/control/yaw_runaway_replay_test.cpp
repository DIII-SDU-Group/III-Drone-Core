// Replay of the 2026-12-08 15-30-16Z yaw runaway from the recorded perception
// inputs (test/data/yaw_runaway_2026-12-08_15-30-16Z.csv, from the flight's
// bag): the camera line angles, the drone heading and the fused drone-frame
// direction pl_dir_computer published.
//
// In flight the aircraft was told to turn 83 deg and then kept re-aligning
// with a direction that turned with it: about 270 deg in 23 s under the
// conductor. Here:
//  - the perception replay checks that the corridor-axis validation keeps
//    the fused direction on the corridor and declares the camera direction
//    unavailable;
//  - the control replay closes the loop with a simulated heading and checks
//    that the commanded yaw stays bounded, where the former re-alignment runs
//    away on the same input.

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "iii_drone_core/control/maneuver/object_yaw_guard.hpp"
#include "iii_drone_core/perception/camera_direction_evidence.hpp"
#include "iii_drone_core/perception/powerline_direction.hpp"
#include "iii_drone_core/utils/math.hpp"

using iii_drone::control::maneuver::ObjectYawGuard;
using iii_drone::perception::CameraDirectionEvidence;
using iii_drone::perception::PowerlineDirection;

namespace {

constexpr double kDeg = M_PI / 180.0;

// GetGripperAlignmentYaw's turn and the fly-to-object phase, in replay time.
constexpr double kAlignmentTurnS = 21.06;
constexpr double kFlyToObjectStartS = 23.0;
constexpr double kTakeoverS = 46.0;

struct Sample {
  double t_s;
  char kind;
  double value;
};

struct Replay {
  std::vector<Sample> samples;
  double corridor_axis_world_yaw = std::nan("");
};

Replay LoadReplay()
{
  Replay replay;
  std::ifstream input(std::string(III_DRONE_CORE_TEST_DATA_DIR) + "/yaw_runaway_2026-12-08_15-30-16Z.csv");
  EXPECT_TRUE(input.good());
  std::string line;
  while (std::getline(input, line)) {
    if (line.empty()) {
      continue;
    }
    if (line[0] == '#') {
      const std::string key = "corridor_axis_world_yaw_rad ";
      const auto at = line.find(key);
      if (at != std::string::npos) {
        replay.corridor_axis_world_yaw = std::stod(line.substr(at + key.size()));
      }
      continue;
    }
    if (line.rfind("t_s", 0) == 0) {
      continue;
    }
    std::stringstream stream(line);
    std::string t, kind, value;
    std::getline(stream, t, ',');
    std::getline(stream, kind, ',');
    std::getline(stream, value, ',');
    replay.samples.push_back({std::stod(t), kind.at(0), std::stod(value)});
  }
  return replay;
}

iii_drone::configuration::Configuration::SharedPtr DirectionConfiguration()
{
  auto parameters = std::make_shared<std::map<std::string, rclcpp::Parameter>>();
  auto set = [&](const std::string & name, double value) {
    (*parameters)[name] = rclcpp::Parameter(name, value);
  };
  set("/perception/pl_dir_computer/kf_r", 0.999);
  set("/perception/pl_dir_computer/kf_q", 0.001);
  set("/perception/pl_dir_computer/corridor_axis_tolerance_rad", 0.35);
  return std::make_shared<iii_drone::configuration::Configuration>(
    "powerline_direction",
    std::vector<iii_drone::configuration::configuration_entry_t>{
      {"/perception/pl_dir_computer/kf_r", rclcpp::ParameterType::PARAMETER_DOUBLE},
      {"/perception/pl_dir_computer/kf_q", rclcpp::ParameterType::PARAMETER_DOUBLE},
      {"/perception/pl_dir_computer/corridor_axis_tolerance_rad", rclcpp::ParameterType::PARAMETER_DOUBLE},
    },
    [parameters](const std::string & name) { return parameters->at(name); });
}

iii_drone::types::quaternion_t DroneQuat(double world_yaw)
{
  return iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0, 0, -world_yaw));
}

double WrapPi(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double FoldCableAxis(double angle)
{
  return ObjectYawGuard::FoldCableAxis(angle);
}

// The recorded fused drone-frame direction at time t (last value at or
// before t), as fly-to-object saw it through the mapper's lines.
class RecordedDroneFrameDirection {
public:
  explicit RecordedDroneFrameDirection(const Replay & replay) {
    for (const auto & sample : replay.samples) {
      if (sample.kind == 'p') {
        samples_.push_back(sample);
      }
    }
  }
  double At(double t_s) const {
    double value = samples_.front().value;
    for (const auto & sample : samples_) {
      if (sample.t_s > t_s) {
        break;
      }
      value = sample.value;
    }
    return value;
  }
  bool empty() const { return samples_.empty(); }

private:
  std::vector<Sample> samples_;
};

}  // namespace

TEST(YawRunawayReplayTest, FixtureHoldsTheRecordedRunaway)
{
  const Replay replay = LoadReplay();
  ASSERT_GT(replay.samples.size(), 1000U);
  ASSERT_TRUE(std::isfinite(replay.corridor_axis_world_yaw));

  std::size_t hough = 0;
  std::size_t zero = 0;
  double heading_travel = 0.0;
  double last_heading = std::nan("");
  for (const auto & sample : replay.samples) {
    if (sample.kind == 'h') {
      hough++;
      zero += sample.value == 0.0 ? 1 : 0;
    } else if (sample.kind == 'a' && sample.t_s >= kFlyToObjectStartS) {
      if (std::isfinite(last_heading)) {
        heading_travel += std::abs(WrapPi(sample.value - last_heading));
      }
      last_heading = sample.value;
    }
  }
  EXPECT_EQ(hough, 221U);
  EXPECT_EQ(zero, 169U);
  // In flight the aircraft turned well over 180 deg after the alignment.
  EXPECT_GT(heading_travel, 180.0 * kDeg);
}

TEST(YawRunawayReplayTest, CorridorValidationKeepsTheFusedDirectionOnTheCorridor)
{
  const Replay replay = LoadReplay();
  const double corridor = replay.corridor_axis_world_yaw;

  PowerlineDirection guarded(DirectionConfiguration());
  guarded.SetCorridorAxis(corridor);
  PowerlineDirection unguarded(DirectionConfiguration());

  CameraDirectionEvidence evidence;
  const auto t0 = CameraDirectionEvidence::Clock::now();
  auto at = [&](double t_s) {
    return t0 + std::chrono::duration_cast<CameraDirectionEvidence::Clock::duration>(
      std::chrono::duration<double>(t_s));
  };

  std::size_t rejected = 0;
  std::size_t accepted = 0;
  std::size_t rejected_before_turn = 0;
  std::size_t zero_before_turn = 0;
  double max_guarded_deviation = 0.0;
  double max_unguarded_deviation = 0.0;
  bool unavailable_before_turn = false;

  for (const auto & sample : replay.samples) {
    if (sample.t_s > kTakeoverS) {
      break;
    }
    if (sample.kind == 'a') {
      guarded.Predict(DroneQuat(sample.value));
      unguarded.Predict(DroneQuat(sample.value));
    } else if (sample.kind == 'h') {
      const auto result = guarded.Update(static_cast<float>(sample.value));
      unguarded.Update(static_cast<float>(sample.value));
      const bool ok = result == PowerlineDirection::UpdateResult::accepted ||
        result == PowerlineDirection::UpdateResult::initialized;
      if (result == PowerlineDirection::UpdateResult::rejected_outside_corridor) {
        rejected++;
        rejected_before_turn += sample.t_s < kAlignmentTurnS ? 1 : 0;
      }
      zero_before_turn += (sample.t_s < kAlignmentTurnS && sample.value == 0.0 &&
        result != PowerlineDirection::UpdateResult::skipped) ? 1 : 0;
      if (ok) {
        accepted++;
      }
      if (result != PowerlineDirection::UpdateResult::skipped) {
        evidence.Add(ok, at(sample.t_s));
      }
      if (sample.t_s < kAlignmentTurnS && sample.t_s > 3.0 &&
        !evidence.Assess(at(sample.t_s)).available)
      {
        unavailable_before_turn = true;
      }
    } else {
      continue;
    }

    // What the node publishes: only a consistent fused direction.
    double deviation = 0.0;
    if (guarded.HasEstimate()) {
      if (guarded.FusedDirectionConsistent(&deviation)) {
        max_guarded_deviation = std::max(max_guarded_deviation, deviation);
      } else {
        guarded.Reset();
      }
    }
    if (const auto fused = unguarded.FusedWorldYaw()) {
      max_unguarded_deviation = std::max(
        max_unguarded_deviation, PowerlineDirection::AxisDeviationRad(*fused, corridor));
    }
  }

  // Before the turn every image-vertical 0.0 output is 90 deg off the
  // corridor and rejected; during the runaway the turning aircraft brought
  // some of them onto the corridor axis. 137 of 219 are rejected.
  EXPECT_GE(rejected, 130U);
  EXPECT_EQ(rejected_before_turn, zero_before_turn);
  EXPECT_GT(accepted, 20U);
  EXPECT_LE(max_guarded_deviation, 0.35 + 1e-6);
  // Without the validation the fused direction wandered far off the axis.
  EXPECT_GT(max_unguarded_deviation, 45.0 * kDeg);
  // Before the turn, the camera direction is already declared unavailable.
  EXPECT_TRUE(unavailable_before_turn);
}

TEST(YawRunawayReplayTest, CommandedYawStaysBoundedUnderTheRecordedPerception)
{
  const Replay replay = LoadReplay();
  const RecordedDroneFrameDirection recorded(replay);
  ASSERT_FALSE(recorded.empty());

  double initial_heading = std::nan("");
  for (const auto & sample : replay.samples) {
    if (sample.kind == 'a' && sample.t_s >= kFlyToObjectStartS) {
      initial_heading = sample.value;
      break;
    }
  }
  ASSERT_TRUE(std::isfinite(initial_heading));

  // The perceived cable axis in the world is the simulated heading plus the
  // recorded drone-frame direction: the direction turns with the aircraft,
  // as the camera does. The heading follows the command with a 0.4 s lag.
  constexpr double dt = 0.04;
  constexpr double lag_s = 0.4;

  double max_heading_offset = 0.0;
  auto run = [&](bool guarded_run, bool camera_unavailable, double & max_command_offset,
    double & heading_travel)
  {
    max_heading_offset = 0.0;
    ObjectYawGuard guard;
    ObjectYawGuard::Limits limits;  // the conservative defaults
    guard.Engage(initial_heading, limits);
    double heading = initial_heading;
    max_command_offset = 0.0;
    heading_travel = 0.0;
    for (double t = kFlyToObjectStartS; t <= kTakeoverS; t += dt) {
      const double perceived_axis = heading + recorded.At(t);
      double command;
      if (guarded_run) {
        command = guard.Update(perceived_axis, t, camera_unavailable).yaw;
      } else {
        // The former fly-to-object: the perceived axis nearest the heading,
        // every cycle.
        command = heading + FoldCableAxis(perceived_axis - heading);
      }
      max_command_offset = std::max(
        max_command_offset, std::abs(WrapPi(command - initial_heading)));
      const double step = WrapPi(command - heading) * std::min(1.0, dt / lag_s);
      heading += step;
      heading_travel += std::abs(step);
      max_heading_offset = std::max(max_heading_offset, std::abs(WrapPi(heading - initial_heading)));
    }
  };

  double legacy_offset = 0.0, legacy_travel = 0.0;
  run(false, false, legacy_offset, legacy_travel);
  // The former re-alignment reproduces the runaway on the recorded input.
  EXPECT_GT(legacy_travel, 180.0 * kDeg);

  double offset = 0.0, travel = 0.0;
  run(true, false, offset, travel);
  const ObjectYawGuard::Limits defaults;
  EXPECT_LE(offset, defaults.max_correction_rad + 1e-9);
  EXPECT_LE(max_heading_offset, defaults.max_correction_rad + 1e-9);
  // It never chases: at most a few small corrections, far from the runaway.
  EXPECT_LT(travel, 3.0 * defaults.max_correction_rad);

  // With the camera direction declared unavailable the heading does not move.
  run(true, true, offset, travel);
  EXPECT_LE(offset, 1e-12);
  EXPECT_LE(travel, 1e-12);
  EXPECT_LE(max_heading_offset, 1e-12);
}
