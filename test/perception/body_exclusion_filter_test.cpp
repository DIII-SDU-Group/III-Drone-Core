#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include <iii_drone_core/perception/body_exclusion_filter.hpp>
#include <iii_drone_core/perception/powerline_estimate.hpp>

using iii_drone::perception::BodyExclusionFilter;
using iii_drone::perception::FilterRadarScan;
using iii_drone::perception::MapperState;
using iii_drone::perception::PowerlineEstimate;
using iii_drone::perception::ResetOnCommand;
using iii_drone::perception::RadarScanFilterParameters;
using iii_drone::types::point_t;
using Msg = iii_drone_interfaces::msg::Powerline;

namespace {

// SingleLine::IsInFOV reads SIMULATION once: the real radar's cone (y is the
// boresight of the IWR6843).
const bool kRealRadar = (setenv("SIMULATION", "false", 1), true);

// The `real` body exclusion boxes (drone frame), from the gripper and GNSS
// antenna returns of the 2026-12-08 flights.
const std::vector<double> kRealBoxes = {
    -0.12, -0.07, 0.03,  0.12, 0.10, 0.25,   // gripper
     0.04, -0.12, 0.13,  0.36, 0.08, 0.40,   // front GNSS antenna and mast
    -0.38, -0.07, 0.03, -0.16, 0.12, 0.40,   // rear GNSS antenna
};

// drone -> mmwave as /tf_static recorded it on 2026-12-08 from 13:52 on
// (radar 0.24 m right of the centre, looking up, 3 degrees tilt), and as
// configured from 2026-12-09 (no tilt: the digital-twin mount fit).
tf2::Transform RealMount(bool tilted) {
    tf2::Quaternion rotation = tilted
        ? tf2::Quaternion(0.5129, -0.4867, -0.5129, 0.4867)
        : tf2::Quaternion(0.5, -0.5, -0.5, 0.5);
    rotation.normalize();
    return tf2::Transform(rotation, tf2::Vector3(-0.008, -0.24, 0.037));
}

point_t ToRadar(const tf2::Transform & drone_from_mmwave, const point_t & drone_point) {
    const tf2::Vector3 radar = drone_from_mmwave.inverse() * tf2::Vector3(drone_point.x(), drone_point.y(), drone_point.z());
    return point_t(radar.x(), radar.y(), radar.z());
}

BodyExclusionFilter RealFilter() {
    std::string error;
    const auto filter = BodyExclusionFilter::FromFlat(kRealBoxes, error);
    EXPECT_TRUE(filter.has_value()) << error;
    return filter.value_or(BodyExclusionFilter());
}

}  // namespace

TEST(BodyExclusionFilter, ParsesBoxesAndRefusesMalformedLists) {
    std::string error;

    const auto none = BodyExclusionFilter::FromFlat({}, error);
    ASSERT_TRUE(none.has_value());
    EXPECT_TRUE(none->boxes().empty());
    EXPECT_FALSE(none->Excludes(point_t(0.0, 0.0, 0.0)));

    const auto three = BodyExclusionFilter::FromFlat(kRealBoxes, error);
    ASSERT_TRUE(three.has_value()) << error;
    EXPECT_EQ(three->boxes().size(), 3u);

    EXPECT_FALSE(BodyExclusionFilter::FromFlat({0.0, 0.0, 0.0, 1.0, 1.0}, error).has_value());
    EXPECT_NE(error.find("6 values per box"), std::string::npos) << error;

    EXPECT_FALSE(BodyExclusionFilter::FromFlat({0.0, 0.2, 0.0, 1.0, 0.1, 1.0}, error).has_value());
    EXPECT_NE(error.find("minimum above its maximum"), std::string::npos) << error;

    EXPECT_FALSE(BodyExclusionFilter::FromFlat(
        {0.0, 0.0, std::numeric_limits<double>::quiet_NaN(), 1.0, 1.0, 1.0}, error).has_value());
    EXPECT_NE(error.find("non-finite"), std::string::npos) << error;
}

TEST(BodyExclusionFilter, PointsInsideAnyBoxAreExcludedBoundsInclusive) {
    std::string error;
    const auto filter = BodyExclusionFilter::FromFlat({0.0, 0.0, 0.0, 1.0, 1.0, 1.0,
                                                       2.0, 2.0, 2.0, 3.0, 3.0, 3.0}, error);
    ASSERT_TRUE(filter.has_value()) << error;

    EXPECT_TRUE(filter->Excludes(point_t(0.5, 0.5, 0.5)));
    EXPECT_TRUE(filter->Excludes(point_t(0.0, 1.0, 0.0)));    // on the faces
    EXPECT_TRUE(filter->Excludes(point_t(2.5, 2.0, 3.0)));    // second box
    EXPECT_FALSE(filter->Excludes(point_t(1.5, 1.5, 1.5)));   // between them
    EXPECT_FALSE(filter->Excludes(point_t(0.5, 0.5, 1.01)));  // just above
    EXPECT_FALSE(filter->Excludes(point_t(-0.01, 0.5, 0.5)));
}

// The returns the radar saw in every scan on 2026-12-08 (drone frame, the
// densest 2.5 cm cells of each cluster), carried into the radar frame
// through the recorded mount: all of them leave the scan.
TEST(BodyExclusionFilter, RealAirframeReturnsAreDroppedThroughTheMount) {
  for (bool tilted : {true, false}) {
    SCOPED_TRACE(tilted ? "recorded 3 degree mount" : "level mount");
    const tf2::Transform mount = RealMount(tilted);
    const BodyExclusionFilter filter = RealFilter();
    const std::vector<point_t> airframe_drone = {
        point_t(-0.025, 0.0, 0.125), point_t(-0.025, 0.0, 0.10), point_t(0.0, -0.025, 0.15),
        point_t(0.025, 0.0, 0.20),                                   // gripper
        point_t(0.25, -0.05, 0.325), point_t(0.25, -0.05, 0.30), point_t(0.30, -0.025, 0.35),
        point_t(0.15, 0.025, 0.20), point_t(0.075, 0.025, 0.25),     // front antenna and mast
        point_t(-0.30, 0.025, 0.20), point_t(-0.275, 0.0, 0.25), point_t(-0.325, 0.05, 0.225),
        point_t(-0.325, 0.025, 0.075),                               // rear antenna
    };
    std::vector<point_t> scan;
    for (const point_t & p : airframe_drone) scan.push_back(ToRadar(mount, p));
    // The review's three most frequent radar-frame returns.
    scan.push_back(point_t(-0.25, 0.06, 0.02));
    scan.push_back(point_t(-0.29, 0.20, 0.30));
    scan.push_back(point_t(-0.21, 0.27, -0.25));

    // A cone of 0 lets everything ahead of the radar through: only the boxes act.
    const auto result = FilterRadarScan(scan, mount, RadarScanFilterParameters{0.1f, 20.0f, 0.0f}, filter);
    EXPECT_TRUE(result.kept.empty());
    EXPECT_EQ(result.body, static_cast<int>(scan.size()));

    // With the `real` cone (0.7) the front antenna passes the cone (it is
    // 0.42 m away, inside the old 0.5 m minimum only): the boxes drop it.
    const auto cone = FilterRadarScan(scan, mount, RadarScanFilterParameters{0.1f, 20.0f, 0.7f}, filter);
    EXPECT_TRUE(cone.kept.empty());
    EXPECT_GT(cone.body, 0);

    // Without boxes the antenna would reach the mapper as a line next to the drone.
    const auto unfiltered = FilterRadarScan(scan, mount, RadarScanFilterParameters{0.1f, 20.0f, 0.7f},
                                            BodyExclusionFilter());
    EXPECT_FALSE(unfiltered.kept.empty());
  }
}

// The conductor during the last second before the latch on 2026-12-08: the
// cable lies across the drone (along y) above the gripper, so its nearest
// returns are straight above the radar (y = -0.24 m). They must survive down
// to the gripper, and keep their drone-frame position through the mount.
TEST(BodyExclusionFilter, CableAtLandingDistanceStaysVisibleToTheLatch) {
  for (bool tilted : {true, false}) {
    SCOPED_TRACE(tilted ? "recorded 3 degree mount" : "level mount");
    const tf2::Transform mount = RealMount(tilted);
    const BodyExclusionFilter filter = RealFilter();
    std::vector<point_t> cable_drone;
    for (double z = 0.15; z <= 1.2; z += 0.05) {
        for (double x : {-0.10, 0.0, 0.10}) {
            for (double y : {-0.36, -0.30, -0.24, -0.18, -0.13}) {
                cable_drone.push_back(point_t(x, y, z));
            }
        }
    }
    // Recorded returns (15-27-18Z, 15-23-38Z) just before the latch.
    cable_drone.push_back(point_t(-0.003, -0.25, 0.15));
    cable_drone.push_back(point_t(0.01, -0.27, 0.16));
    cable_drone.push_back(point_t(0.01, -0.25, 0.20));

    std::vector<point_t> scan;
    for (const point_t & p : cable_drone) scan.push_back(ToRadar(mount, p));

    // The boxes alone (cone 0): nothing of the cable is dropped.
    const auto result = FilterRadarScan(scan, mount, RadarScanFilterParameters{0.1f, 20.0f, 0.0f}, filter);
    EXPECT_EQ(result.body, 0);
    EXPECT_EQ(result.out_of_fov, 0);
    ASSERT_EQ(result.kept.size(), cable_drone.size());
    for (std::size_t i = 0; i < cable_drone.size(); ++i) {
        EXPECT_NEAR((result.kept[i] - cable_drone[i]).norm(), 0.0f, 1e-4f) << cable_drone[i].transpose();
    }

    // The recorded returns pass the `real` cone and the boxes at 0.13-0.17 m.
    const std::vector<point_t> recorded(scan.end() - 3, scan.end());
    const auto real = FilterRadarScan(recorded, mount, RadarScanFilterParameters{0.1f, 20.0f, 0.7f}, filter);
    EXPECT_EQ(real.kept.size(), recorded.size());

    // The old field minimum of 0.5 m hid the last half metre of the ascent.
    const auto old_minimum = FilterRadarScan(scan, mount, RadarScanFilterParameters{0.5f, 20.0f, 0.7f},
                                             BodyExclusionFilter());
    EXPECT_LT(old_minimum.kept.size(), cable_drone.size());
  }
}

TEST(PowerlineEstimate, OnlyRunningWithAFreshScanIsMeasured) {
    using std::chrono::seconds;
    const int64_t now = 100'000'000'000;
    const int64_t fresh = now - 200'000'000;
    const int64_t old = now - 3'000'000'000;
    const auto window = std::chrono::nanoseconds(seconds(1));

    EXPECT_EQ(PowerlineEstimate(MapperState::running, fresh, now, window), Msg::ESTIMATE_MEASURED);
    // No scan fused since the reset: no lines yet, nothing held.
    EXPECT_EQ(PowerlineEstimate(MapperState::running, 0, now, window), Msg::ESTIMATE_MEASURED);
    // Running but the radar stopped: the lines are only predicted.
    EXPECT_EQ(PowerlineEstimate(MapperState::running, old, now, window), Msg::ESTIMATE_PREDICTED);

    for (int64_t last : {int64_t{0}, fresh, old}) {
        EXPECT_EQ(PowerlineEstimate(MapperState::paused, last, now, window), Msg::ESTIMATE_PREDICTED);
        EXPECT_EQ(PowerlineEstimate(MapperState::frozen, last, now, window), Msg::ESTIMATE_FROZEN);
        EXPECT_EQ(PowerlineEstimate(MapperState::idle, last, now, window), Msg::ESTIMATE_NONE);
    }
    EXPECT_EQ(Msg().estimate, Msg::ESTIMATE_UNSPECIFIED);
}

TEST(PowerlineEstimate, AStartFromFrozenDropsTheHeldLines) {
    using S = MapperState;
    EXPECT_TRUE(ResetOnCommand(false, S::frozen, S::running));
    EXPECT_TRUE(ResetOnCommand(false, S::idle, S::running));
    EXPECT_TRUE(ResetOnCommand(true, S::paused, S::paused));
    // Leaving the cable: frozen -> paused keeps the line for the take-off.
    EXPECT_FALSE(ResetOnCommand(false, S::frozen, S::paused));
    EXPECT_FALSE(ResetOnCommand(false, S::paused, S::running));
    EXPECT_FALSE(ResetOnCommand(false, S::running, S::running));
    EXPECT_FALSE(ResetOnCommand(false, S::running, S::frozen));
}

// A frozen line is held relative to the drone: it is next to the gripper
// wherever the drone goes, so alone it is no perch (N65, 2026-12-11).
TEST(PowerlineEstimateTest, FrozenLinesCountForOnCableOnlyWithAConfirmedLatch)
{
    using iii_drone::perception::LineDistanceCountsForOnCable;
    using Msg = iii_drone_interfaces::msg::Powerline;
    EXPECT_FALSE(LineDistanceCountsForOnCable(Msg::ESTIMATE_FROZEN, false));
    EXPECT_TRUE(LineDistanceCountsForOnCable(Msg::ESTIMATE_FROZEN, true));
    for (const uint8_t estimate : {Msg::ESTIMATE_MEASURED, Msg::ESTIMATE_PREDICTED, Msg::ESTIMATE_UNSPECIFIED}) {
        EXPECT_TRUE(LineDistanceCountsForOnCable(estimate, false)) << static_cast<int>(estimate);
    }
    EXPECT_FALSE(LineDistanceCountsForOnCable(Msg::ESTIMATE_NONE, true));
}
