// Association of one radar scan's points to the tracked lines in Powerline:
// points close to each other in one scan are one cable (point_cluster_radius),
// and a measurement next to an existing line never registers a duplicate
// (new_line_exclusion_radius). A radius of 0 is the association before both.

#include <algorithm>
#include <cstdlib>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "iii_drone_core/perception/powerline.hpp"
#include "iii_drone_core/perception/single_line.hpp"

#include "../ros_test_isolation.hpp"

using iii_drone::perception::Powerline;
using iii_drone::perception::SingleLine;
using iii_drone::types::point_t;
using iii_drone::types::pose_t;
using iii_drone::types::quaternion_t;

namespace {

using ParameterMap = std::map<std::string, rclcpp::Parameter>;

std::shared_ptr<ParameterMap> DefaultParameters(double cluster_radius, double exclusion_radius)
{
  auto parameters = std::make_shared<ParameterMap>();
  auto set = [&](const std::string & name, const rclcpp::ParameterValue & value) {
    (*parameters)[name] = rclcpp::Parameter(name, value);
  };
  set("/tf/drone_frame_id", rclcpp::ParameterValue(std::string("drone")));
  set("/tf/mmwave_frame_id", rclcpp::ParameterValue(std::string("iwr6843_frame")));
  set("/perception/pl_mapper/kf_r", rclcpp::ParameterValue(0.999));
  set("/perception/pl_mapper/kf_q", rclcpp::ParameterValue(0.001));
  set("/perception/pl_mapper/alive_cnt_low_thresh", rclcpp::ParameterValue(0));
  set("/perception/pl_mapper/alive_cnt_high_thresh", rclcpp::ParameterValue(60));
  set("/perception/pl_mapper/alive_cnt_ceiling", rclcpp::ParameterValue(150));
  set("/perception/pl_mapper/matching_line_max_dist", rclcpp::ParameterValue(2.0));
  set("/perception/pl_mapper/point_cluster_radius", rclcpp::ParameterValue(cluster_radius));
  set("/perception/pl_mapper/new_line_exclusion_radius", rclcpp::ParameterValue(exclusion_radius));
  set("/perception/pl_mapper/max_lines", rclcpp::ParameterValue(10));
  set("/perception/pl_mapper/min_point_dist", rclcpp::ParameterValue(0.25));
  set("/perception/pl_mapper/max_point_dist", rclcpp::ParameterValue(20.0));
  set("/perception/pl_mapper/view_cone_slope", rclcpp::ParameterValue(0.7));
  set("/perception/pl_mapper/strict_min_point_dist", rclcpp::ParameterValue(0.5));
  set("/perception/pl_mapper/strict_max_point_dist", rclcpp::ParameterValue(18.0));
  set("/perception/pl_mapper/strict_view_cone_slope", rclcpp::ParameterValue(0.75));
  set("/perception/pl_mapper/inter_pos_window_size", rclcpp::ParameterValue(5));
  set("/perception/pl_mapper/overwrite_non_FOV_line_positions_from_inter_pos", rclcpp::ParameterValue(true));
  return parameters;
}

iii_drone::configuration::Configuration::SharedPtr MakeConfiguration(std::shared_ptr<ParameterMap> parameters)
{
  std::vector<iii_drone::configuration::configuration_entry_t> entries;
  for (const auto & [name, parameter] : *parameters) {
    entries.emplace_back(name, parameter.get_type());
  }
  return std::make_shared<iii_drone::configuration::Configuration>(
    "powerline",
    entries,
    [parameters](const std::string & name) { return parameters->at(name); });
}

// The radar looks up along the drone's z axis: its +y axis (the real
// sensor's boresight in SingleLine::IsInFOV) is the drone's +z.
std::shared_ptr<tf2_ros::Buffer> MakeTfBuffer()
{
  auto buffer = std::make_shared<tf2_ros::Buffer>(std::make_shared<rclcpp::Clock>(RCL_ROS_TIME));
  geometry_msgs::msg::TransformStamped drone_to_mmwave;
  drone_to_mmwave.header.frame_id = "drone";
  drone_to_mmwave.child_frame_id = "iwr6843_frame";
  drone_to_mmwave.transform.rotation.x = std::sin(M_PI / 4.0);
  drone_to_mmwave.transform.rotation.w = std::cos(M_PI / 4.0);
  buffer->setTransform(drone_to_mmwave, "powerline_association_test", true);
  return buffer;
}

// Cables run along the drone's x axis; the projection plane is the y-z plane.
point_t Cable(double y, double z)
{
  return point_t(0.0F, static_cast<float>(y), static_cast<float>(z));
}

struct Mapper {
  std::shared_ptr<ParameterMap> parameters;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  std::unique_ptr<Powerline> powerline;

  Mapper(double cluster_radius, double exclusion_radius)
  : parameters(DefaultParameters(cluster_radius, exclusion_radius)),
    tf_buffer(MakeTfBuffer()),
    powerline(std::make_unique<Powerline>(MakeConfiguration(parameters), tf_buffer))
  {
    pose_t pose;
    pose.position = point_t::Zero();
    pose.orientation = quaternion_t::Identity();
    powerline->UpdateOdometry(pose);
    powerline->UpdateOdometry(pose);
    powerline->UpdateDirection(quaternion_t::Identity());
  }

  void Set(const std::string & name, const rclcpp::ParameterValue & value)
  {
    (*parameters)[name] = rclcpp::Parameter(name, value);
  }

  // One radar scan, as PowerlineMapperNode::mmWaveCallback runs it.
  void Scan(const std::vector<point_t> & points)
  {
    powerline->UpdateLines(points);
    powerline->CleanupLines();
    powerline->ComputeInterLinePositions();
  }

  std::vector<iii_drone::adapters::SingleLineAdapter> Lines() const
  {
    return powerline->ToAdapter(false).single_line_adapters();
  }

  int AliveCount(int line_id) const
  {
    for (const auto & line : powerline->GetVisibleLines()) {
      if (line.id() == line_id) {
        return line.alive_cnt();
      }
    }
    return -1;
  }
};

// The association before point_cluster_radius and new_line_exclusion_radius,
// verbatim, on plain SingleLine objects.
struct ReferenceMapper {
  std::shared_ptr<ParameterMap> parameters;
  iii_drone::configuration::Configuration::SharedPtr configuration;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  std::vector<SingleLine> lines;
  int id_cnt = 0;

  ReferenceMapper()
  : parameters(DefaultParameters(0.0, 0.0)),
    configuration(MakeConfiguration(parameters)),
    tf_buffer(MakeTfBuffer()) {}

  void Scan(const std::vector<point_t> & projected_points)
  {
    struct candidate_t {
      size_t point_index;
      size_t line_index;
      double distance;
    };
    std::vector<candidate_t> candidates;
    const double matching_line_max_dist = 2.0;
    for (size_t point_index = 0; point_index < projected_points.size(); point_index++) {
      for (size_t line_index = 0; line_index < lines.size(); line_index++) {
        const double distance = (projected_points[point_index] - lines[line_index].position()).norm();
        if (distance < matching_line_max_dist) {
          candidates.push_back(candidate_t{point_index, line_index, distance});
        }
      }
    }
    std::sort(candidates.begin(), candidates.end(), [](const candidate_t & lhs, const candidate_t & rhs) {
      return lhs.distance < rhs.distance;
    });
    std::vector<bool> point_assigned(projected_points.size(), false);
    std::vector<bool> line_assigned(lines.size(), false);
    for (const auto & candidate : candidates) {
      if (point_assigned[candidate.point_index] || line_assigned[candidate.line_index]) {
        continue;
      }
      lines[candidate.line_index].Update(projected_points[candidate.point_index]);
      point_assigned[candidate.point_index] = true;
      line_assigned[candidate.line_index] = true;
    }
    for (size_t point_index = 0; point_index < projected_points.size(); point_index++) {
      if (point_assigned[point_index] || lines.size() >= 10) {
        continue;
      }
      lines.emplace_back(++id_cnt, projected_points[point_index], quaternion_t::Identity(), tf_buffer, configuration);
    }
    lines.erase(
      std::remove_if(lines.begin(), lines.end(), [](SingleLine & line) { return !line.IsAlive(); }),
      lines.end());
  }
};

class PowerlineAssociationTest : public ::testing::Test {
protected:
  static void SetUpTestSuite()
  {
    // The real radar's field of view convention (boresight +y).
    setenv("SIMULATION", "false", 1);
    if (!rclcpp::ok()) {
      iii_drone_test::IsolatedInit();
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

// Three returns of one conductor in every scan (split detections up to 0.45 m
// apart): before, each extra return was a line of its own and became visible.
TEST_F(PowerlineAssociationTest, SplitDetectionsOfOneCableGiveOneLine)
{
  const std::vector<point_t> scan{Cable(0.0, 5.0), Cable(0.25, 5.1), Cable(-0.2, 4.95)};

  Mapper before(0.0, 0.0);
  Mapper after(0.6, 0.0);
  for (int i = 0; i < 100; i++) {
    before.Scan(scan);
    after.Scan(scan);
  }

  EXPECT_EQ(before.powerline->GetLinesCount(), 3);
  EXPECT_EQ(before.powerline->GetVisibleLines().size(), 3U);

  ASSERT_EQ(after.powerline->GetLinesCount(), 1);
  ASSERT_EQ(after.powerline->GetVisibleLines().size(), 1U);
  // The centroid of the returns.
  const point_t position = after.Lines().front().position();
  EXPECT_NEAR(position.y(), 0.05 / 3.0, 1e-3);
  EXPECT_NEAR(position.z(), 15.05 / 3.0, 1e-3);
}

TEST_F(PowerlineAssociationTest, TwoPointsOfOneCableGiveOneLine)
{
  Mapper mapper(0.6, 0.0);
  for (int i = 0; i < 100; i++) {
    mapper.Scan({Cable(1.0, 6.0), Cable(1.3, 6.2)});
  }
  ASSERT_EQ(mapper.powerline->GetLinesCount(), 1);
  EXPECT_NEAR(mapper.Lines().front().position().y(), 1.15, 1e-3);
}

TEST_F(PowerlineAssociationTest, CablesFurtherApartThanTheRadiusStayTwoLines)
{
  Mapper mapper(0.6, 1.0);
  for (int i = 0; i < 100; i++) {
    mapper.Scan({Cable(0.0, 5.0), Cable(0.2, 5.0), Cable(1.5, 5.0), Cable(1.7, 5.05)});
  }

  const auto lines = mapper.Lines();
  ASSERT_EQ(lines.size(), 2U);
  EXPECT_EQ(mapper.powerline->GetVisibleLines().size(), 2U);
  EXPECT_NEAR(lines[0].position().y(), 0.1, 1e-3);
  EXPECT_NEAR(lines[1].position().y(), 1.6, 1e-3);
}

// Single linkage: a chain of returns closer than the radius pairwise is one
// cable, whatever the order the radar reports them in.
TEST_F(PowerlineAssociationTest, ChainedReturnsAreOneCableInAnyOrder)
{
  Mapper ordered(0.6, 0.0);
  Mapper shuffled(0.6, 0.0);
  ordered.Scan({Cable(0.0, 5.0), Cable(0.5, 5.0), Cable(1.0, 5.0), Cable(4.0, 5.0)});
  shuffled.Scan({Cable(4.0, 5.0), Cable(1.0, 5.0), Cable(0.0, 5.0), Cable(0.5, 5.0)});

  ASSERT_EQ(ordered.powerline->GetLinesCount(), 2);
  ASSERT_EQ(shuffled.powerline->GetLinesCount(), 2);
  std::vector<float> ordered_y, shuffled_y;
  for (const auto & line : ordered.Lines()) ordered_y.push_back(line.position().y());
  for (const auto & line : shuffled.Lines()) shuffled_y.push_back(line.position().y());
  std::sort(ordered_y.begin(), ordered_y.end());
  std::sort(shuffled_y.begin(), shuffled_y.end());
  EXPECT_NEAR(ordered_y[0], 0.5, 1e-5);
  EXPECT_NEAR(ordered_y[1], 4.0, 1e-5);
  EXPECT_NEAR(shuffled_y[0], ordered_y[0], 1e-5);
  EXPECT_NEAR(shuffled_y[1], ordered_y[1], 1e-5);
}

// With both radii 0 the association is the one before them, exactly: line
// ids, positions and alive counts, over random scans with births, matches,
// competition for one line and ageing.
TEST_F(PowerlineAssociationTest, ZeroRadiiReproduceThePreviousAssociationExactly)
{
  Mapper mapper(0.0, 0.0);
  ReferenceMapper reference;

  std::mt19937 generator(20261208);
  std::uniform_real_distribution<double> jitter(-0.4, 0.4);
  std::uniform_int_distribution<int> extra(0, 2);
  const std::vector<double> cable_y{-3.0, 0.0, 0.8, 4.0};

  for (int scan_index = 0; scan_index < 400; scan_index++) {
    std::vector<point_t> scan;
    for (size_t cable = 0; cable < cable_y.size(); cable++) {
      // Cables drop out for stretches, so lines age and die.
      if ((scan_index / 50 + cable) % 3 == 0) {
        continue;
      }
      const int returns = 1 + extra(generator);
      for (int r = 0; r < returns; r++) {
        scan.push_back(Cable(cable_y[cable] + jitter(generator), 6.0 + jitter(generator)));
      }
    }

    const auto projected = mapper.powerline->UpdateLines(scan);
    mapper.powerline->CleanupLines();
    reference.Scan(projected);

    const auto lines = mapper.Lines();
    ASSERT_EQ(lines.size(), reference.lines.size()) << "scan " << scan_index;
    for (size_t i = 0; i < lines.size(); i++) {
      ASSERT_EQ(lines[i].id(), reference.lines[i].id()) << "scan " << scan_index;
      ASSERT_EQ(lines[i].position(), reference.lines[i].position()) << "scan " << scan_index;
      const int alive = mapper.AliveCount(lines[i].id());
      if (alive != -1) {
        ASSERT_EQ(alive, reference.lines[i].alive_cnt()) << "scan " << scan_index;
      } else {
        ASSERT_LT(reference.lines[i].alive_cnt(), 60) << "scan " << scan_index;
      }
    }
  }
}

// A second measurement next to a line that already took a closer one this
// scan (further from it than the cluster radius) is dropped: no duplicate,
// and the line still gets one update per scan.
TEST_F(PowerlineAssociationTest, ExclusionRadiusPreventsANewLineNextToAnExistingOne)
{
  Mapper mapper(0.6, 1.0);
  for (int i = 0; i < 40; i++) {
    mapper.Scan({Cable(0.0, 5.0)});
  }
  ASSERT_EQ(mapper.powerline->GetLinesCount(), 1);
  const int line_id = mapper.Lines().front().id();
  const int alive_before = mapper.AliveCount(line_id);
  ASSERT_GT(alive_before, 60);

  for (int i = 0; i < 20; i++) {
    mapper.Scan({Cable(0.0, 5.0), Cable(0.9, 5.0)});
  }
  EXPECT_EQ(mapper.powerline->GetLinesCount(), 1);
  // +2 for the one update, -1 for the ageing in view: one update per scan.
  EXPECT_EQ(mapper.AliveCount(line_id), alive_before + 20);
  EXPECT_NEAR(mapper.Lines().front().position().y(), 0.0, 1e-6);

  // Without the exclusion, the same scans register the duplicate.
  mapper.Set("/perception/pl_mapper/new_line_exclusion_radius", rclcpp::ParameterValue(0.0));
  mapper.Scan({Cable(0.0, 5.0), Cable(0.9, 5.0)});
  EXPECT_EQ(mapper.powerline->GetLinesCount(), 2);
}

TEST_F(PowerlineAssociationTest, ExclusionRadiusLetsAFarCableRegister)
{
  Mapper mapper(0.6, 1.0);
  for (int i = 0; i < 40; i++) {
    mapper.Scan({Cable(0.0, 5.0)});
  }
  mapper.Scan({Cable(0.0, 5.0), Cable(1.2, 5.0)});
  EXPECT_EQ(mapper.powerline->GetLinesCount(), 2);
}

// Two lines 0.7 m apart (registered before clustering was on) and one group
// of returns between them: one measurement, to the nearer line only, no new
// line; the starved line ages out in view and one line remains.
TEST_F(PowerlineAssociationTest, ClusterStraddlingTwoLinesFeedsOneAndTheOtherAgesOut)
{
  Mapper mapper(0.0, 0.0);
  for (int i = 0; i < 40; i++) {
    mapper.Scan({Cable(0.0, 5.0), Cable(0.7, 5.0)});
  }
  auto lines = mapper.Lines();
  ASSERT_EQ(lines.size(), 2U);
  const int near_id = lines[0].id();
  const int far_id = lines[1].id();
  const int near_alive = mapper.AliveCount(near_id);
  const int far_alive = mapper.AliveCount(far_id);

  // Parameters change at runtime: read on every scan.
  mapper.Set("/perception/pl_mapper/point_cluster_radius", rclcpp::ParameterValue(0.6));
  mapper.Set("/perception/pl_mapper/new_line_exclusion_radius", rclcpp::ParameterValue(1.0));
  const std::vector<point_t> scan{Cable(0.0, 5.0), Cable(0.3, 5.0), Cable(0.6, 5.0)};
  mapper.Scan(scan);
  EXPECT_EQ(mapper.powerline->GetLinesCount(), 2);
  EXPECT_EQ(mapper.AliveCount(near_id), near_alive + 1);
  EXPECT_EQ(mapper.AliveCount(far_id), far_alive - 1);

  for (int i = 0; i < 150; i++) {
    mapper.Scan(scan);
  }
  lines = mapper.Lines();
  ASSERT_EQ(lines.size(), 1U);
  EXPECT_EQ(lines.front().id(), near_id);
  // Pulled from 0 towards the group's centroid at 0.3 m.
  EXPECT_GT(lines.front().position().y(), 0.1);
  EXPECT_LT(lines.front().position().y(), 0.3);
}

TEST_F(PowerlineAssociationTest, MaxLinesCapsTheLinesFromClusters)
{
  Mapper mapper(0.6, 1.0);
  mapper.Set("/perception/pl_mapper/max_lines", rclcpp::ParameterValue(2));
  const std::vector<point_t> scan{
    Cable(-3.0, 5.0), Cable(-2.8, 5.0),
    Cable(0.0, 5.0), Cable(0.2, 5.0),
    Cable(3.0, 5.0), Cable(3.2, 5.0)};
  for (int i = 0; i < 10; i++) {
    mapper.Scan(scan);
  }
  const auto lines = mapper.Lines();
  ASSERT_EQ(lines.size(), 2U);
  // In scan order: the first two groups.
  EXPECT_NEAR(lines[0].position().y(), -2.9, 1e-3);
  EXPECT_NEAR(lines[1].position().y(), 0.1, 1e-3);
}

// One return per scan: birth at (low + high) / 2, +2 per update, -1 per scan
// in the strict view, visible from alive_cnt_high_thresh; the same with and
// without the radii.
TEST_F(PowerlineAssociationTest, SingleReturnScansKeepTheAliveAndVisibilityBehaviour)
{
  for (const auto & radii : std::vector<std::pair<double, double>>{{0.0, 0.0}, {0.6, 1.0}}) {
    Mapper mapper(radii.first, radii.second);

    mapper.Scan({Cable(0.5, 6.0)});
    ASSERT_EQ(mapper.powerline->GetLinesCount(), 1);
    const int line_id = mapper.Lines().front().id();

    for (int i = 0; i < 30; i++) {
      mapper.Scan({Cable(0.5, 6.0)});
    }
    // 30 - 1 + 30 = 59.
    EXPECT_TRUE(mapper.powerline->GetVisibleLines().empty());

    mapper.Scan({Cable(0.5, 6.0)});
    ASSERT_EQ(mapper.powerline->GetVisibleLines().size(), 1U);
    EXPECT_EQ(mapper.AliveCount(line_id), 60);

    for (int i = 0; i < 200; i++) {
      mapper.Scan({Cable(0.5, 6.0)});
    }
    EXPECT_EQ(mapper.AliveCount(line_id), 149);

    // No returns: ages by one per scan while in view, removed at the low threshold.
    for (int i = 0; i < 89; i++) {
      mapper.Scan({});
    }
    EXPECT_EQ(mapper.AliveCount(line_id), 60);
    mapper.Scan({});
    EXPECT_TRUE(mapper.powerline->GetVisibleLines().empty());
    for (int i = 0; i < 58; i++) {
      mapper.Scan({});
    }
    EXPECT_EQ(mapper.powerline->GetLinesCount(), 1);
    mapper.Scan({});
    EXPECT_EQ(mapper.powerline->GetLinesCount(), 0);
  }
}

}  // namespace
