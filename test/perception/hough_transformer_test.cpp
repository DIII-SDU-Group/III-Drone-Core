// HoughTransformer line selection. The 2026-12-08 15-30-16Z flight had 76 %
// of its camera outputs at exactly 0.0: every detected line was
// image-vertical (theta = 0), the old slope-intercept distance divided by
// sin(theta) = 0 (NaN), no line was selected, and lines[-1] was read.

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "iii_drone_core/perception/hough_transformer.hpp"

using iii_drone::perception::HoughTransformer;

namespace {

constexpr int kRows = 100;
constexpr int kCols = 100;

iii_drone::configuration::Configuration::SharedPtr CannyConfiguration()
{
  auto parameters = std::make_shared<std::map<std::string, rclcpp::Parameter>>();
  (*parameters)["/perception/hough_transformer/canny_low_threshold"] =
    rclcpp::Parameter("/perception/hough_transformer/canny_low_threshold", 50);
  (*parameters)["/perception/hough_transformer/canny_ratio"] =
    rclcpp::Parameter("/perception/hough_transformer/canny_ratio", 4);
  (*parameters)["/perception/hough_transformer/canny_kernel_size"] =
    rclcpp::Parameter("/perception/hough_transformer/canny_kernel_size", 3);
  return std::make_shared<iii_drone::configuration::Configuration>(
    "hough_transformer",
    std::vector<iii_drone::configuration::configuration_entry_t>{
      {"/perception/hough_transformer/canny_low_threshold", rclcpp::ParameterType::PARAMETER_INTEGER},
      {"/perception/hough_transformer/canny_ratio", rclcpp::ParameterType::PARAMETER_INTEGER},
      {"/perception/hough_transformer/canny_kernel_size", rclcpp::ParameterType::PARAMETER_INTEGER},
    },
    [parameters](const std::string & name) { return parameters->at(name); });
}

}  // namespace

TEST(HoughTransformerTest, ComputeAngleSelectsLineClosestToImageCenter)
{
  HoughTransformer transformer(nullptr);

  const float center_line_theta = static_cast<float>(M_PI / 2.0);
  const std::vector<cv::Vec2f> lines = {
    cv::Vec2f(50.0F, center_line_theta),
    cv::Vec2f(0.0F, static_cast<float>(M_PI / 4.0)),
  };

  float angle = -1.0F;
  ASSERT_TRUE(transformer.ComputeAngle(lines, kRows, kCols, angle));

  EXPECT_NEAR(angle, center_line_theta, 1e-6F);
}

TEST(HoughTransformerTest, ImageVerticalLineHasFiniteDistanceAndIsSelected)
{
  HoughTransformer transformer(nullptr);

  // theta = 0 is the image-vertical line x = rho. Through the centre
  // (x = 50) it is the nearest line and must win over a far horizontal one.
  const std::vector<cv::Vec2f> lines = {
    cv::Vec2f(5.0F, static_cast<float>(M_PI / 2.0)),
    cv::Vec2f(50.0F, 0.0F),
  };

  const auto index = HoughTransformer::BestLineIndex(lines, kRows, kCols);
  ASSERT_TRUE(index.has_value());
  EXPECT_EQ(*index, 1U);

  float angle = -1.0F;
  ASSERT_TRUE(transformer.ComputeAngle(lines, kRows, kCols, angle));
  EXPECT_FLOAT_EQ(angle, 0.0F);
}

TEST(HoughTransformerTest, OnlyImageVerticalLinesSelectAValidIndex)
{
  // The 15:30 case: every line vertical. The old code never selected one
  // and read lines[-1]; the index must be a real element.
  const std::vector<cv::Vec2f> lines = {
    cv::Vec2f(10.0F, 0.0F),
    cv::Vec2f(48.0F, 0.0F),
    cv::Vec2f(90.0F, 0.0F),
  };

  const auto index = HoughTransformer::BestLineIndex(lines, kRows, kCols);
  ASSERT_TRUE(index.has_value());
  EXPECT_EQ(*index, 1U);
}

TEST(HoughTransformerTest, NoLinesSelectsNothingAndLeavesAngleUnchanged)
{
  HoughTransformer transformer(nullptr);

  const std::vector<cv::Vec2f> lines;

  EXPECT_FALSE(HoughTransformer::BestLineIndex(lines, kRows, kCols).has_value());

  float angle = 1.25F;
  EXPECT_FALSE(transformer.ComputeAngle(lines, kRows, kCols, angle));
  EXPECT_FLOAT_EQ(angle, 1.25F);
}

TEST(HoughTransformerTest, NonFiniteLinesAreSkipped)
{
  HoughTransformer transformer(nullptr);

  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();

  const std::vector<cv::Vec2f> only_invalid = {
    cv::Vec2f(nan, 0.5F),
    cv::Vec2f(50.0F, nan),
    cv::Vec2f(inf, 1.0F),
    cv::Vec2f(10.0F, -inf),
  };

  EXPECT_FALSE(HoughTransformer::BestLineIndex(only_invalid, kRows, kCols).has_value());
  float angle = 2.0F;
  EXPECT_FALSE(transformer.ComputeAngle(only_invalid, kRows, kCols, angle));
  EXPECT_FLOAT_EQ(angle, 2.0F);

  // A NaN line in front of a valid one never shadows it.
  std::vector<cv::Vec2f> mixed = only_invalid;
  mixed.emplace_back(80.0F, static_cast<float>(M_PI / 2.0));

  const auto index = HoughTransformer::BestLineIndex(mixed, kRows, kCols);
  ASSERT_TRUE(index.has_value());
  EXPECT_EQ(*index, mixed.size() - 1);
  ASSERT_TRUE(transformer.ComputeAngle(mixed, kRows, kCols, angle));
  EXPECT_NEAR(angle, M_PI / 2.0, 1e-6);
}

TEST(HoughTransformerTest, EmptyImageComputesNothing)
{
  HoughTransformer transformer(nullptr);

  float angle = 0.75F;
  EXPECT_FALSE(transformer.ComputeAngle(cv::Mat(), angle));
  EXPECT_FLOAT_EQ(angle, 0.75F);
}

TEST(HoughTransformerTest, ImageWithOnlyAVerticalLinePublishesItsAngle)
{
  // End to end through Canny and HoughLines: an image whose only structure
  // is image-vertical yields theta 0 (or its pi equivalent), never memory
  // outside the line list.
  HoughTransformer transformer(CannyConfiguration());

  cv::Mat image(240, 320, CV_8UC1, cv::Scalar(0));
  cv::line(image, cv::Point(160, 0), cv::Point(160, 239), cv::Scalar(255), 3);

  float angle = -1.0F;
  ASSERT_TRUE(transformer.ComputeAngle(image, angle));
  ASSERT_TRUE(std::isfinite(angle));
  const double theta = static_cast<double>(angle);
  const double axis_error = std::min(std::fabs(theta), std::fabs(theta - M_PI));
  EXPECT_LT(axis_error, 2.0 * M_PI / 180.0);
}

TEST(HoughTransformerTest, BlankImagePublishesNothing)
{
  HoughTransformer transformer(CannyConfiguration());

  const cv::Mat image(240, 320, CV_8UC1, cv::Scalar(0));

  float angle = 0.5F;
  EXPECT_FALSE(transformer.ComputeAngle(image, angle));
  EXPECT_FLOAT_EQ(angle, 0.5F);
}
