#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"
#include "lidar_obstacle_filter/urg_filter_core.hpp"

using lidar_obstacle_filter::ObstacleConfig;
using lidar_obstacle_filter::PointXYZd;

TEST(UrgFrontCore, PreservesBeamAnglesAndHandlesPositiveInfinity)
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "laser_front";
  scan.angle_min = -0.5F;
  scan.angle_increment = 0.1F;
  scan.range_min = 0.05F;
  scan.range_max = 10.0F;
  scan.ranges = {std::numeric_limits<float>::infinity(), 1.0F,
    std::numeric_limits<float>::quiet_NaN(), 2.0F, 0.02F, 5.0F};
  ASSERT_TRUE(lidar_obstacle_filter::valid_front_scan_metadata(scan));
  const auto result = lidar_obstacle_filter::split_front_scan(
    scan, lidar_obstacle_filter::FrontUrgConfig{});
  ASSERT_TRUE(result.publish);
  ASSERT_EQ(result.marking.size(), 2U);
  ASSERT_EQ(result.clearing.size(), 4U);
  EXPECT_NEAR(result.marking[0].x, std::cos(-0.4), 1e-6);
  EXPECT_NEAR(result.marking[1].x, 2.0 * std::cos(-0.2), 1e-6);
  EXPECT_NEAR(std::hypot(result.clearing[0].x, result.clearing[0].y), 4.0, 1e-6);
}

TEST(UrgFrontCore, DoesNotPublishAllInvalidScan)
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "laser_front";
  scan.angle_increment = 0.1F;
  scan.range_min = 0.05F;
  scan.range_max = 10.0F;
  scan.ranges = {std::numeric_limits<float>::quiet_NaN(),
    -std::numeric_limits<float>::infinity(), 0.01F, 11.0F};
  EXPECT_FALSE(lidar_obstacle_filter::split_front_scan(
    scan, lidar_obstacle_filter::FrontUrgConfig{}).publish);
}

TEST(UrgSideCore, NormalizesQuaternionAndTransformsPoints)
{
  std::vector<PointXYZd> points{{1.0, 0.0, 0.0}};
  ASSERT_TRUE(lidar_obstacle_filter::transform_points(
    points, {0.4, 0.3, 0.35}, {0.0, 2.0, 0.0, 2.0}));
  EXPECT_NEAR(points[0].x, 0.4, 1e-12);
  EXPECT_NEAR(points[0].y, 0.3, 1e-12);
  EXPECT_NEAR(points[0].z, -0.65, 1e-12);
}

TEST(UrgSideCore, RequiresAdjacentOriginalBeamsForCluster)
{
  const std::vector<std::size_t> indices{10, 12};
  const std::vector<PointXYZd> points{{0.6, 0.3, 0.1}, {0.61, 0.3, 0.1}};
  const auto result = lidar_obstacle_filter::classify_near_field(
    indices, points, ObstacleConfig{});
  ASSERT_TRUE(result.classified);
  EXPECT_TRUE(result.obstacles.empty());
  EXPECT_TRUE(result.clearing.empty());
}

TEST(UrgSideCore, IncludesObstacleAndClearingHeightBoundaries)
{
  const std::vector<std::size_t> indices{0, 1, 2, 3, 4, 5};
  const std::vector<PointXYZd> points{
    {0.6, 0.0, -0.05}, {0.61, 0.0, 0.049999},
    {0.62, 0.0, 0.05}, {0.63, 0.0, 0.05},
    {0.64, 0.0, 0.40}, {0.65, 0.0, 0.40}};
  const auto result = lidar_obstacle_filter::classify_near_field(
    indices, points, ObstacleConfig{});
  ASSERT_EQ(result.obstacles.size(), 4U);
  ASSERT_EQ(result.clearing.size(), 6U);
  EXPECT_DOUBLE_EQ(result.clearing.front().z, -0.05);
  EXPECT_DOUBLE_EQ(result.obstacles.front().z, 0.05);
}

TEST(UrgSideCore, RejectsInvalidQuaternion)
{
  std::vector<PointXYZd> points{{1.0, 0.0, 0.0}};
  EXPECT_FALSE(lidar_obstacle_filter::transform_points(
    points, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}));
}
