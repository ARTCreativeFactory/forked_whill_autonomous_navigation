#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "lidar_obstacle_filter/ouster_filter_core.hpp"
#include "sensor_msgs/msg/point_field.hpp"

using lidar_obstacle_filter::OusterConfig;
using lidar_obstacle_filter::PointXYZ;

TEST(OusterFilterCore, PreservesMarkingOrderAndChoosesNearestPerBin)
{
  const std::vector<PointXYZ> points{{2.0F, 0.0F, -0.5F}, {1.0F, 0.0F, -0.5F},
    {0.0F, 3.0F, -0.5F}, {9.0F, 0.0F, -0.5F}};
  const auto result = lidar_obstacle_filter::split_points(points, OusterConfig{});
  ASSERT_EQ(result.marking.size(), 3U);
  EXPECT_FLOAT_EQ(result.marking[0].x, 2.0F);
  EXPECT_FLOAT_EQ(result.marking[1].x, 1.0F);
  EXPECT_FLOAT_EQ(result.clearing.size(), 2U);
  EXPECT_FLOAT_EQ(result.clearing[0].x, 1.0F);
  EXPECT_FLOAT_EQ(result.clearing[1].y, 3.0F);
}

TEST(OusterFilterCore, ExactTieKeepsFirstInputPoint)
{
  const std::vector<PointXYZ> points{{1.0F, 0.0F, -0.8F}, {1.0F, 0.0F, -0.4F}};
  const auto result = lidar_obstacle_filter::split_points(points, OusterConfig{});
  ASSERT_EQ(result.clearing.size(), 1U);
  EXPECT_FLOAT_EQ(result.clearing[0].z, -0.8F);
}

TEST(OusterFilterCore, RejectsNonFiniteAndOutOfRangePoints)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  const std::vector<PointXYZ> points{{nan, 0.0F, 0.0F}, {1.0F, 0.0F, inf},
    {0.02F, 0.0F, -0.5F}, {11.0F, 0.0F, -0.5F}};
  const auto result = lidar_obstacle_filter::split_points(points, OusterConfig{});
  EXPECT_TRUE(result.marking.empty());
  EXPECT_TRUE(result.clearing.empty());
}

TEST(OusterFilterCore, IncludesConfiguredRangeAndHeightBoundaries)
{
  OusterConfig config;
  const std::vector<PointXYZ> points{
    {0.1F, 0.0F, -0.70F}, {0.0F, 8.0F, 0.10F},
    {-10.0F, 0.0F, -1.0F}, {0.0F, -9.0F, 0.30F}};
  const auto result = lidar_obstacle_filter::split_points(points, config);
  ASSERT_EQ(result.marking.size(), 2U);
  EXPECT_FLOAT_EQ(result.marking[0].x, 0.1F);
  EXPECT_FLOAT_EQ(result.marking[1].y, 8.0F);
  ASSERT_EQ(result.clearing.size(), 4U);
}

TEST(OusterFilterCore, OrdersClearingByAzimuthBin)
{
  const std::vector<PointXYZ> points{
    {0.0F, 1.0F, -0.5F}, {-1.0F, 0.0F, -0.5F},
    {0.0F, -1.0F, -0.5F}, {1.0F, 0.0F, -0.5F}};
  const auto result = lidar_obstacle_filter::split_points(points, OusterConfig{});
  ASSERT_EQ(result.clearing.size(), 4U);
  EXPECT_FLOAT_EQ(result.clearing[0].y, -1.0F);
  EXPECT_FLOAT_EQ(result.clearing[1].x, 1.0F);
  EXPECT_FLOAT_EQ(result.clearing[2].y, 1.0F);
  EXPECT_FLOAT_EQ(result.clearing[3].x, -1.0F);
}

TEST(OusterFilterCore, ReadsOrganizedCloudWithPaddingAndReorderedFields)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 2;
  cloud.width = 1;
  cloud.point_step = 16;
  cloud.row_step = 20;
  cloud.fields.resize(4);
  cloud.fields[0].name = "intensity";
  cloud.fields[0].offset = 0;
  cloud.fields[1].name = "z";
  cloud.fields[1].offset = 4;
  cloud.fields[2].name = "x";
  cloud.fields[2].offset = 8;
  cloud.fields[3].name = "y";
  cloud.fields[3].offset = 12;
  for (auto & field : cloud.fields) {
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
  }
  cloud.data.resize(40);
  const float values[2][3] = {{1.0F, 2.0F, 3.0F}, {4.0F, 5.0F, 6.0F}};
  for (std::size_t row = 0; row < 2; ++row) {
    std::memcpy(cloud.data.data() + row * 20 + 8, &values[row][0], 4);
    std::memcpy(cloud.data.data() + row * 20 + 12, &values[row][1], 4);
    std::memcpy(cloud.data.data() + row * 20 + 4, &values[row][2], 4);
  }
  std::vector<PointXYZ> points;
  std::string error;
  ASSERT_TRUE(lidar_obstacle_filter::read_xyz(cloud, points, error)) << error;
  ASSERT_EQ(points.size(), 2U);
  EXPECT_FLOAT_EQ(points[1].x, 4.0F);
  EXPECT_FLOAT_EQ(points[1].y, 5.0F);
  EXPECT_FLOAT_EQ(points[1].z, 6.0F);
}

TEST(OusterFilterCore, ReadsBigEndianFloatFields)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = 1;
  cloud.point_step = 12;
  cloud.row_step = 12;
  cloud.is_bigendian = true;
  cloud.fields.resize(3);
  const char * names[3] = {"x", "y", "z"};
  for (std::size_t i = 0; i < 3; ++i) {
    cloud.fields[i].name = names[i];
    cloud.fields[i].offset = static_cast<std::uint32_t>(i * 4);
    cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[i].count = 1;
  }
  cloud.data = {0x3f, 0x80, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x00,
    0x40, 0x60, 0x00, 0x00};
  std::vector<PointXYZ> points;
  std::string error;
  ASSERT_TRUE(lidar_obstacle_filter::read_xyz(cloud, points, error)) << error;
  ASSERT_EQ(points.size(), 1U);
  EXPECT_FLOAT_EQ(points[0].x, 1.0F);
  EXPECT_FLOAT_EQ(points[0].y, -2.0F);
  EXPECT_FLOAT_EQ(points[0].z, 3.5F);
}

TEST(OusterFilterCore, RejectsMalformedPointCloudLayouts)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = 1;
  cloud.point_step = 12;
  cloud.row_step = 12;
  cloud.data.resize(12);
  cloud.fields.resize(3);
  const char * names[3] = {"x", "y", "z"};
  for (std::size_t i = 0; i < 3; ++i) {
    cloud.fields[i].name = names[i];
    cloud.fields[i].offset = static_cast<std::uint32_t>(i * 4);
    cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[i].count = 1;
  }
  std::vector<PointXYZ> points;
  std::string error;

  auto malformed = cloud;
  malformed.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT64;
  EXPECT_FALSE(lidar_obstacle_filter::read_xyz(malformed, points, error));

  malformed = cloud;
  malformed.fields.pop_back();
  EXPECT_FALSE(lidar_obstacle_filter::read_xyz(malformed, points, error));

  malformed = cloud;
  malformed.data.resize(11);
  EXPECT_FALSE(lidar_obstacle_filter::read_xyz(malformed, points, error));

  malformed = cloud;
  malformed.row_step = 8;
  EXPECT_FALSE(lidar_obstacle_filter::read_xyz(malformed, points, error));

  malformed = cloud;
  malformed.fields[2].offset = 10;
  EXPECT_FALSE(lidar_obstacle_filter::read_xyz(malformed, points, error));
}

TEST(OusterFilterCore, OutputMatchesCreateCloudXyz32Layout)
{
  std_msgs::msg::Header header;
  header.frame_id = "os_lidar";
  header.stamp.sec = 123;
  const auto cloud = lidar_obstacle_filter::make_xyz_cloud(
    header, std::vector<PointXYZ>{{1.0F, 2.0F, 3.0F}});
  EXPECT_EQ(cloud.header, header);
  EXPECT_EQ(cloud.height, 1U);
  EXPECT_EQ(cloud.width, 1U);
  EXPECT_EQ(cloud.point_step, 12U);
  EXPECT_EQ(cloud.row_step, 12U);
  ASSERT_EQ(cloud.fields.size(), 3U);
  EXPECT_EQ(cloud.fields[0].name, "x");
  EXPECT_EQ(cloud.fields[1].offset, 4U);
  EXPECT_EQ(cloud.fields[2].offset, 8U);
}
