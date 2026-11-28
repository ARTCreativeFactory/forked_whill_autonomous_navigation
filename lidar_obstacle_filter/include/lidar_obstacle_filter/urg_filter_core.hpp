#ifndef LIDAR_OBSTACLE_FILTER__URG_FILTER_CORE_HPP_
#define LIDAR_OBSTACLE_FILTER__URG_FILTER_CORE_HPP_

#include <array>
#include <cstddef>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace lidar_obstacle_filter
{

struct PointXYZd
{
  double x;
  double y;
  double z;
};

struct FrontUrgConfig
{
  double marking_min_range{0.05};
  double marking_max_range{4.0};
  double clearing_max_range{4.0};
  bool clear_on_inf{true};
};

struct ObstacleConfig
{
  double obstacle_x_min{-0.05};
  double obstacle_x_max{1.20};
  double obstacle_min_height{0.05};
  double obstacle_max_height{0.40};
  int min_cluster_points{2};
  double clearing_min_height{-0.05};
  double clearing_max_height{0.05};
};

struct FrontSplitResult
{
  bool publish{false};
  std::vector<PointXYZd> marking;
  std::vector<PointXYZd> clearing;
};

struct IndexedPoints
{
  std::vector<std::size_t> indices;
  std::vector<PointXYZd> points;
};

struct SideSplitResult
{
  bool classified{false};
  std::vector<PointXYZd> obstacles;
  std::vector<PointXYZd> clearing;
};

bool valid_front_config(const FrontUrgConfig & config);
bool valid_side_config(const ObstacleConfig & config);
bool valid_front_scan_metadata(const sensor_msgs::msg::LaserScan & scan);
FrontSplitResult split_front_scan(
  const sensor_msgs::msg::LaserScan & scan, const FrontUrgConfig & config);

IndexedPoints project_valid_scan(
  const sensor_msgs::msg::LaserScan & scan, double min_range, double max_range);
bool transform_points(
  std::vector<PointXYZd> & points,
  const std::array<double, 3> & translation,
  const std::array<double, 4> & quaternion);
SideSplitResult classify_near_field(
  const std::vector<std::size_t> & indices,
  const std::vector<PointXYZd> & points,
  const ObstacleConfig & config);

sensor_msgs::msg::PointCloud2 make_xyz_cloud(
  const std_msgs::msg::Header & header, const std::vector<PointXYZd> & points);

}  // namespace lidar_obstacle_filter

#endif  // LIDAR_OBSTACLE_FILTER__URG_FILTER_CORE_HPP_
