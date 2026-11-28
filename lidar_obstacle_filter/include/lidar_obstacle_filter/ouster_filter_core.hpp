#ifndef LIDAR_OBSTACLE_FILTER__OUSTER_FILTER_CORE_HPP_
#define LIDAR_OBSTACLE_FILTER__OUSTER_FILTER_CORE_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "sensor_msgs/msg/point_cloud2.hpp"

namespace lidar_obstacle_filter
{

struct OusterConfig
{
  double marking_min_z{-0.70};
  double marking_max_z{0.10};
  double clearing_min_z{-1.00};
  double clearing_max_z{0.30};
  double min_range{0.10};
  double marking_max_range{8.0};
  double clearing_max_range{10.0};
  double azimuth_bin_deg{0.5};
};

struct PointXYZ
{
  float x;
  float y;
  float z;
};

struct SplitResult
{
  std::vector<PointXYZ> marking;
  std::vector<PointXYZ> clearing;
};

bool valid_config(const OusterConfig & config);

bool read_xyz(
  const sensor_msgs::msg::PointCloud2 & cloud,
  std::vector<PointXYZ> & points,
  std::string & error);

SplitResult split_points(const std::vector<PointXYZ> & points, const OusterConfig & config);

sensor_msgs::msg::PointCloud2 make_xyz_cloud(
  const std_msgs::msg::Header & header, const std::vector<PointXYZ> & points);

}  // namespace lidar_obstacle_filter

#endif  // LIDAR_OBSTACLE_FILTER__OUSTER_FILTER_CORE_HPP_
