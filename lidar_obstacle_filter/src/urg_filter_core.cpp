#include "lidar_obstacle_filter/urg_filter_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "sensor_msgs/msg/point_field.hpp"

namespace lidar_obstacle_filter
{

bool valid_front_config(const FrontUrgConfig & c)
{
  return 0.0 < c.marking_min_range && c.marking_min_range < c.marking_max_range &&
         c.marking_max_range <= c.clearing_max_range;
}

bool valid_side_config(const ObstacleConfig & c)
{
  return c.obstacle_x_min < c.obstacle_x_max &&
         0.0 <= c.obstacle_min_height && c.obstacle_min_height < c.obstacle_max_height &&
         c.min_cluster_points >= 1 && c.clearing_min_height < c.clearing_max_height &&
         c.clearing_max_height <= c.obstacle_min_height;
}

bool valid_front_scan_metadata(const sensor_msgs::msg::LaserScan & scan)
{
  return scan.header.frame_id == "laser_front" && !scan.ranges.empty() &&
         std::isfinite(scan.angle_min) && std::isfinite(scan.angle_increment) &&
         std::isfinite(scan.range_min) && std::isfinite(scan.range_max) &&
         scan.angle_increment > 0.0F && scan.range_max > scan.range_min;
}

FrontSplitResult split_front_scan(
  const sensor_msgs::msg::LaserScan & scan, const FrontUrgConfig & config)
{
  FrontSplitResult result;
  const double min_range = std::max(config.marking_min_range, static_cast<double>(scan.range_min));
  const double marking_max = std::min(config.marking_max_range, static_cast<double>(scan.range_max));
  const double clearing_max = std::min(config.clearing_max_range, static_cast<double>(scan.range_max));
  if (clearing_max < min_range) {
    return result;
  }

  result.marking.reserve(scan.ranges.size());
  result.clearing.reserve(scan.ranges.size());
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    // rclpy exposes LaserScan float32 values; retain that quantization before projection.
    const float range = scan.ranges[i];
    const bool valid = std::isfinite(range) && range >= min_range && range <= scan.range_max;
    const bool no_return = std::isinf(range) && range > 0.0F && config.clear_on_inf;
    if (!valid && !no_return) {
      continue;
    }
    result.publish = true;
    const double angle = static_cast<double>(scan.angle_min) +
      static_cast<double>(i) * static_cast<double>(scan.angle_increment);
    if (valid && range <= marking_max) {
      result.marking.push_back({
        static_cast<float>(static_cast<double>(range) * std::cos(angle)),
        static_cast<float>(static_cast<double>(range) * std::sin(angle)), 0.0});
    }
    const double clearing_range = valid ?
      std::min(static_cast<double>(range), clearing_max) : clearing_max;
    result.clearing.push_back({
      static_cast<float>(clearing_range * std::cos(angle)),
      static_cast<float>(clearing_range * std::sin(angle)), 0.0});
  }
  return result;
}

IndexedPoints project_valid_scan(
  const sensor_msgs::msg::LaserScan & scan, double min_range, double max_range)
{
  IndexedPoints result;
  result.indices.reserve(scan.ranges.size());
  result.points.reserve(scan.ranges.size());
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (!std::isfinite(range) || range < min_range || range > max_range) {
      continue;
    }
    const double angle = static_cast<double>(scan.angle_min) +
      static_cast<double>(i) * static_cast<double>(scan.angle_increment);
    result.indices.push_back(i);
    result.points.push_back({range * std::cos(angle), range * std::sin(angle), 0.0});
  }
  return result;
}

bool transform_points(
  std::vector<PointXYZd> & points,
  const std::array<double, 3> & t,
  const std::array<double, 4> & quaternion)
{
  double x = quaternion[0];
  double y = quaternion[1];
  double z = quaternion[2];
  double w = quaternion[3];
  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  if (!std::isfinite(norm) || norm < 1e-8) {
    return false;
  }
  x /= norm;
  y /= norm;
  z /= norm;
  w /= norm;
  const double r00 = 1.0 - 2.0 * (y * y + z * z);
  const double r01 = 2.0 * (x * y - z * w);
  const double r02 = 2.0 * (x * z + y * w);
  const double r10 = 2.0 * (x * y + z * w);
  const double r11 = 1.0 - 2.0 * (x * x + z * z);
  const double r12 = 2.0 * (y * z - w * x);
  const double r20 = 2.0 * (x * z - y * w);
  const double r21 = 2.0 * (y * z + x * w);
  const double r22 = 1.0 - 2.0 * (x * x + y * y);
  for (auto & p : points) {
    const auto original = p;
    p.x = r00 * original.x + r01 * original.y + r02 * original.z + t[0];
    p.y = r10 * original.x + r11 * original.y + r12 * original.z + t[1];
    p.z = r20 * original.x + r21 * original.y + r22 * original.z + t[2];
  }
  return true;
}

SideSplitResult classify_near_field(
  const std::vector<std::size_t> & indices,
  const std::vector<PointXYZd> & points,
  const ObstacleConfig & config)
{
  SideSplitResult result;
  if (points.empty() || points.size() != indices.size()) {
    return result;
  }

  std::vector<std::size_t> region;
  region.reserve(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (std::isfinite(points[i].x) && std::isfinite(points[i].z) &&
      points[i].x >= config.obstacle_x_min && points[i].x <= config.obstacle_x_max)
    {
      region.push_back(i);
    }
  }
  if (region.empty()) {
    return result;
  }
  result.classified = true;

  std::vector<bool> obstacle(points.size(), false);
  std::size_t start = 0;
  while (start < region.size()) {
    while (start < region.size()) {
      const auto i = region[start];
      if (points[i].z >= config.obstacle_min_height &&
        points[i].z <= config.obstacle_max_height)
      {
        break;
      }
      ++start;
    }
    if (start == region.size()) {
      break;
    }
    std::size_t end = start + 1;
    while (end < region.size()) {
      const auto previous = region[end - 1];
      const auto current = region[end];
      const bool candidate = points[current].z >= config.obstacle_min_height &&
        points[current].z <= config.obstacle_max_height;
      if (!candidate || indices[current] != indices[previous] + 1) {
        break;
      }
      ++end;
    }
    if (end - start >= static_cast<std::size_t>(config.min_cluster_points)) {
      for (std::size_t j = start; j < end; ++j) {
        obstacle[region[j]] = true;
      }
    }
    start = end;
  }

  for (const auto i : region) {
    if (obstacle[i]) {
      result.obstacles.push_back(points[i]);
    }
    const bool low_return = points[i].z >= config.clearing_min_height &&
      points[i].z < config.clearing_max_height;
    if (low_return || obstacle[i]) {
      result.clearing.push_back(points[i]);
    }
  }
  return result;
}

sensor_msgs::msg::PointCloud2 make_xyz_cloud(
  const std_msgs::msg::Header & header, const std::vector<PointXYZd> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = header;
  cloud.height = 1;
  cloud.width = static_cast<std::uint32_t>(points.size());
  cloud.fields.resize(3);
  const char * names[3] = {"x", "y", "z"};
  for (std::size_t i = 0; i < 3; ++i) {
    cloud.fields[i].name = names[i];
    cloud.fields[i].offset = static_cast<std::uint32_t>(i * sizeof(float));
    cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[i].count = 1;
  }
  cloud.point_step = 3 * sizeof(float);
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.is_dense = false;
  cloud.data.resize(cloud.row_step);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const float values[3] = {
      static_cast<float>(points[i].x), static_cast<float>(points[i].y),
      static_cast<float>(points[i].z)};
    std::memcpy(cloud.data.data() + i * cloud.point_step, values, sizeof(values));
  }
  return cloud;
}

}  // namespace lidar_obstacle_filter
