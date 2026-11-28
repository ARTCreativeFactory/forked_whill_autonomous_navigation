#include "lidar_obstacle_filter/ouster_filter_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

#include "sensor_msgs/msg/point_field.hpp"

namespace lidar_obstacle_filter
{
namespace
{

struct Candidate
{
  std::int32_t bin;
  float range;
  std::size_t index;
};

bool host_is_bigendian()
{
  const std::uint16_t value = 0x0102;
  return *reinterpret_cast<const std::uint8_t *>(&value) == 0x01;
}

float read_float32(const std::uint8_t * data, bool swap)
{
  std::uint8_t bytes[sizeof(float)];
  if (swap) {
    std::reverse_copy(data, data + sizeof(float), bytes);
  } else {
    std::copy(data, data + sizeof(float), bytes);
  }
  float value;
  std::memcpy(&value, bytes, sizeof(value));
  return value;
}

}  // namespace

bool valid_config(const OusterConfig & c)
{
  return 0.0 < c.min_range && c.min_range < c.marking_max_range &&
         c.marking_max_range <= c.clearing_max_range &&
         c.clearing_min_z <= c.marking_min_z &&
         c.marking_min_z <= c.marking_max_z &&
         c.marking_max_z <= c.clearing_max_z && c.azimuth_bin_deg > 0.0;
}

bool read_xyz(
  const sensor_msgs::msg::PointCloud2 & cloud,
  std::vector<PointXYZ> & points,
  std::string & error)
{
  std::uint32_t offsets[3]{};
  const char * names[3] = {"x", "y", "z"};
  for (std::size_t i = 0; i < 3; ++i) {
    const auto field = std::find_if(
      cloud.fields.begin(), cloud.fields.end(),
      [name = names[i]](const auto & f) {return f.name == name;});
    if (field == cloud.fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      field->count != 1)
    {
      error = std::string("PointCloud2 requires float32 field '") + names[i] + "'";
      return false;
    }
    offsets[i] = field->offset;
    if (offsets[i] > cloud.point_step || cloud.point_step - offsets[i] < sizeof(float)) {
      error = std::string("PointCloud2 field outside point_step: ") + names[i];
      return false;
    }
  }

  const std::uint64_t minimum_row = static_cast<std::uint64_t>(cloud.width) * cloud.point_step;
  const std::uint64_t total_size = static_cast<std::uint64_t>(cloud.row_step) * cloud.height;
  if (cloud.row_step < minimum_row || total_size > cloud.data.size()) {
    error = "PointCloud2 data/row layout is inconsistent";
    return false;
  }

  points.clear();
  points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
  const bool swap = cloud.is_bigendian != host_is_bigendian();
  for (std::uint32_t row = 0; row < cloud.height; ++row) {
    const auto row_start = static_cast<std::size_t>(row) * cloud.row_step;
    for (std::uint32_t col = 0; col < cloud.width; ++col) {
      const auto base = row_start + static_cast<std::size_t>(col) * cloud.point_step;
      points.push_back({
        read_float32(cloud.data.data() + base + offsets[0], swap),
        read_float32(cloud.data.data() + base + offsets[1], swap),
        read_float32(cloud.data.data() + base + offsets[2], swap)});
    }
  }
  return true;
}

SplitResult split_points(const std::vector<PointXYZ> & points, const OusterConfig & config)
{
  SplitResult result;
  result.marking.reserve(points.size());
  std::vector<Candidate> candidates;
  candidates.reserve(points.size());

  // NumPy compares the float32 point/range arrays with these scalar values in
  // float32. Cast once so values such as -0.70 have identical boundary behavior.
  const float min_range = static_cast<float>(config.min_range);
  const float marking_max_range = static_cast<float>(config.marking_max_range);
  const float clearing_max_range = static_cast<float>(config.clearing_max_range);
  const float marking_min_z = static_cast<float>(config.marking_min_z);
  const float marking_max_z = static_cast<float>(config.marking_max_z);
  const float clearing_min_z = static_cast<float>(config.clearing_min_z);
  const float clearing_max_z = static_cast<float>(config.clearing_max_z);
  const float bin_width = static_cast<float>(config.azimuth_bin_deg * M_PI / 180.0);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & p = points[i];
    const float range = std::hypot(p.x, p.y);
    const bool valid = std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
      range >= min_range;
    if (!valid) {
      continue;
    }
    if (range <= marking_max_range && p.z >= marking_min_z && p.z <= marking_max_z)
    {
      result.marking.push_back(p);
    }
    if (range <= clearing_max_range) {
      const float angle = std::atan2(p.y, p.x);
      const auto bin = static_cast<std::int32_t>(std::floor((angle + static_cast<float>(M_PI)) / bin_width));
      candidates.push_back({bin, range, i});
    }
  }

  // NumPy lexsort is stable: exact (bin, range) ties retain input order.
  std::stable_sort(candidates.begin(), candidates.end(), [](const auto & a, const auto & b) {
    if (a.bin != b.bin) {
      return a.bin < b.bin;
    }
    return a.range < b.range;
  });

  result.clearing.reserve(candidates.size());
  std::int32_t previous_bin = 0;
  bool have_bin = false;
  for (const auto & candidate : candidates) {
    if (have_bin && candidate.bin == previous_bin) {
      continue;
    }
    have_bin = true;
    previous_bin = candidate.bin;
    const auto & p = points[candidate.index];
    if (p.z >= clearing_min_z && p.z <= clearing_max_z) {
      result.clearing.push_back(p);
    }
  }
  return result;
}

sensor_msgs::msg::PointCloud2 make_xyz_cloud(
  const std_msgs::msg::Header & header, const std::vector<PointXYZ> & points)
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
  cloud.is_bigendian = false;
  cloud.point_step = 3 * sizeof(float);
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.is_dense = false;
  cloud.data.resize(cloud.row_step);
  for (std::size_t i = 0; i < points.size(); ++i) {
    std::memcpy(cloud.data.data() + i * cloud.point_step, &points[i].x, sizeof(float));
    std::memcpy(cloud.data.data() + i * cloud.point_step + 4, &points[i].y, sizeof(float));
    std::memcpy(cloud.data.data() + i * cloud.point_step + 8, &points[i].z, sizeof(float));
  }
  return cloud;
}

}  // namespace lidar_obstacle_filter
