#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "lidar_obstacle_filter/ouster_filter_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace lidar_obstacle_filter
{

class OusterObstacleFilter : public rclcpp::Node
{
public:
  OusterObstacleFilter()
  : Node("ouster_obstacle_filter")
  {
    config_.marking_min_z = declare_parameter("marking_min_z", config_.marking_min_z);
    config_.marking_max_z = declare_parameter("marking_max_z", config_.marking_max_z);
    config_.clearing_min_z = declare_parameter("clearing_min_z", config_.clearing_min_z);
    config_.clearing_max_z = declare_parameter("clearing_max_z", config_.clearing_max_z);
    config_.min_range = declare_parameter("min_range", config_.min_range);
    config_.marking_max_range = declare_parameter("marking_max_range", config_.marking_max_range);
    config_.clearing_max_range = declare_parameter("clearing_max_range", config_.clearing_max_range);
    config_.azimuth_bin_deg = declare_parameter("azimuth_bin_deg", config_.azimuth_bin_deg);
    if (!valid_config(config_)) {
      throw std::invalid_argument("Invalid Ouster filter parameters");
    }

    marking_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/ouster/obstacles", rclcpp::SensorDataQoS());
    clearing_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/ouster/clearing", rclcpp::SensorDataQoS());
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/ouster/points", rclcpp::SensorDataQoS(),
      std::bind(&OusterObstacleFilter::process_cloud, this, std::placeholders::_1));
  }

private:
  void process_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    if (msg->header.frame_id != "os_lidar") {
      RCLCPP_ERROR(get_logger(), "Unexpected point cloud frame: %s", msg->header.frame_id.c_str());
      return;
    }
    std::string error;
    if (!read_xyz(*msg, input_points_, error)) {
      RCLCPP_ERROR(get_logger(), "Point cloud processing failed: %s", error.c_str());
      return;
    }
    const auto result = split_points(input_points_, config_);
    marking_pub_->publish(make_xyz_cloud(msg->header, result.marking));
    clearing_pub_->publish(make_xyz_cloud(msg->header, result.clearing));
  }

  OusterConfig config_;
  std::vector<PointXYZ> input_points_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr marking_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clearing_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

}  // namespace lidar_obstacle_filter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<lidar_obstacle_filter::OusterObstacleFilter>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("ouster_obstacle_filter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
