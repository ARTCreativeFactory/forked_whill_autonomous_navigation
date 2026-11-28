#include <memory>
#include <stdexcept>

#include "lidar_obstacle_filter/urg_filter_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace lidar_obstacle_filter
{

class UrgFrontObstacleFilter : public rclcpp::Node
{
public:
  UrgFrontObstacleFilter()
  : Node("urg_front_obstacle_filter")
  {
    config_.marking_min_range = declare_parameter(
      "marking_min_range", config_.marking_min_range);
    config_.marking_max_range = declare_parameter(
      "marking_max_range", config_.marking_max_range);
    config_.clearing_max_range = declare_parameter(
      "clearing_max_range", config_.clearing_max_range);
    config_.clear_on_inf = declare_parameter("clear_on_inf", config_.clear_on_inf);
    if (!valid_front_config(config_)) {
      throw std::invalid_argument("Invalid front URG range parameters");
    }
    marking_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/urg_front/obstacles", rclcpp::SensorDataQoS());
    clearing_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/urg_front/clearing", rclcpp::SensorDataQoS());
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/urg_front/scan", rclcpp::SensorDataQoS(),
      std::bind(&UrgFrontObstacleFilter::process_scan, this, std::placeholders::_1));
  }

private:
  void process_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
  {
    if (!valid_front_scan_metadata(*scan)) {
      RCLCPP_WARN(get_logger(), "Invalid front URG scan metadata");
      return;
    }
    const auto result = split_front_scan(*scan, config_);
    if (!result.publish) {
      RCLCPP_WARN(get_logger(), "Front URG scan has no usable beams or valid range is too narrow");
      return;
    }
    marking_pub_->publish(make_xyz_cloud(scan->header, result.marking));
    clearing_pub_->publish(make_xyz_cloud(scan->header, result.clearing));
  }

  FrontUrgConfig config_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr marking_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clearing_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

}  // namespace lidar_obstacle_filter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<lidar_obstacle_filter::UrgFrontObstacleFilter>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("urg_front_obstacle_filter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
