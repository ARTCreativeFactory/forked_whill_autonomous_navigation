#include <array>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "lidar_obstacle_filter/urg_filter_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace lidar_obstacle_filter
{

class UrgSideObstacleFilter : public rclcpp::Node
{
public:
  UrgSideObstacleFilter()
  : Node("urg_side_obstacle_filter"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    config_.obstacle_x_min = declare_parameter("obstacle_x_min", config_.obstacle_x_min);
    config_.obstacle_x_max = declare_parameter("obstacle_x_max", config_.obstacle_x_max);
    config_.obstacle_min_height = declare_parameter(
      "obstacle_min_height", config_.obstacle_min_height);
    config_.obstacle_max_height = declare_parameter(
      "obstacle_max_height", config_.obstacle_max_height);
    config_.min_cluster_points = declare_parameter(
      "min_cluster_points", config_.min_cluster_points);
    config_.clearing_min_height = declare_parameter(
      "clearing_min_height", config_.clearing_min_height);
    config_.clearing_max_height = declare_parameter(
      "clearing_max_height", config_.clearing_max_height);
    sensor_timeout_ = declare_parameter("sensor_timeout_sec", 0.6);
    tf_timeout_ = declare_parameter("tf_timeout_sec", 0.2);
    max_scan_range_ = declare_parameter("max_scan_range", 1.6);
    if (!valid_side_config(config_) || sensor_timeout_ <= 0.0 || tf_timeout_ <= 0.0 ||
      max_scan_range_ <= 0.0)
    {
      throw std::invalid_argument("Invalid side URG parameters");
    }

    diagnostic_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/urg_obstacle_filter/status", 10);
    setup_side(0, "left");
    setup_side(1, "right");
    timer_ = create_wall_timer(
      std::chrono::milliseconds(250),
      std::bind(&UrgSideObstacleFilter::publish_diagnostics, this));
  }

private:
  using SteadyTime = std::chrono::steady_clock::time_point;

  struct SideState
  {
    std::string name;
    std::string last_message{"waiting for scan"};
    bool has_valid{false};
    SteadyTime last_valid{};
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clearing_pub;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription;
  };

  void setup_side(std::size_t index, const std::string & name)
  {
    auto & side = sides_[index];
    side.name = name;
    side.obstacle_pub = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/urg_" + name + "/obstacles", rclcpp::SensorDataQoS());
    side.clearing_pub = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/urg_" + name + "/clearing", rclcpp::SensorDataQoS());
    side.subscription = create_subscription<sensor_msgs::msg::LaserScan>(
      "/urg_" + name + "/scan", rclcpp::SensorDataQoS(),
      [this, index](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
        process_scan(index, scan);
      });
  }

  void process_scan(
    std::size_t index, const sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
  {
    auto & side = sides_[index];
    try {
      const auto transform = tf_buffer_.lookupTransform(
        "base_footprint", scan->header.frame_id, rclcpp::Time(scan->header.stamp),
        rclcpp::Duration::from_seconds(tf_timeout_));
      auto projected = project_valid_scan(
        *scan, std::max(static_cast<double>(scan->range_min), 0.05),
        std::min(static_cast<double>(scan->range_max), max_scan_range_));
      if (projected.points.empty()) {
        side.last_message = "no finite scan points";
        return;
      }
      const auto & t = transform.transform.translation;
      const auto & q = transform.transform.rotation;
      if (!transform_points(
          projected.points, {t.x, t.y, t.z}, {q.x, q.y, q.z, q.w}))
      {
        throw std::runtime_error("Invalid TF quaternion");
      }
      const auto classified = classify_near_field(
        projected.indices, projected.points, config_);
      if (!classified.classified) {
        side.last_message = "no valid near-field points";
        return;
      }
      std_msgs::msg::Header header;
      header.stamp = scan->header.stamp;
      header.frame_id = "base_footprint";
      side.clearing_pub->publish(make_xyz_cloud(header, classified.clearing));
      side.obstacle_pub->publish(make_xyz_cloud(header, classified.obstacles));
      side.has_valid = true;
      side.last_valid = std::chrono::steady_clock::now();
      side.last_message = "obstacles=" + std::to_string(classified.obstacles.size()) +
        " clearing=" + std::to_string(classified.clearing.size());
    } catch (const std::exception & error) {
      side.last_message = "processing error: " + std::string(error.what());
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "%s: %s", side.name.c_str(), error.what());
    }
  }

  void publish_diagnostics()
  {
    const auto now = std::chrono::steady_clock::now();
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = get_clock()->now();
    for (const auto & side : sides_) {
      const bool fresh = side.has_valid &&
        std::chrono::duration<double>(now - side.last_valid).count() <= sensor_timeout_;
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "urg_obstacle_filter/" + side.name;
      status.hardware_id = "urg_" + side.name;
      status.level = fresh ? diagnostic_msgs::msg::DiagnosticStatus::OK :
        diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = fresh ? side.last_message :
        "sensor/processing stale: " + side.last_message;
      diagnostic_msgs::msg::KeyValue value;
      value.key = "fresh";
      value.value = fresh ? "true" : "false";
      status.values.push_back(value);
      message.status.push_back(status);
    }
    diagnostic_pub_->publish(message);
  }

  ObstacleConfig config_;
  double sensor_timeout_;
  double tf_timeout_;
  double max_scan_range_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::array<SideState, 2> sides_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace lidar_obstacle_filter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<lidar_obstacle_filter::UrgSideObstacleFilter>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("urg_side_obstacle_filter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
