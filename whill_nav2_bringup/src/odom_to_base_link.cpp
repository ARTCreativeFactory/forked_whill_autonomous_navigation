#include <algorithm>
#include <array>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "whill_nav2_bringup/odom_to_base_link_core.hpp"

namespace whill_nav2_bringup
{

class OdometryToBaseLink : public rclcpp::Node
{
public:
  OdometryToBaseLink()
  : Node("odom_to_base_link"), buffer_(get_clock()), listener_(buffer_), broadcaster_(*this)
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/Odometry");
    output_topic_ = declare_parameter<std::string>("output_topic", "/odom_nav");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publisher_ = create_publisher<nav_msgs::msg::Odometry>(output_topic_, 20);
    subscriber_ = create_subscription<nav_msgs::msg::Odometry>(
      input_topic_, 20,
      std::bind(&OdometryToBaseLink::on_odometry, this, std::placeholders::_1));
  }

private:
  static Quaternion quaternion(const geometry_msgs::msg::Quaternion & q)
  {
    return Quaternion{q.x, q.y, q.z, q.w};
  }

  static Vector3 vector(const geometry_msgs::msg::Vector3 & v)
  {
    return Vector3{v.x, v.y, v.z};
  }

  static Vector3 point(const geometry_msgs::msg::Point & p)
  {
    return Vector3{p.x, p.y, p.z};
  }

  static Matrix6 covariance(const std::array<double, 36> & values)
  {
    return Eigen::Map<const Matrix6>(values.data());
  }

  static void set_covariance(const Matrix6 & matrix, std::array<double, 36> & values)
  {
    std::copy(matrix.data(), matrix.data() + 36, values.begin());
  }

  void on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr message)
  {
    const std::string & imu_frame = message->child_frame_id;
    if (imu_frame.empty() || message->header.frame_id.empty() || imu_frame == base_frame_) {
      RCLCPP_ERROR(
        get_logger(),
        "Expected nonempty odom frame and IMU child_frame_id distinct from base_link");
      return;
    }

    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = buffer_.lookupTransform(imu_frame, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & error) {
      if (!missing_tf_warned_) {
        RCLCPP_WARN(
          get_logger(), "Waiting for static TF %s <- %s: %s", imu_frame.c_str(),
          base_frame_.c_str(), error.what());
        missing_tf_warned_ = true;
      }
      return;
    }
    missing_tf_warned_ = false;

    TransformInput input;
    input.position_odom_imu = point(message->pose.pose.position);
    input.orientation_odom_imu = quaternion(message->pose.pose.orientation);
    input.translation_imu_base = vector(transform.transform.translation);
    input.rotation_imu_base = quaternion(transform.transform.rotation);
    input.linear_velocity_imu = vector(message->twist.twist.linear);
    input.angular_velocity_imu = vector(message->twist.twist.angular);
    input.pose_covariance = covariance(message->pose.covariance);
    input.twist_covariance = covariance(message->twist.covariance);

    TransformOutput output;
    if (!transform_odometry(input, output)) {
      RCLCPP_ERROR(get_logger(), "Odometry, static TF, or quaternion contains NaN/Inf");
      return;
    }

    auto result = *message;
    result.child_frame_id = base_frame_;
    result.pose.pose.position.x = output.position_odom_base.x();
    result.pose.pose.position.y = output.position_odom_base.y();
    result.pose.pose.position.z = output.position_odom_base.z();
    result.pose.pose.orientation.x = output.orientation_odom_base[0];
    result.pose.pose.orientation.y = output.orientation_odom_base[1];
    result.pose.pose.orientation.z = output.orientation_odom_base[2];
    result.pose.pose.orientation.w = output.orientation_odom_base[3];
    result.twist.twist.linear.x = output.linear_velocity_base.x();
    result.twist.twist.linear.y = output.linear_velocity_base.y();
    result.twist.twist.linear.z = output.linear_velocity_base.z();
    result.twist.twist.angular.x = output.angular_velocity_base.x();
    result.twist.twist.angular.y = output.angular_velocity_base.y();
    result.twist.twist.angular.z = output.angular_velocity_base.z();
    set_covariance(output.pose_covariance, result.pose.covariance);
    set_covariance(output.twist_covariance, result.twist.covariance);

    if (output.used_provisional_twist_covariance && !missing_cov_warned_) {
      RCLCPP_WARN(
        get_logger(),
        "Input twist covariance is zero; publishing provisional diagonal covariance");
      missing_cov_warned_ = true;
    }

    geometry_msgs::msg::TransformStamped base_transform;
    base_transform.header = message->header;
    base_transform.child_frame_id = base_frame_;
    base_transform.transform.translation.x = output.position_odom_base.x();
    base_transform.transform.translation.y = output.position_odom_base.y();
    base_transform.transform.translation.z = output.position_odom_base.z();
    base_transform.transform.rotation = result.pose.pose.orientation;

    publisher_->publish(result);
    broadcaster_.sendTransform(base_transform);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string base_frame_;
  bool missing_tf_warned_{false};
  bool missing_cov_warned_{false};
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscriber_;
};

}  // namespace whill_nav2_bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<whill_nav2_bringup::OdometryToBaseLink>());
  rclcpp::shutdown();
  return 0;
}
