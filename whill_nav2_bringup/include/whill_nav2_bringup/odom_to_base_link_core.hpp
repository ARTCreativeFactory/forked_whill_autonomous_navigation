#ifndef WHILL_NAV2_BRINGUP__ODOM_TO_BASE_LINK_CORE_HPP_
#define WHILL_NAV2_BRINGUP__ODOM_TO_BASE_LINK_CORE_HPP_

#include <array>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace whill_nav2_bringup
{

using Vector3 = Eigen::Vector3d;
using Quaternion = Eigen::Vector4d;  // ROS order: x, y, z, w.
using Matrix6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;

struct TransformInput
{
  Vector3 position_odom_imu;
  Quaternion orientation_odom_imu;
  Vector3 translation_imu_base;
  Quaternion rotation_imu_base;
  Vector3 linear_velocity_imu;
  Vector3 angular_velocity_imu;
  Matrix6 pose_covariance;
  Matrix6 twist_covariance;
};

struct TransformOutput
{
  Vector3 position_odom_base;
  Quaternion orientation_odom_base;
  Vector3 linear_velocity_base;
  Vector3 angular_velocity_base;
  Matrix6 pose_covariance;
  Matrix6 twist_covariance;
  bool used_provisional_twist_covariance{false};
};

bool normalize_quaternion(const Quaternion & input, Quaternion & output);
Quaternion quaternion_product(const Quaternion & a, const Quaternion & b);
Eigen::Matrix3d rotation_matrix(const Quaternion & quaternion);
Eigen::Matrix3d skew(const Vector3 & vector);
bool transform_odometry(const TransformInput & input, TransformOutput & output);

}  // namespace whill_nav2_bringup

#endif  // WHILL_NAV2_BRINGUP__ODOM_TO_BASE_LINK_CORE_HPP_
