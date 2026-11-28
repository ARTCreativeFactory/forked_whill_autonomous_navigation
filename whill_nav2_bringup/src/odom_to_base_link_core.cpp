#include "whill_nav2_bringup/odom_to_base_link_core.hpp"

#include <cmath>

namespace whill_nav2_bringup
{

bool normalize_quaternion(const Quaternion & input, Quaternion & output)
{
  const double norm = input.norm();
  if (!std::isfinite(norm) || norm < 1e-9 || !input.allFinite()) {
    return false;
  }
  output = input / norm;
  return true;
}

Quaternion quaternion_product(const Quaternion & a, const Quaternion & b)
{
  const double ax = a[0], ay = a[1], az = a[2], aw = a[3];
  const double bx = b[0], by = b[1], bz = b[2], bw = b[3];
  return Quaternion{
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz};
}

Eigen::Matrix3d rotation_matrix(const Quaternion & q)
{
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  Eigen::Matrix3d result;
  result <<
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
    2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y);
  return result;
}

Eigen::Matrix3d skew(const Vector3 & v)
{
  Eigen::Matrix3d result;
  result << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return result;
}

bool transform_odometry(const TransformInput & input, TransformOutput & output)
{
  Quaternion q_odom_imu;
  Quaternion q_imu_base;
  if (!normalize_quaternion(input.orientation_odom_imu, q_odom_imu) ||
    !normalize_quaternion(input.rotation_imu_base, q_imu_base) ||
    !input.position_odom_imu.allFinite() || !input.translation_imu_base.allFinite() ||
    !input.linear_velocity_imu.allFinite() || !input.angular_velocity_imu.allFinite())
  {
    return false;
  }

  const Eigen::Matrix3d r_odom_imu = rotation_matrix(q_odom_imu);
  const Eigen::Matrix3d r_imu_base = rotation_matrix(q_imu_base);
  const Eigen::Matrix3d r_base_imu = r_imu_base.transpose();
  const Vector3 lever_arm_odom = r_odom_imu * input.translation_imu_base;

  output.position_odom_base = input.position_odom_imu + lever_arm_odom;
  if (!normalize_quaternion(
      quaternion_product(q_odom_imu, q_imu_base), output.orientation_odom_base))
  {
    return false;
  }
  output.linear_velocity_base = r_base_imu *
    (input.linear_velocity_imu + input.angular_velocity_imu.cross(input.translation_imu_base));
  output.angular_velocity_base = r_base_imu * input.angular_velocity_imu;

  Matrix6 pose_jacobian = Matrix6::Identity();
  pose_jacobian.block<3, 3>(0, 3) = -skew(lever_arm_odom);
  output.pose_covariance = pose_jacobian * input.pose_covariance * pose_jacobian.transpose();

  if ((input.twist_covariance.array() == 0.0).all()) {
    output.twist_covariance = Matrix6::Zero();
    output.twist_covariance.diagonal() <<
      0.05 * 0.05, 0.05 * 0.05, 0.10 * 0.10,
      0.10 * 0.10, 0.10 * 0.10, 0.05 * 0.05;
    output.used_provisional_twist_covariance = true;
  } else {
    Matrix6 twist_jacobian = Matrix6::Zero();
    twist_jacobian.block<3, 3>(0, 0) = r_base_imu;
    twist_jacobian.block<3, 3>(0, 3) = -r_base_imu * skew(input.translation_imu_base);
    twist_jacobian.block<3, 3>(3, 3) = r_base_imu;
    output.twist_covariance =
      twist_jacobian * input.twist_covariance * twist_jacobian.transpose();
    output.used_provisional_twist_covariance = false;
  }
  return true;
}

}  // namespace whill_nav2_bringup
