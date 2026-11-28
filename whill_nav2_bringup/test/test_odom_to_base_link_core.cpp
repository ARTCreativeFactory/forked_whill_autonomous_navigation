#include <limits>

#include "gtest/gtest.h"
#include "whill_nav2_bringup/odom_to_base_link_core.hpp"

using whill_nav2_bringup::Matrix6;
using whill_nav2_bringup::Quaternion;
using whill_nav2_bringup::TransformInput;
using whill_nav2_bringup::TransformOutput;
using whill_nav2_bringup::Vector3;

namespace
{

TransformInput identity_input()
{
  TransformInput input;
  input.position_odom_imu = Vector3::Zero();
  input.orientation_odom_imu = Quaternion{0.0, 0.0, 0.0, 1.0};
  input.translation_imu_base = Vector3::Zero();
  input.rotation_imu_base = Quaternion{0.0, 0.0, 0.0, 1.0};
  input.linear_velocity_imu = Vector3::Zero();
  input.angular_velocity_imu = Vector3::Zero();
  input.pose_covariance = Matrix6::Zero();
  input.twist_covariance = Matrix6::Zero();
  return input;
}

}  // namespace

TEST(OdomToBaseLinkCore, AppliesLeverArmAndAngularVelocity)
{
  auto input = identity_input();
  input.position_odom_imu = Vector3{1.0, 2.0, 3.0};
  input.translation_imu_base = Vector3{1.0, 0.0, 0.0};
  input.linear_velocity_imu = Vector3{0.5, 0.0, 0.0};
  input.angular_velocity_imu = Vector3{0.0, 0.0, 2.0};
  TransformOutput output;
  ASSERT_TRUE(whill_nav2_bringup::transform_odometry(input, output));
  EXPECT_TRUE(output.position_odom_base.isApprox(Vector3{2.0, 2.0, 3.0}, 1e-12));
  EXPECT_TRUE(output.linear_velocity_base.isApprox(Vector3{0.5, 2.0, 0.0}, 1e-12));
  EXPECT_TRUE(output.angular_velocity_base.isApprox(Vector3{0.0, 0.0, 2.0}, 1e-12));
}

TEST(OdomToBaseLinkCore, NormalizesAndComposesQuaternion)
{
  auto input = identity_input();
  input.orientation_odom_imu = Quaternion{0.0, 0.0, 2.0, 2.0};
  input.rotation_imu_base = Quaternion{0.0, 0.0, -3.0, 3.0};
  TransformOutput output;
  ASSERT_TRUE(whill_nav2_bringup::transform_odometry(input, output));
  EXPECT_NEAR(output.orientation_odom_base[0], 0.0, 1e-12);
  EXPECT_NEAR(output.orientation_odom_base[1], 0.0, 1e-12);
  EXPECT_NEAR(output.orientation_odom_base[2], 0.0, 1e-12);
  EXPECT_NEAR(output.orientation_odom_base[3], 1.0, 1e-12);
}

TEST(OdomToBaseLinkCore, TransformsAllCovarianceElements)
{
  auto input = identity_input();
  input.translation_imu_base = Vector3{0.4, -0.2, 0.1};
  for (int row = 0; row < 6; ++row) {
    for (int column = 0; column < 6; ++column) {
      input.pose_covariance(row, column) = row * 6 + column + 1.0;
      input.twist_covariance(row, column) = 100.0 + row * 6 + column;
    }
  }
  TransformOutput output;
  ASSERT_TRUE(whill_nav2_bringup::transform_odometry(input, output));
  EXPECT_FALSE(output.used_provisional_twist_covariance);
  for (int i = 0; i < 36; ++i) {
    EXPECT_TRUE(std::isfinite(output.pose_covariance.data()[i]));
    EXPECT_TRUE(std::isfinite(output.twist_covariance.data()[i]));
  }
  EXPECT_FALSE(output.pose_covariance.isApprox(input.pose_covariance, 1e-12));
  EXPECT_FALSE(output.twist_covariance.isApprox(input.twist_covariance, 1e-12));
}

TEST(OdomToBaseLinkCore, SuppliesProvisionalZeroTwistCovariance)
{
  auto input = identity_input();
  TransformOutput output;
  ASSERT_TRUE(whill_nav2_bringup::transform_odometry(input, output));
  ASSERT_TRUE(output.used_provisional_twist_covariance);
  EXPECT_DOUBLE_EQ(output.twist_covariance(0, 0), 0.0025);
  EXPECT_DOUBLE_EQ(output.twist_covariance(2, 2), 0.01);
  EXPECT_DOUBLE_EQ(output.twist_covariance(5, 5), 0.0025);
  EXPECT_DOUBLE_EQ(output.twist_covariance(0, 1), 0.0);
}

TEST(OdomToBaseLinkCore, RejectsInvalidInputs)
{
  auto input = identity_input();
  TransformOutput output;
  input.orientation_odom_imu.setZero();
  EXPECT_FALSE(whill_nav2_bringup::transform_odometry(input, output));
  input = identity_input();
  input.linear_velocity_imu.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(whill_nav2_bringup::transform_odometry(input, output));
}
