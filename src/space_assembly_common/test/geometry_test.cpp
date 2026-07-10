#include <cmath>

#include <gtest/gtest.h>

#include <space_assembly_common/math_utils.h>
#include <space_assembly_common/transformations.h>

namespace math_utils = space_assembly_common::math_utils;
namespace transformations = space_assembly_common::transformations;

TEST(MathUtils, NormalizeAngleWrapsToSignedPi) {
  constexpr double kPi = 3.14159265358979323846;
  EXPECT_NEAR(math_utils::normalizeAngle(3.0 * kPi), -kPi, 1.0e-12);
  EXPECT_NEAR(math_utils::normalizeAngle(-3.0 * kPi), -kPi, 1.0e-12);
}

TEST(Transformations,
     ConvertsWorldGeometricTwistToBodyWithoutTranslationCoupling) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  transform.block<3, 1>(0, 3) = Eigen::Vector3d(1.0, 2.0, 3.0);

  space_assembly_common::lie_group::Vector6d world_twist;
  world_twist << 0.2, -0.1, 0.3, 0.4, 0.5, -0.2;

  const auto body_twist =
      transformations::bodyGeometricTwistFromWorld(transform, world_twist);
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  EXPECT_TRUE(body_twist.head<3>().isApprox(
      rotation.transpose() * world_twist.head<3>(), 1.0e-12));
  EXPECT_TRUE(body_twist.tail<3>().isApprox(
      rotation.transpose() * world_twist.tail<3>(), 1.0e-12));
  EXPECT_TRUE(
      transformations::worldGeometricTwistFromBody(transform, body_twist)
          .isApprox(world_twist, 1.0e-12));
}

TEST(Transformations, ConvertsBodyGeometricAccelerationToWorld) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY()).toRotationMatrix();
  transform.block<3, 1>(0, 3) = Eigen::Vector3d(0.7, -0.2, 0.5);

  space_assembly_common::lie_group::Vector6d body_twist;
  body_twist << 0.3, -0.2, 0.1, 0.4, 0.1, -0.3;
  space_assembly_common::lie_group::Vector6d body_acceleration;
  body_acceleration << 0.5, -0.4, 0.2, -0.1, 0.3, 0.6;

  const auto world_acceleration =
      transformations::worldGeometricAccelerationFromBody(transform, body_twist,
                                                          body_acceleration);
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  const Eigen::Vector3d expected_linear =
      rotation * (body_acceleration.head<3>() +
                  body_twist.tail<3>().cross(body_twist.head<3>()));
  const Eigen::Vector3d expected_angular =
      rotation * body_acceleration.tail<3>();

  EXPECT_TRUE(world_acceleration.head<3>().isApprox(expected_linear, 1.0e-12));
  EXPECT_TRUE(world_acceleration.tail<3>().isApprox(expected_angular, 1.0e-12));
}

TEST(Transformations, UsesZyxRollPitchYawConvention) {
  const Eigen::Vector3d expected(0.2, -0.3, 0.4);
  const Eigen::Matrix3d rotation =
      (Eigen::AngleAxisd(expected.z(), Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(expected.y(), Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(expected.x(), Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  EXPECT_TRUE(
      transformations::rollPitchYawZyx(rotation).isApprox(expected, 1.0e-12));
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
