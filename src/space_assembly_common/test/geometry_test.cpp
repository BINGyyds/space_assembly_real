#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include <space_assembly_common/math_utils.h>
#include <space_assembly_common/transformations.h>

namespace math_utils = space_assembly_common::math_utils;
namespace transformations = space_assembly_common::transformations;
namespace lie_group = space_assembly_common::lie_group;

namespace {

constexpr double kDerivativeAbsoluteTolerance = 1.0e-9;
constexpr double kDerivativeRelativeTolerance = 2.0e-7;

double maximumAbsRelativeToleranceRatio(const lie_group::Matrix6d &actual,
                                        const lie_group::Matrix6d &expected) {
  double maximum_ratio = 0.0;
  for (Eigen::Index row = 0; row < actual.rows(); ++row) {
    for (Eigen::Index column = 0; column < actual.cols(); ++column) {
      const double actual_coefficient = actual(row, column);
      const double expected_coefficient = expected(row, column);
      if (!std::isfinite(actual_coefficient) ||
          !std::isfinite(expected_coefficient)) {
        return std::numeric_limits<double>::infinity();
      }
      const double scale =
          std::max(std::abs(actual_coefficient),
                   std::abs(expected_coefficient));
      const double tolerance =
          kDerivativeAbsoluteTolerance + kDerivativeRelativeTolerance * scale;
      maximum_ratio =
          std::max(maximum_ratio,
                   std::abs(actual_coefficient - expected_coefficient) /
                       tolerance);
    }
  }
  return maximum_ratio;
}

void expectDexpDotMatchesCentralDifference(
    const lie_group::Vector6d &tangent,
    const lie_group::Vector6d &tangent_dot) {
  const double h = 1.0e-7 / std::max(1.0, tangent_dot.norm());
  const lie_group::Matrix6d numerical =
      (lie_group::dexpTransform(tangent + h * tangent_dot) -
       lie_group::dexpTransform(tangent - h * tangent_dot)) /
      (2.0 * h);
  const lie_group::Matrix6d analytical =
      lie_group::dexpDotTransform(tangent, tangent_dot);
  ASSERT_TRUE(numerical.allFinite())
      << "non-finite numerical derivative; h=" << h
      << ", rotation norm=" << tangent.tail<3>().norm();
  ASSERT_TRUE(analytical.allFinite())
      << "non-finite analytical derivative; rotation norm="
      << tangent.tail<3>().norm();
  const double maximum_ratio =
      maximumAbsRelativeToleranceRatio(analytical, numerical);
  EXPECT_LE(maximum_ratio, 1.0)
      << "maximum normalized coefficient error; h=" << h
      << ", rotation norm=" << tangent.tail<3>().norm();
}

} // namespace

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

TEST(LieGroupTestInfrastructure,
     DerivativeToleranceRatioRejectsNonFiniteCoefficients) {
  lie_group::Matrix6d actual = lie_group::Matrix6d::Zero();
  lie_group::Matrix6d expected = lie_group::Matrix6d::Zero();
  actual(2, 4) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(std::isinf(maximumAbsRelativeToleranceRatio(actual, expected)));

  actual.setZero();
  expected(1, 3) = std::numeric_limits<double>::infinity();
  EXPECT_TRUE(std::isinf(maximumAbsRelativeToleranceRatio(actual, expected)));
}

TEST(LieGroup, DifferentialMapsMatchPureTranslationAnalyticAnchor) {
  const Eigen::Vector3d translation(0.2, -0.4, 0.7);
  lie_group::Vector6d tangent = lie_group::Vector6d::Zero();
  tangent.head<3>() = translation;

  const lie_group::Matrix6d differential =
      lie_group::dexpTransform(tangent);
  const lie_group::Matrix6d differential_inverse =
      lie_group::dexpInvTransform(tangent);
  const Eigen::Matrix3d expected_coupling =
      0.5 * lie_group::skew(translation);

  ASSERT_TRUE(differential.allFinite());
  EXPECT_TRUE((differential.topLeftCorner<3, 3>().isApprox(
      Eigen::Matrix3d::Identity(), 1.0e-12)));
  EXPECT_TRUE((differential.topRightCorner<3, 3>().isApprox(
      expected_coupling, 1.0e-12)));
  EXPECT_TRUE((differential.bottomLeftCorner<3, 3>().isApprox(
      Eigen::Matrix3d::Zero(), 1.0e-12)));
  EXPECT_TRUE((differential.bottomRightCorner<3, 3>().isApprox(
      Eigen::Matrix3d::Identity(), 1.0e-12)));

  ASSERT_TRUE(differential_inverse.allFinite());
  EXPECT_TRUE((differential_inverse.topLeftCorner<3, 3>().isApprox(
      Eigen::Matrix3d::Identity(), 1.0e-12)));
  EXPECT_TRUE((differential_inverse.topRightCorner<3, 3>().isApprox(
      -expected_coupling, 1.0e-12)));
  EXPECT_TRUE((differential_inverse.bottomLeftCorner<3, 3>().isApprox(
      Eigen::Matrix3d::Zero(), 1.0e-12)));
  EXPECT_TRUE((differential_inverse.bottomRightCorner<3, 3>().isApprox(
      Eigen::Matrix3d::Identity(), 1.0e-12)));
}

TEST(LieGroup, DexpDotMatchesZeroTangentAnalyticAnchor) {
  const lie_group::Vector6d tangent = lie_group::Vector6d::Zero();
  lie_group::Vector6d tangent_dot;
  tangent_dot << -0.3, 0.6, 0.2, 0.4, -0.5, 0.7;

  const lie_group::Matrix6d actual =
      lie_group::dexpDotTransform(tangent, tangent_dot);
  const lie_group::Matrix6d expected =
      0.5 * lie_group::littleAdjoint(tangent_dot);

  ASSERT_TRUE(actual.allFinite());
  EXPECT_TRUE(actual.isApprox(expected, 1.0e-12));
  EXPECT_TRUE((actual.topLeftCorner<3, 3>().isApprox(
      0.5 * lie_group::skew(tangent_dot.tail<3>()), 1.0e-12)));
  EXPECT_TRUE((actual.topRightCorner<3, 3>().isApprox(
      0.5 * lie_group::skew(tangent_dot.head<3>()), 1.0e-12)));
  EXPECT_TRUE((actual.bottomLeftCorner<3, 3>().isApprox(
      Eigen::Matrix3d::Zero(), 1.0e-12)));
  EXPECT_TRUE((actual.bottomRightCorner<3, 3>().isApprox(
      0.5 * lie_group::skew(tangent_dot.tail<3>()), 1.0e-12)));
}

TEST(LieGroup, DifferentialMapsRemainFiniteAndMutuallyInverse) {
  constexpr std::array<double, 7> kAngles{
      0.0, 1.0e-9, 1.0e-7, 1.0e-6, 1.0e-5, 0.999e-3, 1.001e-3};
  constexpr std::array<double, 4> kTranslationComponents{0.0, 1.0e-6, 0.1,
                                                         -0.3};
  const Eigen::Vector3d rotation_direction =
      Eigen::Vector3d(1.0, -2.0, 3.0).normalized();
  lie_group::Vector6d tangent_dot;
  tangent_dot << 0.4, -0.2, 0.1, -0.3, 0.6, -0.5;

  for (const double angle : kAngles) {
    for (const double x : kTranslationComponents) {
      for (const double y : kTranslationComponents) {
        for (const double z : kTranslationComponents) {
          SCOPED_TRACE(::testing::Message()
                       << "angle=" << angle << ", translation=[" << x << ", "
                       << y << ", " << z << "]");
          lie_group::Vector6d tangent;
          tangent << x, y, z, angle * rotation_direction;

          const lie_group::Matrix6d differential =
              lie_group::dexpTransform(tangent);
          const lie_group::Matrix6d differential_inverse =
              lie_group::dexpInvTransform(tangent);
          const lie_group::Matrix6d differential_dot =
              lie_group::dexpDotTransform(tangent, tangent_dot);
          const lie_group::Matrix6d product =
              differential * differential_inverse;

          EXPECT_TRUE(product.isApprox(lie_group::Matrix6d::Identity(),
                                       1.0e-8))
              << "maximum product error="
              << (product - lie_group::Matrix6d::Identity())
                     .cwiseAbs()
                     .maxCoeff();
          EXPECT_TRUE(differential.allFinite());
          EXPECT_TRUE(differential_inverse.allFinite());
          EXPECT_TRUE(differential_dot.allFinite());
        }
      }
    }
  }
}

TEST(LieGroup, DexpDotMatchesDeterministicCentralDifferences) {
  constexpr std::array<double, 8> kAngles{
      0.0,      1.0e-9,   1.0e-7,   1.0e-6,
      1.0e-5,   0.999e-3, 1.001e-3, 0.2};
  const Eigen::Vector3d rotation_direction =
      Eigen::Vector3d(-2.0, 1.0, 4.0).normalized();
  lie_group::Vector6d tangent_dot;
  tangent_dot << -0.2, 0.05, 0.4, 0.3, -0.6, 0.2;

  for (const double angle : kAngles) {
    SCOPED_TRACE(::testing::Message() << "angle=" << angle);
    lie_group::Vector6d tangent;
    tangent << 0.1, -0.3, 1.0e-6, angle * rotation_direction;
    expectDexpDotMatchesCentralDifference(tangent, tangent_dot);
  }
}

TEST(LieGroup, DexpDotMatchesSeededRandomCentralDifferences) {
  constexpr std::uint32_t kSeed = 0x5E3D1FFU;
  std::mt19937 generator(kSeed);
  std::uniform_real_distribution<double> component_distribution(-1.0, 1.0);
  std::uniform_real_distribution<double> translation_distribution(-0.5, 0.5);
  std::uniform_real_distribution<double> small_angle_distribution(0.0,
                                                                  1.5e-3);
  std::uniform_real_distribution<double> general_angle_distribution(0.2,
                                                                    1.0);

  for (int sample = 0; sample < 64; ++sample) {
    SCOPED_TRACE(::testing::Message() << "seed=" << kSeed
                                     << ", sample=" << sample);
    Eigen::Vector3d rotation_direction(
        component_distribution(generator), component_distribution(generator),
        component_distribution(generator));
    if (rotation_direction.norm() < 1.0e-12) {
      rotation_direction = Eigen::Vector3d::UnitX();
    } else {
      rotation_direction.normalize();
    }
    const double angle = sample < 32 ? small_angle_distribution(generator)
                                     : general_angle_distribution(generator);

    lie_group::Vector6d tangent;
    tangent << translation_distribution(generator),
        translation_distribution(generator), translation_distribution(generator),
        angle * rotation_direction;
    lie_group::Vector6d tangent_dot;
    for (Eigen::Index index = 0; index < tangent_dot.size(); ++index) {
      tangent_dot[index] = component_distribution(generator);
    }
    expectDexpDotMatchesCentralDifference(tangent, tangent_dot);
  }
}

TEST(LieGroup, SmallAngleSeriesJoinsClosedFormContinuously) {
  constexpr double kBranchAngle = 1.0e-3;
  constexpr double kRelativeOffset = 1.0e-8;
  constexpr double kContinuityTolerance = 1.0e-8;
  const Eigen::Vector3d rotation_direction =
      Eigen::Vector3d(2.0, -1.0, 3.0).normalized();
  lie_group::Vector6d below;
  below << 0.1, -0.3, 1.0e-6,
      kBranchAngle * (1.0 - kRelativeOffset) * rotation_direction;
  lie_group::Vector6d above = below;
  above.tail<3>() =
      kBranchAngle * (1.0 + kRelativeOffset) * rotation_direction;
  lie_group::Vector6d tangent_dot;
  tangent_dot << -0.4, 0.2, 0.7, 0.3, -0.6, 0.5;

  const lie_group::Matrix6d differential_below =
      lie_group::dexpTransform(below);
  const lie_group::Matrix6d differential_above =
      lie_group::dexpTransform(above);
  const lie_group::Matrix6d inverse_below =
      lie_group::dexpInvTransform(below);
  const lie_group::Matrix6d inverse_above =
      lie_group::dexpInvTransform(above);
  const lie_group::Matrix6d derivative_below =
      lie_group::dexpDotTransform(below, tangent_dot);
  const lie_group::Matrix6d derivative_above =
      lie_group::dexpDotTransform(above, tangent_dot);

  ASSERT_TRUE(differential_below.allFinite());
  ASSERT_TRUE(differential_above.allFinite());
  ASSERT_TRUE(inverse_below.allFinite());
  ASSERT_TRUE(inverse_above.allFinite());
  ASSERT_TRUE(derivative_below.allFinite());
  ASSERT_TRUE(derivative_above.allFinite());

  EXPECT_LE((differential_below - differential_above)
                .cwiseAbs()
                .maxCoeff(),
            kContinuityTolerance);
  EXPECT_LE((inverse_below - inverse_above).cwiseAbs().maxCoeff(),
            kContinuityTolerance);
  EXPECT_LE((derivative_below - derivative_above).cwiseAbs().maxCoeff(),
            kContinuityTolerance);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
