#include <cmath>
#include <limits>
#include <type_traits>

#include <gtest/gtest.h>

#include <space_assembly_control/compliance_frame_adapter.h>

namespace control = space_assembly_control;

namespace {

constexpr double kPi = 3.14159265358979323846;

Eigen::Matrix3d rotationZ(double angle) {
  const double cosine = std::cos(angle);
  const double sine = std::sin(angle);
  Eigen::Matrix3d rotation;
  rotation << cosine, -sine, 0.0, sine, cosine, 0.0, 0.0, 0.0, 1.0;
  return rotation;
}

control::math::Matrix6d taskRotation(const Eigen::Matrix3d &rotation) {
  control::math::Matrix6d result = control::math::Matrix6d::Zero();
  result.topLeftCorner<3, 3>() = rotation;
  result.bottomRightCorner<3, 3>() = rotation;
  return result;
}

control::ComplianceFrameInput validInput() {
  control::ComplianceFrameInput input;
  input.current_rotation_base_tcp = rotationZ(kPi / 6.0);
  input.desired_rotation_base_tcp = rotationZ(kPi / 2.0);
  input.nominal_stiffness.diagonal() << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;
  input.nominal_damping.diagonal() << 7.0, 8.0, 9.0, 10.0, 11.0, 12.0;
  input.feedforward_wrench_desired_tool << 1.0, -2.0, 3.0, -4.0, 5.0,
      -6.0;
  return input;
}

void expectAdapted(
    control::ControllerType controller_type,
    control::ComplianceFrame compliance_frame,
    const control::math::Matrix6d &gain_rotation,
    const control::math::Matrix6d &wrench_rotation) {
  const control::ComplianceFrameInput input = validInput();
  control::ComplianceFrameOutput output;
  const control::ComplianceFrameAdapter adapter(controller_type,
                                                 compliance_frame);

  ASSERT_TRUE(adapter.adapt(input, &output));
  EXPECT_TRUE(output.native_stiffness.isApprox(
      gain_rotation * input.nominal_stiffness * gain_rotation.transpose(),
      1.0e-12));
  EXPECT_TRUE(output.native_damping.isApprox(
      gain_rotation * input.nominal_damping * gain_rotation.transpose(),
      1.0e-12));
  EXPECT_TRUE(output.native_feedforward_wrench.isApprox(
      wrench_rotation * input.feedforward_wrench_desired_tool, 1.0e-12));
}

} // namespace

TEST(ComplianceFrameAdapter, ClassicalBaseKeepsGainsAndRotatesWrench) {
  const auto input = validInput();
  expectAdapted(control::ControllerType::kClassicalImpedance,
                control::ComplianceFrame::kBase,
                control::math::Matrix6d::Identity(),
                taskRotation(input.desired_rotation_base_tcp));
}

TEST(ComplianceFrameAdapter, ClassicalToolUsesDesiredToolAxes) {
  const auto input = validInput();
  const auto desired = taskRotation(input.desired_rotation_base_tcp);
  expectAdapted(control::ControllerType::kClassicalImpedance,
                control::ComplianceFrame::kTool, desired, desired);
}

TEST(ComplianceFrameAdapter, Se3BaseConvertsBaseGainsToCurrentBody) {
  const auto input = validInput();
  expectAdapted(
      control::ControllerType::kSe3Impedance, control::ComplianceFrame::kBase,
      taskRotation(input.current_rotation_base_tcp.transpose()),
      taskRotation(input.current_rotation_base_tcp.transpose() *
                   input.desired_rotation_base_tcp));
}

TEST(ComplianceFrameAdapter, Se3ToolUsesDesiredRelativeToCurrentAxes) {
  const auto input = validInput();
  const auto desired_in_current = taskRotation(
      input.current_rotation_base_tcp.transpose() *
      input.desired_rotation_base_tcp);
  expectAdapted(control::ControllerType::kSe3Impedance,
                control::ComplianceFrame::kTool, desired_in_current,
                desired_in_current);
}

TEST(ComplianceFrameAdapter, KnownAxisMappingsFixRotationDirection) {
  auto input = validInput();
  input.feedforward_wrench_desired_tool << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0;

  control::ComplianceFrameOutput classical;
  ASSERT_TRUE(control::ComplianceFrameAdapter(
                  control::ControllerType::kClassicalImpedance,
                  control::ComplianceFrame::kTool)
                  .adapt(input, &classical));
  control::math::Vector6d expected_classical_wrench =
      control::math::Vector6d::Zero();
  expected_classical_wrench[1] = 1.0;
  EXPECT_TRUE(classical.native_feedforward_wrench.isApprox(
      expected_classical_wrench, 1.0e-12));
  control::math::Matrix6d expected_classical_stiffness =
      control::math::Matrix6d::Zero();
  expected_classical_stiffness.diagonal() << 2.0, 1.0, 3.0, 5.0, 4.0, 6.0;
  EXPECT_TRUE(classical.native_stiffness.isApprox(
      expected_classical_stiffness, 1.0e-12));

  control::ComplianceFrameOutput se3;
  ASSERT_TRUE(control::ComplianceFrameAdapter(
                  control::ControllerType::kSe3Impedance,
                  control::ComplianceFrame::kTool)
                  .adapt(input, &se3));
  control::math::Vector6d expected_se3_wrench =
      control::math::Vector6d::Zero();
  expected_se3_wrench[0] = 0.5;
  expected_se3_wrench[1] = std::sqrt(3.0) / 2.0;
  EXPECT_TRUE(se3.native_feedforward_wrench.isApprox(expected_se3_wrench,
                                                      1.0e-12));
}

TEST(ComplianceFrameAdapter, WrenchDoesNotDependOnComplianceFrameChoice) {
  const auto input = validInput();
  for (const auto type : {control::ControllerType::kClassicalImpedance,
                          control::ControllerType::kSe3Impedance}) {
    control::ComplianceFrameOutput base;
    control::ComplianceFrameOutput tool;
    ASSERT_TRUE(control::ComplianceFrameAdapter(type,
                                                control::ComplianceFrame::kBase)
                    .adapt(input, &base));
    ASSERT_TRUE(control::ComplianceFrameAdapter(type,
                                                control::ComplianceFrame::kTool)
                    .adapt(input, &tool));
    EXPECT_TRUE(base.native_feedforward_wrench.isApprox(
        tool.native_feedforward_wrench, 1.0e-12));
  }
}

TEST(ComplianceFrameAdapter, RotationDoesNotCreateMomentFromPureForce) {
  auto input = validInput();
  input.feedforward_wrench_desired_tool << 1.0, 2.0, 3.0, 0.0, 0.0, 0.0;
  for (const auto type : {control::ControllerType::kClassicalImpedance,
                          control::ControllerType::kSe3Impedance}) {
    for (const auto frame : {control::ComplianceFrame::kBase,
                             control::ComplianceFrame::kTool}) {
      control::ComplianceFrameOutput output;
      ASSERT_TRUE(
          control::ComplianceFrameAdapter(type, frame).adapt(input, &output));
      EXPECT_TRUE(output.native_feedforward_wrench.tail<3>().isZero(1.0e-12));
    }
  }
}

TEST(ComplianceFrameAdapter, IsotropicGainsAreFrameInvariant) {
  auto input = validInput();
  input.nominal_stiffness.setZero();
  input.nominal_stiffness.diagonal() << 3.0, 3.0, 3.0, 5.0, 5.0, 5.0;
  input.nominal_damping.setZero();
  input.nominal_damping.diagonal() << 7.0, 7.0, 7.0, 11.0, 11.0, 11.0;

  for (const auto type : {control::ControllerType::kClassicalImpedance,
                          control::ControllerType::kSe3Impedance}) {
    control::ComplianceFrameOutput base;
    control::ComplianceFrameOutput tool;
    ASSERT_TRUE(control::ComplianceFrameAdapter(type,
                                                control::ComplianceFrame::kBase)
                    .adapt(input, &base));
    ASSERT_TRUE(control::ComplianceFrameAdapter(type,
                                                control::ComplianceFrame::kTool)
                    .adapt(input, &tool));
    EXPECT_TRUE(base.native_stiffness.isApprox(tool.native_stiffness, 1.0e-12));
    EXPECT_TRUE(base.native_damping.isApprox(tool.native_damping, 1.0e-12));
  }
}

TEST(ComplianceFrameAdapter, RotationPreservesPowerAndJointTorque) {
  const auto input = validInput();
  control::math::Vector6d source_velocity;
  source_velocity << -0.7, 0.4, 1.3, -1.1, 0.2, 0.8;
  control::math::Matrix6x7d source_jacobian;
  for (Eigen::Index row = 0; row < source_jacobian.rows(); ++row) {
    for (Eigen::Index column = 0; column < source_jacobian.cols(); ++column) {
      source_jacobian(row, column) =
          0.03 * static_cast<double>(1 + row * source_jacobian.cols() + column);
    }
  }

  for (const auto type : {control::ControllerType::kClassicalImpedance,
                          control::ControllerType::kSe3Impedance}) {
    const control::math::Matrix6d rotation =
        type == control::ControllerType::kClassicalImpedance
            ? taskRotation(input.desired_rotation_base_tcp)
            : taskRotation(input.current_rotation_base_tcp.transpose() *
                           input.desired_rotation_base_tcp);
    control::ComplianceFrameOutput output;
    ASSERT_TRUE(control::ComplianceFrameAdapter(type,
                                                control::ComplianceFrame::kTool)
                    .adapt(input, &output));
    const control::math::Vector6d native_velocity = rotation * source_velocity;
    const control::math::Matrix6x7d native_jacobian =
        rotation * source_jacobian;
    EXPECT_NEAR(output.native_feedforward_wrench.dot(native_velocity),
                input.feedforward_wrench_desired_tool.dot(source_velocity),
                1.0e-12);
    EXPECT_TRUE((native_jacobian.transpose() *
                 output.native_feedforward_wrench)
                    .isApprox(source_jacobian.transpose() *
                                  input.feedforward_wrench_desired_tool,
                              1.0e-12));
  }
}

TEST(ComplianceFrameAdapter, RejectsNullOutputAndInvalidEnums) {
  const auto input = validInput();
  EXPECT_FALSE(control::ComplianceFrameAdapter(
                   control::ControllerType::kClassicalImpedance,
                   control::ComplianceFrame::kBase)
                   .adapt(input, nullptr));

  control::ComplianceFrameOutput output;
  EXPECT_FALSE(control::ComplianceFrameAdapter(
                   static_cast<control::ControllerType>(255),
                   control::ComplianceFrame::kBase)
                   .adapt(input, &output));
  EXPECT_FALSE(control::ComplianceFrameAdapter(
                   control::ControllerType::kClassicalImpedance,
                   static_cast<control::ComplianceFrame>(255))
                   .adapt(input, &output));
}

TEST(ComplianceFrameAdapter, RejectsInvalidRotationsWithoutPartialOutput) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const control::ComplianceFrameAdapter adapter(
      control::ControllerType::kSe3Impedance,
      control::ComplianceFrame::kTool);

  for (int case_index = 0; case_index < 4; ++case_index) {
    auto input = validInput();
    if (case_index == 0) {
      input.current_rotation_base_tcp(0, 0) = nan;
    } else if (case_index == 1) {
      input.desired_rotation_base_tcp(0, 1) = 0.2;
    } else if (case_index == 2) {
      input.current_rotation_base_tcp =
          (Eigen::Vector3d(-1.0, 1.0, 1.0)).asDiagonal();
    } else {
      input.desired_rotation_base_tcp *= 1.01;
    }
    control::ComplianceFrameOutput output;
    output.native_stiffness.setConstant(17.0);
    output.native_damping.setConstant(19.0);
    output.native_feedforward_wrench.setConstant(23.0);
    const auto before = output;
    EXPECT_FALSE(adapter.adapt(input, &output));
    EXPECT_TRUE(output.native_stiffness == before.native_stiffness);
    EXPECT_TRUE(output.native_damping == before.native_damping);
    EXPECT_TRUE(output.native_feedforward_wrench ==
                before.native_feedforward_wrench);
  }
}

TEST(ComplianceFrameAdapter, RejectsEveryNonFinitePayload) {
  const double infinity = std::numeric_limits<double>::infinity();
  const control::ComplianceFrameAdapter adapter(
      control::ControllerType::kClassicalImpedance,
      control::ComplianceFrame::kBase);
  control::ComplianceFrameOutput output;

  auto input = validInput();
  input.nominal_stiffness(0, 0) = infinity;
  EXPECT_FALSE(adapter.adapt(input, &output));
  input = validInput();
  input.nominal_damping(1, 1) = infinity;
  EXPECT_FALSE(adapter.adapt(input, &output));
  input = validInput();
  input.feedforward_wrench_desired_tool[2] = infinity;
  EXPECT_FALSE(adapter.adapt(input, &output));
}

TEST(ComplianceFrameAdapter,
     RejectsFiniteInputOverflowWithoutPartialOutput) {
  control::ComplianceFrameInput input = validInput();
  input.current_rotation_base_tcp.setIdentity();
  input.desired_rotation_base_tcp = rotationZ(kPi / 3.0);
  input.nominal_stiffness.setConstant(std::numeric_limits<double>::max());
  ASSERT_TRUE(input.nominal_stiffness.allFinite());

  control::ComplianceFrameOutput output;
  output.native_stiffness.setConstant(17.0);
  output.native_damping.setConstant(19.0);
  output.native_feedforward_wrench.setConstant(23.0);
  const control::ComplianceFrameOutput before = output;

  EXPECT_FALSE(control::ComplianceFrameAdapter(
                   control::ControllerType::kClassicalImpedance,
                   control::ComplianceFrame::kTool)
                   .adapt(input, &output));
  EXPECT_TRUE(output.native_stiffness == before.native_stiffness);
  EXPECT_TRUE(output.native_damping == before.native_damping);
  EXPECT_TRUE(output.native_feedforward_wrench ==
              before.native_feedforward_wrench);
}

TEST(ComplianceFrameAdapter, PublicContractIsFixedSizeAndNoexcept) {
  static_assert(control::math::Matrix6d::RowsAtCompileTime == 6);
  static_assert(control::math::Matrix6d::ColsAtCompileTime == 6);
  static_assert(control::math::Vector6d::RowsAtCompileTime == 6);
  static_assert(noexcept(control::ComplianceFrameAdapter(
      control::ControllerType::kClassicalImpedance,
      control::ComplianceFrame::kBase)));

  const auto input = validInput();
  control::ComplianceFrameOutput output;
  const control::ComplianceFrameAdapter adapter(
      control::ControllerType::kClassicalImpedance,
      control::ComplianceFrame::kBase);
  static_assert(noexcept(adapter.adapt(input, &output)));
  SUCCEED();
}

TEST(ComplianceFrameAdapter, TenThousandCyclesDoNotAllocateEigenHeap) {
  const auto input = validInput();
  control::ComplianceFrameOutput output;
  const control::ComplianceFrameAdapter adapter(
      control::ControllerType::kSe3Impedance,
      control::ComplianceFrame::kTool);
  bool succeeded = true;

  Eigen::internal::set_is_malloc_allowed(false);
  for (int cycle = 0; cycle < 10000; ++cycle) {
    succeeded = adapter.adapt(input, &output) && succeeded;
  }
  Eigen::internal::set_is_malloc_allowed(true);

  EXPECT_TRUE(succeeded);
  EXPECT_TRUE(output.native_stiffness.allFinite());
  EXPECT_TRUE(output.native_damping.allFinite());
  EXPECT_TRUE(output.native_feedforward_wrench.allFinite());
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
