#include <cmath>
#include <limits>
#include <type_traits>
#include <utility>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <space_assembly_control/impedance_input_builder.h>

namespace control = space_assembly_control;

namespace {

Eigen::Matrix3d rotation(const Eigen::Vector3d &axis, const double angle) {
  return Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
}

control::math::Matrix6d taskRotation(const Eigen::Matrix3d &rotation_matrix) {
  control::math::Matrix6d result = control::math::Matrix6d::Zero();
  result.topLeftCorner<3, 3>() = rotation_matrix;
  result.bottomRightCorner<3, 3>() = rotation_matrix;
  return result;
}

control::math::ModelData validModel() {
  control::math::ModelData model;
  model.q = control::math::Vector7d::LinSpaced(7, -0.3, 0.3);
  model.dq = control::math::Vector7d::LinSpaced(7, 0.1, 0.7);
  model.coriolis = control::math::Vector7d::Constant(0.25);
  model.tau_ext = control::math::Vector7d::Constant(-0.5);
  model.tau_commanded = control::math::Vector7d::Constant(0.75);
  model.mass.diagonal() << 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0;
  for (Eigen::Index row = 0; row < model.jacobian.rows(); ++row) {
    for (Eigen::Index column = 0; column < model.jacobian.cols(); ++column) {
      model.jacobian(row, column) =
          0.01 * static_cast<double>(1 + row * model.jacobian.cols() + column);
      model.body_jacobian(row, column) = -model.jacobian(row, column);
    }
  }
  model.transform.topLeftCorner<3, 3>() =
      rotation(Eigen::Vector3d(1.0, -2.0, 0.5), 0.61);
  model.transform.topRightCorner<3, 1>() << 0.2, -0.1, 0.4;
  model.twist << 0.1, 0.2, 0.3, -0.1, -0.2, -0.3;
  model.body_twist << -0.3, 0.2, -0.1, 0.3, -0.2, 0.1;
  model.robot_mode_move = true;
  model.has_robot_error = false;
  model.control_command_success_rate = 0.99;
  return model;
}

control::ImpedanceReference validReference() {
  control::ImpedanceReference reference;
  reference.desired_transform.topLeftCorner<3, 3>() =
      rotation(Eigen::Vector3d(-0.25, 0.75, 1.5), -0.83);
  reference.desired_transform.topRightCorner<3, 1>() << 0.4, 0.5, 0.6;
  reference.desired_body_twist << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;
  reference.desired_body_acceleration << -1.0, -2.0, -3.0, -4.0, -5.0,
      -6.0;
  reference.feedforward_wrench_desired_tool << 3.0, -2.0, 1.0, -0.5, 0.25,
      0.75;
  reference.q_nominal = control::math::Vector7d::LinSpaced(7, -0.6, 0.6);
  return reference;
}

control::math::Matrix6d nominalStiffness() {
  control::math::Matrix6d stiffness = control::math::Matrix6d::Zero();
  stiffness.diagonal() << 10.0, 20.0, 30.0, 40.0, 50.0, 60.0;
  stiffness(0, 1) = 1.5;
  stiffness(1, 0) = 1.5;
  stiffness(3, 5) = -0.75;
  stiffness(5, 3) = -0.75;
  return stiffness;
}

control::math::Matrix6d nominalDamping() {
  control::math::Matrix6d damping = control::math::Matrix6d::Zero();
  damping.diagonal() << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;
  damping(0, 2) = -0.2;
  damping(2, 0) = -0.2;
  damping(3, 4) = 0.4;
  damping(4, 3) = 0.4;
  return damping;
}

control::ImpedanceInput sentinelInput() {
  control::ImpedanceInput output;
  output.model.q.setConstant(2.0);
  output.model.dq.setConstant(3.0);
  output.model.coriolis.setConstant(5.0);
  output.model.tau_ext.setConstant(7.0);
  output.model.tau_commanded.setConstant(11.0);
  output.model.mass.setConstant(13.0);
  output.model.jacobian.setConstant(17.0);
  output.model.body_jacobian.setConstant(19.0);
  output.model.transform.setConstant(23.0);
  output.model.twist.setConstant(29.0);
  output.model.body_twist.setConstant(31.0);
  output.model.robot_mode_move = true;
  output.model.has_robot_error = true;
  output.model.control_command_success_rate = 0.37;
  output.desired_transform.setConstant(41.0);
  output.desired_body_twist.setConstant(43.0);
  output.desired_body_acceleration.setConstant(47.0);
  output.native_stiffness.setConstant(53.0);
  output.native_damping.setConstant(59.0);
  output.native_feedforward_wrench.setConstant(61.0);
  output.q_nominal.setConstant(67.0);
  output.dt = 71.0;
  return output;
}

void expectModelEqual(const control::math::ModelData &actual,
                      const control::math::ModelData &expected) {
  EXPECT_TRUE(actual.q == expected.q);
  EXPECT_TRUE(actual.dq == expected.dq);
  EXPECT_TRUE(actual.coriolis == expected.coriolis);
  EXPECT_TRUE(actual.tau_ext == expected.tau_ext);
  EXPECT_TRUE(actual.tau_commanded == expected.tau_commanded);
  EXPECT_TRUE(actual.mass == expected.mass);
  EXPECT_TRUE(actual.jacobian == expected.jacobian);
  EXPECT_TRUE(actual.body_jacobian == expected.body_jacobian);
  EXPECT_TRUE(actual.transform == expected.transform);
  EXPECT_TRUE(actual.twist == expected.twist);
  EXPECT_TRUE(actual.body_twist == expected.body_twist);
  EXPECT_EQ(actual.robot_mode_move, expected.robot_mode_move);
  EXPECT_EQ(actual.has_robot_error, expected.has_robot_error);
  EXPECT_DOUBLE_EQ(actual.control_command_success_rate,
                   expected.control_command_success_rate);
}

void expectInputEqual(const control::ImpedanceInput &actual,
                      const control::ImpedanceInput &expected) {
  expectModelEqual(actual.model, expected.model);
  EXPECT_TRUE(actual.desired_transform == expected.desired_transform);
  EXPECT_TRUE(actual.desired_body_twist == expected.desired_body_twist);
  EXPECT_TRUE(actual.desired_body_acceleration ==
              expected.desired_body_acceleration);
  EXPECT_TRUE(actual.native_stiffness == expected.native_stiffness);
  EXPECT_TRUE(actual.native_damping == expected.native_damping);
  EXPECT_TRUE(actual.native_feedforward_wrench ==
              expected.native_feedforward_wrench);
  EXPECT_TRUE(actual.q_nominal == expected.q_nominal);
  EXPECT_DOUBLE_EQ(actual.dt, expected.dt);
}

void expectRejectedWithoutMutation(
    const control::math::ModelData &model,
    const control::ImpedanceReference &reference,
    const control::math::Matrix6d &stiffness,
    const control::math::Matrix6d &damping, const double dt,
    const control::ComplianceFrameAdapter &adapter) {
  auto output = sentinelInput();
  const auto before = output;
  EXPECT_FALSE(control::buildImpedanceInput(model, reference, stiffness,
                                            damping, dt, adapter, &output));
  expectInputEqual(output, before);
}

void expectCombination(const control::ControllerType type,
                       const control::ComplianceFrame frame,
                       const control::math::Matrix6d &gain_rotation,
                       const control::math::Matrix6d &wrench_rotation) {
  const auto model = validModel();
  const auto reference = validReference();
  const auto stiffness = nominalStiffness();
  const auto damping = nominalDamping();
  const control::ComplianceFrameAdapter adapter(type, frame);
  control::ImpedanceInput output;

  ASSERT_TRUE(control::buildImpedanceInput(model, reference, stiffness, damping,
                                           0.001, adapter, &output));
  expectModelEqual(output.model, model);
  EXPECT_TRUE(output.desired_transform == reference.desired_transform);
  EXPECT_TRUE(output.desired_body_twist == reference.desired_body_twist);
  EXPECT_TRUE(output.desired_body_acceleration ==
              reference.desired_body_acceleration);
  EXPECT_TRUE(output.q_nominal == reference.q_nominal);
  EXPECT_TRUE(output.native_stiffness.isApprox(
      gain_rotation * stiffness * gain_rotation.transpose(), 1.0e-12));
  EXPECT_TRUE(output.native_damping.isApprox(
      gain_rotation * damping * gain_rotation.transpose(), 1.0e-12));
  EXPECT_TRUE(output.native_feedforward_wrench.isApprox(
      wrench_rotation * reference.feedforward_wrench_desired_tool, 1.0e-12));
  EXPECT_DOUBLE_EQ(output.dt, 0.001);
}

template <typename T, typename = void>
struct HasNativeApparentInertia : std::false_type {};

template <typename T>
struct HasNativeApparentInertia<
    T, std::void_t<decltype(std::declval<T &>().native_apparent_inertia)>>
    : std::true_type {};

static_assert(!HasNativeApparentInertia<control::ImpedanceReference>::value,
              "apparent inertia must remain outside the builder API");
static_assert(noexcept(control::buildImpedanceInput(
    std::declval<const control::math::ModelData &>(),
    std::declval<const control::ImpedanceReference &>(),
    std::declval<const control::math::Matrix6d &>(),
    std::declval<const control::math::Matrix6d &>(), 0.001,
    std::declval<const control::ComplianceFrameAdapter &>(), nullptr)));

} // namespace

TEST(ImpedanceInputBuilder, CoversAllControllerAndComplianceFrameCombinations) {
  const auto model = validModel();
  const auto reference = validReference();
  const auto current_rotation = model.transform.topLeftCorner<3, 3>();
  const auto desired_rotation =
      reference.desired_transform.topLeftCorner<3, 3>();
  const auto desired_in_current = current_rotation.transpose() * desired_rotation;

  expectCombination(control::ControllerType::kClassicalImpedance,
                    control::ComplianceFrame::kBase,
                    control::math::Matrix6d::Identity(),
                    taskRotation(desired_rotation));
  expectCombination(control::ControllerType::kClassicalImpedance,
                    control::ComplianceFrame::kTool,
                    taskRotation(desired_rotation),
                    taskRotation(desired_rotation));
  expectCombination(control::ControllerType::kSe3Impedance,
                    control::ComplianceFrame::kBase,
                    taskRotation(current_rotation.transpose()),
                    taskRotation(desired_in_current));
  expectCombination(control::ControllerType::kSe3Impedance,
                    control::ComplianceFrame::kTool,
                    taskRotation(desired_in_current),
                    taskRotation(desired_in_current));
}

TEST(ImpedanceInputBuilder, WrenchMappingIgnoresComplianceFrameChoice) {
  const auto model = validModel();
  const auto reference = validReference();
  for (const auto type : {control::ControllerType::kClassicalImpedance,
                          control::ControllerType::kSe3Impedance}) {
    control::ImpedanceInput base_output;
    control::ImpedanceInput tool_output;
    ASSERT_TRUE(control::buildImpedanceInput(
        model, reference, nominalStiffness(), nominalDamping(), 0.001,
        control::ComplianceFrameAdapter(type, control::ComplianceFrame::kBase),
        &base_output));
    ASSERT_TRUE(control::buildImpedanceInput(
        model, reference, nominalStiffness(), nominalDamping(), 0.001,
        control::ComplianceFrameAdapter(type, control::ComplianceFrame::kTool),
        &tool_output));
    EXPECT_TRUE(base_output.native_feedforward_wrench.isApprox(
        tool_output.native_feedforward_wrench, 1.0e-12));
  }
}

TEST(ImpedanceInputBuilder, RejectsNullOutput) {
  const auto model = validModel();
  const auto reference = validReference();
  const control::ComplianceFrameAdapter adapter(
      control::ControllerType::kClassicalImpedance,
      control::ComplianceFrame::kBase);
  EXPECT_FALSE(control::buildImpedanceInput(
      model, reference, nominalStiffness(), nominalDamping(), 0.001, adapter,
      nullptr));
}

TEST(ImpedanceInputBuilder, RejectsEveryNonFiniteModelFieldTransactionally) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto reference = validReference();
  const auto stiffness = nominalStiffness();
  const auto damping = nominalDamping();
  const control::ComplianceFrameAdapter adapter(
      control::ControllerType::kSe3Impedance,
      control::ComplianceFrame::kTool);
  auto reject = [&](const control::math::ModelData &model) {
    expectRejectedWithoutMutation(model, reference, stiffness, damping, 0.001,
                                  adapter);
  };

  auto model = validModel();
  model.q[0] = nan;
  reject(model);
  model = validModel();
  model.dq[0] = nan;
  reject(model);
  model = validModel();
  model.coriolis[0] = nan;
  reject(model);
  model = validModel();
  model.tau_ext[0] = nan;
  reject(model);
  model = validModel();
  model.tau_commanded[0] = nan;
  reject(model);
  model = validModel();
  model.mass(0, 0) = nan;
  reject(model);
  model = validModel();
  model.jacobian(0, 0) = nan;
  reject(model);
  model = validModel();
  model.body_jacobian(0, 0) = nan;
  reject(model);
  model = validModel();
  model.transform(0, 3) = nan;
  reject(model);
  model = validModel();
  model.twist[0] = nan;
  reject(model);
  model = validModel();
  model.body_twist[0] = nan;
  reject(model);
  model = validModel();
  model.control_command_success_rate = nan;
  reject(model);
}

TEST(ImpedanceInputBuilder, RejectsInvalidReferenceGainsAndPeriodTransactionally) {
  const double infinity = std::numeric_limits<double>::infinity();
  const auto model = validModel();
  const auto stiffness = nominalStiffness();
  const auto damping = nominalDamping();
  const control::ComplianceFrameAdapter adapter(
      control::ControllerType::kSe3Impedance,
      control::ComplianceFrame::kTool);

  auto reference = validReference();
  reference.desired_transform(0, 3) = infinity;
  expectRejectedWithoutMutation(model, reference, stiffness, damping, 0.001,
                                adapter);
  reference = validReference();
  reference.desired_body_twist[0] = infinity;
  expectRejectedWithoutMutation(model, reference, stiffness, damping, 0.001,
                                adapter);
  reference = validReference();
  reference.desired_body_acceleration[0] = infinity;
  expectRejectedWithoutMutation(model, reference, stiffness, damping, 0.001,
                                adapter);
  reference = validReference();
  reference.feedforward_wrench_desired_tool[0] = infinity;
  expectRejectedWithoutMutation(model, reference, stiffness, damping, 0.001,
                                adapter);
  reference = validReference();
  reference.q_nominal[0] = infinity;
  expectRejectedWithoutMutation(model, reference, stiffness, damping, 0.001,
                                adapter);

  auto invalid_stiffness = stiffness;
  invalid_stiffness(0, 0) = infinity;
  expectRejectedWithoutMutation(model, validReference(), invalid_stiffness,
                                damping, 0.001, adapter);
  auto invalid_damping = damping;
  invalid_damping(0, 0) = infinity;
  expectRejectedWithoutMutation(model, validReference(), stiffness,
                                invalid_damping, 0.001, adapter);
  for (const double invalid_dt :
       {0.0, -0.001, infinity,
        std::numeric_limits<double>::quiet_NaN()}) {
    expectRejectedWithoutMutation(model, validReference(), stiffness, damping,
                                  invalid_dt, adapter);
  }
}

TEST(ImpedanceInputBuilder, RejectsInvalidCurrentAndDesiredRotations) {
  const auto stiffness = nominalStiffness();
  const auto damping = nominalDamping();
  const control::ComplianceFrameAdapter adapter(
      control::ControllerType::kSe3Impedance,
      control::ComplianceFrame::kTool);

  auto model = validModel();
  model.transform.topLeftCorner<3, 3>() =
      Eigen::Vector3d(-1.0, 1.0, 1.0).asDiagonal();
  expectRejectedWithoutMutation(model, validReference(), stiffness, damping,
                                0.001, adapter);
  model = validModel();
  model.transform(0, 0) *= 1.01;
  expectRejectedWithoutMutation(model, validReference(), stiffness, damping,
                                0.001, adapter);

  auto reference = validReference();
  reference.desired_transform.topLeftCorner<3, 3>() =
      Eigen::Vector3d(1.0, -1.0, 1.0).asDiagonal();
  expectRejectedWithoutMutation(validModel(), reference, stiffness, damping,
                                0.001, adapter);
  reference = validReference();
  reference.desired_transform(0, 1) += 0.01;
  expectRejectedWithoutMutation(validModel(), reference, stiffness, damping,
                                0.001, adapter);
}

TEST(ImpedanceInputBuilder, AdapterFailureLeavesOutputUnchanged) {
  expectRejectedWithoutMutation(
      validModel(), validReference(), nominalStiffness(), nominalDamping(),
      0.001,
      control::ComplianceFrameAdapter(
          static_cast<control::ControllerType>(255),
          control::ComplianceFrame::kBase));
}

TEST(ImpedanceInputBuilder, TenThousandCyclesDoNotAllocateEigenHeap) {
  const auto model = validModel();
  const auto reference = validReference();
  const auto stiffness = nominalStiffness();
  const auto damping = nominalDamping();
  const control::ComplianceFrameAdapter adapter(
      control::ControllerType::kSe3Impedance,
      control::ComplianceFrame::kTool);
  control::ImpedanceInput output;
  bool succeeded = true;

  Eigen::internal::set_is_malloc_allowed(false);
  for (int cycle = 0; cycle < 10000; ++cycle) {
    succeeded = control::buildImpedanceInput(
                    model, reference, stiffness, damping, 0.001, adapter,
                    &output) &&
                succeeded;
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
