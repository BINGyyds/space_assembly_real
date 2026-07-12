#include <memory>
#include <string>

#include <gtest/gtest.h>

#include <space_assembly_control/impedance_algorithm_factory.h>
#include <space_assembly_control/impedance_input_builder.h>

namespace control = space_assembly_control;

namespace {

control::math::ModelData validModel() {
  control::math::ModelData model;
  model.mass.setIdentity();
  model.jacobian.leftCols<6>().setIdentity();
  model.body_jacobian.leftCols<6>().setIdentity();
  model.robot_mode_move = true;
  model.control_command_success_rate = 1.0;
  return model;
}

control::ImpedanceReference validReference() {
  control::ImpedanceReference reference;
  reference.feedforward_wrench_desired_tool << 0.1, -0.2, 0.3, -0.4, 0.5,
      -0.6;
  return reference;
}

control::AlgorithmProfile profileFor(const control::ControllerType type) {
  control::AlgorithmProfile profile;
  profile.controller_type = type;
  profile.nominal_stiffness.diagonal() << 10.0, 20.0, 30.0, 4.0, 5.0, 6.0;
  profile.nominal_damping.diagonal() << 2.0, 3.0, 4.0, 0.5, 0.6, 0.7;
  profile.native_apparent_inertia.diagonal() << 1.0, 1.5, 2.0, 0.1, 0.2,
      0.3;
  profile.classical_config.jacobian_dot_cutoff_hz = 1.0e12;
  profile.se3_config.native_apparent_inertia =
      profile.native_apparent_inertia;
  profile.se3_config.jacobian_dot_cutoff_hz = 1.0e12;
  return profile;
}

std::unique_ptr<control::ImpedanceAlgorithm>
makeSelected(const control::ControllerType type) {
  std::string detail;
  auto algorithm = control::makeImpedanceAlgorithm(profileFor(type), &detail);
  EXPECT_NE(algorithm, nullptr) << detail;
  return algorithm;
}

} // namespace

TEST(ControllerStrategyIntegration,
     ResetMakesFirstSelectedAlgorithmCycleHaveZeroJacobianHistory) {
  for (const auto type : {control::ControllerType::kClassicalImpedance,
                          control::ControllerType::kSe3Impedance}) {
    auto algorithm = makeSelected(type);
    ASSERT_NE(algorithm, nullptr);
    auto model = validModel();
    const auto reference = validReference();
    const auto profile = profileFor(type);
    const control::ComplianceFrameAdapter adapter(
        type, control::ComplianceFrame::kBase);
    control::ImpedanceInput input;
    control::ImpedanceOutput output;
    ASSERT_TRUE(control::buildImpedanceInput(
        model, reference, profile.nominal_stiffness,
        profile.nominal_damping, 0.001, adapter, &input));
    ASSERT_TRUE(algorithm->update(input, &output));

    model.jacobian(0, 0) = 1.01;
    model.body_jacobian(0, 0) = 1.01;
    model.dq[0] = 1.0;
    ASSERT_TRUE(control::buildImpedanceInput(
        model, reference, profile.nominal_stiffness,
        profile.nominal_damping, 0.001, adapter, &input));
    ASSERT_TRUE(algorithm->update(input, &output));
    EXPECT_GT(output.jacobian_dot_q_dot.norm(), 0.0);

    algorithm->reset();
    ASSERT_TRUE(algorithm->update(input, &output));
    EXPECT_TRUE(output.jacobian_dot_q_dot.isZero(0.0));
  }
}

TEST(ControllerStrategyIntegration,
     FourSelectedStrategiesExecuteTenThousandCyclesWithoutEigenAllocation) {
  for (const auto type : {control::ControllerType::kClassicalImpedance,
                          control::ControllerType::kSe3Impedance}) {
    for (const auto frame : {control::ComplianceFrame::kBase,
                             control::ComplianceFrame::kTool}) {
      auto algorithm = makeSelected(type);
      ASSERT_NE(algorithm, nullptr);
      const auto model = validModel();
      const auto reference = validReference();
      const auto profile = profileFor(type);
      const control::ComplianceFrameAdapter adapter(type, frame);
      control::ImpedanceInput input;
      control::ImpedanceOutput output;
      bool succeeded = true;

      Eigen::internal::set_is_malloc_allowed(false);
      for (int cycle = 0; cycle < 10000; ++cycle) {
        succeeded = control::buildImpedanceInput(
                        model, reference, profile.nominal_stiffness,
                        profile.nominal_damping, 0.001, adapter, &input) &&
                    algorithm->update(input, &output) && succeeded;
      }
      Eigen::internal::set_is_malloc_allowed(true);

      EXPECT_TRUE(succeeded);
      EXPECT_TRUE(output.torque.allFinite());
    }
  }
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
