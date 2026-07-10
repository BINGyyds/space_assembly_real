#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <space_assembly_sensor/ft_sensor_calibration.h>

namespace sensor = space_assembly_sensor;

TEST(FtSensorCalibration, RecoversSyntheticMassCenterOfMassAndBias) {
  sensor::FtSensorCalibrationConfig config;
  constexpr double kMass = 0.75;
  const Eigen::Vector3d center_of_mass(0.01, -0.02, 0.08);
  const Eigen::Vector3d force_bias(0.3, -0.2, 0.1);
  const Eigen::Vector3d torque_bias(0.02, -0.03, 0.01);

  const std::vector<Eigen::Matrix3d> rotations = {
      Eigen::Matrix3d::Identity(),
      Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitX()).toRotationMatrix(),
      Eigen::AngleAxisd(-0.8, Eigen::Vector3d::UnitX()).toRotationMatrix(),
      Eigen::AngleAxisd(0.9, Eigen::Vector3d::UnitY()).toRotationMatrix(),
      Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitY()).toRotationMatrix(),
  };

  std::vector<sensor::FtSensorStaticSample> samples;
  for (const Eigen::Matrix3d &rotation : rotations) {
    sensor::FtSensorStaticSample sample;
    sample.rotation_base_tcp = rotation;
    const Eigen::Vector3d gravity_force =
        kMass * rotation.transpose() * config.gravity_base;
    sample.force_sensor = gravity_force + force_bias;
    sample.torque_sensor = center_of_mass.cross(gravity_force) + torque_bias;
    samples.push_back(sample);
  }

  const auto result = sensor::solveFtSensorStaticCalibration(samples, config);
  ASSERT_TRUE(result.valid) << result.detail;
  EXPECT_NEAR(result.mass, kMass, 1.0e-10);
  EXPECT_TRUE(result.center_of_mass_tcp.isApprox(center_of_mass, 1.0e-10));
  EXPECT_TRUE(result.force_bias_tcp.isApprox(force_bias, 1.0e-10));
  EXPECT_TRUE(result.torque_bias_tcp.isApprox(torque_bias, 1.0e-10));
  EXPECT_NEAR(result.force_rmse, 0.0, 1.0e-10);
  EXPECT_NEAR(result.torque_rmse, 0.0, 1.0e-10);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
