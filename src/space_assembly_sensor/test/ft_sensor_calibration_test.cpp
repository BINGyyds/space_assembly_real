#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <space_assembly_sensor/ft_sensor_calibration.h>

namespace sensor = space_assembly_sensor;

namespace {

struct SyntheticFixture {
  sensor::FtSensorCalibrationConfig config;
  double mass = 0.75;
  Eigen::Vector3d center_of_mass = Eigen::Vector3d(0.01, -0.02, 0.08);
  Eigen::Vector3d force_bias = Eigen::Vector3d(0.3, -0.2, 0.1);
  Eigen::Vector3d torque_bias = Eigen::Vector3d(0.02, -0.03, 0.01);
  std::vector<sensor::FtSensorStaticSample> samples;

  sensor::FtSensorStaticSample
  makeSample(const Eigen::Matrix3d &rotation) const {
    sensor::FtSensorStaticSample sample;
    sample.rotation_base_tcp = rotation;
    const Eigen::Vector3d gravity_force =
        mass * rotation.transpose() * config.gravity_base;
    sample.force_sensor = gravity_force + force_bias;
    sample.torque_sensor = center_of_mass.cross(gravity_force) + torque_bias;
    return sample;
  }

  SyntheticFixture() {
    config.sensor_id = "HPS74B-SN001";
    const std::vector<Eigen::Matrix3d> rotations = {
        Eigen::Matrix3d::Identity(),
        Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitX()).toRotationMatrix(),
        Eigen::AngleAxisd(-0.8, Eigen::Vector3d::UnitX()).toRotationMatrix(),
        Eigen::AngleAxisd(0.9, Eigen::Vector3d::UnitY()).toRotationMatrix(),
        Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitY()).toRotationMatrix(),
    };
    for (const Eigen::Matrix3d &rotation : rotations) {
      samples.push_back(makeSample(rotation));
    }
  }
};

TEST(FtSensorCalibration, RecoversSyntheticMassCenterOfMassAndBias) {
  const SyntheticFixture fixture;
  const auto result =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);

  ASSERT_TRUE(result.valid) << result.detail;
  EXPECT_FALSE(result.approved);
  EXPECT_EQ("HPS74B-SN001", result.sensor_id);
  EXPECT_EQ(1, result.calibration_version);
  EXPECT_EQ("static_multi_pose", result.source);
  EXPECT_EQ(fixture.samples.size(), result.sample_count);
  EXPECT_TRUE(std::isfinite(result.condition_number));
  EXPECT_GE(result.condition_number, 1.0);
  EXPECT_NEAR(result.mass, fixture.mass, 1.0e-10);
  EXPECT_TRUE(result.center_of_mass_tcp.isApprox(fixture.center_of_mass,
                                                 1.0e-10));
  EXPECT_TRUE(result.force_bias_tcp.isApprox(fixture.force_bias, 1.0e-10));
  EXPECT_TRUE(result.torque_bias_tcp.isApprox(fixture.torque_bias, 1.0e-10));
  EXPECT_NEAR(result.force_rmse, 0.0, 1.0e-10);
  EXPECT_NEAR(result.torque_rmse, 0.0, 1.0e-10);
}

TEST(FtSensorCalibration,
     NearDuplicateGravityDirectionDoesNotMeetFourPoseReadinessCount) {
  const SyntheticFixture fixture;
  std::vector<sensor::FtSensorStaticSample> samples = {
      fixture.samples[0], fixture.samples[1], fixture.samples[3]};
  constexpr double kPi = 3.141592653589793238462643383279502884;
  samples.push_back(fixture.makeSample(
      Eigen::AngleAxisd(4.0 * kPi / 180.0, Eigen::Vector3d::UnitX())
          .toRotationMatrix()));

  const auto result =
      sensor::solveFtSensorStaticCalibration(samples, fixture.config);

  ASSERT_TRUE(result.valid) << result.detail;
  EXPECT_EQ(3U, result.sample_count);
  EXPECT_LT(result.sample_count, 4U);
}

TEST(FtSensorCalibration, CountsGravityDirectionsAtAndAboveFiveDegrees) {
  const SyntheticFixture fixture;
  constexpr double kPi = 3.141592653589793238462643383279502884;
  constexpr double kFiveDegrees = 5.0 * kPi / 180.0;
  EXPECT_DOUBLE_EQ(
      kFiveDegrees,
      sensor::kFtSensorMinimumGravityDirectionSeparationRadians);

  struct BoundaryCase {
    double separation;
    std::size_t expected_count;
  };
  const std::vector<BoundaryCase> cases = {
      {kFiveDegrees - 1.0e-6, fixture.samples.size()},
      {kFiveDegrees, fixture.samples.size() + 1U},
      {kFiveDegrees + 1.0e-6, fixture.samples.size() + 1U},
  };
  for (const BoundaryCase &boundary : cases) {
    SCOPED_TRACE(boundary.separation);
    auto samples = fixture.samples;
    samples.push_back(fixture.makeSample(
        Eigen::AngleAxisd(boundary.separation, Eigen::Vector3d::UnitX())
            .toRotationMatrix()));
    const auto result =
        sensor::solveFtSensorStaticCalibration(samples, fixture.config);
    ASSERT_TRUE(result.valid) << result.detail;
    EXPECT_EQ(boundary.expected_count, result.sample_count);
  }
}

TEST(FtSensorCalibration,
     SingleLinkDirectionCountIsPermutationInvariantForProximityChain) {
  const SyntheticFixture fixture;
  constexpr double kPi = 3.141592653589793238462643383279502884;
  const auto zero_degrees = fixture.makeSample(Eigen::Matrix3d::Identity());
  const auto four_degrees = fixture.makeSample(
      Eigen::AngleAxisd(4.0 * kPi / 180.0, Eigen::Vector3d::UnitX())
          .toRotationMatrix());
  const auto eight_degrees = fixture.makeSample(
      Eigen::AngleAxisd(8.0 * kPi / 180.0, Eigen::Vector3d::UnitX())
          .toRotationMatrix());

  const auto endpoint_first = sensor::solveFtSensorStaticCalibration(
      {zero_degrees, four_degrees, eight_degrees}, fixture.config);
  const auto middle_first = sensor::solveFtSensorStaticCalibration(
      {four_degrees, zero_degrees, eight_degrees}, fixture.config);

  ASSERT_TRUE(endpoint_first.valid) << endpoint_first.detail;
  ASSERT_TRUE(middle_first.valid) << middle_first.detail;
  EXPECT_EQ(endpoint_first.sample_count, middle_first.sample_count);
  EXPECT_EQ(1U, endpoint_first.sample_count);
  EXPECT_EQ(1U, middle_first.sample_count);
}

TEST(FtSensorCalibration, RejectsDegeneratePoseGeometry) {
  SyntheticFixture fixture;
  for (auto &sample : fixture.samples) {
    sample.rotation_base_tcp = Eigen::Matrix3d::Identity();
  }
  const auto result =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  EXPECT_FALSE(result.valid);
  EXPECT_FALSE(result.detail.empty());
}

TEST(FtSensorCalibration, RequiresAnEffectivePhysicalSensorId) {
  SyntheticFixture fixture;
  fixture.config.sensor_id.clear();
  const auto result =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(result.sensor_id.empty());
}

TEST(FtSensorCalibration, RejectsInvalidSamplesAndGravity) {
  SyntheticFixture fixture;
  fixture.samples[0].rotation_base_tcp(0, 0) = 2.0;
  EXPECT_FALSE(sensor::solveFtSensorStaticCalibration(fixture.samples,
                                                       fixture.config)
                   .valid);

  fixture = SyntheticFixture{};
  fixture.samples[1].force_sensor.x() =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(sensor::solveFtSensorStaticCalibration(fixture.samples,
                                                       fixture.config)
                   .valid);

  fixture = SyntheticFixture{};
  fixture.config.gravity_base.setZero();
  EXPECT_FALSE(sensor::solveFtSensorStaticCalibration(fixture.samples,
                                                       fixture.config)
                   .valid);
}

TEST(FtSensorCalibration, ReportsComponentRmse) {
  SyntheticFixture fixture;
  fixture.samples[0].force_sensor.x() += 0.4;
  fixture.samples[1].torque_sensor.y() -= 0.08;
  const auto result =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(result.valid) << result.detail;

  double force_sse = 0.0;
  double torque_sse = 0.0;
  for (const auto &sample : fixture.samples) {
    const Eigen::Vector3d gravity_tcp =
        sample.rotation_base_tcp.transpose() * fixture.config.gravity_base;
    const Eigen::Vector3d predicted_force =
        result.mass * gravity_tcp + result.force_bias_tcp;
    const auto raw = sensor::transformFtSensorWrenchToTcp(
        fixture.config, sample.force_sensor, sample.torque_sensor);
    const Eigen::Vector3d predicted_torque =
        result.center_of_mass_tcp.cross(result.mass * gravity_tcp) +
        result.torque_bias_tcp;
    force_sse += (predicted_force - raw.force).squaredNorm();
    torque_sse += (predicted_torque - raw.torque).squaredNorm();
  }
  const double denominator = 3.0 * static_cast<double>(fixture.samples.size());
  EXPECT_NEAR(std::sqrt(force_sse / denominator), result.force_rmse, 1.0e-12);
  EXPECT_NEAR(std::sqrt(torque_sse / denominator), result.torque_rmse,
              1.0e-12);
  EXPECT_GT(result.force_rmse, 0.0);
  EXPECT_GT(result.torque_rmse, 0.0);
}

TEST(FtSensorCalibration, WritesCheckedUnrootedCalibrationFragment) {
  const SyntheticFixture fixture;
  auto result =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(result.valid);
  result.approved = true;

  const std::string path =
      std::string(testing::TempDir()) + "ft_calibration_fragment.yaml";
  std::string detail = "sentinel";
  ASSERT_TRUE(sensor::writeFtSensorCalibrationResultYaml(path, result, &detail))
      << detail;
  EXPECT_TRUE(detail.empty());

  std::ifstream stream(path);
  std::ostringstream contents;
  contents << stream.rdbuf();
  const std::string yaml = contents.str();
  EXPECT_NE(std::string::npos, yaml.find("sensor_id: HPS74B-SN001"));
  EXPECT_NE(std::string::npos, yaml.find("calibration_version: 1"));
  EXPECT_NE(std::string::npos, yaml.find("approved: false"));
  EXPECT_NE(std::string::npos, yaml.find("valid: true"));
  EXPECT_NE(std::string::npos, yaml.find("condition_number:"));
  EXPECT_NE(std::string::npos, yaml.find("sample_count: 5"));
  EXPECT_EQ(std::string::npos,
            yaml.find("ft_sensor_contact_wrench_publisher"));
  EXPECT_EQ(std::string::npos, yaml.find("ft_compensation_calibration:"));
  EXPECT_EQ(std::string::npos, yaml.find("topics:"));
  EXPECT_EQ(std::string::npos, yaml.find("gravity:"));
  EXPECT_EQ(std::string::npos, yaml.find("detail:"));
  std::remove(path.c_str());
}

TEST(FtSensorCalibration, ReportsFragmentOpenFailure) {
  const SyntheticFixture fixture;
  const auto result =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(result.valid) << result.detail;
  std::string detail;
  EXPECT_FALSE(sensor::writeFtSensorCalibrationResultYaml(
      "/definitely/not/a/real/directory/calibration.yaml", result, &detail));
  EXPECT_NE(std::string::npos, detail.find("cannot open"));
}

TEST(FtSensorCalibration, FragmentRejectsNegativeQualityMetadata) {
  const SyntheticFixture fixture;
  const auto valid =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(valid.valid) << valid.detail;
  const std::string path =
      std::string(testing::TempDir()) + "ft_negative_metadata.yaml";

  auto result = valid;
  std::string detail;
  result.force_rmse = -1.0;
  EXPECT_FALSE(sensor::writeFtSensorCalibrationResultYaml(path, result, &detail));
  EXPECT_FALSE(detail.empty());

  result = valid;
  result.torque_rmse = -1.0;
  EXPECT_FALSE(sensor::writeFtSensorCalibrationResultYaml(path, result, &detail));
  EXPECT_FALSE(detail.empty());

  result = valid;
  result.condition_number = -1.0;
  EXPECT_FALSE(sensor::writeFtSensorCalibrationResultYaml(path, result, &detail));
  EXPECT_FALSE(detail.empty());
  std::remove(path.c_str());
}

TEST(FtSensorCalibration, FragmentRejectsSampleCountBeyondXmlRpcIntegerRange) {
  const SyntheticFixture fixture;
  auto result =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(result.valid) << result.detail;
  result.sample_count =
      static_cast<std::size_t>(std::numeric_limits<int>::max()) + 1U;
  const std::string path =
      std::string(testing::TempDir()) + "ft_oversized_sample_count.yaml";

  std::string detail;
  EXPECT_FALSE(sensor::writeFtSensorCalibrationResultYaml(path, result, &detail));
  EXPECT_FALSE(detail.empty());
  std::remove(path.c_str());
}

TEST(FtSensorCalibration, FragmentPreservesAnInvalidSolveForReview) {
  SyntheticFixture fixture;
  for (auto &sample : fixture.samples) {
    sample.rotation_base_tcp = Eigen::Matrix3d::Identity();
  }
  const auto result =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_FALSE(result.valid);

  const std::string path =
      std::string(testing::TempDir()) + "ft_invalid_calibration_fragment.yaml";
  std::string detail;
  ASSERT_TRUE(sensor::writeFtSensorCalibrationResultYaml(path, result, &detail))
      << detail;
  std::ifstream stream(path);
  std::ostringstream contents;
  contents << stream.rdbuf();
  EXPECT_NE(std::string::npos, contents.str().find("approved: false"));
  EXPECT_NE(std::string::npos, contents.str().find("valid: false"));
  std::remove(path.c_str());
}

TEST(FtSensorCalibration, CheckedCompensationMatchesCompatibleReturnApi) {
  const SyntheticFixture fixture;
  const auto calibration =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(calibration.valid) << calibration.detail;
  const Eigen::Matrix3d rotation_base_tcp =
      Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d force_sensor(1.2, -2.3, 3.4);
  const Eigen::Vector3d torque_sensor(-0.12, 0.23, -0.34);
  const auto expected = sensor::compensateFtSensorWrench(
      fixture.config, calibration, rotation_base_tcp, force_sensor,
      torque_sensor);

  sensor::FtSensorWrenchTcp actual;
  ASSERT_TRUE(sensor::compensateFtSensorWrenchChecked(
      fixture.config, calibration, rotation_base_tcp, force_sensor,
      torque_sensor, &actual));
  EXPECT_TRUE(actual.force.isApprox(expected.force, 0.0));
  EXPECT_TRUE(actual.torque.isApprox(expected.torque, 0.0));
}

TEST(FtSensorCalibration,
     CheckedCompensationRejectsNullOutputAndPreservesSentinel) {
  const SyntheticFixture fixture;
  const auto calibration =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(calibration.valid) << calibration.detail;
  const Eigen::Matrix3d rotation_base_tcp = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d force_sensor(1.0, 2.0, 3.0);
  const Eigen::Vector3d torque_sensor(0.1, 0.2, 0.3);

  EXPECT_FALSE(sensor::compensateFtSensorWrenchChecked(
      fixture.config, calibration, rotation_base_tcp, force_sensor,
      torque_sensor, nullptr));

  sensor::FtSensorWrenchTcp sentinel;
  sentinel.force = Eigen::Vector3d(11.0, 12.0, 13.0);
  sentinel.torque = Eigen::Vector3d(21.0, 22.0, 23.0);
  const auto unchanged = sentinel;
  Eigen::Matrix3d invalid_rotation = Eigen::Matrix3d::Identity();
  invalid_rotation(0, 0) = 2.0;
  EXPECT_FALSE(sensor::compensateFtSensorWrenchChecked(
      fixture.config, calibration, invalid_rotation, force_sensor,
      torque_sensor, &sentinel));
  EXPECT_TRUE(sentinel.force.isApprox(unchanged.force, 0.0));
  EXPECT_TRUE(sentinel.torque.isApprox(unchanged.torque, 0.0));
}

TEST(FtSensorCalibration,
     CheckedCompensationRejectsNonFinitePoseWrenchAndCalibration) {
  const SyntheticFixture fixture;
  const auto valid_calibration =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(valid_calibration.valid) << valid_calibration.detail;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  const Eigen::Vector3d valid_force(1.0, 2.0, 3.0);
  const Eigen::Vector3d valid_torque(0.1, 0.2, 0.3);

  sensor::FtSensorWrenchTcp sentinel;
  sentinel.force = Eigen::Vector3d(11.0, 12.0, 13.0);
  sentinel.torque = Eigen::Vector3d(21.0, 22.0, 23.0);
  const auto unchanged = sentinel;

  Eigen::Matrix3d nonfinite_rotation = Eigen::Matrix3d::Identity();
  nonfinite_rotation(1, 2) = nan;
  EXPECT_FALSE(sensor::compensateFtSensorWrenchChecked(
      fixture.config, valid_calibration, nonfinite_rotation, valid_force,
      valid_torque, &sentinel));

  Eigen::Vector3d nonfinite_force = valid_force;
  nonfinite_force.z() = infinity;
  EXPECT_FALSE(sensor::compensateFtSensorWrenchChecked(
      fixture.config, valid_calibration, Eigen::Matrix3d::Identity(),
      nonfinite_force, valid_torque, &sentinel));

  auto nonfinite_calibration = valid_calibration;
  nonfinite_calibration.center_of_mass_tcp.x() = nan;
  EXPECT_FALSE(sensor::compensateFtSensorWrenchChecked(
      fixture.config, nonfinite_calibration, Eigen::Matrix3d::Identity(),
      valid_force, valid_torque, &sentinel));

  auto overflowing_gravity_config = fixture.config;
  overflowing_gravity_config.gravity_base.setConstant(
      std::numeric_limits<double>::max());
  EXPECT_FALSE(sensor::compensateFtSensorWrenchChecked(
      overflowing_gravity_config, valid_calibration,
      Eigen::Matrix3d::Identity(), valid_force, valid_torque, &sentinel));
  EXPECT_TRUE(sentinel.force.isApprox(unchanged.force, 0.0));
  EXPECT_TRUE(sentinel.torque.isApprox(unchanged.torque, 0.0));
}

TEST(FtSensorCalibration,
     CheckedCompensationCoversEveryConfigAndCalibrationBoundary) {
  const SyntheticFixture fixture;
  const auto valid_calibration =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(valid_calibration.valid) << valid_calibration.detail;
  const Eigen::Matrix3d valid_rotation = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d valid_force(1.0, 2.0, 3.0);
  const Eigen::Vector3d valid_torque(0.1, 0.2, 0.3);
  const double infinity = std::numeric_limits<double>::infinity();
  const double maximum = std::numeric_limits<double>::max();

  sensor::FtSensorWrenchTcp sentinel;
  sentinel.force = Eigen::Vector3d(11.0, 12.0, 13.0);
  sentinel.torque = Eigen::Vector3d(21.0, 22.0, 23.0);
  const auto unchanged = sentinel;
  const auto expect_rejected = [&](const sensor::FtSensorCalibrationConfig &config,
                                   const sensor::FtSensorCalibrationResult &calibration,
                                   const Eigen::Vector3d &force,
                                   const Eigen::Vector3d &torque) {
    sentinel = unchanged;
    EXPECT_FALSE(sensor::compensateFtSensorWrenchChecked(
        config, calibration, valid_rotation, force, torque, &sentinel));
    EXPECT_TRUE(sentinel.force.isApprox(unchanged.force, 0.0));
    EXPECT_TRUE(sentinel.torque.isApprox(unchanged.torque, 0.0));
  };

  auto config = fixture.config;
  config.rotation_tcp_sensor(0, 0) = 2.0;
  expect_rejected(config, valid_calibration, valid_force, valid_torque);

  config = fixture.config;
  config.position_tcp_sensor.x() = infinity;
  expect_rejected(config, valid_calibration, valid_force, valid_torque);

  // The mount and raw vectors are finite, but their derived moment overflows.
  config = fixture.config;
  config.position_tcp_sensor = Eigen::Vector3d(maximum, maximum, 0.0);
  const Eigen::Vector3d overflowing_force(0.0, 0.0, maximum);
  expect_rejected(config, valid_calibration, overflowing_force, valid_torque);

  config = fixture.config;
  config.gravity_base.setZero();
  expect_rejected(config, valid_calibration, valid_force, valid_torque);

  auto calibration = valid_calibration;
  calibration.mass = 0.0;
  expect_rejected(fixture.config, calibration, valid_force, valid_torque);

  calibration = valid_calibration;
  calibration.mass = infinity;
  expect_rejected(fixture.config, calibration, valid_force, valid_torque);

  calibration = valid_calibration;
  calibration.force_bias_tcp.y() = infinity;
  expect_rejected(fixture.config, calibration, valid_force, valid_torque);

  calibration = valid_calibration;
  calibration.torque_bias_tcp.z() = infinity;
  expect_rejected(fixture.config, calibration, valid_force, valid_torque);

  Eigen::Vector3d invalid_torque = valid_torque;
  invalid_torque.x() = infinity;
  expect_rejected(fixture.config, valid_calibration, valid_force,
                  invalid_torque);

  // Every input component is finite, but the derived gravity moment overflows.
  calibration = valid_calibration;
  calibration.mass = 1.0;
  calibration.center_of_mass_tcp = Eigen::Vector3d(maximum, maximum, 0.0);
  expect_rejected(fixture.config, calibration, valid_force, valid_torque);
}

TEST(FtSensorCalibration, CheckedCompensationSupportsInputOutputAliasing) {
  const SyntheticFixture fixture;
  const auto calibration =
      sensor::solveFtSensorStaticCalibration(fixture.samples, fixture.config);
  ASSERT_TRUE(calibration.valid) << calibration.detail;
  const Eigen::Matrix3d rotation_base_tcp = Eigen::Matrix3d::Identity();

  sensor::FtSensorWrenchTcp aliased;
  aliased.force = Eigen::Vector3d(1.0, 2.0, 3.0);
  aliased.torque = Eigen::Vector3d(0.1, 0.2, 0.3);
  const auto expected = sensor::compensateFtSensorWrench(
      fixture.config, calibration, rotation_base_tcp, aliased.force,
      aliased.torque);

  ASSERT_TRUE(sensor::compensateFtSensorWrenchChecked(
      fixture.config, calibration, rotation_base_tcp, aliased.force,
      aliased.torque, &aliased));
  EXPECT_TRUE(aliased.force.isApprox(expected.force, 0.0));
  EXPECT_TRUE(aliased.torque.isApprox(expected.torque, 0.0));
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
