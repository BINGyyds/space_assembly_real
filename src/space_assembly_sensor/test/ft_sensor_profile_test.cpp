#include <limits>
#include <string>
#include <type_traits>

#include <gtest/gtest.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <space_assembly_sensor/ft_sensor_profile.h>

namespace sensor = space_assembly_sensor;

namespace {

using XmlValue = XmlRpc::XmlRpcValue;

XmlValue numberArray(std::initializer_list<double> values) {
  XmlValue output;
  output.setSize(static_cast<int>(values.size()));
  int index = 0;
  for (double value : values) {
    output[index++] = value;
  }
  return output;
}

void removeMember(XmlValue *parent, const std::string &key) {
  XmlValue replacement;
  for (auto iterator = parent->begin(); iterator != parent->end(); ++iterator) {
    if (iterator->first != key) {
      replacement[iterator->first] = iterator->second;
    }
  }
  *parent = replacement;
}

XmlValue robotEnvelope(bool complete_metadata = true) {
  XmlValue root;
  root["schema_version"] = 1;
  root["profile_name"] = "panda_attachment_v1";
  root["arm_id"] = "panda";
  root["base_frame_id"] = "panda_link0";
  root["ee_frame_id"] = "panda_EE";
  root["joint_names"].setSize(7);
  for (int index = 0; index < 7; ++index) {
    root["joint_names"][index] = "panda_joint" + std::to_string(index + 1);
  }
  root["home_joint_position"] =
      numberArray({0.0, -0.7, 0.0, -2.3, 0.0, 1.5, 0.7});
  root["tcp"]["tcp_frame_id"] = "attachment";
  root["tcp"]["rotation_ee_tcp"] =
      numberArray({1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
  root["tcp"]["position_ee_tcp"] = numberArray({0.0, 0.0, 0.107});

  root["sensor_extrinsics"]["sensor_frame_id"] = "ft_sensor";
  root["sensor_extrinsics"]["sensor_id"] = "HPS74B-SN001";
  root["sensor_extrinsics"]["rotation_tcp_sensor"] =
      numberArray({-1.0, 0.0, 0.0,
                   0.0, -1.0, 0.0,
                   0.0, 0.0, 1.0});
  root["sensor_extrinsics"]["position_tcp_sensor"] =
      numberArray({0.0, 0.0, 0.0488});
  root["gravity"]["base"] = numberArray({0.0, 0.0, -9.80665});

  root["franka_load"]["mass"] = 0.609;
  root["franka_load"]["center_of_mass_ee"] = numberArray({0.0, 0.0, 0.132});
  root["franka_load"]["inertia_com_ee"] =
      numberArray({0.0003, 0.0, 0.0,
                   0.0, 0.0003, 0.0,
                   0.0, 0.0, 0.0002});

  XmlValue &calibration = root["ft_compensation_calibration"];
  calibration["approved"] = true;
  calibration["valid"] = true;
  calibration["source"] = "reviewed_fixture";
  calibration["mass"] = 0.184227275;
  calibration["center_of_mass_tcp"] = numberArray({0.0, 0.0, 0.0461319336});
  calibration["force_bias_tcp"] =
      numberArray({0.760384833, -1.02036425, 1.24905744});
  calibration["torque_bias_tcp"] =
      numberArray({0.0442778993, 0.0284940364, 0.00120937});
  if (complete_metadata) {
    calibration["sensor_id"] = "HPS74B-SN001";
    calibration["calibration_version"] = 1;
    calibration["force_rmse"] = 0.5;
    calibration["torque_rmse"] = 0.02;
    calibration["condition_number"] = 100.0;
    calibration["sample_count"] = 4;
  }
  return root;
}

sensor::FtSensorProfile sentinelProfile() {
  sensor::FtSensorProfile profile;
  profile.robot.profile_name = "sentinel_robot";
  profile.sensor_frame_id = "sentinel_frame";
  profile.sensor_id = "sentinel_id";
  profile.rotation_tcp_sensor = Eigen::Matrix3d::Constant(71.0);
  profile.position_tcp_sensor = Eigen::Vector3d::Constant(72.0);
  profile.gravity_base = Eigen::Vector3d::Constant(73.0);
  profile.calibration.mass = 74.0;
  return profile;
}

void expectSentinel(const sensor::FtSensorProfile &profile) {
  EXPECT_EQ("sentinel_robot", profile.robot.profile_name);
  EXPECT_EQ("sentinel_frame", profile.sensor_frame_id);
  EXPECT_EQ("sentinel_id", profile.sensor_id);
  EXPECT_EQ(Eigen::Matrix3d::Constant(71.0), profile.rotation_tcp_sensor);
  EXPECT_EQ(Eigen::Vector3d::Constant(72.0), profile.position_tcp_sensor);
  EXPECT_EQ(Eigen::Vector3d::Constant(73.0), profile.gravity_base);
  EXPECT_DOUBLE_EQ(74.0, profile.calibration.mass);
}

void expectProfileFailure(const XmlValue &input) {
  sensor::FtSensorProfile output = sentinelProfile();
  std::string detail;
  EXPECT_FALSE(sensor::parseFtSensorProfile(input, &output, &detail));
  EXPECT_FALSE(detail.empty());
  expectSentinel(output);
}

static_assert(std::is_same_v<
              decltype(sensor::parseFtSensorMountProfile),
              bool(const XmlValue &, sensor::FtSensorMountProfile *,
                   std::string *)>);
static_assert(std::is_same_v<
              decltype(sensor::parseFtSensorProfile),
              bool(const XmlValue &, sensor::FtSensorProfile *, std::string *)>);

TEST(FtSensorProfile, ParsesOnlyTheFtDownstreamModel) {
  sensor::FtSensorProfile profile;
  std::string detail = "sentinel";
  ASSERT_TRUE(sensor::parseFtSensorProfile(robotEnvelope(), &profile, &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  EXPECT_EQ("panda_attachment_v1", profile.robot.profile_name);
  EXPECT_EQ("ft_sensor", profile.sensor_frame_id);
  EXPECT_EQ("HPS74B-SN001", profile.sensor_id);
  EXPECT_DOUBLE_EQ(0.184227275, profile.calibration.mass);
  EXPECT_NE(0.609, profile.calibration.mass);
  EXPECT_EQ(1, profile.calibration.calibration_version);
}

TEST(FtSensorProfile, RejectsNullOutputs) {
  std::string detail;
  EXPECT_FALSE(sensor::parseFtSensorMountProfile(robotEnvelope(), nullptr,
                                                 &detail));
  EXPECT_FALSE(detail.empty());
  detail.clear();
  EXPECT_FALSE(sensor::parseFtSensorProfile(robotEnvelope(), nullptr, &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(FtSensorProfile, RequiresEveryMountOwnedKey) {
  for (const std::string &key :
       {"sensor_frame_id", "rotation_tcp_sensor", "position_tcp_sensor"}) {
    XmlValue input = robotEnvelope();
    removeMember(&input["sensor_extrinsics"], key);
    expectProfileFailure(input);
  }
  XmlValue missing_sensor = robotEnvelope();
  removeMember(&missing_sensor, "sensor_extrinsics");
  expectProfileFailure(missing_sensor);
  XmlValue missing_gravity = robotEnvelope();
  removeMember(&missing_gravity, "gravity");
  expectProfileFailure(missing_gravity);
  XmlValue missing_calibration = robotEnvelope();
  removeMember(&missing_calibration, "ft_compensation_calibration");
  expectProfileFailure(missing_calibration);
}

TEST(FtSensorProfile, RequiresOwnedStructsAndExactArrayShapes) {
  for (const std::string &key :
       {"sensor_extrinsics", "gravity", "ft_compensation_calibration"}) {
    for (const XmlValue &invalid :
         {XmlValue(true), XmlValue(1), XmlValue(1.0), XmlValue("map")}) {
      XmlValue input = robotEnvelope();
      input[key] = invalid;
      expectProfileFailure(input);
    }
  }

  for (const XmlValue &invalid :
       {XmlValue(true), XmlValue("rotation"),
        numberArray({1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0}),
        numberArray({1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0})}) {
    XmlValue input = robotEnvelope();
    input["sensor_extrinsics"]["rotation_tcp_sensor"] = invalid;
    expectProfileFailure(input);
  }
  for (const XmlValue &invalid :
       {XmlValue(true), XmlValue("vector"), numberArray({0.0, 0.0}),
        numberArray({0.0, 0.0, 0.0, 0.0})}) {
    XmlValue input = robotEnvelope();
    input["gravity"]["base"] = invalid;
    expectProfileFailure(input);
  }
  XmlValue nonnumeric = robotEnvelope();
  nonnumeric["sensor_extrinsics"]["position_tcp_sensor"][1] = true;
  expectProfileFailure(nonnumeric);
}

TEST(FtSensorProfile, RejectsEmptyProvidedFramesAndIds) {
  XmlValue empty_frame = robotEnvelope();
  empty_frame["sensor_extrinsics"]["sensor_frame_id"] = "";
  expectProfileFailure(empty_frame);

  XmlValue empty_mount_id = robotEnvelope();
  empty_mount_id["sensor_extrinsics"]["sensor_id"] = "";
  expectProfileFailure(empty_mount_id);

  XmlValue empty_calibration_id = robotEnvelope();
  empty_calibration_id["ft_compensation_calibration"]["sensor_id"] = "";
  expectProfileFailure(empty_calibration_id);
}

TEST(FtSensorProfile, MountParserDoesNotRequireCalibration) {
  XmlValue input = robotEnvelope();
  removeMember(&input, "ft_compensation_calibration");
  sensor::FtSensorMountProfile mount;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorMountProfile(input, &mount, &detail))
      << detail;
  EXPECT_EQ("ft_sensor", mount.sensor_frame_id);
  EXPECT_EQ("HPS74B-SN001", mount.sensor_id);
  EXPECT_EQ(Eigen::Vector3d(0.0, 0.0, -9.80665), mount.gravity_base);
}

TEST(FtSensorProfile, MountAllowsAnAbsentPhysicalIdentity) {
  XmlValue input = robotEnvelope();
  removeMember(&input["sensor_extrinsics"], "sensor_id");
  sensor::FtSensorMountProfile mount;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorMountProfile(input, &mount, &detail))
      << detail;
  EXPECT_TRUE(mount.sensor_id.empty());
}

TEST(FtSensorProfile, AcceptsOnlyTheCompleteLegacyIncompleteState) {
  XmlValue input = robotEnvelope(false);
  removeMember(&input["sensor_extrinsics"], "sensor_id");
  input["ft_compensation_calibration"]["approved"] = false;
  input["ft_compensation_calibration"]["valid"] = false;

  sensor::FtSensorProfile profile;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorProfile(input, &profile, &detail)) << detail;
  EXPECT_FALSE(profile.calibration.approved);
  EXPECT_FALSE(profile.calibration.valid);
  EXPECT_EQ(0, profile.calibration.calibration_version);

  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(
      profile, sensor::defaultFtSensorCompensationLimits(), &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(FtSensorProfile, RequiresMetadataAllOrNone) {
  XmlValue partial = robotEnvelope();
  removeMember(&partial["ft_compensation_calibration"], "sample_count");
  expectProfileFailure(partial);

  XmlValue invalid_partial = robotEnvelope(false);
  invalid_partial["ft_compensation_calibration"]["approved"] = false;
  invalid_partial["ft_compensation_calibration"]["valid"] = false;
  invalid_partial["ft_compensation_calibration"]["sensor_id"] = "HPS74B-SN001";
  expectProfileFailure(invalid_partial);

  expectProfileFailure(robotEnvelope(false));
}

TEST(FtSensorProfile, RequiresEveryCalibrationDataKey) {
  for (const std::string &key :
       {"approved", "valid", "mass", "center_of_mass_tcp",
        "force_bias_tcp", "torque_bias_tcp"}) {
    XmlValue input = robotEnvelope();
    removeMember(&input["ft_compensation_calibration"], key);
    expectProfileFailure(input);
  }
  XmlValue empty_source = robotEnvelope();
  empty_source["ft_compensation_calibration"]["source"] = "";
  expectProfileFailure(empty_source);
}

TEST(FtSensorProfile, RequiresExactBooleanAndMetadataTypes) {
  for (const std::string &key : {"approved", "valid"}) {
    for (const XmlValue &invalid :
         {XmlValue(0), XmlValue(1.0), XmlValue("true")}) {
      XmlValue input = robotEnvelope();
      input["ft_compensation_calibration"][key] = invalid;
      expectProfileFailure(input);
    }
  }
  for (const XmlValue &invalid_version :
       {XmlValue(true), XmlValue(1.0), XmlValue("1")}) {
    XmlValue input = robotEnvelope();
    input["ft_compensation_calibration"]["calibration_version"] =
        invalid_version;
    expectProfileFailure(input);
  }
  for (const XmlValue &invalid_count :
       {XmlValue(true), XmlValue(4.0), XmlValue("4")}) {
    XmlValue input = robotEnvelope();
    input["ft_compensation_calibration"]["sample_count"] = invalid_count;
    expectProfileFailure(input);
  }
}

TEST(FtSensorProfile, RejectsBadMountRotationAndFrameAliasing) {
  XmlValue non_rotation = robotEnvelope();
  non_rotation["sensor_extrinsics"]["rotation_tcp_sensor"] =
      numberArray({1.0, 0.0, 0.0,
                   0.0, 1.0, 0.0,
                   0.0, 0.0, -1.0});
  expectProfileFailure(non_rotation);

  for (const std::string &invalid_frame :
       {"/ft_sensor", "panda_link0", "panda_EE", "attachment"}) {
    XmlValue input = robotEnvelope();
    input["sensor_extrinsics"]["sensor_frame_id"] = invalid_frame;
    expectProfileFailure(input);
  }
}

TEST(FtSensorProfile, RejectsNonFiniteMountAndCalibrationValues) {
  const double invalid = std::numeric_limits<double>::infinity();
  XmlValue position = robotEnvelope();
  position["sensor_extrinsics"]["position_tcp_sensor"][2] = invalid;
  expectProfileFailure(position);

  XmlValue gravity = robotEnvelope();
  gravity["gravity"]["base"][0] = invalid;
  expectProfileFailure(gravity);

  XmlValue calibration = robotEnvelope();
  calibration["ft_compensation_calibration"]["force_rmse"] = invalid;
  expectProfileFailure(calibration);
}

TEST(FtSensorProfile, MountRejectsFiniteGravityComponentsWhoseNormOverflows) {
  XmlValue input = robotEnvelope();
  const double maximum = std::numeric_limits<double>::max();
  input["gravity"]["base"] = numberArray({maximum, maximum, maximum});

  sensor::FtSensorMountProfile mount;
  std::string detail;
  EXPECT_FALSE(sensor::parseFtSensorMountProfile(input, &mount, &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(FtSensorProfile, RejectsUnknownOwnedKeysAndWrongVersion) {
  XmlValue unknown = robotEnvelope();
  unknown["sensor_extrinsics"]["frame_fallback"] = "ft_sensor";
  expectProfileFailure(unknown);

  XmlValue version = robotEnvelope();
  version["ft_compensation_calibration"]["calibration_version"] = 2;
  expectProfileFailure(version);
}

TEST(FtSensorProfile, ReadinessRequiresExactPhysicalIdentity) {
  sensor::FtSensorProfile profile;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorProfile(robotEnvelope(), &profile, &detail));
  EXPECT_TRUE(sensor::validateFtSensorCompensationReadiness(
      profile, sensor::defaultFtSensorCompensationLimits(), &detail))
      << detail;

  profile.calibration.sensor_id = "different-sensor";
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(
      profile, sensor::defaultFtSensorCompensationLimits(), &detail));

  profile.calibration.sensor_id = profile.sensor_id;
  profile.sensor_id.clear();
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(
      profile, sensor::defaultFtSensorCompensationLimits(), &detail));
}

TEST(FtSensorProfile, ReadinessRequiresApprovalValidityAndPositiveFiniteMass) {
  sensor::FtSensorProfile profile;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorProfile(robotEnvelope(), &profile, &detail));
  const auto limits = sensor::defaultFtSensorCompensationLimits();

  profile.calibration.approved = false;
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(profile, limits,
                                                             &detail));
  profile.calibration.approved = true;
  profile.calibration.valid = false;
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(profile, limits,
                                                             &detail));
  profile.calibration.valid = true;

  for (double invalid : {0.0, -0.1,
                         std::numeric_limits<double>::infinity()}) {
    profile.calibration.mass = invalid;
    EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(profile, limits,
                                                               &detail));
  }
}

TEST(FtSensorProfile, ReadinessRejectsANonfiniteGravityNorm) {
  sensor::FtSensorProfile profile;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorProfile(robotEnvelope(), &profile, &detail));
  profile.gravity_base =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::max());

  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(
      profile, sensor::defaultFtSensorCompensationLimits(), &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(FtSensorProfile, ReadinessRejectsOverflowingGravityForceMagnitude) {
  sensor::FtSensorProfile profile;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorProfile(robotEnvelope(), &profile, &detail));
  profile.gravity_base = Eigen::Vector3d(
      std::numeric_limits<double>::max() / 4.0, 0.0, 0.0);
  profile.calibration.mass = 8.0;

  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(
      profile, sensor::defaultFtSensorCompensationLimits(), &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(FtSensorProfile, ReadinessRejectsFiniteComComponentsWhoseNormOverflows) {
  sensor::FtSensorProfile profile;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorProfile(robotEnvelope(), &profile, &detail));
  profile.calibration.center_of_mass_tcp =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::max());

  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(
      profile, sensor::defaultFtSensorCompensationLimits(), &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(FtSensorProfile, ReadinessRejectsOverflowingGravityTorqueMagnitude) {
  sensor::FtSensorProfile profile;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorProfile(robotEnvelope(), &profile, &detail));
  profile.calibration.mass = 1.0;
  profile.calibration.center_of_mass_tcp = Eigen::Vector3d(
      std::numeric_limits<double>::max() / 4.0, 0.0, 0.0);

  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(
      profile, sensor::defaultFtSensorCompensationLimits(), &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(FtSensorProfile, ReadinessUsesInclusiveImmutableBoundaries) {
  sensor::FtSensorProfile profile;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorProfile(robotEnvelope(), &profile, &detail));
  const auto limits = sensor::defaultFtSensorCompensationLimits();
  EXPECT_TRUE(sensor::validateFtSensorCompensationReadiness(profile, limits,
                                                            &detail));

  profile.calibration.force_rmse = limits.max_force_rmse + 1.0e-12;
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(profile, limits,
                                                             &detail));
  profile.calibration.force_rmse = limits.max_force_rmse;
  profile.calibration.torque_rmse = limits.max_torque_rmse + 1.0e-12;
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(profile, limits,
                                                             &detail));
  profile.calibration.torque_rmse = limits.max_torque_rmse;
  profile.calibration.condition_number = limits.max_condition_number + 1.0e-12;
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(profile, limits,
                                                             &detail));
  profile.calibration.condition_number = limits.max_condition_number;
  profile.calibration.sample_count = limits.min_sample_count - 1;
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(profile, limits,
                                                             &detail));
}

TEST(FtSensorProfile, CustomLimitsMayOnlyBecomeMoreConservative) {
  sensor::FtSensorProfile profile;
  std::string detail;
  ASSERT_TRUE(sensor::parseFtSensorProfile(robotEnvelope(), &profile, &detail));

  auto tighter = sensor::defaultFtSensorCompensationLimits();
  tighter.max_force_rmse = 0.4;
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(profile, tighter,
                                                             &detail));

  auto looser = sensor::defaultFtSensorCompensationLimits();
  looser.max_condition_number = 101.0;
  EXPECT_FALSE(sensor::validateFtSensorCompensationReadiness(profile, looser,
                                                             &detail));
  EXPECT_NE(std::string::npos, detail.find("immutable"));
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
