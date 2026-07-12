#include <cmath>
#include <limits>
#include <string>
#include <type_traits>

#include <gtest/gtest.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_common/robot_profile.h"

namespace common = space_assembly_common;

namespace {

XmlRpc::XmlRpcValue numberArray(
    const std::initializer_list<double> elements) {
  XmlRpc::XmlRpcValue values;
  values.setSize(static_cast<int>(elements.size()));
  int index = 0;
  for (const double element : elements) {
    values[index++] = element;
  }
  return values;
}

XmlRpc::XmlRpcValue jointNameArray(const int size) {
  XmlRpc::XmlRpcValue values;
  values.setSize(size);
  for (int index = 0; index < size; ++index) {
    values[index] = std::string("explicit_joint_") + std::to_string(index + 1);
  }
  return values;
}

XmlRpc::XmlRpcValue productionLikeProfile(
    const std::string &omitted_key = std::string()) {
  XmlRpc::XmlRpcValue profile;
  if (omitted_key != "schema_version") {
    profile["schema_version"] = 1;
  }
  if (omitted_key != "profile_name") {
    profile["profile_name"] = "panda_attachment_v1";
  }
  if (omitted_key != "arm_id") {
    profile["arm_id"] = "panda";
  }
  if (omitted_key != "base_frame_id") {
    profile["base_frame_id"] = "panda_link0";
  }
  if (omitted_key != "ee_frame_id") {
    profile["ee_frame_id"] = "panda_EE";
  }
  if (omitted_key != "joint_names") {
    profile["joint_names"] = numberArray({});
    profile["joint_names"].setSize(7);
    for (int index = 0; index < 7; ++index) {
      profile["joint_names"][index] =
          std::string("panda_joint") + std::to_string(index + 1);
    }
  }
  if (omitted_key != "home_joint_position") {
    profile["home_joint_position"] =
        numberArray({0.0, -0.7853981633974483, 0.0, -2.356194490192345,
                     0.0, 1.5707963267948966, 0.7853981633974483});
  }
  if (omitted_key != "tcp") {
    if (omitted_key != "tcp.tcp_frame_id") {
      profile["tcp"]["tcp_frame_id"] = "attachment";
    }
    if (omitted_key != "tcp.rotation_ee_tcp") {
      profile["tcp"]["rotation_ee_tcp"] =
          numberArray({-0.70710678, -0.70710678, 0.0,
                        0.70710678, -0.70710678, 0.0,
                        0.0, 0.0, 1.0});
    }
    if (omitted_key != "tcp.position_ee_tcp") {
      profile["tcp"]["position_ee_tcp"] = numberArray({0.0, 0.0, 0.107});
    }
  }

  // These sibling sections are owned by later typed readers. Their presence
  // must not make the kinematics-only parser reject a complete robot profile.
  profile["sensor_extrinsics"]["sensor_frame_id"] = "ft_sensor";
  profile["gravity"]["base"] = numberArray({0.0, 0.0, -9.80665});
  profile["franka_load"]["mass"] = 0.609;
  profile["ft_compensation_calibration"]["approved"] = false;
  profile["software_torque_limits"]["absolute_torque_limit"] =
      numberArray({60, 60, 60, 60, 10, 10, 10});
  return profile;
}

common::RobotKinematicsProfile sentinelProfile() {
  common::RobotKinematicsProfile profile;
  profile.schema_version = 77;
  profile.profile_name = "sentinel_profile";
  profile.arm_id = "sentinel_arm";
  profile.base_frame_id = "sentinel_base";
  profile.ee_frame_id = "sentinel_ee";
  for (std::size_t index = 0; index < profile.joint_names.size(); ++index) {
    profile.joint_names[index] =
        std::string("sentinel_joint_") + std::to_string(index);
    profile.home_joint_position[static_cast<Eigen::Index>(index)] =
        20.0 + static_cast<double>(index);
  }
  profile.tcp.frame_id = "sentinel_tcp";
  profile.tcp.transform_ee_tcp = Eigen::Matrix4d::Constant(23.0);
  return profile;
}

void expectSentinelProfile(const common::RobotKinematicsProfile &profile) {
  EXPECT_EQ(77, profile.schema_version);
  EXPECT_EQ("sentinel_profile", profile.profile_name);
  EXPECT_EQ("sentinel_arm", profile.arm_id);
  EXPECT_EQ("sentinel_base", profile.base_frame_id);
  EXPECT_EQ("sentinel_ee", profile.ee_frame_id);
  for (std::size_t index = 0; index < profile.joint_names.size(); ++index) {
    EXPECT_EQ(std::string("sentinel_joint_") + std::to_string(index),
              profile.joint_names[index]);
    EXPECT_DOUBLE_EQ(20.0 + static_cast<double>(index),
                     profile.home_joint_position[
                         static_cast<Eigen::Index>(index)]);
  }
  EXPECT_EQ("sentinel_tcp", profile.tcp.frame_id);
  for (Eigen::Index row = 0; row < 4; ++row) {
    for (Eigen::Index column = 0; column < 4; ++column) {
      EXPECT_DOUBLE_EQ(23.0, profile.tcp.transform_ee_tcp(row, column));
    }
  }
}

void expectProfileParseFailure(const XmlRpc::XmlRpcValue &input) {
  common::RobotKinematicsProfile profile = sentinelProfile();
  std::string detail;

  EXPECT_FALSE(common::parseRobotKinematicsProfile(input, &profile, &detail));
  EXPECT_FALSE(detail.empty());
  expectSentinelProfile(profile);
}

XmlRpc::XmlRpcValue canonicalTcpValue() {
  XmlRpc::XmlRpcValue profile = productionLikeProfile();
  return profile["tcp"];
}

common::tcp_frame::TcpFrameConfig sentinelTcp() {
  common::tcp_frame::TcpFrameConfig tcp;
  tcp.frame_id = "sentinel_tcp";
  tcp.transform_ee_tcp = Eigen::Matrix4d::Constant(31.0);
  return tcp;
}

void expectSentinelTcp(const common::tcp_frame::TcpFrameConfig &tcp) {
  EXPECT_EQ("sentinel_tcp", tcp.frame_id);
  for (Eigen::Index row = 0; row < 4; ++row) {
    for (Eigen::Index column = 0; column < 4; ++column) {
      EXPECT_DOUBLE_EQ(31.0, tcp.transform_ee_tcp(row, column));
    }
  }
}

void expectTcpParseFailure(const XmlRpc::XmlRpcValue &input) {
  common::tcp_frame::TcpFrameConfig tcp = sentinelTcp();
  std::string detail;

  EXPECT_FALSE(common::tcp_frame::parseRequiredTcpFrameParameters(
      input, &tcp, &detail));
  EXPECT_FALSE(detail.empty());
  expectSentinelTcp(tcp);
}

static_assert(std::is_same_v<
              decltype(common::loadRobotKinematicsProfile),
              bool(const ros::NodeHandle &, common::RobotKinematicsProfile *,
                   std::string *)>);

TEST(RobotProfileParser, ParsesProductionLikeProfileWithLaterSiblings) {
  const XmlRpc::XmlRpcValue input = productionLikeProfile();
  common::RobotKinematicsProfile profile;
  std::string detail = "sentinel";

  ASSERT_TRUE(common::parseRobotKinematicsProfile(input, &profile, &detail));
  EXPECT_EQ(1, profile.schema_version);
  EXPECT_EQ("panda_attachment_v1", profile.profile_name);
  EXPECT_EQ("panda", profile.arm_id);
  EXPECT_EQ("panda_link0", profile.base_frame_id);
  EXPECT_EQ("panda_EE", profile.ee_frame_id);
  EXPECT_EQ("panda_joint7", profile.joint_names[6]);
  EXPECT_DOUBLE_EQ(-2.356194490192345, profile.home_joint_position[3]);
  EXPECT_EQ("attachment", profile.tcp.frame_id);
  EXPECT_DOUBLE_EQ(0.107, profile.tcp.transform_ee_tcp(2, 3));
  EXPECT_TRUE(detail.empty());
}

TEST(RobotProfileParser, RejectsRootedWrapperWithoutUnwrappingIt) {
  XmlRpc::XmlRpcValue wrapper;
  wrapper["space_assembly_controller"] = productionLikeProfile();

  expectProfileParseFailure(wrapper);
}

TEST(RobotProfileParser, RejectsNullOutputWithDetail) {
  std::string detail;

  EXPECT_FALSE(common::parseRobotKinematicsProfile(
      productionLikeProfile(), nullptr, &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(RobotProfileParser, RejectsEveryMissingRequiredRootKey) {
  for (const std::string &key :
       {"schema_version", "profile_name", "arm_id", "base_frame_id",
        "ee_frame_id", "home_joint_position", "tcp"}) {
    expectProfileParseFailure(productionLikeProfile(key));
  }
}

TEST(RobotProfileParser, RejectsEveryMissingRequiredTcpKey) {
  for (const std::string &key :
       {"tcp.tcp_frame_id", "tcp.rotation_ee_tcp",
        "tcp.position_ee_tcp"}) {
    expectProfileParseFailure(productionLikeProfile(key));
  }
}

TEST(RobotProfileParser, RejectsWrongSchemaTypeAndVersion) {
  for (const XmlRpc::XmlRpcValue &invalid_schema :
       {XmlRpc::XmlRpcValue(1.0), XmlRpc::XmlRpcValue("1"),
        XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue(0),
        XmlRpc::XmlRpcValue(2)}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["schema_version"] = invalid_schema;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RequiresStructRootAndTcp) {
  for (const XmlRpc::XmlRpcValue &invalid_root :
       {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue(1),
        XmlRpc::XmlRpcValue(1.0), XmlRpc::XmlRpcValue("profile")}) {
    expectProfileParseFailure(invalid_root);
  }

  for (const XmlRpc::XmlRpcValue &invalid_tcp :
       {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue(1),
        XmlRpc::XmlRpcValue(1.0), XmlRpc::XmlRpcValue("tcp")}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["tcp"] = invalid_tcp;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RejectsEmptyIdentityAndFrameStrings) {
  for (const std::string &key :
       {"profile_name", "arm_id", "base_frame_id", "ee_frame_id"}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input[key] = "";
    expectProfileParseFailure(input);
  }

  XmlRpc::XmlRpcValue empty_tcp_frame = productionLikeProfile();
  empty_tcp_frame["tcp"]["tcp_frame_id"] = "";
  expectProfileParseFailure(empty_tcp_frame);
}

TEST(RobotProfileParser, RejectsLeadingSlashAndSelfTransformFrames) {
  for (const std::string &key : {"base_frame_id", "ee_frame_id"}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input[key] = "/invalid_frame";
    expectProfileParseFailure(input);
  }

  XmlRpc::XmlRpcValue leading_slash_tcp = productionLikeProfile();
  leading_slash_tcp["tcp"]["tcp_frame_id"] = "/attachment";
  expectProfileParseFailure(leading_slash_tcp);

  XmlRpc::XmlRpcValue self_transform = productionLikeProfile();
  self_transform["tcp"]["tcp_frame_id"] = "panda_EE";
  expectProfileParseFailure(self_transform);

  XmlRpc::XmlRpcValue base_is_ee = productionLikeProfile();
  base_is_ee["ee_frame_id"] = "panda_link0";
  expectProfileParseFailure(base_is_ee);

  XmlRpc::XmlRpcValue base_is_tcp = productionLikeProfile();
  base_is_tcp["tcp"]["tcp_frame_id"] = "panda_link0";
  expectProfileParseFailure(base_is_tcp);
}

TEST(RobotProfileParser, RejectsHomeArrayTypeLengthAndElementTypes) {
  for (const XmlRpc::XmlRpcValue &invalid_home :
       {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue("home"),
        numberArray({0.0, 0.0, 0.0, 0.0, 0.0, 0.0}),
        numberArray({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0})}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["home_joint_position"] = invalid_home;
    expectProfileParseFailure(input);
  }

  for (const XmlRpc::XmlRpcValue &invalid_element :
       {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue("joint")}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["home_joint_position"][3] = invalid_element;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RejectsNonFiniteHomeValues) {
  for (const double invalid :
       {std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["home_joint_position"][4] = invalid;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RejectsRotationArrayTypeLengthAndElementTypes) {
  for (const XmlRpc::XmlRpcValue &invalid_rotation :
       {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue("rotation"),
        numberArray({1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0}),
        numberArray({1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
                     0.0})}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["tcp"]["rotation_ee_tcp"] = invalid_rotation;
    expectProfileParseFailure(input);
  }

  for (const XmlRpc::XmlRpcValue &invalid_element :
       {XmlRpc::XmlRpcValue(false), XmlRpc::XmlRpcValue("r00")}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["tcp"]["rotation_ee_tcp"][0] = invalid_element;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RejectsNonFiniteRotationValues) {
  for (const double invalid :
       {std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["tcp"]["rotation_ee_tcp"][4] = invalid;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RejectsPositionArrayTypeLengthAndElementTypes) {
  for (const XmlRpc::XmlRpcValue &invalid_position :
       {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue("position"),
        numberArray({0.0, 0.0}), numberArray({0.0, 0.0, 0.0, 0.0})}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["tcp"]["position_ee_tcp"] = invalid_position;
    expectProfileParseFailure(input);
  }

  for (const XmlRpc::XmlRpcValue &invalid_element :
       {XmlRpc::XmlRpcValue(false), XmlRpc::XmlRpcValue("z")}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["tcp"]["position_ee_tcp"][2] = invalid_element;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RejectsNonFinitePositionValues) {
  for (const double invalid :
       {std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["tcp"]["position_ee_tcp"][1] = invalid;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RejectsReflectionShearAndScaleAsNonSO3) {
  for (const XmlRpc::XmlRpcValue &invalid_rotation :
       {numberArray({1.0, 0.0, 0.0,
                     0.0, 1.0, 0.0,
                     0.0, 0.0, -1.0}),
        numberArray({1.0, 0.01, 0.0,
                     0.0, 1.0, 0.0,
                     0.0, 0.0, 1.0}),
        numberArray({1.1, 0.0, 0.0,
                     0.0, 1.0, 0.0,
                     0.0, 0.0, 1.0})}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["tcp"]["rotation_ee_tcp"] = invalid_rotation;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RejectsStrictOrthogonalityToleranceBoundary) {
  // Mathematically, R^T R - I has Frobenius norm exactly 1e-6 while
  // |det(R)-1| remains below 1e-6. The contract requires strict `< 1e-6`.
  const double boundary_scale = std::sqrt(1.0 + 1.0e-6);
  XmlRpc::XmlRpcValue input = productionLikeProfile();
  input["tcp"]["rotation_ee_tcp"] =
      numberArray({boundary_scale, 0.0, 0.0,
                   0.0, 1.0, 0.0,
                   0.0, 0.0, 1.0});

  expectProfileParseFailure(input);
}

TEST(RobotProfileParser, RejectsUnknownTcpKey) {
  XmlRpc::XmlRpcValue input = productionLikeProfile();
  input["tcp"]["rotation_tcp_ee"] =
      numberArray({1.0, 0.0, 0.0,
                   0.0, 1.0, 0.0,
                   0.0, 0.0, 1.0});

  expectProfileParseFailure(input);
}

TEST(RobotProfileParser, DerivesExactJointNamesWhenOmitted) {
  const XmlRpc::XmlRpcValue input = productionLikeProfile("joint_names");
  common::RobotKinematicsProfile profile;
  std::string detail = "sentinel";

  ASSERT_TRUE(common::parseRobotKinematicsProfile(input, &profile, &detail));
  for (std::size_t index = 0; index < profile.joint_names.size(); ++index) {
    EXPECT_EQ(std::string("panda_joint") + std::to_string(index + 1),
              profile.joint_names[index]);
  }
  EXPECT_TRUE(detail.empty());
}

TEST(RobotProfileParser, AcceptsSevenExplicitUniqueJointNames) {
  XmlRpc::XmlRpcValue input = productionLikeProfile();
  input["joint_names"] = jointNameArray(7);
  common::RobotKinematicsProfile profile;
  std::string detail = "sentinel";

  ASSERT_TRUE(common::parseRobotKinematicsProfile(input, &profile, &detail));
  for (std::size_t index = 0; index < profile.joint_names.size(); ++index) {
    EXPECT_EQ(std::string("explicit_joint_") + std::to_string(index + 1),
              profile.joint_names[index]);
  }
  EXPECT_TRUE(detail.empty());
}

TEST(RobotProfileParser, RejectsJointNamesWrongTypeOrCount) {
  for (const XmlRpc::XmlRpcValue &invalid_names :
       {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue(7),
        XmlRpc::XmlRpcValue("joint_names"), jointNameArray(6),
        jointNameArray(8)}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["joint_names"] = invalid_names;
    expectProfileParseFailure(input);
  }
}

TEST(RobotProfileParser, RejectsNonStringEmptyOrDuplicateJointNames) {
  for (const XmlRpc::XmlRpcValue &invalid_element :
       {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue(1),
        XmlRpc::XmlRpcValue(1.0)}) {
    XmlRpc::XmlRpcValue input = productionLikeProfile();
    input["joint_names"][2] = invalid_element;
    expectProfileParseFailure(input);
  }

  XmlRpc::XmlRpcValue empty_name = productionLikeProfile();
  empty_name["joint_names"][4] = "";
  expectProfileParseFailure(empty_name);

  XmlRpc::XmlRpcValue duplicate_name = productionLikeProfile();
  duplicate_name["joint_names"][4] = "panda_joint1";
  expectProfileParseFailure(duplicate_name);
}

TEST(TcpFrameParser, ParsesRequiredTcpAndClearsDetail) {
  const XmlRpc::XmlRpcValue input = canonicalTcpValue();
  common::tcp_frame::TcpFrameConfig tcp = sentinelTcp();
  std::string detail = "sentinel";

  ASSERT_TRUE(common::tcp_frame::parseRequiredTcpFrameParameters(
      input, &tcp, &detail));
  EXPECT_EQ("attachment", tcp.frame_id);
  EXPECT_DOUBLE_EQ(-0.70710678, tcp.transform_ee_tcp(0, 0));
  EXPECT_DOUBLE_EQ(0.107, tcp.transform_ee_tcp(2, 3));
  EXPECT_DOUBLE_EQ(1.0, tcp.transform_ee_tcp(3, 3));
  EXPECT_TRUE(detail.empty());
}

TEST(TcpFrameParser, RejectsNullOutputWithDetail) {
  std::string detail;

  EXPECT_FALSE(common::tcp_frame::parseRequiredTcpFrameParameters(
      canonicalTcpValue(), nullptr, &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(TcpFrameParser, RejectsLeadingSlashFrameIdTransactionally) {
  XmlRpc::XmlRpcValue input = canonicalTcpValue();
  input["tcp_frame_id"] = "/attachment";

  expectTcpParseFailure(input);
}

TEST(TcpFrameParser, LeavesOutputUnchangedAndSetsDetailOnFailure) {
  XmlRpc::XmlRpcValue missing_key;
  missing_key["tcp_frame_id"] = "attachment";
  missing_key["rotation_ee_tcp"] =
      numberArray({1.0, 0.0, 0.0,
                   0.0, 1.0, 0.0,
                   0.0, 0.0, 1.0});
  expectTcpParseFailure(missing_key);

  XmlRpc::XmlRpcValue wrong_type = canonicalTcpValue();
  wrong_type["position_ee_tcp"] = "position";
  expectTcpParseFailure(wrong_type);

  XmlRpc::XmlRpcValue non_finite = canonicalTcpValue();
  non_finite["position_ee_tcp"][0] =
      std::numeric_limits<double>::quiet_NaN();
  expectTcpParseFailure(non_finite);

  XmlRpc::XmlRpcValue unknown_key = canonicalTcpValue();
  unknown_key["position_tcp_ee"] = numberArray({0.0, 0.0, -0.107});
  expectTcpParseFailure(unknown_key);
}

TEST(RobotConfigNamespace, AcceptsCanonicalAbsoluteNamespaces) {
  for (const std::string &valid :
       {"/space_assembly/profiles/robots/panda_attachment_v1",
        "/Cell_A/Robot_2"}) {
    std::string detail = "sentinel";
    EXPECT_TRUE(common::validateAbsoluteRobotConfigNamespace(valid, &detail));
    EXPECT_TRUE(detail.empty());
  }
}

TEST(RobotConfigNamespace, RejectsInvalidNamespaceFormsWithDetail) {
  for (const std::string &invalid :
       {"", "/", "space_assembly/profiles/robots/panda", "/robots/",
        "/robots/2panda", "/robots/_panda", "/robots//panda",
        "/robots/panda-profile"}) {
    std::string detail;
    EXPECT_FALSE(
        common::validateAbsoluteRobotConfigNamespace(invalid, &detail));
    EXPECT_FALSE(detail.empty());
  }
}

}  // namespace
