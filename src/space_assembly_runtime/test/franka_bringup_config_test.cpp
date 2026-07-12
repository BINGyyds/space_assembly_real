#include <array>
#include <limits>
#include <string>
#include <type_traits>

#include <gtest/gtest.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <space_assembly_runtime/franka_bringup_config.h>

namespace runtime = space_assembly_runtime;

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

XmlValue robotEnvelope() {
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

  root["franka_load"]["mass"] = 0.609;
  root["franka_load"]["center_of_mass_ee"] =
      numberArray({0.0, 0.0, 0.132});
  root["franka_load"]["inertia_com_ee"] =
      numberArray({0.0003, 0.0, 0.0,
                   0.0, 0.0003, 0.0,
                   0.0, 0.0, 0.0002});

  root["ft_compensation_calibration"]["approved"] = false;
  root["ft_compensation_calibration"]["valid"] = false;
  root["ft_compensation_calibration"]["mass"] = 0.184227275;
  root["ft_compensation_calibration"]["center_of_mass_tcp"] =
      numberArray({0.0, 0.0, 0.046});
  root["ft_compensation_calibration"]["force_bias_tcp"] =
      numberArray({0.7, -1.0, 1.2});
  root["ft_compensation_calibration"]["torque_bias_tcp"] =
      numberArray({0.04, 0.02, 0.001});
  return root;
}

runtime::FrankaLoadConfig sentinel() {
  runtime::FrankaLoadConfig value;
  value.mass = 77.0;
  value.center_of_mass_ee = Eigen::Vector3d::Constant(78.0);
  value.inertia_com_ee = Eigen::Matrix3d::Constant(79.0);
  return value;
}

void expectSentinel(const runtime::FrankaLoadConfig &value) {
  EXPECT_DOUBLE_EQ(77.0, value.mass);
  EXPECT_EQ(Eigen::Vector3d::Constant(78.0), value.center_of_mass_ee);
  EXPECT_EQ(Eigen::Matrix3d::Constant(79.0), value.inertia_com_ee);
}

void expectFailure(const XmlValue &input) {
  runtime::FrankaLoadConfig output = sentinel();
  std::string detail;
  EXPECT_FALSE(runtime::parseFrankaLoadConfig(input, &output, &detail));
  EXPECT_FALSE(detail.empty());
  expectSentinel(output);
}

static_assert(std::is_same_v<
              decltype(runtime::parseFrankaLoadConfig),
              bool(const XmlValue &, runtime::FrankaLoadConfig *,
                   std::string *)>);

TEST(FrankaBringupConfig, SerializesEveryServicePayloadFieldColumnMajor) {
  runtime::FrankaLoadConfig config;
  config.mass = 7.25;
  config.center_of_mass_ee = Eigen::Vector3d(-1.5, 2.75, -3.125);
  config.inertia_com_ee << 11.0, 12.0, 13.0,
                           21.0, 22.0, 23.0,
                           31.0, 32.0, 33.0;

  const runtime::FrankaLoadServicePayload payload =
      runtime::makeFrankaLoadServicePayload(config);

  EXPECT_DOUBLE_EQ(7.25, payload.mass);
  const std::array<double, 3> expected_center = {-1.5, 2.75, -3.125};
  for (std::size_t index = 0; index < expected_center.size(); ++index) {
    EXPECT_DOUBLE_EQ(expected_center[index], payload.center_of_mass[index]);
  }
  const std::array<double, 9> expected_inertia = {
      11.0, 21.0, 31.0,
      12.0, 22.0, 32.0,
      13.0, 23.0, 33.0,
  };
  for (std::size_t index = 0; index < expected_inertia.size(); ++index) {
    EXPECT_DOUBLE_EQ(expected_inertia[index],
                     payload.inertia_column_major[index]);
  }
}

TEST(FrankaBringupConfig, ParsesOnlyTheFrankaLoadModel) {
  runtime::FrankaLoadConfig output;
  std::string detail = "sentinel";

  ASSERT_TRUE(runtime::parseFrankaLoadConfig(robotEnvelope(), &output, &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  EXPECT_DOUBLE_EQ(0.609, output.mass);
  EXPECT_EQ(Eigen::Vector3d(0.0, 0.0, 0.132), output.center_of_mass_ee);
  EXPECT_DOUBLE_EQ(0.0003, output.inertia_com_ee(0, 0));
  EXPECT_DOUBLE_EQ(0.0002, output.inertia_com_ee(2, 2));
  EXPECT_NE(0.184227275, output.mass);
}

TEST(FrankaBringupConfig, RejectsNullOutput) {
  std::string detail;
  EXPECT_FALSE(runtime::parseFrankaLoadConfig(robotEnvelope(), nullptr, &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(FrankaBringupConfig, RequiresEveryOwnedKey) {
  for (const std::string &key :
       {"mass", "center_of_mass_ee", "inertia_com_ee"}) {
    XmlValue input = robotEnvelope();
    removeMember(&input["franka_load"], key);
    expectFailure(input);
  }
}

TEST(FrankaBringupConfig, RequiresOwnedStructAndNumericMass) {
  for (const XmlValue &invalid : {XmlValue(true), XmlValue(1), XmlValue(1.0),
                                  XmlValue("load")}) {
    XmlValue input = robotEnvelope();
    input["franka_load"] = invalid;
    expectFailure(input);
  }
  for (const XmlValue &invalid : {XmlValue(true), XmlValue("0.609")}) {
    XmlValue input = robotEnvelope();
    input["franka_load"]["mass"] = invalid;
    expectFailure(input);
  }
}

TEST(FrankaBringupConfig, RequiresExactNumericArrayShapes) {
  for (const XmlValue &invalid :
       {XmlValue(true), XmlValue("center"), numberArray({0.0, 0.0}),
        numberArray({0.0, 0.0, 0.0, 0.0})}) {
    XmlValue input = robotEnvelope();
    input["franka_load"]["center_of_mass_ee"] = invalid;
    expectFailure(input);
  }
  for (const XmlValue &invalid :
       {XmlValue(true), XmlValue("inertia"),
        numberArray({1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0}),
        numberArray({1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0})}) {
    XmlValue input = robotEnvelope();
    input["franka_load"]["inertia_com_ee"] = invalid;
    expectFailure(input);
  }
  XmlValue nonnumeric_center = robotEnvelope();
  nonnumeric_center["franka_load"]["center_of_mass_ee"][1] = true;
  expectFailure(nonnumeric_center);
  XmlValue nonnumeric_inertia = robotEnvelope();
  nonnumeric_inertia["franka_load"]["inertia_com_ee"][5] = "zero";
  expectFailure(nonnumeric_inertia);
}

TEST(FrankaBringupConfig, NeverFallsBackToFtCalibrationMass) {
  XmlValue input = robotEnvelope();
  removeMember(&input["franka_load"], "mass");
  expectFailure(input);
}

TEST(FrankaBringupConfig, RejectsNonFiniteNumbersTransactionally) {
  for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity()}) {
    XmlValue mass = robotEnvelope();
    mass["franka_load"]["mass"] = invalid;
    expectFailure(mass);

    XmlValue center = robotEnvelope();
    center["franka_load"]["center_of_mass_ee"][1] = invalid;
    expectFailure(center);

    XmlValue inertia = robotEnvelope();
    inertia["franka_load"]["inertia_com_ee"][8] = invalid;
    expectFailure(inertia);
  }
}

TEST(FrankaBringupConfig, RejectsNonPositiveMassAndUnknownOwnedKeys) {
  for (double invalid : {0.0, -0.1}) {
    XmlValue input = robotEnvelope();
    input["franka_load"]["mass"] = invalid;
    expectFailure(input);
  }
  XmlValue unknown = robotEnvelope();
  unknown["franka_load"]["fallback_mass"] = 0.184227275;
  expectFailure(unknown);
}

TEST(FrankaBringupConfig, RejectsNonSymmetricInertia) {
  XmlValue input = robotEnvelope();
  input["franka_load"]["inertia_com_ee"][1] = 1.0e-5;
  input["franka_load"]["inertia_com_ee"][3] = 0.0;
  expectFailure(input);
}

TEST(FrankaBringupConfig, RejectsNonPsdInertia) {
  XmlValue input = robotEnvelope();
  input["franka_load"]["inertia_com_ee"] =
      numberArray({-1.0e-4, 0.0, 0.0,
                   0.0, 2.0e-4, 0.0,
                   0.0, 0.0, 2.0e-4});
  expectFailure(input);
}

TEST(FrankaBringupConfig, RejectsRigidBodyTriangleViolation) {
  XmlValue input = robotEnvelope();
  input["franka_load"]["inertia_com_ee"] =
      numberArray({0.001, 0.0, 0.0,
                   0.0, 0.001, 0.0,
                   0.0, 0.0, 0.003});
  expectFailure(input);
}

TEST(FrankaBringupConfig, AcceptsScaleAwareBoundaryNoise) {
  XmlValue input = robotEnvelope();
  input["franka_load"]["inertia_com_ee"] =
      numberArray({0.001, 5.0e-13, 0.0,
                   0.0, 0.001, 0.0,
                   0.0, 0.0, 0.002000000001});
  runtime::FrankaLoadConfig output;
  std::string detail;
  ASSERT_TRUE(runtime::parseFrankaLoadConfig(input, &output, &detail)) << detail;
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      EXPECT_DOUBLE_EQ(output.inertia_com_ee(row, column),
                       output.inertia_com_ee(column, row));
    }
  }
  EXPECT_DOUBLE_EQ(2.5e-13, output.inertia_com_ee(0, 1));
  EXPECT_DOUBLE_EQ(2.5e-13, output.inertia_com_ee(1, 0));
}

TEST(FrankaBringupConfig, RequiresDirectVersionedRobotEnvelope) {
  XmlValue rooted;
  rooted["panda_attachment_v1"] = robotEnvelope();
  expectFailure(rooted);

  XmlValue wrong_version = robotEnvelope();
  wrong_version["schema_version"] = 2;
  expectFailure(wrong_version);

  for (const XmlValue &invalid_version :
       {XmlValue(true), XmlValue(1.0), XmlValue("1")}) {
    XmlValue input = robotEnvelope();
    input["schema_version"] = invalid_version;
    expectFailure(input);
  }

  XmlValue missing_name = robotEnvelope();
  removeMember(&missing_name, "profile_name");
  expectFailure(missing_name);

  XmlValue empty_name = robotEnvelope();
  empty_name["profile_name"] = "";
  expectFailure(empty_name);
}

}  // namespace
