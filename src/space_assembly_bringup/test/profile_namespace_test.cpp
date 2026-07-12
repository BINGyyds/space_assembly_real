#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <xmlrpcpp/XmlRpcValue.h>

namespace {

using XmlValue = XmlRpc::XmlRpcValue;

const std::set<std::string> kRobotProfileKeys = {
    "arm_id",
    "base_frame_id",
    "ee_frame_id",
    "franka_load",
    "ft_compensation_calibration",
    "gravity",
    "home_joint_position",
    "joint_names",
    "profile_name",
    "schema_version",
    "sensor_extrinsics",
    "software_torque_limits",
    "tcp",
};

const std::set<std::string> kFixtureNames = {
    "fixture_a",
    "fixture_b",
};

const std::set<std::string> kTcpKeys = {
    "position_ee_tcp",
    "rotation_ee_tcp",
    "tcp_frame_id",
};

const std::set<std::string> kSensorExtrinsicKeys = {
    "position_tcp_sensor",
    "rotation_tcp_sensor",
    "sensor_frame_id",
};

const std::set<std::string> kGravityKeys = {
    "base",
};

const std::set<std::string> kFrankaLoadKeys = {
    "center_of_mass_ee",
    "inertia_com_ee",
    "mass",
};

const std::set<std::string> kFtCalibrationKeys = {
    "approved",
    "center_of_mass_tcp",
    "force_bias_tcp",
    "mass",
    "source",
    "torque_bias_tcp",
    "valid",
};

const std::set<std::string> kSoftwareTorqueLimitKeys = {
    "absolute_torque_limit",
    "max_torque_rate",
};

std::set<std::string> structKeys(const XmlValue &value) {
  std::set<std::string> keys;
  for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
    keys.insert(iterator->first);
  }
  return keys;
}

void expectString(const XmlValue &parent, const std::string &key,
                  const std::string &expected) {
  ASSERT_EQ(XmlValue::TypeStruct, parent.getType());
  ASSERT_TRUE(parent.hasMember(key)) << "missing key: " << key;
  const XmlValue &value = parent[key];
  ASSERT_EQ(XmlValue::TypeString, value.getType()) << "key: " << key;
  EXPECT_EQ(expected, static_cast<std::string>(value)) << "key: " << key;
}

void expectBool(const XmlValue &parent, const std::string &key,
                const bool expected) {
  ASSERT_EQ(XmlValue::TypeStruct, parent.getType());
  ASSERT_TRUE(parent.hasMember(key)) << "missing key: " << key;
  const XmlValue &value = parent[key];
  ASSERT_EQ(XmlValue::TypeBoolean, value.getType()) << "key: " << key;
  EXPECT_EQ(expected, static_cast<bool>(value)) << "key: " << key;
}

void expectInteger(const XmlValue &parent, const std::string &key,
                   const int expected) {
  ASSERT_EQ(XmlValue::TypeStruct, parent.getType());
  ASSERT_TRUE(parent.hasMember(key)) << "missing key: " << key;
  const XmlValue &value = parent[key];
  ASSERT_EQ(XmlValue::TypeInt, value.getType()) << "key: " << key;
  EXPECT_EQ(expected, static_cast<int>(value)) << "key: " << key;
}

double numericValue(const XmlValue &value) {
  if (value.getType() == XmlValue::TypeInt) {
    return static_cast<int>(value);
  }
  return static_cast<double>(value);
}

void expectNumber(const XmlValue &parent, const std::string &key,
                  const double expected) {
  ASSERT_EQ(XmlValue::TypeStruct, parent.getType());
  ASSERT_TRUE(parent.hasMember(key)) << "missing key: " << key;
  const XmlValue &value = parent[key];
  ASSERT_TRUE(value.getType() == XmlValue::TypeInt ||
              value.getType() == XmlValue::TypeDouble)
      << "key: " << key;
  EXPECT_DOUBLE_EQ(expected, numericValue(value)) << "key: " << key;
}

void expectNumberArray(const XmlValue &parent, const std::string &key,
                       const std::vector<double> &expected) {
  ASSERT_EQ(XmlValue::TypeStruct, parent.getType());
  ASSERT_TRUE(parent.hasMember(key)) << "missing key: " << key;
  const XmlValue &value = parent[key];
  ASSERT_EQ(XmlValue::TypeArray, value.getType()) << "key: " << key;
  ASSERT_EQ(static_cast<int>(expected.size()), value.size()) << "key: " << key;
  for (int index = 0; index < value.size(); ++index) {
    ASSERT_TRUE(value[index].getType() == XmlValue::TypeInt ||
                value[index].getType() == XmlValue::TypeDouble)
        << "key: " << key << " index: " << index;
    EXPECT_DOUBLE_EQ(expected[static_cast<std::size_t>(index)],
                     numericValue(value[index]))
        << "key: " << key << " index: " << index;
  }
}

void expectStringArray(const XmlValue &parent, const std::string &key,
                       const std::vector<std::string> &expected) {
  ASSERT_EQ(XmlValue::TypeStruct, parent.getType());
  ASSERT_TRUE(parent.hasMember(key)) << "missing key: " << key;
  const XmlValue &value = parent[key];
  ASSERT_EQ(XmlValue::TypeArray, value.getType()) << "key: " << key;
  ASSERT_EQ(static_cast<int>(expected.size()), value.size()) << "key: " << key;
  for (int index = 0; index < value.size(); ++index) {
    ASSERT_EQ(XmlValue::TypeString, value[index].getType())
        << "key: " << key << " index: " << index;
    EXPECT_EQ(expected[static_cast<std::size_t>(index)],
              static_cast<std::string>(value[index]))
        << "key: " << key << " index: " << index;
  }
}

void expectFixtureA(const XmlValue &profile) {
  ASSERT_EQ(XmlValue::TypeStruct, profile.getType());
  EXPECT_EQ(kRobotProfileKeys, structKeys(profile));
  expectInteger(profile, "schema_version", 1);
  expectString(profile, "profile_name", "fixture_a");
  expectString(profile, "arm_id", "fixture_a_arm");
  expectString(profile, "base_frame_id", "fixture_a_base");
  expectString(profile, "ee_frame_id", "fixture_a_ee");
  expectStringArray(profile, "joint_names",
                    {"fixture_a_joint1", "fixture_a_joint2",
                     "fixture_a_joint3", "fixture_a_joint4",
                     "fixture_a_joint5", "fixture_a_joint6",
                     "fixture_a_joint7"});
  expectNumberArray(profile, "home_joint_position",
                    {0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70});

  const XmlValue &tcp = profile["tcp"];
  ASSERT_EQ(XmlValue::TypeStruct, tcp.getType());
  EXPECT_EQ(kTcpKeys, structKeys(tcp));
  expectString(tcp, "tcp_frame_id", "fixture_a_tcp");
  expectNumberArray(tcp, "rotation_ee_tcp",
                    {1.0, 0.0, 0.0,
                     0.0, 1.0, 0.0,
                     0.0, 0.0, 1.0});
  expectNumberArray(tcp, "position_ee_tcp", {0.10, 0.20, 0.30});

  const XmlValue &sensor = profile["sensor_extrinsics"];
  ASSERT_EQ(XmlValue::TypeStruct, sensor.getType());
  EXPECT_EQ(kSensorExtrinsicKeys, structKeys(sensor));
  expectString(sensor, "sensor_frame_id", "fixture_a_sensor");
  expectNumberArray(sensor, "rotation_tcp_sensor",
                    {1.0, 0.0, 0.0,
                     0.0, 1.0, 0.0,
                     0.0, 0.0, 1.0});
  expectNumberArray(sensor, "position_tcp_sensor", {0.01, 0.02, 0.03});

  const XmlValue &gravity = profile["gravity"];
  ASSERT_EQ(XmlValue::TypeStruct, gravity.getType());
  EXPECT_EQ(kGravityKeys, structKeys(gravity));
  expectNumberArray(gravity, "base", {0.0, 0.0, -9.70});

  const XmlValue &load = profile["franka_load"];
  ASSERT_EQ(XmlValue::TypeStruct, load.getType());
  EXPECT_EQ(kFrankaLoadKeys, structKeys(load));
  expectNumber(load, "mass", 1.10);
  expectNumberArray(load, "center_of_mass_ee", {0.01, 0.02, 0.03});
  expectNumberArray(load, "inertia_com_ee",
                    {0.010, 0.0, 0.0,
                     0.0, 0.011, 0.0,
                     0.0, 0.0, 0.012});

  const XmlValue &calibration = profile["ft_compensation_calibration"];
  ASSERT_EQ(XmlValue::TypeStruct, calibration.getType());
  EXPECT_EQ(kFtCalibrationKeys, structKeys(calibration));
  expectBool(calibration, "approved", false);
  expectBool(calibration, "valid", false);
  expectString(calibration, "source", "fixture_a_only");
  expectNumber(calibration, "mass", 0.11);
  expectNumberArray(calibration, "center_of_mass_tcp",
                    {0.011, 0.012, 0.013});
  expectNumberArray(calibration, "force_bias_tcp", {0.11, 0.12, 0.13});
  expectNumberArray(calibration, "torque_bias_tcp",
                    {0.011, 0.012, 0.013});

  const XmlValue &limits = profile["software_torque_limits"];
  ASSERT_EQ(XmlValue::TypeStruct, limits.getType());
  EXPECT_EQ(kSoftwareTorqueLimitKeys, structKeys(limits));
  expectNumberArray(limits, "absolute_torque_limit",
                    {11.0, 12.0, 13.0, 14.0, 15.0, 16.0, 17.0});
  expectNumberArray(limits, "max_torque_rate",
                    {101.0, 102.0, 103.0, 104.0, 105.0, 106.0, 107.0});
}

void expectFixtureB(const XmlValue &profile) {
  ASSERT_EQ(XmlValue::TypeStruct, profile.getType());
  EXPECT_EQ(kRobotProfileKeys, structKeys(profile));
  expectInteger(profile, "schema_version", 1);
  expectString(profile, "profile_name", "fixture_b");
  expectString(profile, "arm_id", "fixture_b_arm");
  expectString(profile, "base_frame_id", "fixture_b_base");
  expectString(profile, "ee_frame_id", "fixture_b_ee");
  expectStringArray(profile, "joint_names",
                    {"fixture_b_joint1", "fixture_b_joint2",
                     "fixture_b_joint3", "fixture_b_joint4",
                     "fixture_b_joint5", "fixture_b_joint6",
                     "fixture_b_joint7"});
  expectNumberArray(profile, "home_joint_position",
                    {-0.10, -0.20, -0.30, -0.40, -0.50, -0.60, -0.70});

  const XmlValue &tcp = profile["tcp"];
  ASSERT_EQ(XmlValue::TypeStruct, tcp.getType());
  EXPECT_EQ(kTcpKeys, structKeys(tcp));
  expectString(tcp, "tcp_frame_id", "fixture_b_tcp");
  expectNumberArray(tcp, "rotation_ee_tcp",
                    {0.0, -1.0, 0.0,
                     1.0, 0.0, 0.0,
                     0.0, 0.0, 1.0});
  expectNumberArray(tcp, "position_ee_tcp", {-0.40, -0.50, -0.60});

  const XmlValue &sensor = profile["sensor_extrinsics"];
  ASSERT_EQ(XmlValue::TypeStruct, sensor.getType());
  EXPECT_EQ(kSensorExtrinsicKeys, structKeys(sensor));
  expectString(sensor, "sensor_frame_id", "fixture_b_sensor");
  expectNumberArray(sensor, "rotation_tcp_sensor",
                    {-1.0, 0.0, 0.0,
                     0.0, -1.0, 0.0,
                     0.0, 0.0, 1.0});
  expectNumberArray(sensor, "position_tcp_sensor", {-0.04, -0.05, -0.06});

  const XmlValue &gravity = profile["gravity"];
  ASSERT_EQ(XmlValue::TypeStruct, gravity.getType());
  EXPECT_EQ(kGravityKeys, structKeys(gravity));
  expectNumberArray(gravity, "base", {0.0, 0.0, -9.81});

  const XmlValue &load = profile["franka_load"];
  ASSERT_EQ(XmlValue::TypeStruct, load.getType());
  EXPECT_EQ(kFrankaLoadKeys, structKeys(load));
  expectNumber(load, "mass", 2.20);
  expectNumberArray(load, "center_of_mass_ee", {-0.04, -0.05, -0.06});
  expectNumberArray(load, "inertia_com_ee",
                    {0.020, 0.0, 0.0,
                     0.0, 0.021, 0.0,
                     0.0, 0.0, 0.022});

  const XmlValue &calibration = profile["ft_compensation_calibration"];
  ASSERT_EQ(XmlValue::TypeStruct, calibration.getType());
  EXPECT_EQ(kFtCalibrationKeys, structKeys(calibration));
  expectBool(calibration, "approved", false);
  expectBool(calibration, "valid", false);
  expectString(calibration, "source", "fixture_b_only");
  expectNumber(calibration, "mass", 0.22);
  expectNumberArray(calibration, "center_of_mass_tcp",
                    {-0.021, -0.022, -0.023});
  expectNumberArray(calibration, "force_bias_tcp", {-0.21, -0.22, -0.23});
  expectNumberArray(calibration, "torque_bias_tcp",
                    {-0.021, -0.022, -0.023});

  const XmlValue &limits = profile["software_torque_limits"];
  ASSERT_EQ(XmlValue::TypeStruct, limits.getType());
  EXPECT_EQ(kSoftwareTorqueLimitKeys, structKeys(limits));
  expectNumberArray(limits, "absolute_torque_limit",
                    {21.0, 22.0, 23.0, 24.0, 25.0, 26.0, 27.0});
  expectNumberArray(limits, "max_torque_rate",
                    {201.0, 202.0, 203.0, 204.0, 205.0, 206.0, 207.0});
}

TEST(ProfileNamespace, LoadsCompleteProfilesWithoutCrossNamespaceLeakage) {
  ros::NodeHandle node_handle;
  ros::NodeHandle private_node_handle("~");
  std::string profile_root_ns;
  ASSERT_TRUE(private_node_handle.getParam("profile_root_ns", profile_root_ns));
  ASSERT_FALSE(profile_root_ns.empty());
  ASSERT_EQ('/', profile_root_ns.front());

  XmlValue profile_root;
  ASSERT_TRUE(node_handle.getParam(profile_root_ns, profile_root));
  ASSERT_EQ(XmlValue::TypeStruct, profile_root.getType());
  EXPECT_EQ(kFixtureNames, structKeys(profile_root));
  ASSERT_TRUE(profile_root.hasMember("fixture_a"));
  ASSERT_TRUE(profile_root.hasMember("fixture_b"));
  const XmlValue &fixture_a = profile_root["fixture_a"];
  const XmlValue &fixture_b = profile_root["fixture_b"];
  expectFixtureA(fixture_a);
  expectFixtureB(fixture_b);

  ASSERT_EQ(XmlValue::TypeStruct,
            fixture_a["ft_compensation_calibration"].getType());
  ASSERT_EQ(XmlValue::TypeStruct,
            fixture_b["ft_compensation_calibration"].getType());
  ASSERT_TRUE(fixture_a["ft_compensation_calibration"].hasMember("source"));
  ASSERT_TRUE(fixture_b["ft_compensation_calibration"].hasMember("source"));
  ASSERT_EQ(XmlValue::TypeString,
            fixture_a["ft_compensation_calibration"]["source"].getType());
  ASSERT_EQ(XmlValue::TypeString,
            fixture_b["ft_compensation_calibration"]["source"].getType());
  EXPECT_NE("fixture_b_only",
            static_cast<std::string>(
                fixture_a["ft_compensation_calibration"]["source"]));
  EXPECT_NE("fixture_a_only",
            static_cast<std::string>(
                fixture_b["ft_compensation_calibration"]["source"]));

  EXPECT_FALSE(
      node_handle.hasParam(profile_root_ns + "/fixture_a/stale_sentinel"));
  EXPECT_FALSE(node_handle.hasParam("/tcp"));
  EXPECT_FALSE(node_handle.hasParam("/frames"));
  EXPECT_FALSE(node_handle.hasParam("/controller/homepos"));
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "profile_namespace_rostest");
  return RUN_ALL_TESTS();
}
