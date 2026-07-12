#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <space_assembly_runtime/collision_profile.h>

namespace runtime = space_assembly_runtime;

namespace {

using XmlValue = XmlRpc::XmlRpcValue;

constexpr std::array<double, 7> kTorqueCaps = {
    20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0};
constexpr std::array<double, 6> kForceCaps = {
    20.0, 20.0, 20.0, 25.0, 25.0, 25.0};

const std::array<const char *, 4> kTorqueKeys = {
    "lower_torque_thresholds_acceleration",
    "upper_torque_thresholds_acceleration",
    "lower_torque_thresholds_nominal",
    "upper_torque_thresholds_nominal",
};
const std::array<const char *, 4> kForceKeys = {
    "lower_force_thresholds_acceleration",
    "upper_force_thresholds_acceleration",
    "lower_force_thresholds_nominal",
    "upper_force_thresholds_nominal",
};
const std::array<const char *, 13> kRequiredRootKeys = {
    "schema_version",
    "profile_id",
    "profile_version",
    "approved",
    "service",
    "lower_torque_thresholds_acceleration",
    "upper_torque_thresholds_acceleration",
    "lower_torque_thresholds_nominal",
    "upper_torque_thresholds_nominal",
    "lower_force_thresholds_acceleration",
    "upper_force_thresholds_acceleration",
    "lower_force_thresholds_nominal",
    "upper_force_thresholds_nominal",
};

template <std::size_t Size>
XmlValue integerArray(const std::array<double, Size> &values) {
  XmlValue output;
  output.setSize(static_cast<int>(Size));
  for (std::size_t index = 0; index < Size; ++index) {
    output[static_cast<int>(index)] = static_cast<int>(values[index]);
  }
  return output;
}

XmlValue repeatedArray(int size, double value) {
  XmlValue output;
  output.setSize(size);
  for (int index = 0; index < size; ++index) {
    output[index] = value;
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

XmlValue validProfile() {
  XmlValue root;
  root["schema_version"] = 1;
  root["profile_id"] = "panda_conservative";
  root["profile_version"] = 1;
  root["approved"] = true;
  root["service"]["name"] = "/franka_control/set_full_collision_behavior";
  root["service"]["wait_timeout"] = 5.0;

  for (const char *key : kTorqueKeys) {
    root[key] = integerArray(kTorqueCaps);
  }
  for (const char *key : kForceKeys) {
    root[key] = integerArray(kForceCaps);
  }
  return root;
}

runtime::CollisionProfile sentinel() {
  runtime::CollisionProfile profile;
  profile.profile_id = "sentinel";
  profile.profile_version = 77;
  profile.approved = false;
  profile.service.name = "/sentinel/service";
  profile.service.wait_timeout = 78.0;
  profile.lower_torque_acceleration.fill(79.0);
  profile.upper_torque_acceleration.fill(80.0);
  profile.lower_torque_nominal.fill(81.0);
  profile.upper_torque_nominal.fill(82.0);
  profile.lower_force_acceleration.fill(83.0);
  profile.upper_force_acceleration.fill(84.0);
  profile.lower_force_nominal.fill(85.0);
  profile.upper_force_nominal.fill(86.0);
  return profile;
}

void expectSentinel(const runtime::CollisionProfile &profile) {
  EXPECT_EQ("sentinel", profile.profile_id);
  EXPECT_EQ(77, profile.profile_version);
  EXPECT_FALSE(profile.approved);
  EXPECT_EQ("/sentinel/service", profile.service.name);
  EXPECT_DOUBLE_EQ(78.0, profile.service.wait_timeout);
  EXPECT_EQ((std::array<double, 7>{79.0, 79.0, 79.0, 79.0, 79.0, 79.0,
                                   79.0}),
            profile.lower_torque_acceleration);
  EXPECT_EQ((std::array<double, 7>{80.0, 80.0, 80.0, 80.0, 80.0, 80.0,
                                   80.0}),
            profile.upper_torque_acceleration);
  EXPECT_EQ((std::array<double, 7>{81.0, 81.0, 81.0, 81.0, 81.0, 81.0,
                                   81.0}),
            profile.lower_torque_nominal);
  EXPECT_EQ((std::array<double, 7>{82.0, 82.0, 82.0, 82.0, 82.0, 82.0,
                                   82.0}),
            profile.upper_torque_nominal);
  EXPECT_EQ((std::array<double, 6>{83.0, 83.0, 83.0, 83.0, 83.0, 83.0}),
            profile.lower_force_acceleration);
  EXPECT_EQ((std::array<double, 6>{84.0, 84.0, 84.0, 84.0, 84.0, 84.0}),
            profile.upper_force_acceleration);
  EXPECT_EQ((std::array<double, 6>{85.0, 85.0, 85.0, 85.0, 85.0, 85.0}),
            profile.lower_force_nominal);
  EXPECT_EQ((std::array<double, 6>{86.0, 86.0, 86.0, 86.0, 86.0, 86.0}),
            profile.upper_force_nominal);
}

void expectFailure(const XmlValue &input) {
  runtime::CollisionProfile output = sentinel();
  std::string detail;
  EXPECT_FALSE(runtime::parseCollisionProfile(input, &output, &detail));
  EXPECT_FALSE(detail.empty());
  expectSentinel(output);
}

static_assert(
    std::is_same_v<decltype(runtime::parseCollisionProfile),
                   bool(const XmlValue &, runtime::CollisionProfile *,
                        std::string *)>);

TEST(CollisionProfile, ParsesCanonicalApprovedProfileExactly) {
  runtime::CollisionProfile output;
  std::string detail = "sentinel";

  ASSERT_TRUE(runtime::parseCollisionProfile(validProfile(), &output, &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  EXPECT_EQ("panda_conservative", output.profile_id);
  EXPECT_EQ(1, output.profile_version);
  EXPECT_TRUE(output.approved);
  EXPECT_EQ("/franka_control/set_full_collision_behavior",
            output.service.name);
  EXPECT_DOUBLE_EQ(5.0, output.service.wait_timeout);
  EXPECT_EQ(kTorqueCaps, output.lower_torque_acceleration);
  EXPECT_EQ(kTorqueCaps, output.upper_torque_acceleration);
  EXPECT_EQ(kTorqueCaps, output.lower_torque_nominal);
  EXPECT_EQ(kTorqueCaps, output.upper_torque_nominal);
  EXPECT_EQ(kForceCaps, output.lower_force_acceleration);
  EXPECT_EQ(kForceCaps, output.upper_force_acceleration);
  EXPECT_EQ(kForceCaps, output.lower_force_nominal);
  EXPECT_EQ(kForceCaps, output.upper_force_nominal);
}

TEST(CollisionProfile, RejectsNullOutputAndPermitsNullDetail) {
  std::string detail;
  EXPECT_FALSE(
      runtime::parseCollisionProfile(validProfile(), nullptr, &detail));
  EXPECT_FALSE(detail.empty());
  EXPECT_FALSE(runtime::parseCollisionProfile(validProfile(), nullptr,
                                               nullptr));

  runtime::CollisionProfile output;
  EXPECT_TRUE(
      runtime::parseCollisionProfile(validProfile(), &output, nullptr));
  XmlValue invalid = validProfile();
  invalid["approved"] = false;
  runtime::CollisionProfile unchanged = sentinel();
  EXPECT_FALSE(runtime::parseCollisionProfile(invalid, &unchanged, nullptr));
  expectSentinel(unchanged);
}

TEST(CollisionProfile, RequiresDirectStructAndEveryRootKey) {
  for (const XmlValue &invalid :
       {XmlValue(), XmlValue(true), XmlValue(1), XmlValue(1.0),
        XmlValue("profile"), repeatedArray(13, 1.0)}) {
    expectFailure(invalid);
  }
  for (const char *key : kRequiredRootKeys) {
    XmlValue input = validProfile();
    removeMember(&input, key);
    expectFailure(input);
  }
  XmlValue rooted;
  rooted["panda_conservative_v1"] = validProfile();
  expectFailure(rooted);
}

TEST(CollisionProfile, RejectsUnknownAndLegacyRootKeys) {
  for (const char *key : {"description", "configure", "torque_threshold",
                          "force_threshold"}) {
    XmlValue input = validProfile();
    input[key] = key;
    expectFailure(input);
  }
}

TEST(CollisionProfile, RequiresExactIntegerSchemaVersionOne) {
  for (const XmlValue &invalid : {XmlValue(true), XmlValue(1.0), XmlValue("1"),
                                  XmlValue(0), XmlValue(2), XmlValue(-1)}) {
    XmlValue input = validProfile();
    input["schema_version"] = invalid;
    expectFailure(input);
  }
}

TEST(CollisionProfile, RequiresNonEmptyStringProfileId) {
  for (const XmlValue &invalid : {XmlValue(true), XmlValue(1), XmlValue(1.0),
                                  XmlValue(""), XmlValue("   "),
                                  XmlValue("_panda"), XmlValue("1panda"),
                                  XmlValue("panda-conservative"),
                                  XmlValue("panda conservative"),
                                  XmlValue("panda/conservative")}) {
    XmlValue input = validProfile();
    input["profile_id"] = invalid;
    expectFailure(input);
  }
}

TEST(CollisionProfile, RequiresPositiveIntegerProfileVersion) {
  for (const XmlValue &invalid : {XmlValue(true), XmlValue(1.0), XmlValue("1"),
                                  XmlValue(0), XmlValue(-1)}) {
    XmlValue input = validProfile();
    input["profile_version"] = invalid;
    expectFailure(input);
  }

  XmlValue input = validProfile();
  input["profile_version"] = std::numeric_limits<int>::max();
  runtime::CollisionProfile output;
  std::string detail;
  ASSERT_TRUE(runtime::parseCollisionProfile(input, &output, &detail))
      << detail;
  EXPECT_EQ(std::numeric_limits<int>::max(), output.profile_version);
}

TEST(CollisionProfile, RequiresLiteralBooleanApprovalTrue) {
  for (const XmlValue &invalid : {XmlValue(false), XmlValue(1), XmlValue(1.0),
                                  XmlValue("true")}) {
    XmlValue input = validProfile();
    input["approved"] = invalid;
    expectFailure(input);
  }
}

TEST(CollisionProfile, RequiresExactServiceSchema) {
  for (const XmlValue &invalid : {XmlValue(), XmlValue(true), XmlValue(1),
                                  XmlValue(1.0), XmlValue("service"),
                                  repeatedArray(2, 1.0)}) {
    XmlValue input = validProfile();
    input["service"] = invalid;
    expectFailure(input);
  }
  for (const char *key : {"name", "wait_timeout"}) {
    XmlValue input = validProfile();
    removeMember(&input["service"], key);
    expectFailure(input);
  }
  XmlValue unknown = validProfile();
  unknown["service"]["retries"] = 3;
  expectFailure(unknown);
}

TEST(CollisionProfile, RequiresValidAbsoluteServiceName) {
  const std::vector<XmlValue> invalid = {
      XmlValue(true),
      XmlValue(1),
      XmlValue(1.0),
      XmlValue(""),
      XmlValue("/"),
      XmlValue("relative/service"),
      XmlValue("/trailing/"),
      XmlValue("/double//slash"),
      XmlValue("/contains space"),
      XmlValue("/~private"),
      XmlValue("/1starts_with_digit"),
  };
  for (const XmlValue &value : invalid) {
    XmlValue input = validProfile();
    input["service"]["name"] = value;
    expectFailure(input);
  }

  for (const char *name : {"/_private", "/a", "/a_1/b2"}) {
    XmlValue input = validProfile();
    input["service"]["name"] = name;
    runtime::CollisionProfile output;
    std::string detail;
    EXPECT_TRUE(runtime::parseCollisionProfile(input, &output, &detail))
        << name << ": " << detail;
  }
}

TEST(CollisionProfile, BoundsFinitePositiveServiceWaitTimeout) {
  for (double invalid : {0.0, -1.0,
                         std::nextafter(60.0,
                                        std::numeric_limits<double>::infinity()),
                         std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity()}) {
    XmlValue input = validProfile();
    input["service"]["wait_timeout"] = invalid;
    expectFailure(input);
  }
  for (const XmlValue &invalid : {XmlValue(true), XmlValue("5")}) {
    XmlValue input = validProfile();
    input["service"]["wait_timeout"] = invalid;
    expectFailure(input);
  }

  for (double valid : {std::numeric_limits<double>::denorm_min(), 60.0}) {
    XmlValue input = validProfile();
    input["service"]["wait_timeout"] = valid;
    runtime::CollisionProfile output;
    std::string detail;
    ASSERT_TRUE(runtime::parseCollisionProfile(input, &output, &detail))
        << detail;
    EXPECT_DOUBLE_EQ(valid, output.service.wait_timeout);
  }
  XmlValue integer_timeout = validProfile();
  integer_timeout["service"]["wait_timeout"] = 5;
  runtime::CollisionProfile output;
  std::string detail;
  EXPECT_TRUE(runtime::parseCollisionProfile(integer_timeout, &output, &detail))
      << detail;
}

TEST(CollisionProfile, RequiresExactArrayTypeAndLengthForEveryField) {
  for (const auto &entry :
       {std::make_pair(kTorqueKeys[0], 7), std::make_pair(kTorqueKeys[1], 7),
        std::make_pair(kTorqueKeys[2], 7), std::make_pair(kTorqueKeys[3], 7),
        std::make_pair(kForceKeys[0], 6), std::make_pair(kForceKeys[1], 6),
        std::make_pair(kForceKeys[2], 6), std::make_pair(kForceKeys[3], 6)}) {
    for (const XmlValue &invalid : {XmlValue(true), XmlValue(10),
                                    XmlValue(10.0), XmlValue("10")}) {
      XmlValue input = validProfile();
      input[entry.first] = invalid;
      expectFailure(input);
    }
    for (int size : {entry.second - 1, entry.second + 1}) {
      XmlValue input = validProfile();
      input[entry.first] = repeatedArray(size, 1.0);
      expectFailure(input);
    }
  }
}

TEST(CollisionProfile, RequiresFinitePositiveNumericArrayElements) {
  std::vector<std::pair<const char *, int>> fields;
  for (const char *key : kTorqueKeys) {
    fields.emplace_back(key, 7);
  }
  for (const char *key : kForceKeys) {
    fields.emplace_back(key, 6);
  }
  for (const auto &field : fields) {
    for (double invalid : {0.0, -1.0,
                           std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
      XmlValue input = validProfile();
      input[field.first][field.second - 1] = invalid;
      expectFailure(input);
    }
    for (const XmlValue &invalid : {XmlValue(true), XmlValue("1")}) {
      XmlValue input = validProfile();
      input[field.first][0] = invalid;
      expectFailure(input);
    }

    XmlValue minimum = validProfile();
    for (const char *key : kTorqueKeys) {
      minimum[key][0] = std::numeric_limits<double>::denorm_min();
    }
    for (const char *key : kForceKeys) {
      minimum[key][0] = std::numeric_limits<double>::denorm_min();
    }
    minimum[field.first][0] = std::numeric_limits<double>::denorm_min();
    runtime::CollisionProfile output;
    std::string detail;
    EXPECT_TRUE(runtime::parseCollisionProfile(minimum, &output, &detail))
        << field.first << ": " << detail;
  }
}

TEST(CollisionProfile, AcceptsEveryImmutableCapExactly) {
  runtime::CollisionProfile output;
  std::string detail;
  ASSERT_TRUE(runtime::parseCollisionProfile(validProfile(), &output, &detail))
      << detail;
}

TEST(CollisionProfile, RejectsEveryValueAboveItsImmutableCapWithoutClipping) {
  for (const char *key : kTorqueKeys) {
    for (std::size_t index = 0; index < kTorqueCaps.size(); ++index) {
      XmlValue input = validProfile();
      input[key][static_cast<int>(index)] =
          std::nextafter(kTorqueCaps[index],
                         std::numeric_limits<double>::infinity());
      expectFailure(input);
    }
  }
  for (const char *key : kForceKeys) {
    for (std::size_t index = 0; index < kForceCaps.size(); ++index) {
      XmlValue input = validProfile();
      input[key][static_cast<int>(index)] =
          std::nextafter(kForceCaps[index],
                         std::numeric_limits<double>::infinity());
      expectFailure(input);
    }
  }
}

TEST(CollisionProfile, RequiresEveryLowerArrayNotExceedItsUpperArray) {
  const std::array<std::pair<const char *, const char *>, 4> pairs = {{
      {kTorqueKeys[0], kTorqueKeys[1]},
      {kTorqueKeys[2], kTorqueKeys[3]},
      {kForceKeys[0], kForceKeys[1]},
      {kForceKeys[2], kForceKeys[3]},
  }};
  for (const auto &pair : pairs) {
    const int size = pair.first == kTorqueKeys[0] ||
                             pair.first == kTorqueKeys[2]
                         ? 7
                         : 6;
    for (int index = 0; index < size; ++index) {
      XmlValue input = validProfile();
      input[pair.first][index] = 2.0;
      input[pair.second][index] = 1.0;
      expectFailure(input);
    }
  }
}

TEST(CollisionProfile, AcceptsMoreConservativeLowerAndUpperArrays) {
  XmlValue input = validProfile();
  for (const char *key : kTorqueKeys) {
    input[key] = repeatedArray(7, 1.0);
  }
  for (const char *key : kForceKeys) {
    input[key] = repeatedArray(6, 1.0);
  }
  runtime::CollisionProfile output;
  std::string detail;
  ASSERT_TRUE(runtime::parseCollisionProfile(input, &output, &detail))
      << detail;
  EXPECT_EQ((std::array<double, 7>{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0}),
            output.lower_torque_acceleration);
  EXPECT_EQ((std::array<double, 6>{1.0, 1.0, 1.0, 1.0, 1.0, 1.0}),
            output.upper_force_nominal);
}

}  // namespace
