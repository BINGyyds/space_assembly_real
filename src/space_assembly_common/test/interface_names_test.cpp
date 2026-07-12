#include <string>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>

#include "space_assembly_common/interface_names.h"

namespace common = space_assembly_common;

namespace {

common::InterfaceNames sentinelNames() {
  common::InterfaceNames names;
  names.trajectory = "sentinel_trajectory";
  names.controller_status = "sentinel_controller_status";
  names.controller_cancel = "sentinel_controller_cancel";
  names.controller_diagnostics = "sentinel_controller_diagnostics";
  names.planner_command = "sentinel_planner_command";
  names.planner_status = "sentinel_planner_status";
  names.raw_wrench = "sentinel_raw_wrench";
  names.contact_wrench = "sentinel_contact_wrench";
  names.contact_state = "sentinel_contact_state";
  names.trajectory_error = "sentinel_trajectory_error";
  names.hardware_safety_status = "sentinel_hardware_safety_status";
  return names;
}

void expectSentinel(const common::InterfaceNames &names) {
  EXPECT_EQ("sentinel_trajectory", names.trajectory);
  EXPECT_EQ("sentinel_controller_status", names.controller_status);
  EXPECT_EQ("sentinel_controller_cancel", names.controller_cancel);
  EXPECT_EQ("sentinel_controller_diagnostics", names.controller_diagnostics);
  EXPECT_EQ("sentinel_planner_command", names.planner_command);
  EXPECT_EQ("sentinel_planner_status", names.planner_status);
  EXPECT_EQ("sentinel_raw_wrench", names.raw_wrench);
  EXPECT_EQ("sentinel_contact_wrench", names.contact_wrench);
  EXPECT_EQ("sentinel_contact_state", names.contact_state);
  EXPECT_EQ("sentinel_trajectory_error", names.trajectory_error);
  EXPECT_EQ("sentinel_hardware_safety_status",
            names.hardware_safety_status);
}

void expectExactNames(const std::string &root,
                      const common::InterfaceNames &names) {
  EXPECT_EQ(root + "/control/trajectory", names.trajectory);
  EXPECT_EQ(root + "/control/status", names.controller_status);
  EXPECT_EQ(root + "/control/cancel", names.controller_cancel);
  EXPECT_EQ(root + "/control/diagnostics", names.controller_diagnostics);
  EXPECT_EQ(root + "/planner/command", names.planner_command);
  EXPECT_EQ(root + "/planner/status", names.planner_status);
  EXPECT_EQ(root + "/ft_sensor/raw", names.raw_wrench);
  EXPECT_EQ(root + "/ft_sensor/contact_wrench", names.contact_wrench);
  EXPECT_EQ(root + "/data/contact_state", names.contact_state);
  EXPECT_EQ(root + "/data/trajectory_error", names.trajectory_error);
  EXPECT_EQ(root + "/hardware/safety_status",
            names.hardware_safety_status);
}

static_assert(std::is_same_v<
              decltype(common::makeInterfaceNames),
              bool(const std::string &, common::InterfaceNames *,
                   std::string *)>);

TEST(InterfaceNames, ResolvesAllElevenDefaultNamespaceEndpoints) {
  common::InterfaceNames names;
  std::string detail = "sentinel";

  ASSERT_TRUE(common::makeInterfaceNames("/space_assembly", &names, &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  expectExactNames("/space_assembly", names);
}

TEST(InterfaceNames, ResolvesAllElevenNestedNamespaceEndpoints) {
  common::InterfaceNames names;
  std::string detail;

  ASSERT_TRUE(common::makeInterfaceNames("/cell_a/space_assembly", &names,
                                         &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  expectExactNames("/cell_a/space_assembly", names);
}

TEST(InterfaceNames, AcceptsMixedCaseDigitAndUnderscoreSegments) {
  common::InterfaceNames names;
  std::string detail = "sentinel";

  ASSERT_TRUE(common::makeInterfaceNames("/Cell_A/Robot_2", &names, &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  expectExactNames("/Cell_A/Robot_2", names);
}

TEST(InterfaceNames, SuccessOverwritesEverySentinelField) {
  common::InterfaceNames names = sentinelNames();
  std::string detail = "sentinel";

  ASSERT_TRUE(common::makeInterfaceNames("/space_assembly", &names, &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  expectExactNames("/space_assembly", names);
}

TEST(InterfaceNames, AcceptsExactlyOneOptionalTrailingSlash) {
  for (const std::string &root :
       {"/space_assembly", "/cell_a/space_assembly"}) {
    SCOPED_TRACE(root);
    common::InterfaceNames without_slash;
    common::InterfaceNames with_slash;
    std::string detail = "sentinel";
    ASSERT_TRUE(common::makeInterfaceNames(root, &without_slash, &detail))
        << detail;
    ASSERT_TRUE(
        common::makeInterfaceNames(root + "/", &with_slash, &detail))
        << detail;
    EXPECT_TRUE(detail.empty());
    expectExactNames(root, without_slash);
    expectExactNames(root, with_slash);
  }
}

TEST(InterfaceNames, RejectsEveryMalformedNamespaceTransactionally) {
  struct InvalidCase {
    std::string value;
    const char *category;
  };
  const std::vector<InvalidCase> invalid = {
      {"", "empty"},
      {"/", "root-only"},
      {"space_assembly", "relative"},
      {"~", "private"},
      {"~/space_assembly", "private path"},
      {"/space_assembly//", "repeated trailing slash"},
      {"/space//assembly", "empty segment"},
      {"/space-assembly", "invalid character"},
      {"/space_assembly/2cell", "digit segment prefix"},
      {"/space_assembly/_cell", "underscore segment prefix"},
      {"/space_assembly ", "untrimmed whitespace"},
      {"/space_assembly/设备", "non-ASCII characters"},
  };

  for (const InvalidCase &input : invalid) {
    SCOPED_TRACE(input.category);
    common::InterfaceNames names = sentinelNames();
    std::string detail;
    EXPECT_FALSE(common::makeInterfaceNames(input.value, &names, &detail));
    EXPECT_FALSE(detail.empty());
    EXPECT_NE(std::string::npos, detail.find("interface_namespace"));
    expectSentinel(names);
  }
}

TEST(InterfaceNames, RejectsNullOutputAndExplainsFailure) {
  std::string detail = "sentinel";
  EXPECT_FALSE(
      common::makeInterfaceNames("/space_assembly", nullptr, &detail));
  EXPECT_NE(std::string::npos, detail.find("null"));
  EXPECT_FALSE(common::makeInterfaceNames("/space_assembly", nullptr,
                                          nullptr));
}

TEST(InterfaceNames, SupportsNullDetailOnSuccessAndFailure) {
  common::InterfaceNames names;
  EXPECT_TRUE(
      common::makeInterfaceNames("/space_assembly/", &names, nullptr));
  expectExactNames("/space_assembly", names);

  names = sentinelNames();
  EXPECT_FALSE(common::makeInterfaceNames("relative", &names, nullptr));
  expectSentinel(names);
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
