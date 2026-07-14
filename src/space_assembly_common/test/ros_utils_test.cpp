#include <gtest/gtest.h>

#include "space_assembly_common/ros_utils.h"

TEST(RosUtils, BuildsBenchmarkTopicsFromInterfaceNamespace) {
  space_assembly_common::InterfaceNames names;
  std::string detail;

  ASSERT_TRUE(space_assembly_common::makeInterfaceNames(
      "/space_assembly", &names, &detail))
      << detail;
  EXPECT_EQ("/space_assembly/benchmark/status", names.benchmark_status);
  EXPECT_EQ("/space_assembly/benchmark/cancel", names.benchmark_cancel);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
