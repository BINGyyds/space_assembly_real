#include <string>

#include <gtest/gtest.h>

#include <space_assembly_control/controller_startup_validation.h>

namespace control = space_assembly_control;

TEST(ControllerStartupValidation, AcceptsCanonicalAbsoluteNamespaces) {
  std::string detail;
  EXPECT_TRUE(control::validateAbsoluteControllerNamespace(
      "/space_assembly/profiles/controllers/se3_default", &detail));
  EXPECT_TRUE(detail.empty());
  EXPECT_TRUE(control::validateAbsoluteControllerNamespace(
      "/space_assembly/profiles/advanced/controller_numerics", nullptr));
}

TEST(ControllerStartupValidation, RejectsMissingRootRelativeAndBadNames) {
  for (const std::string invalid :
       {"", "/", "relative", "/1bad", "/_bad", "//bad", "/bad-name",
        "/bad/"}) {
    std::string detail;
    EXPECT_FALSE(
        control::validateAbsoluteControllerNamespace(invalid, &detail))
        << invalid;
    EXPECT_FALSE(detail.empty()) << invalid;
  }
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
