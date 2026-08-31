#include "space_assembly_control/axial_contact_support.h"

#include <gtest/gtest.h>

namespace space_assembly_control {
namespace {

AxialContactSupportOutput step(AxialContactSupport *support, double force,
                               bool in_contact, double dt = 0.01,
                               bool valid = true, bool enabled = true) {
  AxialContactSupportInput input;
  input.enabled = enabled;
  input.measurement_valid = valid;
  input.in_contact = in_contact;
  input.force_norm = force;
  input.dt = dt;
  AxialContactSupportOutput output;
  EXPECT_TRUE(support->update(input, &output));
  return output;
}

void arm(AxialContactSupport *support) {
  for (int index = 0; index < 11; ++index) {
    step(support, 2.0, true);
  }
}

TEST(AxialContactSupportTest, DoesNotSeekBeforeReliableFirstContact) {
  AxialContactSupport support;
  AxialContactSupportOutput output;
  for (int index = 0; index < 100; ++index) {
    output = step(&support, 0.0, false);
  }
  EXPECT_EQ(output.state, AxialContactSupportState::kUnarmed);
  EXPECT_DOUBLE_EQ(output.offset_male_z, 0.0);
  EXPECT_DOUBLE_EQ(output.velocity_male_z, 0.0);
}

TEST(AxialContactSupportTest, WeakContactCreatesBoundedInsertionOffset) {
  AxialContactSupport support;
  arm(&support);
  EXPECT_EQ(step(&support, 2.0, true).state,
            AxialContactSupportState::kContact);

  AxialContactSupportOutput output;
  for (int index = 0; index < 1200; ++index) {
    output = step(&support, 0.2, false);
  }
  EXPECT_EQ(output.state, AxialContactSupportState::kWeak);
  EXPECT_NEAR(output.offset_male_z, -0.001, 1.0e-12);
  EXPECT_DOUBLE_EQ(output.velocity_male_z, 0.0);
}

TEST(AxialContactSupportTest, RecoveredContactStopsIntegration) {
  AxialContactSupport support;
  arm(&support);
  for (int index = 0; index < 20; ++index) {
    step(&support, 0.2, false);
  }
  const double weak_offset = step(&support, 0.2, false).offset_male_z;
  AxialContactSupportOutput output;
  for (int index = 0; index < 12; ++index) {
    output = step(&support, 1.5, true);
  }
  EXPECT_EQ(output.state, AxialContactSupportState::kContact);
  EXPECT_DOUBLE_EQ(output.velocity_male_z, 0.0);
  EXPECT_LE(output.offset_male_z, weak_offset);
}

TEST(AxialContactSupportTest, HighForceReleasesAndStaleInputFreezes) {
  AxialContactSupport support;
  arm(&support);
  AxialContactSupportOutput output;
  for (int index = 0; index < 4; ++index) {
    output = step(&support, 4.0, true);
  }
  EXPECT_EQ(output.state, AxialContactSupportState::kHigh);
  EXPECT_GT(output.velocity_male_z, 0.0);
  const double released_offset = output.offset_male_z;

  output = step(&support, 0.0, false, 0.02, false);
  EXPECT_EQ(output.state, AxialContactSupportState::kHigh);
  EXPECT_DOUBLE_EQ(output.offset_male_z, released_offset);
  EXPECT_DOUBLE_EQ(output.velocity_male_z, 0.0);
}

TEST(AxialContactSupportTest, ForceLimitReleasesImmediatelyAndDisableResets) {
  AxialContactSupport support;
  arm(&support);
  AxialContactSupportOutput output = step(&support, 5.1, true);
  EXPECT_TRUE(output.force_limit_exceeded);
  EXPECT_EQ(output.state, AxialContactSupportState::kHigh);
  EXPECT_GT(output.velocity_male_z, 0.0);

  output = step(&support, 0.0, false, 0.01, false, false);
  EXPECT_EQ(output.state, AxialContactSupportState::kUnarmed);
  EXPECT_DOUBLE_EQ(output.offset_male_z, 0.0);
}

} // namespace
} // namespace space_assembly_control

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
