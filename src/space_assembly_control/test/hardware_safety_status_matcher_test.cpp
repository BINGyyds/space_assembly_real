#include <cstdint>
#include <string>

#include <gtest/gtest.h>

#include "space_assembly_control/hardware_safety_status_matcher.h"

namespace control = space_assembly_control;

namespace {

control::HardwareSafetyExpectation exactExpectation() {
  control::HardwareSafetyExpectation expectation;
  expectation.robot_profile_id = "panda_attachment_v1";
  expectation.collision_profile_id = "panda_conservative";
  expectation.collision_profile_version = 1;
  return expectation;
}

control::HardwareSafetyObservation exactObservation() {
  control::HardwareSafetyObservation observation;
  observation.service_available = true;
  observation.transport_ok = true;
  observation.ready = true;
  observation.robot_profile_id = "panda_attachment_v1";
  observation.collision_profile_id = "panda_conservative";
  observation.collision_profile_version = 1;
  return observation;
}

void expectNotReady(const control::HardwareSafetyMatchResult &result,
                    control::HardwareSafetyMatchStatus expected_status) {
  EXPECT_EQ(expected_status, result.status);
  EXPECT_FALSE(result.ready());
}

control::HardwareSafetyExpectation expectationSentinel() {
  control::HardwareSafetyExpectation expectation;
  expectation.robot_profile_id = "sentinel_robot";
  expectation.collision_profile_id = "sentinel_collision";
  expectation.collision_profile_version = 77;
  return expectation;
}

void expectExpectationSentinel(
    const control::HardwareSafetyExpectation &expectation) {
  EXPECT_EQ("sentinel_robot", expectation.robot_profile_id);
  EXPECT_EQ("sentinel_collision", expectation.collision_profile_id);
  EXPECT_EQ(77, expectation.collision_profile_version);
}

}  // namespace

TEST(HardwareSafetyStatusMatcher,
     BuildsExpectationFromCanonicalCollisionSelection) {
  control::HardwareSafetyExpectation expectation;
  std::string detail = "sentinel";
  ASSERT_TRUE(control::makeHardwareSafetyExpectationFromSelection(
      "panda_attachment_v1",
      "/space_assembly/profiles/collision/panda_conservative_v1",
      &expectation, &detail)) << detail;
  EXPECT_TRUE(detail.empty());
  EXPECT_EQ("panda_attachment_v1", expectation.robot_profile_id);
  EXPECT_EQ("panda_conservative", expectation.collision_profile_id);
  EXPECT_EQ(1, expectation.collision_profile_version);

  ASSERT_TRUE(control::makeHardwareSafetyExpectationFromSelection(
      "robot_v2", "/cell/profiles/collision/family_vbeta_v2147483647",
      &expectation, &detail)) << detail;
  EXPECT_EQ("family_vbeta", expectation.collision_profile_id);
  EXPECT_EQ(2147483647, expectation.collision_profile_version);
}

TEST(HardwareSafetyStatusMatcher,
     RejectsMalformedSelectionTransactionally) {
  const std::string valid_robot = "panda_attachment_v1";
  const std::string valid_selection =
      "/space_assembly/profiles/collision/panda_conservative_v1";
  for (const auto &input : {
           std::make_pair(std::string(), valid_selection),
           std::make_pair(valid_robot, std::string()),
           std::make_pair(valid_robot, std::string("relative/profile_v1")),
           std::make_pair(valid_robot, std::string("/")),
           std::make_pair(valid_robot, std::string("/profile_v1/")),
           std::make_pair(valid_robot, std::string("/profile")),
           std::make_pair(valid_robot, std::string("/_profile_v1")),
           std::make_pair(valid_robot, std::string("/profile_v0")),
           std::make_pair(valid_robot, std::string("/profile_v-1")),
           std::make_pair(valid_robot, std::string("/profile_v1x")),
           std::make_pair(valid_robot,
                          std::string("/profile_v2147483648")),
       }) {
    control::HardwareSafetyExpectation expectation = expectationSentinel();
    std::string detail;
    EXPECT_FALSE(control::makeHardwareSafetyExpectationFromSelection(
        input.first, input.second, &expectation, &detail));
    EXPECT_FALSE(detail.empty());
    expectExpectationSentinel(expectation);
  }

  std::string detail;
  EXPECT_FALSE(control::makeHardwareSafetyExpectationFromSelection(
      valid_robot, valid_selection, nullptr, &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(HardwareSafetyStatusMatcher,
     RejectsEmptyIdsAndNonPositiveVersionInExpectation) {
  const auto observation = exactObservation();

  auto expectation = exactExpectation();
  expectation.robot_profile_id.clear();
  expectNotReady(
      control::matchHardwareSafetyStatus(expectation, observation),
      control::HardwareSafetyMatchStatus::kInvalidExpectedRobotProfileId);

  expectation = exactExpectation();
  expectation.collision_profile_id.clear();
  expectNotReady(
      control::matchHardwareSafetyStatus(expectation, observation),
      control::HardwareSafetyMatchStatus::kInvalidExpectedCollisionProfileId);

  expectation = exactExpectation();
  expectation.robot_profile_id = "bad-robot";
  expectNotReady(
      control::matchHardwareSafetyStatus(expectation, observation),
      control::HardwareSafetyMatchStatus::kInvalidExpectedRobotProfileId);

  expectation = exactExpectation();
  expectation.collision_profile_id = "bad collision";
  expectNotReady(
      control::matchHardwareSafetyStatus(expectation, observation),
      control::HardwareSafetyMatchStatus::kInvalidExpectedCollisionProfileId);

  for (const std::int32_t invalid_version : {0, -1}) {
    expectation = exactExpectation();
    expectation.collision_profile_version = invalid_version;
    expectNotReady(
        control::matchHardwareSafetyStatus(expectation, observation),
        control::HardwareSafetyMatchStatus::
            kInvalidExpectedCollisionProfileVersion);
  }
}

TEST(HardwareSafetyStatusMatcher, MissingServiceFailsClosed) {
  auto observation = exactObservation();
  observation.service_available = false;

  expectNotReady(
      control::matchHardwareSafetyStatus(exactExpectation(), observation),
      control::HardwareSafetyMatchStatus::kServiceUnavailable);
}

TEST(HardwareSafetyStatusMatcher, TransportFailureFailsClosed) {
  auto observation = exactObservation();
  observation.transport_ok = false;

  expectNotReady(
      control::matchHardwareSafetyStatus(exactExpectation(), observation),
      control::HardwareSafetyMatchStatus::kTransportFailure);
}

TEST(HardwareSafetyStatusMatcher, ReadyFalseFailsClosed) {
  auto observation = exactObservation();
  observation.ready = false;

  expectNotReady(control::matchHardwareSafetyStatus(exactExpectation(),
                                                    observation),
                 control::HardwareSafetyMatchStatus::kHardwareNotReady);
}

TEST(HardwareSafetyStatusMatcher,
     EmptyOrMismatchedObservedRobotIdentityFailsClosed) {
  auto observation = exactObservation();
  observation.robot_profile_id.clear();
  expectNotReady(
      control::matchHardwareSafetyStatus(exactExpectation(), observation),
      control::HardwareSafetyMatchStatus::kEmptyObservedRobotProfileId);

  observation = exactObservation();
  observation.robot_profile_id = "panda_attachment_v2";
  expectNotReady(
      control::matchHardwareSafetyStatus(exactExpectation(), observation),
      control::HardwareSafetyMatchStatus::kRobotProfileIdMismatch);
}

TEST(HardwareSafetyStatusMatcher,
     EmptyOrMismatchedObservedCollisionIdentityFailsClosed) {
  auto observation = exactObservation();
  observation.collision_profile_id.clear();
  expectNotReady(
      control::matchHardwareSafetyStatus(exactExpectation(), observation),
      control::HardwareSafetyMatchStatus::kEmptyObservedCollisionProfileId);

  observation = exactObservation();
  observation.collision_profile_id = "panda_permissive";
  expectNotReady(
      control::matchHardwareSafetyStatus(exactExpectation(), observation),
      control::HardwareSafetyMatchStatus::kCollisionProfileIdMismatch);
}

TEST(HardwareSafetyStatusMatcher,
     MismatchedOrNonPositiveObservedCollisionVersionFailsClosed) {
  for (const std::int32_t wrong_version : {0, -1, 2}) {
    auto observation = exactObservation();
    observation.collision_profile_version = wrong_version;
    expectNotReady(
        control::matchHardwareSafetyStatus(exactExpectation(), observation),
        control::HardwareSafetyMatchStatus::kCollisionProfileVersionMismatch);
  }
}

TEST(HardwareSafetyStatusMatcher, OnlyExactLiveStatusIsReady) {
  const control::HardwareSafetyMatchResult result =
      control::matchHardwareSafetyStatus(exactExpectation(),
                                         exactObservation());
  EXPECT_EQ(control::HardwareSafetyMatchStatus::kReady, result.status);
  EXPECT_TRUE(result.ready());
}

TEST(HardwareSafetyStatusMatcher, FailedMatchDoesNotPoisonLaterExactMatch) {
  auto mismatch = exactObservation();
  mismatch.robot_profile_id = "wrong_robot";
  expectNotReady(
      control::matchHardwareSafetyStatus(exactExpectation(), mismatch),
      control::HardwareSafetyMatchStatus::kRobotProfileIdMismatch);

  const auto recovered = control::matchHardwareSafetyStatus(
      exactExpectation(), exactObservation());
  EXPECT_EQ(control::HardwareSafetyMatchStatus::kReady, recovered.status);
  EXPECT_TRUE(recovered.ready());
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
