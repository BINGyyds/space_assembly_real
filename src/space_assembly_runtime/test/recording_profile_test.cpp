#include <string>

#include <gtest/gtest.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_runtime/recording/recording_profile.h"

namespace recording = space_assembly_runtime::recording;

namespace {

XmlRpc::XmlRpcValue validProfile() {
  XmlRpc::XmlRpcValue root;
  root["schema_version"] = 1;
  root["profile_name"] = "experiment";
  root["recorder"]["run_id"] = "experiment";
  return root;
}

}  // namespace

TEST(RecordingProfile, AcceptsExactSchemaAndNamespaceIdentity) {
  std::string detail = "sentinel";
  EXPECT_TRUE(recording::validateCanonicalRecordingProfile(
      validProfile(), "/space_assembly/profiles/recording/experiment",
      &detail));
  EXPECT_TRUE(detail.empty());
}

TEST(RecordingProfile, RejectsMissingOrWrongMetadata) {
  auto root = validProfile();
  root["schema_version"] = 2;
  std::string detail;
  EXPECT_FALSE(recording::validateCanonicalRecordingProfile(
      root, "/space_assembly/profiles/recording/experiment", &detail));
  EXPECT_FALSE(detail.empty());

  root = validProfile();
  root["profile_name"] = true;
  EXPECT_FALSE(recording::validateCanonicalRecordingProfile(
      root, "/space_assembly/profiles/recording/experiment", &detail));
}

TEST(RecordingProfile, RejectsNamespaceLeafMismatch) {
  std::string detail;
  EXPECT_FALSE(recording::validateCanonicalRecordingProfile(
      validProfile(),
      "/space_assembly/profiles/recording/trajectory_tracking", &detail));
  EXPECT_NE(std::string::npos, detail.find("namespace leaf"));
}
