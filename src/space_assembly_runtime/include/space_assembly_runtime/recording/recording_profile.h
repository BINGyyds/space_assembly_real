#pragma once

#include <string>

#include <xmlrpcpp/XmlRpcValue.h>

namespace space_assembly_runtime {
namespace recording {

inline bool validateCanonicalRecordingProfile(
    const XmlRpc::XmlRpcValue &root, const std::string &config_namespace,
    std::string *detail) {
  using XmlValue = XmlRpc::XmlRpcValue;
  const auto fail = [detail](const std::string &message) {
    if (detail != nullptr) {
      *detail = message;
    }
    return false;
  };

  if (root.getType() != XmlValue::TypeStruct) {
    return fail("recording profile root: expected struct");
  }
  if (!root.hasMember("schema_version") ||
      root["schema_version"].getType() != XmlValue::TypeInt ||
      static_cast<int>(root["schema_version"]) != 1) {
    return fail("recording profile schema_version: expected exact integer 1");
  }
  if (!root.hasMember("profile_name") ||
      root["profile_name"].getType() != XmlValue::TypeString) {
    return fail("recording profile profile_name: expected string");
  }
  const std::string profile_name =
      static_cast<std::string>(root["profile_name"]);
  if (profile_name.empty()) {
    return fail("recording profile profile_name: value must be non-empty");
  }
  const std::size_t separator = config_namespace.find_last_of('/');
  if (separator == std::string::npos || separator + 1U >= config_namespace.size() ||
      config_namespace.substr(separator + 1U) != profile_name) {
    return fail("recording profile namespace leaf does not match profile_name");
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace recording
}  // namespace space_assembly_runtime
