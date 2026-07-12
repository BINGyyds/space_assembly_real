#include "space_assembly_control/hardware_safety_status_matcher.h"

#include <cstddef>
#include <limits>
#include <utility>

namespace space_assembly_control {
namespace {

HardwareSafetyMatchResult result(HardwareSafetyMatchStatus status) noexcept {
  HardwareSafetyMatchResult candidate;
  candidate.status = status;
  return candidate;
}

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool asciiLetter(unsigned char character) noexcept {
  return (character >= 'A' && character <= 'Z') ||
         (character >= 'a' && character <= 'z');
}

bool asciiDigit(unsigned char character) noexcept {
  return character >= '0' && character <= '9';
}

bool validIdentifier(const std::string &value) noexcept {
  if (value.empty()) {
    return false;
  }
  for (std::size_t index = 0; index < value.size(); ++index) {
    const unsigned char character =
        static_cast<unsigned char>(value[index]);
    if ((index == 0U && !asciiLetter(character)) ||
        (index > 0U && !asciiLetter(character) &&
         !asciiDigit(character) && character != '_')) {
      return false;
    }
  }
  return true;
}

bool validAbsoluteNamespace(const std::string &value) {
  if (value.size() <= 1U || value.front() != '/' || value.back() == '/') {
    return false;
  }
  std::size_t segment_begin = 1U;
  while (segment_begin < value.size()) {
    const std::size_t separator = value.find('/', segment_begin);
    const std::size_t segment_end =
        separator == std::string::npos ? value.size() : separator;
    if (!validIdentifier(
            value.substr(segment_begin, segment_end - segment_begin))) {
      return false;
    }
    if (separator == std::string::npos) {
      break;
    }
    segment_begin = separator + 1U;
  }
  return true;
}

}  // namespace

bool makeHardwareSafetyExpectationFromSelection(
    const std::string &robot_profile_id,
    const std::string &collision_config_ns,
    HardwareSafetyExpectation *expectation, std::string *detail) {
  if (expectation == nullptr) {
    return fail(detail, "hardware safety expectation output is null");
  }
  if (!validIdentifier(robot_profile_id)) {
    return fail(detail, "robot profile id must match "
                        "[A-Za-z][A-Za-z0-9_]*");
  }
  if (!validAbsoluteNamespace(collision_config_ns)) {
    return fail(detail, "collision_config_ns must be a canonical absolute "
                        "namespace");
  }

  const std::size_t leaf_separator = collision_config_ns.find_last_of('/');
  const std::string leaf = collision_config_ns.substr(leaf_separator + 1U);
  const std::size_t version_separator = leaf.rfind("_v");
  if (version_separator == std::string::npos || version_separator == 0U) {
    return fail(detail, "collision namespace leaf must end in _v<version>");
  }
  const std::string collision_profile_id =
      leaf.substr(0U, version_separator);
  const std::string version_text = leaf.substr(version_separator + 2U);
  if (!validIdentifier(collision_profile_id) || version_text.empty() ||
      version_text.front() < '1' || version_text.front() > '9') {
    return fail(detail, "collision namespace leaf has an invalid profile id "
                        "or version");
  }

  std::uint64_t parsed_version = 0U;
  for (const unsigned char character : version_text) {
    if (!asciiDigit(character)) {
      return fail(detail, "collision profile version must contain digits");
    }
    const std::uint64_t digit =
        static_cast<std::uint64_t>(character - '0');
    const std::uint64_t maximum = static_cast<std::uint64_t>(
        std::numeric_limits<std::int32_t>::max());
    if (parsed_version > (maximum - digit) / 10U) {
      return fail(detail, "collision profile version exceeds int32 range");
    }
    parsed_version = parsed_version * 10U + digit;
  }

  HardwareSafetyExpectation candidate;
  candidate.robot_profile_id = robot_profile_id;
  candidate.collision_profile_id = collision_profile_id;
  candidate.collision_profile_version =
      static_cast<std::int32_t>(parsed_version);
  *expectation = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

HardwareSafetyMatchResult matchHardwareSafetyStatus(
    const HardwareSafetyExpectation &expectation,
    const HardwareSafetyObservation &observation) noexcept {
  if (!validIdentifier(expectation.robot_profile_id)) {
    return result(
        HardwareSafetyMatchStatus::kInvalidExpectedRobotProfileId);
  }
  if (!validIdentifier(expectation.collision_profile_id)) {
    return result(
        HardwareSafetyMatchStatus::kInvalidExpectedCollisionProfileId);
  }
  if (expectation.collision_profile_version <= 0) {
    return result(
        HardwareSafetyMatchStatus::kInvalidExpectedCollisionProfileVersion);
  }
  if (!observation.service_available) {
    return result(HardwareSafetyMatchStatus::kServiceUnavailable);
  }
  if (!observation.transport_ok) {
    return result(HardwareSafetyMatchStatus::kTransportFailure);
  }
  if (!observation.ready) {
    return result(HardwareSafetyMatchStatus::kHardwareNotReady);
  }
  if (observation.robot_profile_id.empty()) {
    return result(HardwareSafetyMatchStatus::kEmptyObservedRobotProfileId);
  }
  if (observation.robot_profile_id != expectation.robot_profile_id) {
    return result(HardwareSafetyMatchStatus::kRobotProfileIdMismatch);
  }
  if (observation.collision_profile_id.empty()) {
    return result(
        HardwareSafetyMatchStatus::kEmptyObservedCollisionProfileId);
  }
  if (observation.collision_profile_id != expectation.collision_profile_id) {
    return result(HardwareSafetyMatchStatus::kCollisionProfileIdMismatch);
  }
  if (observation.collision_profile_version !=
      expectation.collision_profile_version) {
    return result(
        HardwareSafetyMatchStatus::kCollisionProfileVersionMismatch);
  }
  return result(HardwareSafetyMatchStatus::kReady);
}

}  // namespace space_assembly_control
