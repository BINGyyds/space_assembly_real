#include "space_assembly_control/hardware_startup_gate.h"

#include <cstddef>
#include <utility>

namespace space_assembly_control {
namespace {
namespace hardware_safety_status_matcher_detail {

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
    const unsigned char character = static_cast<unsigned char>(value[index]);
    if ((index == 0U && !asciiLetter(character)) ||
        (index > 0U && !asciiLetter(character) && !asciiDigit(character) &&
         character != '_')) {
      return false;
    }
  }
  return true;
}

} // namespace hardware_safety_status_matcher_detail
} // namespace
using namespace hardware_safety_status_matcher_detail;
bool makeHardwareSafetyExpectation(const std::string &robot_profile_id,
                                   HardwareSafetyExpectation *expectation,
                                   std::string *detail) {
  if (expectation == nullptr) {
    return fail(detail, "hardware safety expectation output is null");
  }
  if (!validIdentifier(robot_profile_id)) {
    return fail(detail, "robot profile id must match "
                        "[A-Za-z][A-Za-z0-9_]*");
  }
  HardwareSafetyExpectation candidate;
  candidate.robot_profile_id = robot_profile_id;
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
    return result(HardwareSafetyMatchStatus::kInvalidExpectedRobotProfileId);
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
  return result(HardwareSafetyMatchStatus::kReady);
}

} // namespace space_assembly_control
