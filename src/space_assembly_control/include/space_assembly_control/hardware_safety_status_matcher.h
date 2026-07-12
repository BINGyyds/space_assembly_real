#pragma once

#include <cstdint>
#include <string>

namespace space_assembly_control {

/**
 * @brief Immutable identities that Controller::init expects from the live
 * hardware-safety service.
 *
 * This value must be built from the already selected startup profiles.  The
 * matcher deliberately has no rosparam access and must not be called from the
 * real-time update path.
 */
struct HardwareSafetyExpectation {
  std::string robot_profile_id;
  std::string collision_profile_id;
  std::int32_t collision_profile_version = 0;
};

/**
 * @brief One startup-time observation of service discovery, transport, and
 * response fields.
 */
struct HardwareSafetyObservation {
  bool service_available = false;
  bool transport_ok = false;
  bool ready = false;
  std::string robot_profile_id;
  std::string collision_profile_id;
  std::int32_t collision_profile_version = 0;
};

enum class HardwareSafetyMatchStatus : std::uint8_t {
  kReady = 0,
  kInvalidExpectedRobotProfileId,
  kInvalidExpectedCollisionProfileId,
  kInvalidExpectedCollisionProfileVersion,
  kServiceUnavailable,
  kTransportFailure,
  kHardwareNotReady,
  kEmptyObservedRobotProfileId,
  kRobotProfileIdMismatch,
  kEmptyObservedCollisionProfileId,
  kCollisionProfileIdMismatch,
  kCollisionProfileVersionMismatch,
};

struct HardwareSafetyMatchResult {
  HardwareSafetyMatchStatus status =
      HardwareSafetyMatchStatus::kInvalidExpectedRobotProfileId;

  bool ready() const noexcept {
    return status == HardwareSafetyMatchStatus::kReady;
  }
};

/**
 * @brief Build the expected live identity from immutable startup selections.
 *
 * collision_config_ns must be an absolute canonical namespace whose leaf is
 * `<profile_id>_v<positive int32 version>`.  The output is transactional.
 */
bool makeHardwareSafetyExpectationFromSelection(
    const std::string &robot_profile_id,
    const std::string &collision_config_ns,
    HardwareSafetyExpectation *expectation, std::string *detail);

/**
 * @brief Match one live service observation against immutable startup
 * expectations.
 *
 * The function is stateless and returns its decision by value, so a failed
 * observation cannot partially mutate or poison a later startup attempt.
 * Only an available service, successful transport, ready response, and exact
 * identity/version equality returns kReady.
 */
HardwareSafetyMatchResult matchHardwareSafetyStatus(
    const HardwareSafetyExpectation &expectation,
    const HardwareSafetyObservation &observation) noexcept;

}  // namespace space_assembly_control
