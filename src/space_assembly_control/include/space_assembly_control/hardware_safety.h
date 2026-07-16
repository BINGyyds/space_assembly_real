#pragma once

#include <cstdint>
#include <string>

namespace space_assembly_control {

/**
 * @brief ImpedanceController::init 对在线硬件安全服务的不可变身份期望。
 *
 * 必须由已选定的启动配置构造；匹配器不读取 rosparam，且不得在实时更新路径调用。
 */
struct HardwareSafetyExpectation {
  std::string robot_profile_id;
  std::string safety_profile_id;
  std::int32_t safety_profile_version = 0;
};

/**
 * @brief 启动阶段一次服务发现、传输及响应字段观测。
 */
struct HardwareSafetyObservation {
  bool service_available = false;
  bool transport_ok = false;
  bool ready = false;
  std::string robot_profile_id;
  std::string safety_profile_id;
  std::int32_t safety_profile_version = 0;
};

enum class HardwareSafetyMatchStatus : std::uint8_t {
  kReady = 0,
  kInvalidExpectedRobotProfileId,
  kInvalidExpectedSafetyProfileId,
  kInvalidExpectedSafetyProfileVersion,
  kServiceUnavailable,
  kTransportFailure,
  kHardwareNotReady,
  kEmptyObservedRobotProfileId,
  kRobotProfileIdMismatch,
  kEmptyObservedSafetyProfileId,
  kSafetyProfileIdMismatch,
  kSafetyProfileVersionMismatch,
};

struct HardwareSafetyMatchResult {
  HardwareSafetyMatchStatus status =
      HardwareSafetyMatchStatus::kInvalidExpectedRobotProfileId;

  bool ready() const noexcept {
    return status == HardwareSafetyMatchStatus::kReady;
  }
};

/**
 * @brief 从已解析的 robot/safety 身份构造硬件安全期望。
 *
 * 不再从 collision namespace 推导身份；输出保持事务性。
 */
bool makeHardwareSafetyExpectation(
    const std::string &robot_profile_id,
    const std::string &safety_profile_id,
    std::int32_t safety_profile_version,
    HardwareSafetyExpectation *expectation, std::string *detail);

/**
 * @brief 将在线服务观测与不可变启动期望匹配。
 *
 * 函数无状态并按值返回，失败观测不会污染后续启动。仅当服务可用、传输成功、
 * 响应 ready 且身份与版本完全相等时才返回 kReady（fail-closed）。
 */
HardwareSafetyMatchResult matchHardwareSafetyStatus(
    const HardwareSafetyExpectation &expectation,
    const HardwareSafetyObservation &observation) noexcept;

}  // namespace space_assembly_control
