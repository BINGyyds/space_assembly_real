#pragma once

#include <cstdint>
#include <string>

namespace space_assembly_control {

/**
 * @brief Controller::init 对在线负载就绪服务的机器人身份期望。
 *
 * 必须由已选定的启动配置构造；匹配器不读取 rosparam，且不得在实时更新路径调用。
 */
struct HardwareSafetyExpectation {
  std::string robot_profile_id;
};

/**
 * @brief 启动阶段一次服务发现、传输及响应字段观测。
 */
struct HardwareSafetyObservation {
  bool service_available = false;
  bool transport_ok = false;
  bool ready = false;
  std::string robot_profile_id;
};

enum class HardwareSafetyMatchStatus : std::uint8_t {
  kReady = 0,
  kInvalidExpectedRobotProfileId,
  kServiceUnavailable,
  kTransportFailure,
  kHardwareNotReady,
  kEmptyObservedRobotProfileId,
  kRobotProfileIdMismatch,
};

struct HardwareSafetyMatchResult {
  HardwareSafetyMatchStatus status =
      HardwareSafetyMatchStatus::kInvalidExpectedRobotProfileId;

  bool ready() const noexcept {
    return status == HardwareSafetyMatchStatus::kReady;
  }
};

/**
 * @brief 从已解析的 robot 身份构造负载就绪期望。
 *
 * 不再从 collision namespace 推导身份；输出保持事务性。
 */
bool makeHardwareSafetyExpectation(
    const std::string &robot_profile_id,
    HardwareSafetyExpectation *expectation, std::string *detail);

/**
 * @brief 将在线服务观测与不可变启动期望匹配。
 *
 * 函数无状态并按值返回。仅当负载服务就绪且机器人身份一致时
 * 返回 kReady，不再要求或匹配自定义碰撞配置。
 */
HardwareSafetyMatchResult matchHardwareSafetyStatus(
    const HardwareSafetyExpectation &expectation,
    const HardwareSafetyObservation &observation) noexcept;

}  // namespace space_assembly_control
