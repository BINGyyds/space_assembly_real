#pragma once

#include <cstdint>

namespace space_assembly_control {

/** 螺旋探索期间使用的有界轴向接触支持参数。 */
struct AxialContactSupportConfig {
  double weak_force_norm = 1.0;
  double recovered_force_norm = 1.2;
  double high_release_force_norm = 3.0;
  double high_force_norm = 3.5;
  double abort_force_norm = 5.0;
  double weak_dwell = 0.05;
  double recovered_dwell = 0.10;
  double high_dwell = 0.03;
  double insertion_speed = 0.00010;
  double release_speed = 0.00020;
  double max_insertion_offset = 0.0010;
  double max_release_offset = 0.0005;
  double source_timeout = 0.10;
};

enum class AxialContactSupportState : std::uint8_t {
  kUnarmed = 0,
  kContact,
  kWeak,
  kHigh,
};

struct AxialContactSupportInput {
  bool enabled = false;
  bool measurement_valid = false;
  bool in_contact = false;
  double force_norm = 0.0;
  double dt = 0.0;
};

struct AxialContactSupportOutput {
  AxialContactSupportState state = AxialContactSupportState::kUnarmed;
  // 表达在 male 坐标系；负值为沿 -z 更深插入。
  double offset_male_z = 0.0;
  double velocity_male_z = 0.0;
  bool force_limit_exceeded = false;
};

/**
 * 不跟踪固定目标力，只在断触、高载两侧以低速修正有界参考偏移。
 * 无效或超时测量会冻结偏移；未观察到可靠接触前不会主动下压。
 */
class AxialContactSupport {
public:
  explicit AxialContactSupport(AxialContactSupportConfig config = {});

  bool valid() const noexcept;
  void reset() noexcept;
  bool update(const AxialContactSupportInput &input,
              AxialContactSupportOutput *output) noexcept;

private:
  void clearDwellTimers() noexcept;
  void writeOutput(double velocity, bool force_limit_exceeded,
                   AxialContactSupportOutput *output) const noexcept;

  AxialContactSupportConfig config_;
  AxialContactSupportState state_ = AxialContactSupportState::kUnarmed;
  double offset_male_z_ = 0.0;
  double weak_time_ = 0.0;
  double recovered_time_ = 0.0;
  double high_time_ = 0.0;
};

const char *
axialContactSupportStateName(AxialContactSupportState state) noexcept;

} // namespace space_assembly_control
