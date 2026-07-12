#pragma once

#include <space_assembly_sensor/ft_sensor_calibration.h>

namespace space_assembly_sensor {

/**
 * @brief Source-period-aware first-order low-pass filter for compensated FT
 * wrench samples.
 *
 * The cutoff is immutable for the object's lifetime. A caller must seed the
 * filter with the first sample after construction or reset, then supply the
 * positive source-stamp interval for each subsequent sample.
 */
class FtWrenchFilter {
public:
  /**
   * @param cutoff_hz Finite, strictly positive physical cutoff in hertz.
   */
  explicit FtWrenchFilter(double cutoff_hz) noexcept;

  /** @return True when the immutable cutoff is finite and positive. */
  bool valid() const noexcept;

  /**
   * @brief Initialize the filter and pass the current sample through exactly.
   * @return False without changing state or output for invalid input/config.
   */
  bool seed(const FtSensorWrenchTcp &input,
            FtSensorWrenchTcp *output) noexcept;

  /**
   * @brief Filter a subsequent sample using its source-stamp interval.
   * @return False without changing state or output when unseeded or invalid.
   */
  bool update(const FtSensorWrenchTcp &input, double source_dt_s,
              FtSensorWrenchTcp *output) noexcept;

  /** @brief Clear sample history while preserving the immutable cutoff. */
  void reset() noexcept;

private:
  const double cutoff_hz_;
  const bool valid_;
  FtSensorWrenchTcp filtered_wrench_;
  bool seeded_ = false;
};

} // namespace space_assembly_sensor
