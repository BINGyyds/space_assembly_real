#include "space_assembly_sensor/ft_wrench_filter.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_sensor {
namespace {

constexpr double kTwoPi = 6.283185307179586476925286766559005768;

bool wrenchFinite(const FtSensorWrenchTcp &wrench) noexcept {
  return wrench.force.allFinite() && wrench.torque.allFinite();
}

double scaledPositiveProduct(const double first, const double second,
                             const double third) noexcept {
  int first_exponent = 0;
  int second_exponent = 0;
  int third_exponent = 0;
  const double first_fraction = std::frexp(first, &first_exponent);
  const double second_fraction = std::frexp(second, &second_exponent);
  const double third_fraction = std::frexp(third, &third_exponent);
  const double fraction_product =
      first_fraction * second_fraction * third_fraction;
  return std::ldexp(
      fraction_product,
      first_exponent + second_exponent + third_exponent);
}

} // namespace

FtWrenchFilter::FtWrenchFilter(const double cutoff_hz) noexcept
    : cutoff_hz_(cutoff_hz),
      valid_(std::isfinite(cutoff_hz_) && cutoff_hz_ > 0.0) {}

bool FtWrenchFilter::valid() const noexcept { return valid_; }

bool FtWrenchFilter::seed(const FtSensorWrenchTcp &input,
                          FtSensorWrenchTcp *output) noexcept {
  if (!valid_ || output == nullptr || !wrenchFinite(input)) {
    return false;
  }

  const FtSensorWrenchTcp candidate = input;
  filtered_wrench_ = candidate;
  seeded_ = true;
  *output = candidate;
  return true;
}

bool FtWrenchFilter::update(const FtSensorWrenchTcp &input,
                            const double source_dt_s,
                            FtSensorWrenchTcp *output) noexcept {
  if (!valid_ || !seeded_ || output == nullptr || !wrenchFinite(input) ||
      !std::isfinite(source_dt_s) || source_dt_s <= 0.0) {
    return false;
  }

  const double exponent =
      scaledPositiveProduct(kTwoPi, cutoff_hz_, source_dt_s);
  const double alpha =
      std::clamp(-std::expm1(-exponent), 0.0, 1.0);
  FtSensorWrenchTcp candidate;
  candidate.force =
      alpha * input.force + (1.0 - alpha) * filtered_wrench_.force;
  candidate.torque =
      alpha * input.torque + (1.0 - alpha) * filtered_wrench_.torque;
  if (!std::isfinite(alpha) || !wrenchFinite(candidate)) {
    return false;
  }

  filtered_wrench_ = candidate;
  *output = candidate;
  return true;
}

void FtWrenchFilter::reset() noexcept {
  filtered_wrench_ = FtSensorWrenchTcp{};
  seeded_ = false;
}

} // namespace space_assembly_sensor
