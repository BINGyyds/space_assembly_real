#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <space_assembly_sensor/ft_wrench_filter.h>

namespace sensor = space_assembly_sensor;

namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;

sensor::FtSensorWrenchTcp makeWrench(const double scale) {
  sensor::FtSensorWrenchTcp wrench;
  wrench.force = Eigen::Vector3d(1.0, -2.0, 3.0) * scale;
  wrench.torque = Eigen::Vector3d(-4.0, 5.0, -6.0) * scale;
  return wrench;
}

void expectWrenchExactlyEqual(const sensor::FtSensorWrenchTcp &expected,
                              const sensor::FtSensorWrenchTcp &actual) {
  EXPECT_EQ(expected.force, actual.force);
  EXPECT_EQ(expected.torque, actual.torque);
}

void expectWrenchNear(const sensor::FtSensorWrenchTcp &expected,
                      const sensor::FtSensorWrenchTcp &actual,
                      const double tolerance) {
  EXPECT_TRUE(expected.force.isApprox(actual.force, tolerance));
  EXPECT_TRUE(expected.torque.isApprox(actual.torque, tolerance));
}

TEST(FtWrenchFilter, RejectsNonPositiveAndNonFiniteCutoffs) {
  const std::vector<double> invalid_cutoffs = {
      0.0,
      -1.0,
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };
  const auto input = makeWrench(1.0);

  for (const double cutoff_hz : invalid_cutoffs) {
    SCOPED_TRACE(cutoff_hz);
    sensor::FtWrenchFilter filter(cutoff_hz);
    EXPECT_FALSE(filter.valid());

    auto output = makeWrench(17.0);
    const auto sentinel = output;
    EXPECT_FALSE(filter.seed(input, &output));
    expectWrenchExactlyEqual(sentinel, output);
    EXPECT_FALSE(filter.update(input, 0.01, &output));
    expectWrenchExactlyEqual(sentinel, output);
  }
}

TEST(FtWrenchFilter, SeedPassesTheFirstWrenchThroughExactly) {
  sensor::FtWrenchFilter filter(5.0);
  ASSERT_TRUE(filter.valid());

  const auto input = makeWrench(2.5);
  auto output = makeWrench(-9.0);
  ASSERT_TRUE(filter.seed(input, &output));

  expectWrenchExactlyEqual(input, output);
}

TEST(FtWrenchFilter, SupportsInputOutputAliasingTransactionally) {
  constexpr double dt_s = 0.01;
  const double cutoff_hz = std::log(2.0) / (2.0 * kPi * dt_s);
  sensor::FtWrenchFilter filter(cutoff_hz);

  auto wrench = makeWrench(0.0);
  ASSERT_TRUE(filter.seed(wrench, &wrench));
  expectWrenchExactlyEqual(makeWrench(0.0), wrench);

  wrench = makeWrench(1.0);
  ASSERT_TRUE(filter.update(wrench, dt_s, &wrench));
  expectWrenchNear(makeWrench(0.5), wrench, 1.0e-14);
}

TEST(FtWrenchFilter, UsesTheExactPhysicalCutoffAlpha) {
  constexpr double dt_s = 0.01;
  const double cutoff_hz = std::log(2.0) / (2.0 * kPi * dt_s);
  sensor::FtWrenchFilter filter(cutoff_hz);
  EXPECT_FALSE(filter.seed(makeWrench(0.0), nullptr));

  auto output = makeWrench(-1.0);
  ASSERT_TRUE(filter.seed(makeWrench(0.0), &output));
  ASSERT_TRUE(filter.update(makeWrench(1.0), dt_s, &output));
  expectWrenchNear(makeWrench(0.5), output, 1.0e-14);

  ASSERT_TRUE(filter.update(makeWrench(1.0), dt_s, &output));
  expectWrenchNear(makeWrench(0.75), output, 1.0e-14);
}

TEST(FtWrenchFilter, SplitSourceIntervalsHaveTheSameContinuousTimePole) {
  sensor::FtWrenchFilter split_filter(3.5);
  sensor::FtWrenchFilter combined_filter(3.5);
  auto split_output = makeWrench(-1.0);
  auto combined_output = makeWrench(-1.0);
  ASSERT_TRUE(split_filter.seed(makeWrench(0.0), &split_output));
  ASSERT_TRUE(combined_filter.seed(makeWrench(0.0), &combined_output));

  ASSERT_TRUE(split_filter.update(makeWrench(1.0), 0.01, &split_output));
  ASSERT_TRUE(split_filter.update(makeWrench(1.0), 0.02, &split_output));
  ASSERT_TRUE(
      combined_filter.update(makeWrench(1.0), 0.03, &combined_output));

  expectWrenchNear(combined_output, split_output, 1.0e-14);
}

TEST(FtWrenchFilter, TinyPositiveSourceIntervalDoesNotCancelAlphaToZero) {
  constexpr double cutoff_hz = 1.0;
  constexpr double dt_s = 1.0e-12;
  const double expected_alpha = -std::expm1(-2.0 * kPi * cutoff_hz * dt_s);
  sensor::FtWrenchFilter filter(cutoff_hz);
  auto output = makeWrench(-1.0);
  ASSERT_TRUE(filter.seed(makeWrench(0.0), &output));

  ASSERT_TRUE(filter.update(makeWrench(1.0), dt_s, &output));

  EXPECT_GT(output.force.x(), 0.0);
  EXPECT_DOUBLE_EQ(expected_alpha, output.force.x());
  EXPECT_DOUBLE_EQ(-2.0 * expected_alpha, output.force.y());
  EXPECT_DOUBLE_EQ(-4.0 * expected_alpha, output.torque.x());
}

TEST(FtWrenchFilter, ExtremeCutoffAndDenormalDtAvoidIntermediateOverflow) {
  const double cutoff_hz = std::numeric_limits<double>::max();
  const double dt_s = std::numeric_limits<double>::denorm_min();
  const double expected_exponent = 2.0 * kPi * (cutoff_hz * dt_s);
  const double expected_alpha = -std::expm1(-expected_exponent);
  ASSERT_TRUE(std::isfinite(expected_exponent));
  ASSERT_GT(expected_exponent, 0.0);

  sensor::FtWrenchFilter filter(cutoff_hz);
  auto output = makeWrench(-1.0);
  ASSERT_TRUE(filter.seed(makeWrench(0.0), &output));
  ASSERT_TRUE(filter.update(makeWrench(1.0), dt_s, &output));

  EXPECT_DOUBLE_EQ(expected_alpha, output.force.x());
}

TEST(FtWrenchFilter, DenormalCutoffAndExtremeDtAvoidIntermediateUnderflow) {
  const double cutoff_hz = std::numeric_limits<double>::denorm_min();
  const double dt_s = std::numeric_limits<double>::max();
  const double expected_exponent = 2.0 * kPi * (cutoff_hz * dt_s);
  const double expected_alpha = -std::expm1(-expected_exponent);
  ASSERT_TRUE(std::isfinite(expected_exponent));
  ASSERT_GT(expected_exponent, 0.0);

  sensor::FtWrenchFilter filter(cutoff_hz);
  auto output = makeWrench(-1.0);
  ASSERT_TRUE(filter.seed(makeWrench(0.0), &output));
  ASSERT_TRUE(filter.update(makeWrench(1.0), dt_s, &output));

  EXPECT_DOUBLE_EQ(expected_alpha, output.force.x());
}

TEST(FtWrenchFilter, InvalidUpdatesAreTransactional) {
  constexpr double dt_s = 0.01;
  const double cutoff_hz = std::log(2.0) / (2.0 * kPi * dt_s);
  const std::vector<double> invalid_dt = {
      0.0,
      -0.01,
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };

  for (const double candidate_dt : invalid_dt) {
    SCOPED_TRACE(candidate_dt);
    sensor::FtWrenchFilter filter(cutoff_hz);
    auto output = makeWrench(-3.0);
    ASSERT_TRUE(filter.seed(makeWrench(0.0), &output));

    const auto sentinel = makeWrench(11.0);
    output = sentinel;
    EXPECT_FALSE(filter.update(makeWrench(1.0), candidate_dt, &output));
    expectWrenchExactlyEqual(sentinel, output);

    ASSERT_TRUE(filter.update(makeWrench(1.0), dt_s, &output));
    expectWrenchNear(makeWrench(0.5), output, 1.0e-14);
  }

  sensor::FtWrenchFilter filter(cutoff_hz);
  auto output = makeWrench(-3.0);
  ASSERT_TRUE(filter.seed(makeWrench(0.0), &output));
  auto invalid_force = makeWrench(1.0);
  invalid_force.force.y() = std::numeric_limits<double>::quiet_NaN();
  const auto sentinel = makeWrench(11.0);
  output = sentinel;
  EXPECT_FALSE(filter.update(invalid_force, dt_s, &output));
  expectWrenchExactlyEqual(sentinel, output);

  auto invalid_torque = makeWrench(1.0);
  invalid_torque.torque.z() = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(filter.update(invalid_torque, dt_s, &output));
  expectWrenchExactlyEqual(sentinel, output);

  EXPECT_FALSE(filter.update(makeWrench(1.0), dt_s, nullptr));
  ASSERT_TRUE(filter.update(makeWrench(1.0), dt_s, &output));
  expectWrenchNear(makeWrench(0.5), output, 1.0e-14);
}

TEST(FtWrenchFilter, InvalidSeedsDoNotInitializeOrOverwriteOutput) {
  sensor::FtWrenchFilter filter(5.0);
  auto invalid_input = makeWrench(1.0);
  invalid_input.force.x() = std::numeric_limits<double>::quiet_NaN();
  auto output = makeWrench(7.0);
  const auto sentinel = output;

  EXPECT_FALSE(filter.seed(invalid_input, &output));
  expectWrenchExactlyEqual(sentinel, output);
  EXPECT_FALSE(filter.seed(makeWrench(1.0), nullptr));
  EXPECT_FALSE(filter.update(makeWrench(1.0), 0.01, &output));
  expectWrenchExactlyEqual(sentinel, output);

  ASSERT_TRUE(filter.seed(makeWrench(0.0), &output));
  ASSERT_TRUE(filter.update(makeWrench(1.0), 0.01, &output));
}

TEST(FtWrenchFilter, ResetAfterRestartOrStaleGapRequiresANewExactSeed) {
  for (const std::string &reset_reason : {"source restart", "stale gap"}) {
    SCOPED_TRACE(reset_reason);
    constexpr double dt_s = 0.01;
    const double cutoff_hz = std::log(2.0) / (2.0 * kPi * dt_s);
    sensor::FtWrenchFilter filter(cutoff_hz);
    auto output = makeWrench(-1.0);
    ASSERT_TRUE(filter.seed(makeWrench(0.0), &output));
    ASSERT_TRUE(filter.update(makeWrench(1.0), dt_s, &output));
    expectWrenchNear(makeWrench(0.5), output, 1.0e-14);

    filter.reset();
    const auto sentinel = makeWrench(13.0);
    output = sentinel;
    EXPECT_FALSE(filter.update(makeWrench(2.0), dt_s, &output));
    expectWrenchExactlyEqual(sentinel, output);

    ASSERT_TRUE(filter.seed(makeWrench(2.0), &output));
    expectWrenchExactlyEqual(makeWrench(2.0), output);
  }
}

} // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
