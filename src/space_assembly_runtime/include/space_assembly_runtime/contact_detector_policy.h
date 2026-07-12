#pragma once

#include <array>
#include <cstdint>

namespace space_assembly_runtime {

constexpr std::uint64_t kContactSourcePastTtlNanoseconds = 50000000ULL;
constexpr std::uint64_t kContactSourceGapLimitNanoseconds = 50000000ULL;
constexpr std::int64_t kContactSteadyGapLimitNanoseconds = 50000000LL;
constexpr std::uint64_t kContactFutureToleranceNanoseconds = 5000000ULL;
constexpr double kContactSourcePastTtlSeconds =
    static_cast<double>(kContactSourcePastTtlNanoseconds) * 1.0e-9;
constexpr double kContactSourceGapLimitSeconds =
    static_cast<double>(kContactSourceGapLimitNanoseconds) * 1.0e-9;
constexpr double kContactSteadyGapLimitSeconds =
    static_cast<double>(kContactSteadyGapLimitNanoseconds) * 1.0e-9;
constexpr double kContactFutureToleranceSeconds =
    static_cast<double>(kContactFutureToleranceNanoseconds) * 1.0e-9;

struct ContactDetectorConfig {
  double on_threshold = 5.0;
  double off_threshold = 3.0;
  double on_duration_s = 0.020;
  double off_duration_s = 0.050;
};

struct ContactDetectorInput {
  std::uint64_t source_frame_number = 0U;
  std::uint64_t source_time_ns = 0U;
  std::uint64_t ros_now_ns = 0U;
  std::int64_t receipt_steady_time_ns = 0;
  std::array<double, 6> wrench{};
};

struct ContactDetectorOutput {
  std::uint64_t source_frame_number = 0U;
  std::uint64_t source_time_ns = 0U;
  bool in_contact = false;
  bool rising_edge = false;
  bool falling_edge = false;
  double force_norm = 0.0;
  double on_threshold = 0.0;
  double off_threshold = 0.0;
};

enum class ContactDetectorStatus : std::uint8_t {
  kAccepted = 0,
  kSourceGapReset,
  kSteadyGapReset,
  kSourceRestartReset,
  kRosClockRollbackReset,
  kSteadyClockRollbackReset,
  kInvalidPolicy,
  kNullOutput,
  kInvalidStamp,
  kNonFiniteInput,
  kForceNormOverflow,
  kStale,
  kFuture,
  kDuplicate,
  kSequenceConflict,
  kOutOfOrder,
};

bool contactDetectorOutputReady(ContactDetectorStatus status) noexcept;

class ContactStateWatchdog {
 public:
  bool observe(std::int64_t receipt_steady_time_ns) noexcept;
  bool takeExpired(std::int64_t steady_now_ns) noexcept;
  void disarm() noexcept;

 private:
  bool armed_ = false;
  std::int64_t last_receipt_steady_time_ns_ = 0;
};

class ContactDetectorPolicy {
 public:
  explicit ContactDetectorPolicy(ContactDetectorConfig config = {});

  bool valid() const noexcept;
  // Fail closed while preserving the last accepted source-order cursor.  This
  // prevents a replayed identity from becoming a new first sample after a
  // watchdog or rejected-input invalidation.
  void invalidate() noexcept;
  // Clear both detection state and source ordering only when the caller has
  // explicit evidence that a completely new source epoch is beginning.
  void resetSourceEpoch() noexcept;
  ContactDetectorStatus update(const ContactDetectorInput &input,
                               ContactDetectorOutput *output);

 private:
  static bool validConfig(const ContactDetectorConfig &config) noexcept;
  void resetDetection() noexcept;
  void resetAll() noexcept;

  ContactDetectorConfig config_;
  bool valid_ = false;
  std::uint64_t on_duration_ns_ = 0U;
  std::uint64_t off_duration_ns_ = 0U;

  bool has_last_sample_ = false;
  std::uint64_t last_source_frame_number_ = 0U;
  std::uint64_t last_source_time_ns_ = 0U;
  std::int64_t last_receipt_steady_time_ns_ = 0;

  bool in_contact_ = false;
  bool on_candidate_active_ = false;
  bool off_candidate_active_ = false;
  std::uint64_t on_candidate_start_ns_ = 0U;
  std::uint64_t off_candidate_start_ns_ = 0U;
};

}  // namespace space_assembly_runtime
