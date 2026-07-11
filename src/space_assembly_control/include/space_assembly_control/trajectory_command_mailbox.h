#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "space_assembly_control/trajectory_command_validator.h"

namespace space_assembly_control {

class TrajectoryReceiptCounter {
public:
  explicit TrajectoryReceiptCounter(std::uint64_t initial_generation = 0)
      noexcept;

  bool beginReceipt(std::uint64_t *generation) noexcept;
  std::uint64_t snapshot() const noexcept;

private:
  std::atomic<std::uint64_t> receipt_generation_;
};

class TrajectoryCommandMailbox {
public:
  static constexpr std::size_t kSlotCount = 3;
  static constexpr std::size_t kInvalidSlot = kSlotCount;

  enum class SlotState : std::uint8_t { FREE, WRITING, READY, ACTIVE };

  struct ReadyCommand {
    std::size_t slot = kInvalidSlot;
    std::uint64_t generation = 0;
    const ValidatedTrajectoryCommand *command = nullptr;

    explicit operator bool() const noexcept { return command != nullptr; }
  };

  TrajectoryCommandMailbox() noexcept;
  TrajectoryCommandMailbox(const TrajectoryCommandMailbox &) = delete;
  TrajectoryCommandMailbox &
  operator=(const TrajectoryCommandMailbox &) = delete;

  bool submit(ValidatedTrajectoryCommand &&command) noexcept;

  void markStarted(std::uint64_t generation) noexcept;
  std::uint64_t startGeneration() const noexcept;

  ReadyCommand latestReady() noexcept;
  bool accept(const ReadyCommand &ready) noexcept;
  bool reject(const ReadyCommand &ready) noexcept;
  bool clearActive() noexcept;
  const ValidatedTrajectoryCommand *active() const noexcept;

  SlotState slotState(std::size_t slot) const noexcept;

private:
  struct Slot {
    std::atomic<SlotState> state{SlotState::FREE};
    ValidatedTrajectoryCommand command;
  };

  std::array<Slot, kSlotCount> slots_{};
  std::atomic<std::uint64_t> start_generation_{0};
};

} // namespace space_assembly_control
