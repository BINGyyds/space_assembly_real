#include "space_assembly_control/trajectory_command_mailbox.h"

#include <limits>
#include <utility>

namespace space_assembly_control {

TrajectoryReceiptCounter::TrajectoryReceiptCounter(
    std::uint64_t initial_generation) noexcept
    : receipt_generation_(initial_generation) {}

bool TrajectoryReceiptCounter::beginReceipt(
    std::uint64_t *generation) noexcept {
  if (generation == nullptr) {
    return false;
  }

  std::uint64_t current = receipt_generation_.load(std::memory_order_acquire);
  while (current != std::numeric_limits<std::uint64_t>::max()) {
    const std::uint64_t next = current + 1U;
    if (receipt_generation_.compare_exchange_weak(
            current, next, std::memory_order_acq_rel,
            std::memory_order_acquire)) {
      *generation = next;
      return true;
    }
  }
  return false;
}

std::uint64_t TrajectoryReceiptCounter::snapshot() const noexcept {
  return receipt_generation_.load(std::memory_order_acquire);
}

TrajectoryCommandMailbox::TrajectoryCommandMailbox() noexcept {
  for (auto &slot : slots_) {
    slot.state.store(SlotState::FREE, std::memory_order_relaxed);
  }
}

bool TrajectoryCommandMailbox::submit(
    ValidatedTrajectoryCommand &&command) noexcept {
  if (!command.valid || command.generation == 0) {
    return false;
  }

  for (auto &slot : slots_) {
    SlotState expected = SlotState::FREE;
    if (!slot.state.compare_exchange_strong(
            expected, SlotState::WRITING, std::memory_order_acq_rel,
            std::memory_order_acquire)) {
      continue;
    }
    try {
      slot.command = std::move(command);
    } catch (...) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
      return false;
    }
    slot.state.store(SlotState::READY, std::memory_order_release);
    return true;
  }
  return false;
}

void TrajectoryCommandMailbox::markStarted(std::uint64_t generation) noexcept {
  start_generation_.store(generation, std::memory_order_release);
  for (auto &slot : slots_) {
    const SlotState state = slot.state.load(std::memory_order_acquire);
    if ((state == SlotState::READY || state == SlotState::ACTIVE) &&
        slot.command.generation <= generation) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
    }
  }
}

std::uint64_t TrajectoryCommandMailbox::startGeneration() const noexcept {
  return start_generation_.load(std::memory_order_acquire);
}

TrajectoryCommandMailbox::ReadyCommand
TrajectoryCommandMailbox::latestReady() noexcept {
  std::uint64_t minimum_generation = startGeneration();
  if (const auto *active_command = active(); active_command != nullptr) {
    if (active_command->generation > minimum_generation) {
      minimum_generation = active_command->generation;
    }
  }

  std::size_t newest_slot = kInvalidSlot;
  std::uint64_t newest_generation = minimum_generation;
  for (std::size_t index = 0; index < slots_.size(); ++index) {
    auto &slot = slots_[index];
    if (slot.state.load(std::memory_order_acquire) != SlotState::READY) {
      continue;
    }
    if (slot.command.generation <= minimum_generation) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
      continue;
    }
    if (newest_slot == kInvalidSlot ||
        slot.command.generation > newest_generation) {
      newest_slot = index;
      newest_generation = slot.command.generation;
    }
  }

  if (newest_slot == kInvalidSlot) {
    return ReadyCommand{};
  }

  for (std::size_t index = 0; index < slots_.size(); ++index) {
    if (index == newest_slot) {
      continue;
    }
    auto &slot = slots_[index];
    if (slot.state.load(std::memory_order_acquire) == SlotState::READY &&
        slot.command.generation <= newest_generation) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
    }
  }

  return ReadyCommand{newest_slot, newest_generation,
                      &slots_[newest_slot].command};
}

bool TrajectoryCommandMailbox::accept(const ReadyCommand &ready) noexcept {
  if (ready.slot >= slots_.size() || ready.command == nullptr) {
    return false;
  }
  Slot &candidate = slots_[ready.slot];
  if (ready.command != &candidate.command ||
      candidate.state.load(std::memory_order_acquire) != SlotState::READY ||
      candidate.command.generation != ready.generation ||
      candidate.command.generation <= startGeneration()) {
    return false;
  }

  std::size_t previous_active = kInvalidSlot;
  for (std::size_t index = 0; index < slots_.size(); ++index) {
    if (index != ready.slot &&
        slots_[index].state.load(std::memory_order_acquire) ==
            SlotState::ACTIVE) {
      previous_active = index;
      break;
    }
  }

  candidate.state.store(SlotState::ACTIVE, std::memory_order_release);
  if (previous_active != kInvalidSlot) {
    slots_[previous_active].state.store(SlotState::FREE,
                                        std::memory_order_release);
  }
  return true;
}

bool TrajectoryCommandMailbox::reject(const ReadyCommand &ready) noexcept {
  if (ready.slot >= slots_.size() || ready.command == nullptr) {
    return false;
  }
  Slot &candidate = slots_[ready.slot];
  if (ready.command != &candidate.command ||
      candidate.state.load(std::memory_order_acquire) != SlotState::READY ||
      candidate.command.generation != ready.generation) {
    return false;
  }
  candidate.state.store(SlotState::FREE, std::memory_order_release);
  return true;
}

bool TrajectoryCommandMailbox::clearActive() noexcept {
  for (auto &slot : slots_) {
    if (slot.state.load(std::memory_order_acquire) == SlotState::ACTIVE) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
      return true;
    }
  }
  return false;
}

const ValidatedTrajectoryCommand *
TrajectoryCommandMailbox::active() const noexcept {
  for (const auto &slot : slots_) {
    if (slot.state.load(std::memory_order_acquire) == SlotState::ACTIVE) {
      return &slot.command;
    }
  }
  return nullptr;
}

TrajectoryCommandMailbox::SlotState
TrajectoryCommandMailbox::slotState(std::size_t slot) const noexcept {
  if (slot >= slots_.size()) {
    return SlotState::FREE;
  }
  return slots_[slot].state.load(std::memory_order_acquire);
}

} // namespace space_assembly_control
