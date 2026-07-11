#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>

#include <gtest/gtest.h>

#include "space_assembly_control/trajectory_command_mailbox.h"

namespace control = space_assembly_control;

namespace {

control::ValidatedTrajectoryCommand command(std::uint64_t generation,
                                            const std::string &id,
                                            double first_x = 0.0) {
  control::ValidatedTrajectoryCommand result;
  result.valid = true;
  result.generation = generation;
  result.trajectory.trajectory_id = id;
  result.trajectory.header.frame_id = "panda_link0";
  result.receipt_steady = control::TrajectorySteadyClock::time_point(
      std::chrono::milliseconds(generation));
  result.scheduled_start_steady = result.receipt_steady;
  space_assembly_msgs::ReferenceTrajectoryPoint point;
  point.pose.position.x = first_x;
  point.pose.orientation.w = 1.0;
  result.trajectory.points.push_back(point);
  return result;
}

std::size_t countState(const control::TrajectoryCommandMailbox &mailbox,
                       control::TrajectoryCommandMailbox::SlotState state) {
  std::size_t count = 0;
  for (std::size_t slot = 0;
       slot < control::TrajectoryCommandMailbox::kSlotCount; ++slot) {
    if (mailbox.slotState(slot) == state) {
      ++count;
    }
  }
  return count;
}

TEST(TrajectoryCommandMailbox, RejectsCommandsBufferedBeforeStartup) {
  control::TrajectoryCommandMailbox mailbox;
  ASSERT_TRUE(mailbox.submit(command(7, "before_start")));

  mailbox.markStarted(7);

  EXPECT_FALSE(mailbox.latestReady());
  EXPECT_EQ(mailbox.active(), nullptr);
  EXPECT_EQ(countState(mailbox,
                       control::TrajectoryCommandMailbox::SlotState::READY),
            0U);
  EXPECT_EQ(countState(mailbox,
                       control::TrajectoryCommandMailbox::SlotState::ACTIVE),
            0U);
}

TEST(TrajectoryCommandMailbox, ReceiptReservedBeforeStartupStaysStale) {
  control::TrajectoryReceiptCounter receipts;
  control::TrajectoryCommandMailbox mailbox;
  std::uint64_t generation = 0;

  ASSERT_TRUE(receipts.beginReceipt(&generation));
  mailbox.markStarted(receipts.snapshot());
  ASSERT_TRUE(mailbox.submit(command(generation, "validation_finished_late")));

  EXPECT_FALSE(mailbox.latestReady());
  EXPECT_EQ(mailbox.active(), nullptr);
}

TEST(TrajectoryCommandMailbox, ReceiptReservedAfterStartupCanActivate) {
  control::TrajectoryReceiptCounter receipts;
  control::TrajectoryCommandMailbox mailbox;
  mailbox.markStarted(receipts.snapshot());
  std::uint64_t generation = 0;

  ASSERT_TRUE(receipts.beginReceipt(&generation));
  ASSERT_TRUE(mailbox.submit(command(generation, "after_start")));

  const auto ready = mailbox.latestReady();
  ASSERT_TRUE(ready);
  EXPECT_EQ(ready.generation, generation);
}

TEST(TrajectoryCommandMailbox, AcceptsOnlyGenerationAfterStartup) {
  control::TrajectoryCommandMailbox mailbox;
  mailbox.markStarted(7);
  ASSERT_TRUE(mailbox.submit(command(8, "after_start")));

  const auto ready = mailbox.latestReady();
  ASSERT_TRUE(ready);
  ASSERT_NE(ready.command, nullptr);
  EXPECT_EQ(ready.command->generation, 8U);
  ASSERT_TRUE(mailbox.accept(ready));
  ASSERT_NE(mailbox.active(), nullptr);
  EXPECT_EQ(mailbox.active()->trajectory.trajectory_id, "after_start");
}

TEST(TrajectoryCommandMailbox, RejectingDiscontinuousPreemptPreservesActive) {
  control::TrajectoryCommandMailbox mailbox;
  mailbox.markStarted(0);
  ASSERT_TRUE(mailbox.submit(command(1, "active", 0.0)));
  auto ready = mailbox.latestReady();
  ASSERT_TRUE(mailbox.accept(ready));
  const auto *active_before = mailbox.active();
  ASSERT_NE(active_before, nullptr);
  const auto *points_before = active_before->trajectory.points.data();
  const std::size_t capacity_before =
      active_before->trajectory.points.capacity();

  ASSERT_TRUE(mailbox.submit(command(2, "discontinuous", 1.0)));
  ready = mailbox.latestReady();
  ASSERT_TRUE(ready);
  ASSERT_EQ(ready.command->trajectory.trajectory_id, "discontinuous");
  ASSERT_TRUE(mailbox.reject(ready));

  ASSERT_EQ(mailbox.active(), active_before);
  EXPECT_EQ(mailbox.active()->trajectory.trajectory_id, "active");
  EXPECT_EQ(mailbox.active()->trajectory.points.data(), points_before);
  EXPECT_EQ(mailbox.active()->trajectory.points.capacity(), capacity_before);
  EXPECT_EQ(countState(mailbox,
                       control::TrajectoryCommandMailbox::SlotState::ACTIVE),
            1U);
}

TEST(TrajectoryCommandMailbox, NewestReadyWinsAndOlderReadyIsFreed) {
  control::TrajectoryCommandMailbox mailbox;
  mailbox.markStarted(0);
  ASSERT_TRUE(mailbox.submit(command(1, "older")));
  ASSERT_TRUE(mailbox.submit(command(2, "newer")));

  const auto ready = mailbox.latestReady();
  ASSERT_TRUE(ready);
  EXPECT_EQ(ready.command->generation, 2U);
  EXPECT_EQ(countState(mailbox,
                       control::TrajectoryCommandMailbox::SlotState::READY),
            1U);
  EXPECT_EQ(countState(mailbox,
                       control::TrajectoryCommandMailbox::SlotState::FREE),
            2U);
}

TEST(TrajectoryCommandMailbox, NonRtSubmissionNeverOverwritesActiveSlot) {
  control::TrajectoryCommandMailbox mailbox;
  mailbox.markStarted(0);
  ASSERT_TRUE(mailbox.submit(command(1, "active")));
  ASSERT_TRUE(mailbox.accept(mailbox.latestReady()));
  const auto *active = mailbox.active();
  ASSERT_NE(active, nullptr);
  const auto *active_points = active->trajectory.points.data();

  for (std::uint64_t generation = 2; generation < 1002; ++generation) {
    ASSERT_TRUE(mailbox.submit(
        command(generation, "candidate", static_cast<double>(generation))));
    const auto ready = mailbox.latestReady();
    ASSERT_TRUE(ready);
    if ((generation % 2U) == 0U) {
      ASSERT_TRUE(mailbox.reject(ready));
      EXPECT_EQ(mailbox.active(), active);
      EXPECT_EQ(mailbox.active()->trajectory.points.data(), active_points);
    } else {
      ASSERT_TRUE(mailbox.accept(ready));
      active = mailbox.active();
      active_points = active->trajectory.points.data();
    }
    EXPECT_EQ(countState(
                  mailbox,
                  control::TrajectoryCommandMailbox::SlotState::WRITING),
              0U);
    EXPECT_EQ(countState(mailbox,
                         control::TrajectoryCommandMailbox::SlotState::ACTIVE),
              1U);
  }
}

TEST(TrajectoryCommandMailbox, FullMailboxRejectsWithoutTouchingActive) {
  control::TrajectoryCommandMailbox mailbox;
  mailbox.markStarted(0);
  ASSERT_TRUE(mailbox.submit(command(1, "active")));
  ASSERT_TRUE(mailbox.accept(mailbox.latestReady()));
  const auto *active = mailbox.active();
  ASSERT_TRUE(mailbox.submit(command(2, "ready_2")));
  ASSERT_TRUE(mailbox.submit(command(3, "ready_3")));

  EXPECT_FALSE(mailbox.submit(command(4, "no_slot")));
  ASSERT_EQ(mailbox.active(), active);
  EXPECT_EQ(active->generation, 1U);
  EXPECT_EQ(active->trajectory.trajectory_id, "active");
}

TEST(TrajectoryCommandMailbox, GenerationOverflowRejectsWithoutWrapping) {
  control::TrajectoryReceiptCounter receipts(
      std::numeric_limits<std::uint64_t>::max() - 1U);
  std::uint64_t generation = 0;
  ASSERT_TRUE(receipts.beginReceipt(&generation));
  EXPECT_EQ(generation, std::numeric_limits<std::uint64_t>::max());
  EXPECT_EQ(receipts.snapshot(), std::numeric_limits<std::uint64_t>::max());

  generation = 17;
  EXPECT_FALSE(receipts.beginReceipt(&generation));
  EXPECT_EQ(generation, 17U);
  EXPECT_EQ(receipts.snapshot(), std::numeric_limits<std::uint64_t>::max());
}

TEST(TrajectoryCommandMailbox, RejectsInvalidOrZeroGenerationCommand) {
  control::TrajectoryCommandMailbox mailbox;
  auto invalid = command(1, "invalid");
  invalid.valid = false;
  EXPECT_FALSE(mailbox.submit(std::move(invalid)));
  EXPECT_FALSE(mailbox.submit(command(0, "zero")));
}

TEST(TrajectoryCommandMailbox, ClearActiveDiscardsAcceptedCommand) {
  control::TrajectoryCommandMailbox mailbox;
  ASSERT_TRUE(mailbox.submit(command(1, "active")));
  const auto ready = mailbox.latestReady();
  ASSERT_TRUE(mailbox.accept(ready));
  ASSERT_NE(mailbox.active(), nullptr);

  EXPECT_TRUE(mailbox.clearActive());
  EXPECT_EQ(mailbox.active(), nullptr);
  EXPECT_EQ(mailbox.slotState(ready.slot),
            control::TrajectoryCommandMailbox::SlotState::FREE);
  EXPECT_FALSE(mailbox.clearActive());
}

} // namespace
