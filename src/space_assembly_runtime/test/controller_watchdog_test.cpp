#ifdef SPACE_ASSEMBLY_RUNTIME_ROSTEST

#include <atomic>
#include <chrono>
#include <mutex>

#include <controller_manager_msgs/SwitchController.h>
#include <gtest/gtest.h>
#include <ros/ros.h>
#include <space_assembly_msgs/ControllerStatus.h>

namespace {

std::atomic<int> switch_calls{0};
std::mutex request_mutex;
controller_manager_msgs::SwitchController::Request last_request;

bool handleSwitch(controller_manager_msgs::SwitchController::Request &request,
                  controller_manager_msgs::SwitchController::Response &response) {
  {
    const std::lock_guard<std::mutex> lock(request_mutex);
    last_request = request;
  }
  const int call = ++switch_calls;
  response.ok = call >= 2;
  return true;
}

template <typename Predicate>
bool waitFor(Predicate predicate, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    ros::WallDuration(0.005).sleep();
  }
  return predicate();
}

TEST(ControllerWatchdogRostest,
     StopsStrictlyRetriesFailureAndLatchesSuccess) {
  ros::NodeHandle node_handle;
  const ros::ServiceServer service = node_handle.advertiseService(
      "/controller_watchdog_test/controller_manager/switch_controller",
      handleSwitch);
  const ros::Publisher status_publisher =
      node_handle.advertise<space_assembly_msgs::ControllerStatus>(
          "/controller_watchdog_test/space_assembly/control/status", 1, true);
  ASSERT_TRUE(waitFor([&status_publisher] {
    return status_publisher.getNumSubscribers() > 0U;
  }, std::chrono::seconds(2)));

  space_assembly_msgs::ControllerStatus status;
  status.state = space_assembly_msgs::ControllerStatus::STATE_HARD_FAULT;
  status.stop_requested = false;
  status_publisher.publish(status);
  ros::WallDuration(0.08).sleep();
  EXPECT_EQ(switch_calls.load(), 0);

  status.state = space_assembly_msgs::ControllerStatus::STATE_HOLD;
  status.stop_requested = true;
  status_publisher.publish(status);
  ros::WallDuration(0.08).sleep();
  EXPECT_EQ(switch_calls.load(), 0);

  status.state = space_assembly_msgs::ControllerStatus::STATE_HOLD;
  status.hard_fault = true;
  status.stop_requested = true;
  status_publisher.publish(status);
  ASSERT_TRUE(waitFor([] { return switch_calls.load() == 1; },
                      std::chrono::seconds(2)));

  controller_manager_msgs::SwitchController::Request request;
  {
    const std::lock_guard<std::mutex> lock(request_mutex);
    request = last_request;
  }
  EXPECT_TRUE(request.start_controllers.empty());
  ASSERT_EQ(request.stop_controllers.size(), 1U);
  EXPECT_EQ(request.stop_controllers.front(),
            "test_space_assembly_controller");
  EXPECT_EQ(request.strictness,
            controller_manager_msgs::SwitchController::Request::STRICT);
  EXPECT_FALSE(request.start_asap);
  EXPECT_DOUBLE_EQ(request.timeout, 0.25);

  ros::WallDuration(0.08).sleep();
  EXPECT_EQ(switch_calls.load(), 1);
  ASSERT_TRUE(waitFor([] { return switch_calls.load() == 2; },
                      std::chrono::seconds(2)));

  ros::WallDuration(0.6).sleep();
  EXPECT_EQ(switch_calls.load(), 2);

  status.state = space_assembly_msgs::ControllerStatus::STATE_HOLD;
  status.hard_fault = false;
  status.stop_requested = false;
  status_publisher.publish(status);
  ros::WallDuration(0.08).sleep();

  status.hard_fault = true;
  status.stop_requested = true;
  status_publisher.publish(status);
  ASSERT_TRUE(waitFor([] { return switch_calls.load() == 3; },
                      std::chrono::seconds(2)));
  ros::WallDuration(0.6).sleep();
  EXPECT_EQ(switch_calls.load(), 3);
  (void)service;
}

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "controller_watchdog_rostest");
  testing::InitGoogleTest(&argc, argv);
  ros::AsyncSpinner spinner(2);
  spinner.start();
  const int result = RUN_ALL_TESTS();
  spinner.stop();
  return result;
}

#else

#include <chrono>
#include <cstdint>
#include <string>

#include "space_assembly_runtime/controller_watchdog_policy.h"

#ifdef SPACE_ASSEMBLY_RUNTIME_STANDALONE_TEST
#include <cstdlib>
#include <iostream>
#else
#include <gtest/gtest.h>
#endif

namespace {

using Policy = space_assembly_runtime::ControllerWatchdogPolicy;
using Status = space_assembly_runtime::ControllerWatchdogStatus;

#ifdef SPACE_ASSEMBLY_RUNTIME_STANDALONE_TEST
int failures = 0;

void expect(bool condition, const std::string &message) {
  if (!condition) {
    ++failures;
    std::cerr << "FAILED: " << message << '\n';
  }
}
#else
void expect(bool condition, const std::string &message) {
  EXPECT_TRUE(condition) << message;
}
#endif

Policy::TimePoint atMilliseconds(std::int64_t milliseconds) {
  return Policy::TimePoint(std::chrono::milliseconds(milliseconds));
}

void testRequiresHardFaultAndStopRequest() {
  Policy policy(std::chrono::milliseconds(100));

  policy.observeStatus(Status{false, true});
  expect(!policy.shouldAttemptStop(atMilliseconds(0)),
         "stop_requested without HARD_FAULT must not stop the controller");

  policy.observeStatus(Status{true, false});
  expect(!policy.shouldAttemptStop(atMilliseconds(0)),
         "HARD_FAULT without stop_requested must not stop the controller");

  policy.observeStatus(Status{true, true});
  expect(policy.shouldAttemptStop(atMilliseconds(0)),
         "HARD_FAULT with stop_requested must request an immediate stop");
}

void testSuccessfulStopLatches() {
  Policy policy(std::chrono::milliseconds(100));
  policy.observeStatus(Status{true, true});
  const Policy::TimePoint first_attempt = atMilliseconds(10);
  expect(policy.shouldAttemptStop(first_attempt),
         "qualified status must permit the first stop attempt");

  policy.recordStopAttempt(first_attempt, true);
  expect(policy.stopSucceeded(), "successful stop must be latched");
  expect(!policy.shouldAttemptStop(atMilliseconds(10000)),
         "successful stop must never be repeated");

  policy.observeStatus(Status{true, true});
  expect(!policy.shouldAttemptStop(atMilliseconds(20000)),
         "later HARD_FAULT messages must not clear the success latch");
}

void testHealthyStatusRearmsAfterSuccessfulStop() {
  Policy policy(std::chrono::milliseconds(100));
  policy.observeStatus(Status{true, true});
  const Policy::TimePoint first_attempt = atMilliseconds(10);
  policy.recordStopAttempt(first_attempt, true);
  expect(!policy.shouldAttemptStop(atMilliseconds(1000)),
         "one fault cycle must not repeat a successful stop");

  policy.observeStatus(Status{false, true});
  expect(policy.stopSucceeded(),
         "stop-only mixed status must preserve the success latch");
  expect(!policy.shouldAttemptStop(atMilliseconds(1000)),
         "stop-only mixed status must not rearm the policy");
  policy.observeStatus(Status{true, false});
  expect(policy.stopSucceeded(),
         "fault-only mixed status must preserve the success latch");
  expect(!policy.shouldAttemptStop(atMilliseconds(1000)),
         "fault-only mixed status must not rearm the policy");

  policy.observeStatus(Status{false, false});
  expect(!policy.stopSucceeded(),
         "explicit healthy status must clear the prior success latch");
  expect(!policy.shouldAttemptStop(atMilliseconds(1001)),
         "healthy status must clear the pending stop request");

  policy.observeStatus(Status{true, true});
  expect(policy.shouldAttemptStop(atMilliseconds(1001)),
         "a second fault after health must request a fresh immediate stop");
}

void testFailedStopIsRateLimited() {
  Policy policy(std::chrono::milliseconds(100));
  policy.observeStatus(Status{true, true});
  const Policy::TimePoint first_attempt = atMilliseconds(20);
  policy.recordStopAttempt(first_attempt, false);

  expect(!policy.stopSucceeded(), "failed stop must not set the success latch");
  expect(!policy.shouldAttemptStop(atMilliseconds(119)),
         "failed stop must not retry before the retry period");
  expect(policy.shouldAttemptStop(atMilliseconds(120)),
         "failed stop must retry at the retry-period boundary");

  policy.recordStopAttempt(atMilliseconds(120), false);
  expect(!policy.shouldAttemptStop(atMilliseconds(219)),
         "each failure must start a new retry interval");
  expect(policy.shouldAttemptStop(atMilliseconds(220)),
         "a second failure must become retryable after one full interval");
}

} // namespace

#ifdef SPACE_ASSEMBLY_RUNTIME_STANDALONE_TEST
int main() {
  testRequiresHardFaultAndStopRequest();
  testSuccessfulStopLatches();
  testHealthyStatusRearmsAfterSuccessfulStop();
  testFailedStopIsRateLimited();

  if (failures != 0) {
    std::cerr << failures << " controller watchdog assertion(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "All controller watchdog policy tests passed\n";
  return EXIT_SUCCESS;
}
#else
TEST(ControllerWatchdogPolicy, RequiresHardFaultAndStopRequest) {
  testRequiresHardFaultAndStopRequest();
}

TEST(ControllerWatchdogPolicy, LatchesSuccessfulStop) {
  testSuccessfulStopLatches();
}

TEST(ControllerWatchdogPolicy, HealthyStatusRearmsAfterSuccessfulStop) {
  testHealthyStatusRearmsAfterSuccessfulStop();
}

TEST(ControllerWatchdogPolicy, RateLimitsFailedStop) {
  testFailedStopIsRateLimited();
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
#endif

#endif
