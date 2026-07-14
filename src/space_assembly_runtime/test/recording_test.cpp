#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <franka_msgs/FrankaState.h>
#include <space_assembly_msgs/BenchmarkStatus.h>
#include <space_assembly_runtime/recording.h>
#include <yaml-cpp/yaml.h>

namespace recording = space_assembly_runtime::recording;

namespace {

TEST(RecordingUtils, EmitsBenchmarkSummaryWithTraceableTransforms) {
  space_assembly_msgs::BenchmarkStatus status;
  status.header.frame_id = "panda_link0";
  status.trial_id = "benchmark_B03_r2";
  status.bias_id = "B03";
  status.repeat_index = 2U;
  status.state = space_assembly_msgs::BenchmarkStatus::STATE_SUCCESS;
  status.terminal = true;
  status.success = true;
  status.failure_reason = "none";
  status.elapsed_time = 8.0;
  status.axial_error = 0.0008;
  status.force_norm = 12.0;
  status.peak_force_norm = 14.0;
  status.stable_elapsed_time = 2.0;
  status.home_camera_target_distance = 0.5;
  status.bias_translation_camera.x = 0.001;
  status.bias_rpy_camera_deg.z = 0.5;
  status.true_target_pose.position.x = 0.4;
  status.true_target_pose.orientation.w = 1.0;
  status.estimated_target_pose.position.y = -0.1;
  status.estimated_target_pose.orientation.z = 0.1;
  status.estimated_target_pose.orientation.w = 0.994987437;

  const YAML::Node summary =
      YAML::Load(recording::benchmarkSummaryYaml(status));

  EXPECT_EQ("benchmark_B03_r2", summary["trial_id"].as<std::string>());
  EXPECT_EQ("success", summary["state"].as<std::string>());
  EXPECT_TRUE(summary["success"].as<bool>());
  EXPECT_DOUBLE_EQ(14.0, summary["peak_force_norm"].as<double>());
  EXPECT_DOUBLE_EQ(0.001,
                   summary["bias"]["translation_camera"][0].as<double>());
  EXPECT_EQ("panda_link0",
            summary["true_target"]["frame_id"].as<std::string>());
  ASSERT_TRUE(summary["true_target"]["orientation_xyzw"].IsSequence());
  EXPECT_DOUBLE_EQ(1.0,
                   summary["true_target"]["orientation_xyzw"][3].as<double>());
  ASSERT_TRUE(summary["estimated_target"]["position"].IsSequence());
  EXPECT_DOUBLE_EQ(-0.1,
                   summary["estimated_target"]["position"][1].as<double>());
}

recording::ContactWrenchSnapshot
wrenchSnapshot(double source_time, std::uint64_t source_frame_number,
               double receipt_steady_seconds, double force_x = 3.0) {
  recording::ContactWrenchSnapshot snapshot;
  snapshot.received = true;
  snapshot.source_stamp = ros::Time(source_time);
  snapshot.source_frame_number = source_frame_number;
  snapshot.receipt_steady_seconds = receipt_steady_seconds;
  snapshot.wrench.fx = force_x;
  snapshot.wrench.fy = 4.0;
  snapshot.wrench.fz = 0.0;
  snapshot.wrench.tx = 1.0;
  snapshot.wrench.ty = 2.0;
  snapshot.wrench.tz = 3.0;
  return snapshot;
}

recording::ContactStateSnapshot stateSnapshot(double source_time,
                                              std::uint64_t source_frame_number,
                                              double receipt_steady_seconds,
                                              bool in_contact = true,
                                              bool rising_edge = true) {
  recording::ContactStateSnapshot snapshot;
  snapshot.received = true;
  snapshot.valid = true;
  snapshot.source_stamp = ros::Time(source_time);
  snapshot.source_frame_number = source_frame_number;
  snapshot.receipt_steady_seconds = receipt_steady_seconds;
  snapshot.in_contact = in_contact;
  snapshot.rising_edge = rising_edge;
  snapshot.force_norm = 5.0;
  snapshot.on_threshold = 4.0;
  snapshot.off_threshold = 2.0;
  return snapshot;
}

recording::RobotPoseSnapshot
poseSnapshot(double source_time, double receipt_steady_seconds, double x) {
  recording::RobotPoseSnapshot snapshot;
  snapshot.received = true;
  snapshot.source_stamp = ros::Time(source_time);
  snapshot.receipt_steady_seconds = receipt_steady_seconds;
  snapshot.transform(0, 3) = x;
  return snapshot;
}

recording::ContactSample contactSample(double sample_time, double source_time,
                                       std::uint64_t source_frame_number,
                                       double force_norm, double transform_x) {
  recording::ContactSample sample;
  sample.valid = true;
  sample.contact_wrench_valid = true;
  sample.stamp = ros::Time(sample_time);
  sample.contact_source_stamp = ros::Time(source_time);
  sample.contact_source_frame_number = source_frame_number;
  sample.force_norm = force_norm;
  sample.wrench.fx = force_norm;
  sample.transform(0, 3) = transform_x;
  return sample;
}

recording::ContactObservation
risingObservation(double source_time, std::uint64_t source_frame_number,
                  double wrench_receipt_steady_seconds,
                  double state_receipt_steady_seconds) {
  recording::ContactObservation observation;
  observation.wrench_valid = true;
  observation.state_valid = true;
  observation.source_stamp = ros::Time(source_time);
  observation.source_frame_number = source_frame_number;
  observation.wrench_receipt_steady_seconds = wrench_receipt_steady_seconds;
  observation.state_receipt_steady_seconds = state_receipt_steady_seconds;
  observation.wrench = wrenchSnapshot(source_time, source_frame_number,
                                      wrench_receipt_steady_seconds)
                           .wrench;
  observation.force_norm = 5.0;
  observation.in_contact = true;
  observation.rising_edge = true;
  observation.on_threshold = 4.0;
  observation.off_threshold = 2.0;
  return observation;
}

} // namespace

TEST(RecordingUtils, WritesJointStateTorqueHeaderInStableOrder) {
  std::ostringstream stream;
  recording::writeJointStateTorqueCsvHeader(stream);
  EXPECT_EQ("t,q1,q2,q3,q4,q5,q6,q7,dq1,dq2,dq3,dq4,dq5,dq6,dq7,"
            "tau_commanded_1,tau_commanded_2,tau_commanded_3,"
            "tau_commanded_4,tau_commanded_5,tau_commanded_6,"
            "tau_commanded_7,tau_measured_1,tau_measured_2,"
            "tau_measured_3,tau_measured_4,tau_measured_5,"
            "tau_measured_6,tau_measured_7\n",
            stream.str());
}

TEST(RecordingUtils, WritesJointStateTorqueValuesInCompleteStableOrder) {
  recording::JointStateTorqueRow row;
  row.t = 0.25;
  for (Eigen::Index index = 0; index < 7; ++index) {
    row.q[index] = 1.0 + static_cast<double>(index);
    row.dq[index] = 11.0 + static_cast<double>(index);
    row.tau_commanded[index] = 21.0 + static_cast<double>(index);
    row.tau_measured[index] = 31.0 + static_cast<double>(index);
  }
  row.dq[3] = recording::kNaN;

  std::ostringstream stream;
  recording::writeJointStateTorqueCsvRow(stream, row);

  std::vector<std::string> columns;
  std::stringstream row_stream(stream.str());
  for (std::string column; std::getline(row_stream, column, ',');) {
    columns.push_back(column);
  }

  ASSERT_EQ(29U, columns.size());
  EXPECT_DOUBLE_EQ(0.25, std::stod(columns[0]));
  for (std::size_t index = 0; index < 7; ++index) {
    EXPECT_DOUBLE_EQ(1.0 + static_cast<double>(index),
                     std::stod(columns[1U + index]));
    if (index == 3U) {
      EXPECT_TRUE(std::isnan(std::stod(columns[8U + index])));
    } else {
      EXPECT_DOUBLE_EQ(11.0 + static_cast<double>(index),
                       std::stod(columns[8U + index]));
    }
    EXPECT_DOUBLE_EQ(21.0 + static_cast<double>(index),
                     std::stod(columns[15U + index]));
    EXPECT_DOUBLE_EQ(31.0 + static_cast<double>(index),
                     std::stod(columns[22U + index]));
  }
}

TEST(RecordingUtils, MapsFrankaJointStateAndTorqueWithoutUsingQDesired) {
  franka_msgs::FrankaState state;
  for (std::size_t index = 0; index < 7; ++index) {
    state.q[index] = 1.0 + static_cast<double>(index);
    state.dq[index] = 11.0 + static_cast<double>(index);
    state.q_d[index] = 101.0 + static_cast<double>(index);
    state.tau_J_d[index] = 21.0 + static_cast<double>(index);
    state.tau_J[index] = 31.0 + static_cast<double>(index);
  }

  const recording::JointStateTorqueRow row =
      recording::jointStateTorqueRowFromFrankaState(state, 0.25);

  EXPECT_DOUBLE_EQ(row.t, 0.25);
  for (std::size_t index = 0; index < 7; ++index) {
    EXPECT_DOUBLE_EQ(row.q[index], state.q[index]);
    EXPECT_DOUBLE_EQ(row.dq[index], state.dq[index]);
    EXPECT_DOUBLE_EQ(row.tau_commanded[index], state.tau_J_d[index]);
    EXPECT_DOUBLE_EQ(row.tau_measured[index], state.tau_J[index]);
  }
  EXPECT_NE(row.q[0], state.q_d[0]);
}

TEST(RecordingFreshness, AcceptsExactPastAndSteadyTtlBoundaries) {
  EXPECT_TRUE(recording::isFreshSourceSample(ros::Time(9.950), 19.950,
                                             ros::Time(10.0), 20.0));
}

TEST(RecordingFreshness, RejectsPastSourceBeyondTtl) {
  EXPECT_FALSE(recording::isFreshSourceSample(ros::Time(9.949), 19.950,
                                              ros::Time(10.0), 20.0));
}

TEST(RecordingFreshness, AcceptsExactFutureTolerance) {
  EXPECT_TRUE(recording::isFreshSourceSample(ros::Time(10.005), 19.999,
                                             ros::Time(10.0), 20.0));
}

TEST(RecordingFreshness, RejectsSourceBeyondFutureTolerance) {
  EXPECT_FALSE(recording::isFreshSourceSample(ros::Time(10.006), 19.999,
                                              ros::Time(10.0), 20.0));
}

TEST(RecordingFreshness, RejectsSteadyReceiptBeyondTtl) {
  EXPECT_FALSE(recording::isFreshSourceSample(ros::Time(9.999), 19.949,
                                              ros::Time(10.0), 20.0));
}

TEST(RecordingFreshness, RejectsSteadyClockRollback) {
  EXPECT_FALSE(recording::isFreshSourceSample(ros::Time(9.999), 20.001,
                                              ros::Time(10.0), 20.0));
}

TEST(RecordingFreshness, RejectsZeroSourceStampAndNonFiniteSteadyTimes) {
  EXPECT_FALSE(recording::isFreshSourceSample(ros::Time(), 19.999,
                                              ros::Time(10.0), 20.0));
  EXPECT_FALSE(recording::isFreshSourceSample(
      ros::Time(9.999), std::numeric_limits<double>::quiet_NaN(),
      ros::Time(10.0), 20.0));
  EXPECT_FALSE(
      recording::isFreshSourceSample(ros::Time(9.999), 19.999, ros::Time(10.0),
                                     std::numeric_limits<double>::infinity()));
}

TEST(RecordingFreshness, MatchingFreshStateProvidesContactFlags) {
  const auto wrench = wrenchSnapshot(10.0, 0x100000001ULL, 20.0);
  const auto state = stateSnapshot(10.0, 0x100000001ULL, 20.001);

  const recording::ContactObservation observation =
      recording::evaluateContactObservation(wrench, &state, ros::Time(10.010),
                                            20.010);

  ASSERT_TRUE(observation.wrench_valid);
  EXPECT_TRUE(observation.state_valid);
  EXPECT_TRUE(observation.in_contact);
  EXPECT_TRUE(observation.rising_edge);
  EXPECT_EQ(0x100000001ULL, observation.source_frame_number);
  EXPECT_DOUBLE_EQ(10.0, observation.source_stamp.toSec());
  EXPECT_NEAR(0.010, observation.source_age_seconds, 1.0e-12);
  EXPECT_DOUBLE_EQ(5.0, observation.force_norm);
}

TEST(RecordingFreshness, ExplicitlyInvalidMatchingStateFailsClosed) {
  const auto wrench = wrenchSnapshot(10.0, 42U, 20.0);
  auto invalid_state = stateSnapshot(10.0, 42U, 20.001);
  invalid_state.valid = false;

  const recording::ContactObservation observation =
      recording::evaluateContactObservation(wrench, &invalid_state,
                                            ros::Time(10.010), 20.010);

  ASSERT_TRUE(observation.wrench_valid);
  EXPECT_FALSE(observation.state_valid);
  EXPECT_FALSE(observation.in_contact);
  EXPECT_FALSE(observation.rising_edge);
  EXPECT_TRUE(std::isnan(observation.on_threshold));
}

TEST(RecordingFreshness, MismatchedFrameFailsContactStateClosed) {
  const auto wrench = wrenchSnapshot(10.0, 42U, 20.0);
  const auto state = stateSnapshot(10.0, 43U, 20.001);

  const recording::ContactObservation observation =
      recording::evaluateContactObservation(wrench, &state, ros::Time(10.010),
                                            20.010);

  ASSERT_TRUE(observation.wrench_valid);
  EXPECT_FALSE(observation.state_valid);
  EXPECT_FALSE(observation.in_contact);
  EXPECT_FALSE(observation.rising_edge);
  EXPECT_TRUE(std::isnan(observation.on_threshold));
}

TEST(RecordingFreshness, MismatchedStampFailsContactStateClosed) {
  const auto wrench = wrenchSnapshot(10.0, 42U, 20.0);
  const auto state = stateSnapshot(10.001, 42U, 20.001);

  const recording::ContactObservation observation =
      recording::evaluateContactObservation(wrench, &state, ros::Time(10.010),
                                            20.010);

  ASSERT_TRUE(observation.wrench_valid);
  EXPECT_FALSE(observation.state_valid);
  EXPECT_FALSE(observation.in_contact);
  EXPECT_FALSE(observation.rising_edge);
}

TEST(RecordingFreshness, StaleMatchingStateFailsClosedButKeepsFreshWrench) {
  const auto wrench = wrenchSnapshot(10.0, 42U, 20.0);
  const auto stale_state = stateSnapshot(10.0, 42U, 19.0);

  const recording::ContactObservation observation =
      recording::evaluateContactObservation(wrench, &stale_state,
                                            ros::Time(10.010), 20.010);

  ASSERT_TRUE(observation.wrench_valid);
  EXPECT_FALSE(observation.state_valid);
  EXPECT_FALSE(observation.in_contact);
  EXPECT_FALSE(observation.rising_edge);
  EXPECT_TRUE(std::isnan(observation.on_threshold));
}

TEST(RecordingFreshness, StaleWrenchDoesNotReusePreviousValues) {
  const auto wrench = wrenchSnapshot(10.0, 42U, 20.0);
  const auto state = stateSnapshot(10.0, 42U, 20.001);
  const recording::ContactObservation fresh =
      recording::evaluateContactObservation(wrench, &state, ros::Time(10.010),
                                            20.010);
  ASSERT_TRUE(fresh.wrench_valid);

  const recording::ContactObservation stale =
      recording::evaluateContactObservation(wrench, &state, ros::Time(10.051),
                                            20.051);

  EXPECT_FALSE(stale.wrench_valid);
  EXPECT_FALSE(stale.state_valid);
  EXPECT_TRUE(std::isnan(stale.wrench.fx));
  EXPECT_TRUE(std::isnan(stale.force_norm));
  EXPECT_TRUE(std::isnan(stale.source_age_seconds));
}

TEST(RecordingFreshness, HistoryMatchesDelayedStateAfterNextWrenchArrives) {
  recording::ContactWrenchHistory history;
  history.add(wrenchSnapshot(10.000, 41U, 20.000, 2.0));
  history.add(wrenchSnapshot(10.010, 42U, 20.010, 6.0));
  const auto delayed_state = stateSnapshot(10.000, 41U, 20.012);

  const recording::ContactObservation observation =
      history.matching(delayed_state, ros::Time(10.015), 20.015);

  ASSERT_TRUE(observation.wrench_valid);
  EXPECT_TRUE(observation.state_valid);
  EXPECT_TRUE(observation.rising_edge);
  EXPECT_EQ(41U, observation.source_frame_number);
  EXPECT_DOUBLE_EQ(2.0, observation.wrench.fx);
}

TEST(RecordingFreshness, HistoryLatestUsesOnlyMatchingStateFlags) {
  recording::ContactWrenchHistory history;
  history.add(wrenchSnapshot(10.000, 41U, 20.000));
  history.add(wrenchSnapshot(10.010, 42U, 20.010));
  const auto old_state = stateSnapshot(10.000, 41U, 20.012);

  const recording::ContactObservation observation =
      history.latest(&old_state, ros::Time(10.015), 20.015);

  ASSERT_TRUE(observation.wrench_valid);
  EXPECT_EQ(42U, observation.source_frame_number);
  EXPECT_FALSE(observation.state_valid);
  EXPECT_FALSE(observation.in_contact);
}

TEST(RecordingFreshness, InvalidNewestWrenchDoesNotFallBackToOlderSample) {
  recording::ContactWrenchHistory history;
  history.add(wrenchSnapshot(10.000, 41U, 20.000));
  history.add(wrenchSnapshot(10.100, 42U, 20.010));

  const recording::ContactObservation observation =
      history.latest(nullptr, ros::Time(10.015), 20.015);

  EXPECT_FALSE(observation.wrench_valid);
  EXPECT_TRUE(std::isnan(observation.wrench.fx));
  EXPECT_TRUE(std::isnan(observation.source_age_seconds));
}

TEST(RecordingFreshness, HistoryClearsOldEpochOnReceiptRollback) {
  recording::ContactWrenchHistory history;
  history.add(wrenchSnapshot(10.000, 41U, 20.000));
  history.add(wrenchSnapshot(10.010, 42U, 1.000));

  const auto old_state = stateSnapshot(10.000, 41U, 1.001);
  EXPECT_FALSE(
      history.matching(old_state, ros::Time(10.015), 1.010).wrench_valid);
  EXPECT_EQ(1U, history.size());
}

TEST(RecordingFreshness, QueryRollbackPermanentlyDropsOldEpoch) {
  recording::ContactWrenchHistory history;
  history.add(wrenchSnapshot(10.000, 41U, 20.000));
  ASSERT_TRUE(history.latest(nullptr, ros::Time(10.010), 20.010).wrench_valid);

  EXPECT_FALSE(history.latest(nullptr, ros::Time(10.010), 1.000).wrench_valid);
  EXPECT_FALSE(history.latest(nullptr, ros::Time(10.010), 20.020).wrench_valid);
  EXPECT_EQ(0U, history.size());
}

TEST(RecordingFreshness, HistoryIsBounded) {
  recording::ContactWrenchHistory history;
  for (std::uint64_t index = 0; index < 40U; ++index) {
    history.add(wrenchSnapshot(10.0 + 0.001 * static_cast<double>(index), index,
                               20.0 + 0.001 * index));
  }
  EXPECT_EQ(32U, history.size());
}

TEST(RecordingFreshness, RejectedIdentityTombstonesAreBounded) {
  static_assert(recording::kRejectedContactIdentityCapacity == 256U,
                "tombstones must cover the full 1 kHz freshness window");
  recording::ContactWrenchHistory wrenches;
  recording::PendingRisingContactStateQueue states;
  for (std::size_t index = 0;
       index < recording::kRejectedContactIdentityCapacity + 16U; ++index) {
    const double offset = 0.0001 * static_cast<double>(index);
    const std::uint64_t frame = 1U + index;
    wrenches.add(wrenchSnapshot(10.0 + offset, frame, 20.0 + offset, 2.0));
    EXPECT_TRUE(wrenches.add(
        wrenchSnapshot(10.0 + offset, frame, 20.0 + offset + 0.00001, 6.0)));
    auto invalid = stateSnapshot(10.0 + offset, frame, 20.0 + offset + 0.00002);
    invalid.valid = false;
    EXPECT_TRUE(states.add(invalid, recording::ContactSample{}));
  }

  EXPECT_EQ(recording::kRejectedContactIdentityCapacity,
            wrenches.rejectedIdentityCount());
  EXPECT_EQ(recording::kRejectedContactIdentityCapacity,
            states.rejectedIdentityCount());
}

TEST(RecordingFreshness, WrenchHistoryAcceptsExactFiftyMillisecondGap) {
  recording::ContactWrenchHistory history;
  EXPECT_FALSE(history.add(wrenchSnapshot(10.000, 41U, 20.000)));
  EXPECT_FALSE(history.add(wrenchSnapshot(10.050, 42U, 20.050)));

  EXPECT_EQ(2U, history.size());
}

TEST(RecordingFreshness, WrenchHistoryClearsOnSourceOrSteadyGap) {
  recording::ContactWrenchHistory source_gap;
  source_gap.add(wrenchSnapshot(10.000, 41U, 20.000));
  EXPECT_TRUE(source_gap.add(wrenchSnapshot(10.050001, 42U, 20.010)));
  EXPECT_EQ(1U, source_gap.size());

  recording::ContactWrenchHistory steady_gap;
  steady_gap.add(wrenchSnapshot(10.000, 41U, 20.000));
  EXPECT_TRUE(steady_gap.add(wrenchSnapshot(10.010, 42U, 20.050001)));
  EXPECT_EQ(1U, steady_gap.size());
}

TEST(RecordingFreshness, WrenchHistoryClearsOnFrameOrStampRollback) {
  recording::ContactWrenchHistory frame_rollback;
  frame_rollback.add(wrenchSnapshot(10.000, 100U, 20.000));
  EXPECT_TRUE(frame_rollback.add(wrenchSnapshot(10.010, 1U, 20.010)));
  EXPECT_EQ(1U, frame_rollback.size());

  recording::ContactWrenchHistory stamp_rollback;
  stamp_rollback.add(wrenchSnapshot(10.000, 100U, 20.000));
  EXPECT_TRUE(stamp_rollback.add(wrenchSnapshot(9.999, 101U, 20.010)));
  EXPECT_EQ(1U, stamp_rollback.size());
}

TEST(RecordingFreshness,
     WrenchHistoryRejectsConflictingRepeatedIdentityUntilSourceAdvances) {
  recording::ContactWrenchHistory history;
  history.add(wrenchSnapshot(10.000, 41U, 20.000, 2.0));
  EXPECT_TRUE(history.add(wrenchSnapshot(10.000, 41U, 20.010, 6.0)));

  EXPECT_EQ(0U, history.size());
  EXPECT_TRUE(history.add(wrenchSnapshot(10.000, 41U, 20.011, 6.0)));
  EXPECT_EQ(0U, history.size());
  EXPECT_FALSE(history
                   .matching(stateSnapshot(10.000, 41U, 20.012),
                             ros::Time(10.012), 20.012)
                   .wrench_valid);

  EXPECT_FALSE(history.add(wrenchSnapshot(10.010, 42U, 20.013, 6.0)));
  const recording::ContactObservation observation = history.matching(
      stateSnapshot(10.010, 42U, 20.014), ros::Time(10.014), 20.014);
  ASSERT_TRUE(observation.wrench_valid);
  EXPECT_DOUBLE_EQ(6.0, observation.wrench.fx);

  EXPECT_TRUE(history.add(wrenchSnapshot(10.000, 41U, 20.015, 6.0)));
  EXPECT_EQ(0U, history.size());
  EXPECT_FALSE(history
                   .matching(stateSnapshot(10.010, 42U, 20.016),
                             ros::Time(10.016), 20.016)
                   .wrench_valid);
}

TEST(RecordingFreshness, WrenchHistoryUsesFullUint64FrameOrder) {
  recording::ContactWrenchHistory history;
  history.add(wrenchSnapshot(10.000, 1U, 20.000));
  EXPECT_FALSE(history.add(wrenchSnapshot(10.010, 0x100000001ULL, 20.010)));

  EXPECT_EQ(2U, history.size());
}

TEST(RecordingFreshness, IdenticalRepeatedWrenchWithSteadyRollbackIsRejected) {
  recording::ContactWrenchHistory history;
  const auto snapshot = wrenchSnapshot(10.000, 41U, 20.000);
  history.add(snapshot);
  auto rolled_back = snapshot;
  rolled_back.receipt_steady_seconds = 1.000;

  EXPECT_TRUE(history.add(rolled_back));
  EXPECT_EQ(0U, history.size());
  EXPECT_TRUE(history.add(snapshot));
  EXPECT_EQ(0U, history.size());
}

TEST(RecordingFreshness, IdenticalRepeatedWrenchDoesNotRefreshLifetime) {
  recording::ContactWrenchHistory history;
  const auto snapshot = wrenchSnapshot(10.000, 41U, 20.000);
  history.add(snapshot);
  auto duplicate = snapshot;
  duplicate.receipt_steady_seconds = 20.040;

  EXPECT_FALSE(history.add(duplicate));
  EXPECT_FALSE(history.latest(nullptr, ros::Time(10.000), 20.051).wrench_valid);
}

TEST(RecordingRobotPoseHistory, SelectsNearestFreshPoseToContactSource) {
  recording::RobotPoseHistory history;
  history.add(poseSnapshot(10.000, 20.000, 1.0));
  history.add(poseSnapshot(10.015, 20.015, 2.0));

  const recording::RobotPoseObservation observation =
      history.matching(ros::Time(10.004), ros::Time(10.020), 20.020);

  ASSERT_TRUE(observation.valid);
  EXPECT_DOUBLE_EQ(10.000, observation.source_stamp.toSec());
  EXPECT_NEAR(0.004, observation.source_skew_seconds, 1.0e-12);
  EXPECT_DOUBLE_EQ(1.0, observation.transform(0, 3));
}

TEST(RecordingRobotPoseHistory, AcceptsExactContactSkewBoundary) {
  recording::RobotPoseHistory history;
  history.add(poseSnapshot(9.980, 19.980, 1.0));
  history.add(poseSnapshot(10.021, 20.021, 2.0));

  EXPECT_TRUE(
      history.matching(ros::Time(10.000), ros::Time(10.030), 20.030).valid);
}

TEST(RecordingRobotPoseHistory, RejectsPoseBeyondContactSkew) {
  recording::RobotPoseHistory history;
  history.add(poseSnapshot(9.979, 19.979, 1.0));

  EXPECT_FALSE(
      history.matching(ros::Time(10.000), ros::Time(10.010), 20.010).valid);
}

TEST(RecordingRobotPoseHistory, RejectsStalePoseInsteadOfReusingIt) {
  recording::RobotPoseHistory history;
  history.add(poseSnapshot(10.000, 20.000, 1.0));
  ASSERT_TRUE(history.latest(ros::Time(10.010), 20.010).valid);

  EXPECT_FALSE(history.latest(ros::Time(10.051), 20.051).valid);
}

TEST(RecordingRobotPoseHistory, WaitsForSourceWatermarkBeforeMatching) {
  recording::RobotPoseHistory history;
  history.add(poseSnapshot(9.995, 20.000, 1.0));

  EXPECT_FALSE(
      history.matching(ros::Time(10.000), ros::Time(10.005), 20.005).valid);

  history.add(poseSnapshot(10.001, 20.006, 2.0));
  const recording::RobotPoseObservation observation =
      history.matching(ros::Time(10.000), ros::Time(10.007), 20.007);
  ASSERT_TRUE(observation.valid);
  EXPECT_DOUBLE_EQ(2.0, observation.transform(0, 3));
}

TEST(RecordingRobotPoseHistory, RejectsFuturePoseBeyondTolerance) {
  recording::RobotPoseHistory history;
  history.add(poseSnapshot(10.006, 20.000, 1.0));

  EXPECT_FALSE(
      history.matching(ros::Time(10.006), ros::Time(10.000), 20.001).valid);
}

TEST(RecordingRobotPoseHistory, ClearsOldEpochOnReceiptRollback) {
  recording::RobotPoseHistory history;
  history.add(poseSnapshot(10.000, 20.000, 1.0));
  history.add(poseSnapshot(10.030, 1.000, 2.0));

  const recording::RobotPoseObservation observation =
      history.matching(ros::Time(10.000), ros::Time(10.035), 1.010);

  EXPECT_FALSE(observation.valid);
  EXPECT_EQ(1U, history.size());
}

TEST(RecordingRobotPoseHistory, ClearsOldEpochOnSourceStampRollback) {
  recording::RobotPoseHistory history;
  history.add(poseSnapshot(10.000, 20.000, 1.0));
  history.add(poseSnapshot(9.999, 20.001, 2.0));

  const recording::RobotPoseObservation observation =
      history.matching(ros::Time(9.999), ros::Time(10.000), 20.002);

  ASSERT_TRUE(observation.valid);
  EXPECT_DOUBLE_EQ(2.0, observation.transform(0, 3));
  EXPECT_EQ(1U, history.size());
}

TEST(RecordingRobotPoseHistory, QueryRollbackPermanentlyDropsOldEpoch) {
  recording::RobotPoseHistory history;
  history.add(poseSnapshot(10.000, 20.000, 1.0));
  ASSERT_TRUE(
      history.matching(ros::Time(10.000), ros::Time(10.010), 20.010).valid);

  EXPECT_FALSE(
      history.matching(ros::Time(10.000), ros::Time(10.010), 1.000).valid);
  EXPECT_FALSE(
      history.matching(ros::Time(10.000), ros::Time(10.010), 20.020).valid);
  EXPECT_EQ(0U, history.size());
}

TEST(RecordingRobotPoseHistory, IsBounded) {
  recording::RobotPoseHistory history;
  for (std::size_t index = 0; index < 40U; ++index) {
    history.add(poseSnapshot(10.0 + 0.001 * static_cast<double>(index),
                             20.0 + 0.001 * static_cast<double>(index),
                             static_cast<double>(index)));
  }

  EXPECT_EQ(32U, history.size());
}

TEST(RecordingRobotPoseHistory, IgnoresNonFiniteTransforms) {
  recording::RobotPoseHistory history;
  auto invalid = poseSnapshot(10.000, 20.000, 1.0);
  invalid.transform(2, 3) = std::numeric_limits<double>::quiet_NaN();
  history.add(invalid);

  EXPECT_EQ(0U, history.size());
  EXPECT_FALSE(
      history.matching(ros::Time(10.000), ros::Time(10.010), 20.010).valid);
}

TEST(RecordingPendingBoundary,
     RetriesAfterPoseWatermarkAndFreezesPreContactSample) {
  recording::RobotPoseHistory poses;
  poses.add(poseSnapshot(9.995, 20.000, 0.15));
  recording::PendingContactBoundaryQueue pending;
  const recording::ContactSample pre_contact =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  pending.add(risingObservation(10.000, 41U, 20.001, 20.002), pre_contact);

  EXPECT_TRUE(pending.takeReady(&poses, ros::Time(10.005), 20.005).empty());
  EXPECT_EQ(1U, pending.size());

  const recording::ContactSample post_contact =
      contactSample(10.006, 10.006, 42U, 7.0, 0.30);
  ASSERT_NE(pre_contact.contact_source_frame_number,
            post_contact.contact_source_frame_number);
  pending.add(risingObservation(10.000, 41U, 20.001, 20.006), post_contact);
  poses.add(poseSnapshot(10.001, 20.006, 0.20));

  const auto ready = pending.takeReady(&poses, ros::Time(10.007), 20.007);
  ASSERT_EQ(1U, ready.size());
  EXPECT_EQ(40U, ready.front().previous.contact_source_frame_number);
  EXPECT_DOUBLE_EQ(0.10, ready.front().previous.transform(0, 3));
  EXPECT_EQ(41U, ready.front().contact.source_frame_number);
  EXPECT_NEAR(0.007, ready.front().contact.source_age_seconds, 1.0e-12);
  EXPECT_DOUBLE_EQ(0.20, ready.front().pose.transform(0, 3));
  EXPECT_EQ(0U, pending.size());
  EXPECT_TRUE(pending.takeReady(&poses, ros::Time(10.008), 20.008).empty());
}

TEST(RecordingPendingBoundary, ExpiresAfterSourceOrReceiptTtl) {
  recording::RobotPoseHistory poses;
  recording::PendingContactBoundaryQueue pending;
  pending.add(risingObservation(10.000, 41U, 20.000, 20.000),
              contactSample(9.990, 9.990, 40U, 2.0, 0.10));

  EXPECT_TRUE(pending.takeReady(&poses, ros::Time(10.051), 20.051).empty());
  EXPECT_EQ(0U, pending.size());
}

TEST(RecordingPendingBoundary, IsBoundedAndRejectsInvalidObservations) {
  recording::PendingContactBoundaryQueue pending;
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  auto invalid = risingObservation(10.000, 41U, 20.000, 20.000);
  invalid.state_valid = false;
  pending.add(invalid, previous);
  EXPECT_EQ(0U, pending.size());

  for (std::size_t index = 0;
       index < recording::kPendingContactBoundaryCapacity + 3U; ++index) {
    pending.add(risingObservation(10.000 + 0.001 * static_cast<double>(index),
                                  41U + index,
                                  20.000 + 0.001 * static_cast<double>(index),
                                  20.000 + 0.001 * static_cast<double>(index)),
                previous);
  }
  EXPECT_EQ(recording::kPendingContactBoundaryCapacity, pending.size());
}

TEST(RecordingPendingContactState,
     StateFirstThenWrenchThenPoseWritesOnceWithFrozenPrevious) {
  recording::ContactWrenchHistory wrenches;
  recording::RobotPoseHistory poses;
  poses.add(poseSnapshot(9.995, 19.995, 0.15));
  recording::PendingRisingContactStateQueue pending_states;
  recording::PendingContactBoundaryQueue pending_boundaries;
  const recording::ContactSample pre_contact =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  pending_states.add(stateSnapshot(10.000, 41U, 20.000), pre_contact);

  EXPECT_TRUE(
      pending_states.takeMatched(&wrenches, ros::Time(10.001), 20.001).empty());
  EXPECT_EQ(1U, pending_states.size());

  const recording::ContactSample post_contact =
      contactSample(10.002, 10.002, 42U, 7.0, 0.30);
  pending_states.add(stateSnapshot(10.000, 41U, 20.002), post_contact);
  wrenches.add(wrenchSnapshot(10.000, 41U, 20.003, 6.0));
  const auto matched =
      pending_states.takeMatched(&wrenches, ros::Time(10.004), 20.004);

  ASSERT_EQ(1U, matched.size());
  EXPECT_EQ(40U, matched.front().previous.contact_source_frame_number);
  EXPECT_DOUBLE_EQ(0.10, matched.front().previous.transform(0, 3));
  EXPECT_EQ(41U, matched.front().contact.source_frame_number);
  EXPECT_EQ(0U, pending_states.size());
  pending_boundaries.add(matched.front().contact, matched.front().previous);

  EXPECT_TRUE(
      pending_boundaries.takeReady(&poses, ros::Time(10.004), 20.004).empty());
  poses.add(poseSnapshot(10.001, 20.005, 0.20));
  const auto ready =
      pending_boundaries.takeReady(&poses, ros::Time(10.006), 20.006);
  ASSERT_EQ(1U, ready.size());
  EXPECT_EQ(40U, ready.front().previous.contact_source_frame_number);
  EXPECT_EQ(41U, ready.front().contact.source_frame_number);
  EXPECT_DOUBLE_EQ(0.20, ready.front().pose.transform(0, 3));
  EXPECT_TRUE(
      pending_boundaries.takeReady(&poses, ros::Time(10.007), 20.007).empty());
}

TEST(RecordingPendingContactState,
     NewEpochStateFirstSurvivesOldWrenchHistoryReset) {
  recording::ContactWrenchHistory wrenches;
  wrenches.add(wrenchSnapshot(100.000, 100U, 20.000, 2.0));
  recording::PendingRisingContactStateQueue pending;
  const recording::ContactSample previous =
      contactSample(99.990, 99.990, 99U, 2.0, 0.10);
  pending.add(stateSnapshot(100.000, 100U, 20.000, false, false), previous);

  EXPECT_TRUE(pending.add(stateSnapshot(10.000, 1U, 20.010), previous));
  EXPECT_TRUE(
      pending.takeMatched(&wrenches, ros::Time(10.011), 20.011).empty());
  EXPECT_EQ(1U, pending.size());

  EXPECT_TRUE(wrenches.add(wrenchSnapshot(10.000, 1U, 20.012, 6.0)));
  const auto matched =
      pending.takeMatched(&wrenches, ros::Time(10.013), 20.013);
  ASSERT_EQ(1U, matched.size());
  EXPECT_EQ(1U, matched.front().contact.source_frame_number);
  EXPECT_DOUBLE_EQ(6.0, matched.front().contact.wrench.fx);
  EXPECT_FALSE(matched.front().previous.valid);
}

TEST(RecordingPendingContactState, ExpiresAfterFiftyMilliseconds) {
  recording::ContactWrenchHistory wrenches;
  recording::PendingRisingContactStateQueue pending;
  pending.add(stateSnapshot(10.000, 41U, 20.000),
              contactSample(9.990, 9.990, 40U, 2.0, 0.10));

  EXPECT_TRUE(
      pending.takeMatched(&wrenches, ros::Time(10.050), 20.050).empty());
  EXPECT_EQ(1U, pending.size());
  EXPECT_TRUE(
      pending.takeMatched(&wrenches, ros::Time(10.051), 20.051).empty());
  EXPECT_EQ(0U, pending.size());
}

TEST(RecordingPendingContactState, InvalidStateAndRollbackClearOldEpoch) {
  recording::PendingRisingContactStateQueue pending;
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  pending.add(stateSnapshot(10.000, 100U, 20.000), previous);
  auto invalid = stateSnapshot(10.001, 101U, 20.001);
  invalid.valid = false;
  EXPECT_TRUE(pending.add(invalid, previous));
  EXPECT_EQ(0U, pending.size());

  pending.add(stateSnapshot(10.010, 100U, 20.010), previous);
  EXPECT_TRUE(pending.add(stateSnapshot(10.020, 1U, 20.020), previous));
  EXPECT_EQ(1U, pending.size());

  recording::ContactWrenchHistory wrenches;
  wrenches.add(wrenchSnapshot(10.020, 1U, 20.021));
  const auto matched =
      pending.takeMatched(&wrenches, ros::Time(10.022), 20.022);
  ASSERT_EQ(1U, matched.size());
  EXPECT_FALSE(matched.front().previous.valid);
}

TEST(RecordingPendingContactState,
     NonRisingStateDiscontinuityClearsPendingEpoch) {
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);

  recording::PendingRisingContactStateQueue frame_rollback;
  frame_rollback.add(stateSnapshot(10.000, 100U, 20.000), previous);
  EXPECT_TRUE(frame_rollback.add(
      stateSnapshot(10.010, 1U, 20.010, false, false), previous));
  EXPECT_EQ(0U, frame_rollback.size());

  recording::PendingRisingContactStateQueue stamp_rollback;
  stamp_rollback.add(stateSnapshot(10.000, 100U, 20.000), previous);
  EXPECT_TRUE(stamp_rollback.add(
      stateSnapshot(9.999, 101U, 20.010, false, false), previous));
  EXPECT_EQ(0U, stamp_rollback.size());
}

TEST(RecordingPendingContactState, ExactFiftyMillisecondContinuityIsAccepted) {
  recording::PendingRisingContactStateQueue pending;
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  pending.add(stateSnapshot(10.000, 100U, 20.000), previous);

  EXPECT_FALSE(
      pending.add(stateSnapshot(10.050, 101U, 20.050, false, false), previous));
  EXPECT_EQ(1U, pending.size());
}

TEST(RecordingPendingContactState,
     SourceOrSteadyGapBeyondFiftyMillisecondsClearsPending) {
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);

  recording::PendingRisingContactStateQueue source_gap;
  source_gap.add(stateSnapshot(10.000, 100U, 20.000), previous);
  EXPECT_TRUE(source_gap.add(
      stateSnapshot(10.050001, 101U, 20.010, false, false), previous));
  EXPECT_EQ(0U, source_gap.size());

  recording::PendingRisingContactStateQueue steady_gap;
  steady_gap.add(stateSnapshot(10.000, 100U, 20.000), previous);
  EXPECT_TRUE(steady_gap.add(
      stateSnapshot(10.010, 101U, 20.050001, false, false), previous));
  EXPECT_EQ(0U, steady_gap.size());
}

TEST(RecordingPendingContactState,
     RepeatedIdentityStillClearsOnSteadyRollback) {
  recording::PendingRisingContactStateQueue pending;
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  pending.add(stateSnapshot(10.000, 100U, 20.000), previous);

  EXPECT_TRUE(
      pending.add(stateSnapshot(10.000, 100U, 1.000, false, false), previous));
  EXPECT_EQ(0U, pending.size());
}

TEST(RecordingPendingContactState,
     ConflictingRepeatedIdentityClearsInsteadOfChangingEdgeMeaning) {
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);

  recording::PendingRisingContactStateQueue non_rising_then_rising;
  non_rising_then_rising.add(stateSnapshot(10.000, 100U, 20.000, false, false),
                             previous);
  EXPECT_TRUE(non_rising_then_rising.add(
      stateSnapshot(10.000, 100U, 20.001, true, true), previous));
  EXPECT_EQ(0U, non_rising_then_rising.size());

  recording::PendingRisingContactStateQueue rising_then_non_rising;
  rising_then_non_rising.add(stateSnapshot(10.000, 100U, 20.000, true, true),
                             previous);
  EXPECT_TRUE(rising_then_non_rising.add(
      stateSnapshot(10.000, 100U, 20.001, false, false), previous));
  EXPECT_EQ(0U, rising_then_non_rising.size());
}

TEST(RecordingPendingContactState, InvalidIdentityCannotReenterAsFirstSample) {
  recording::PendingRisingContactStateQueue pending;
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  auto invalid = stateSnapshot(10.000, 41U, 20.000);
  invalid.valid = false;

  EXPECT_TRUE(pending.add(invalid, previous));
  EXPECT_TRUE(pending.add(stateSnapshot(10.000, 41U, 20.001), previous));
  EXPECT_EQ(0U, pending.size());

  recording::ContactWrenchHistory wrenches;
  wrenches.add(wrenchSnapshot(10.000, 41U, 20.002));
  EXPECT_TRUE(
      pending.takeMatched(&wrenches, ros::Time(10.003), 20.003).empty());

  EXPECT_FALSE(pending.add(stateSnapshot(10.010, 42U, 20.004),
                           recording::ContactSample{}));
  EXPECT_TRUE(pending.add(stateSnapshot(10.000, 41U, 20.005), previous));
  EXPECT_EQ(0U, pending.size());

  EXPECT_FALSE(pending.add(stateSnapshot(10.010, 42U, 20.006),
                           recording::ContactSample{}));
  wrenches.add(wrenchSnapshot(10.010, 42U, 20.007));
  const auto matched =
      pending.takeMatched(&wrenches, ros::Time(10.008), 20.008);
  ASSERT_EQ(1U, matched.size());
  EXPECT_FALSE(matched.front().previous.valid);
}

TEST(RecordingPendingContactState,
     IdenticalDuplicateDoesNotRefreshStateLifetime) {
  recording::PendingRisingContactStateQueue pending;
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  const auto state = stateSnapshot(10.000, 41U, 20.000);
  pending.add(state, previous);
  auto duplicate = state;
  duplicate.receipt_steady_seconds = 20.040;
  EXPECT_FALSE(pending.add(duplicate, previous));
  EXPECT_TRUE(pending.lastAddWasIdenticalDuplicate());

  recording::ContactWrenchHistory wrenches;
  wrenches.add(wrenchSnapshot(10.000, 41U, 20.049));
  EXPECT_TRUE(
      pending.takeMatched(&wrenches, ros::Time(10.000), 20.051).empty());
  EXPECT_EQ(0U, pending.size());
}

TEST(RecordingContactEpochCoordinator,
     StateResetClearsOldWrenchButPreservesNewStatePending) {
  recording::ContactEpochCoordinator epochs;
  recording::ContactWrenchHistory wrenches;
  wrenches.add(wrenchSnapshot(10.000, 1U, 20.000, 2.0));
  recording::PendingRisingContactStateQueue states;
  recording::PendingContactBoundaryQueue boundaries;
  const recording::ContactSample previous =
      contactSample(99.990, 99.990, 99U, 2.0, 0.10);
  states.add(stateSnapshot(100.000, 100U, 20.000, false, false), previous);
  ASSERT_TRUE(states.add(stateSnapshot(10.000, 1U, 20.010), previous));
  boundaries.add(risingObservation(100.000, 100U, 20.000, 20.000), previous);

  epochs.advanceFromStateReset(&wrenches, &boundaries);

  EXPECT_EQ(1U, epochs.generation());
  EXPECT_EQ(0U, wrenches.size());
  EXPECT_EQ(0U, boundaries.size());
  EXPECT_EQ(1U, states.size());
  EXPECT_TRUE(states.takeMatched(&wrenches, ros::Time(10.011), 20.011).empty());

  wrenches.add(wrenchSnapshot(10.000, 1U, 20.012, 6.0));
  const auto matched = states.takeMatched(&wrenches, ros::Time(10.013), 20.013);
  ASSERT_EQ(1U, matched.size());
  EXPECT_DOUBLE_EQ(6.0, matched.front().contact.wrench.fx);
  EXPECT_FALSE(matched.front().previous.valid);
}

TEST(RecordingContactEpochCoordinator,
     WrenchResetClearsOldStateAndFrozenPrevious) {
  recording::ContactEpochCoordinator epochs;
  recording::PendingRisingContactStateQueue states;
  recording::PendingContactBoundaryQueue boundaries;
  const recording::ContactSample old_previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  states.add(stateSnapshot(10.000, 41U, 20.000), old_previous);
  boundaries.add(risingObservation(10.000, 41U, 20.000, 20.000), old_previous);

  epochs.advanceFromWrenchReset(&states, &boundaries);

  EXPECT_EQ(1U, epochs.generation());
  EXPECT_EQ(0U, states.size());
  EXPECT_EQ(0U, boundaries.size());
  recording::ContactWrenchHistory wrenches;
  wrenches.add(wrenchSnapshot(10.000, 41U, 20.010, 6.0));
  states.add(stateSnapshot(10.000, 41U, 20.011), recording::ContactSample{});
  const auto matched = states.takeMatched(&wrenches, ros::Time(10.012), 20.012);
  ASSERT_EQ(1U, matched.size());
  EXPECT_FALSE(matched.front().previous.valid);
}

TEST(RecordingContactEpochCoordinator,
     WrenchConflictCannotRegenerateSameIdentityBoundary) {
  recording::ContactEpochCoordinator epochs;
  recording::ContactWrenchHistory wrenches;
  recording::PendingRisingContactStateQueue states;
  recording::PendingContactBoundaryQueue boundaries;
  const recording::ContactSample old_previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);

  wrenches.add(wrenchSnapshot(10.000, 41U, 20.000, 2.0));
  states.add(stateSnapshot(10.000, 41U, 20.001), old_previous);
  const auto first = states.takeMatched(&wrenches, ros::Time(10.002), 20.002);
  ASSERT_EQ(1U, first.size());
  boundaries.add(first.front().contact, first.front().previous);

  ASSERT_TRUE(wrenches.add(wrenchSnapshot(10.000, 41U, 20.003, 6.0)));
  epochs.advanceFromWrenchReset(&states, &boundaries);
  EXPECT_EQ(0U, states.size());
  EXPECT_EQ(0U, boundaries.size());
  EXPECT_EQ(0U, wrenches.size());

  states.add(stateSnapshot(10.000, 41U, 20.004), recording::ContactSample{});
  ASSERT_TRUE(wrenches.add(wrenchSnapshot(10.000, 41U, 20.005, 6.0)));
  epochs.advanceFromWrenchReset(&states, &boundaries);
  EXPECT_TRUE(states.takeMatched(&wrenches, ros::Time(10.006), 20.006).empty());

  EXPECT_FALSE(wrenches.add(wrenchSnapshot(10.010, 42U, 20.007, 6.0)));
  states.add(stateSnapshot(10.010, 42U, 20.008), recording::ContactSample{});
  const auto next = states.takeMatched(&wrenches, ros::Time(10.009), 20.009);
  ASSERT_EQ(1U, next.size());
  EXPECT_FALSE(next.front().previous.valid);
}

TEST(RecordingContactEpochCoordinator,
     RejectedReplayClearsBothSidesBeforeRetry) {
  {
    recording::ContactEpochCoordinator epochs;
    recording::ContactWrenchHistory wrenches;
    recording::PendingRisingContactStateQueue states;
    recording::PendingContactBoundaryQueue boundaries;
    auto invalid = stateSnapshot(10.000, 41U, 20.000);
    invalid.valid = false;
    ASSERT_TRUE(states.add(invalid, recording::ContactSample{}));
    epochs.advanceFromStateReset(&wrenches, &boundaries);

    wrenches.add(wrenchSnapshot(10.010, 42U, 20.010));
    states.add(stateSnapshot(10.010, 42U, 20.011), recording::ContactSample{});
    boundaries.add(risingObservation(10.010, 42U, 20.010, 20.011),
                   recording::ContactSample{});
    ASSERT_TRUE(states.add(stateSnapshot(10.000, 41U, 20.012),
                           recording::ContactSample{}));
    epochs.advanceFromStateReset(&wrenches, &boundaries);

    EXPECT_EQ(0U, wrenches.size());
    EXPECT_EQ(0U, states.size());
    EXPECT_EQ(0U, boundaries.size());
  }

  {
    recording::ContactEpochCoordinator epochs;
    recording::ContactWrenchHistory wrenches;
    recording::PendingRisingContactStateQueue states;
    recording::PendingContactBoundaryQueue boundaries;
    wrenches.add(wrenchSnapshot(10.000, 41U, 20.000, 2.0));
    ASSERT_TRUE(wrenches.add(wrenchSnapshot(10.000, 41U, 20.001, 6.0)));
    epochs.advanceFromWrenchReset(&states, &boundaries);

    wrenches.add(wrenchSnapshot(10.010, 42U, 20.010));
    states.add(stateSnapshot(10.010, 42U, 20.011), recording::ContactSample{});
    boundaries.add(risingObservation(10.010, 42U, 20.010, 20.011),
                   recording::ContactSample{});
    ASSERT_TRUE(wrenches.add(wrenchSnapshot(10.000, 41U, 20.012, 6.0)));
    epochs.advanceFromWrenchReset(&states, &boundaries);

    EXPECT_EQ(0U, wrenches.size());
    EXPECT_EQ(0U, states.size());
    EXPECT_EQ(0U, boundaries.size());
  }
}

TEST(RecordingPendingContactState, IsBounded) {
  recording::PendingRisingContactStateQueue pending;
  const recording::ContactSample previous =
      contactSample(9.990, 9.990, 40U, 2.0, 0.10);
  for (std::size_t index = 0;
       index < recording::kPendingContactStateCapacity + 3U; ++index) {
    pending.add(stateSnapshot(10.000 + 0.001 * static_cast<double>(index),
                              41U + index,
                              20.000 + 0.001 * static_cast<double>(index)),
                previous);
  }
  EXPECT_EQ(recording::kPendingContactStateCapacity, pending.size());
}

TEST(RecordingUtils, ReadsGeometryWrench) {
  geometry_msgs::Wrench wrench;
  wrench.force.x = 1.0;
  wrench.force.y = 2.0;
  wrench.force.z = 3.0;
  wrench.torque.x = 4.0;
  wrench.torque.y = 5.0;
  wrench.torque.z = 6.0;

  const recording::WrenchRow row = recording::wrenchRowFromWrench(wrench);
  EXPECT_DOUBLE_EQ(1.0, row.fx);
  EXPECT_DOUBLE_EQ(2.0, row.fy);
  EXPECT_DOUBLE_EQ(3.0, row.fz);
  EXPECT_DOUBLE_EQ(4.0, row.tx);
  EXPECT_DOUBLE_EQ(5.0, row.ty);
  EXPECT_DOUBLE_EQ(6.0, row.tz);
}

TEST(RecordingUtils, InterpolatesThresholdCrossing) {
  recording::ContactSample previous;
  previous.valid = true;
  previous.contact_wrench_valid = true;
  previous.stamp = ros::Time(1.0);
  previous.contact_source_stamp = ros::Time(0.999);
  previous.contact_source_frame_number = 11U;
  previous.contact_source_age_seconds = 0.001;
  previous.force_norm = 2.0;
  previous.transform(0, 3) = 0.1;
  previous.wrench.fx = 2.0;

  recording::ContactSample current;
  current.valid = true;
  current.contact_wrench_valid = true;
  current.stamp = ros::Time(1.02);
  current.contact_source_stamp = ros::Time(1.019);
  current.contact_source_frame_number = 12U;
  current.contact_source_age_seconds = 0.001;
  current.force_norm = 6.0;
  current.transform(0, 3) = 0.2;
  current.wrench.fx = 6.0;

  const recording::ContactBoundary boundary =
      recording::interpolateContactBoundary(previous, current, 4.0);
  EXPECT_DOUBLE_EQ(boundary.alpha, 0.5);
  EXPECT_NEAR(boundary.stamp.toSec(), 1.009, 1.0e-12);
  EXPECT_NEAR(boundary.transform(0, 3), 0.15, 1.0e-12);
  EXPECT_NEAR(boundary.force_norm, 4.0, 1.0e-12);
  EXPECT_NEAR(boundary.wrench.fx, 4.0, 1.0e-12);
  EXPECT_NEAR(boundary.contact_source_stamp.toSec(), 1.009, 1.0e-12);
  EXPECT_EQ(boundary.contact_source_frame_number, 12U);
  EXPECT_NEAR(boundary.contact_source_age_seconds, 0.011, 1.0e-12);
}

TEST(RecordingUtils, DoesNotInterpolateAcrossReversedSourceChronology) {
  recording::ContactSample previous;
  previous.valid = true;
  previous.contact_wrench_valid = true;
  previous.stamp = ros::Time(1.02);
  previous.contact_source_stamp = ros::Time(1.019);
  previous.contact_source_frame_number = 12U;
  previous.force_norm = 2.0;
  previous.wrench.fx = 2.0;

  recording::ContactSample delayed_current;
  delayed_current.valid = true;
  delayed_current.contact_wrench_valid = true;
  delayed_current.stamp = ros::Time(1.00);
  delayed_current.contact_source_stamp = ros::Time(0.999);
  delayed_current.contact_source_frame_number = 11U;
  delayed_current.force_norm = 6.0;
  delayed_current.wrench.fx = 6.0;

  const recording::ContactBoundary boundary =
      recording::interpolateContactBoundary(previous, delayed_current, 4.0);

  EXPECT_DOUBLE_EQ(1.0, boundary.alpha);
  EXPECT_DOUBLE_EQ(1.00, boundary.stamp.toSec());
  EXPECT_DOUBLE_EQ(6.0, boundary.wrench.fx);
  EXPECT_EQ(11U, boundary.contact_source_frame_number);
}

TEST(RecordingUtils, DoesNotInterpolateWhenSourceFrameRepeats) {
  const recording::ContactSample previous =
      contactSample(1.000, 0.999, 11U, 2.0, 0.1);
  const recording::ContactSample repeated =
      contactSample(1.010, 1.009, 11U, 6.0, 0.2);

  const recording::ContactBoundary boundary =
      recording::interpolateContactBoundary(previous, repeated, 4.0);

  EXPECT_DOUBLE_EQ(1.0, boundary.alpha);
  EXPECT_DOUBLE_EQ(0.2, boundary.transform(0, 3));
  EXPECT_DOUBLE_EQ(6.0, boundary.force_norm);
}

TEST(RecordingUtils, DoesNotInterpolateWhenSourceFrameDecreases) {
  const recording::ContactSample previous =
      contactSample(1.000, 0.999, 12U, 2.0, 0.1);
  const recording::ContactSample restarted =
      contactSample(1.010, 1.009, 1U, 6.0, 0.2);

  const recording::ContactBoundary boundary =
      recording::interpolateContactBoundary(previous, restarted, 4.0);

  EXPECT_DOUBLE_EQ(1.0, boundary.alpha);
  EXPECT_DOUBLE_EQ(0.2, boundary.transform(0, 3));
}

TEST(RecordingUtils, DoesNotInterpolateAcrossSourceFrameDiscontinuity) {
  const recording::ContactSample previous =
      contactSample(1.000, 0.999, 11U, 2.0, 0.1);
  const recording::ContactSample after_gap =
      contactSample(1.010, 1.009, 13U, 6.0, 0.2);

  const recording::ContactBoundary boundary =
      recording::interpolateContactBoundary(previous, after_gap, 4.0);

  EXPECT_DOUBLE_EQ(1.0, boundary.alpha);
  EXPECT_DOUBLE_EQ(0.2, boundary.transform(0, 3));
}

TEST(RecordingUtils, DoesNotInterpolateAcrossSourceTimeGap) {
  const recording::ContactSample previous =
      contactSample(1.000, 1.000, 11U, 2.0, 0.1);
  const recording::ContactSample after_gap =
      contactSample(1.051, 1.051, 12U, 6.0, 0.2);

  const recording::ContactBoundary boundary =
      recording::interpolateContactBoundary(previous, after_gap, 4.0);

  EXPECT_DOUBLE_EQ(1.0, boundary.alpha);
  EXPECT_DOUBLE_EQ(0.2, boundary.transform(0, 3));
}

TEST(RecordingUtils, InterpolatesAtExactSourceTimeGapBoundary) {
  const recording::ContactSample previous =
      contactSample(1.000, 1.000, 11U, 2.0, 0.1);
  const recording::ContactSample current =
      contactSample(1.050, 1.050, 12U, 6.0, 0.2);

  const recording::ContactBoundary boundary =
      recording::interpolateContactBoundary(previous, current, 4.0);

  EXPECT_DOUBLE_EQ(0.5, boundary.alpha);
  EXPECT_NEAR(0.15, boundary.transform(0, 3), 1.0e-12);
}

TEST(RecordingUtils, DoesNotInterpolateAcrossSourceStampRollback) {
  const recording::ContactSample previous =
      contactSample(1.020, 1.019, 11U, 2.0, 0.1);
  const recording::ContactSample restarted =
      contactSample(1.010, 1.009, 12U, 6.0, 0.2);

  const recording::ContactBoundary boundary =
      recording::interpolateContactBoundary(previous, restarted, 4.0);

  EXPECT_DOUBLE_EQ(1.0, boundary.alpha);
  EXPECT_DOUBLE_EQ(0.2, boundary.transform(0, 3));
}

TEST(RecordingUtils, WritesFreshContactMetadataAndValues) {
  recording::ContactSample sample;
  sample.contact_wrench_valid = true;
  sample.contact_state_valid = true;
  sample.contact_source_stamp = ros::Time(10.0);
  sample.contact_source_frame_number = 0x100000001ULL;
  sample.contact_source_age_seconds = 0.012;
  sample.wrench = wrenchSnapshot(10.0, 1U, 20.0).wrench;
  sample.force_norm = 5.0;
  sample.in_contact = true;

  std::ostringstream stream;
  recording::writeContactColumns(stream, sample);

  EXPECT_EQ(",10,4294967297,0.012,3,4,0,1,2,3,5,1", stream.str());
}

TEST(RecordingUtils, WritesNaNForUnmatchedStateButKeepsFreshWrench) {
  recording::ContactSample sample;
  sample.contact_wrench_valid = true;
  sample.contact_source_stamp = ros::Time(10.0);
  sample.contact_source_frame_number = 7U;
  sample.contact_source_age_seconds = -0.003;
  sample.wrench = wrenchSnapshot(10.0, 7U, 20.0).wrench;
  sample.force_norm = 5.0;

  std::ostringstream stream;
  recording::writeContactColumns(stream, sample);

  EXPECT_EQ(",10,7,-0.003,3,4,0,1,2,3,5,nan", stream.str());
}

TEST(RecordingUtils, WritesOnlyNaNContactColumnsAfterWrenchStales) {
  recording::ContactSample sample;
  std::ostringstream stream;

  recording::writeContactColumns(stream, sample);

  EXPECT_EQ(",nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan", stream.str());
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
