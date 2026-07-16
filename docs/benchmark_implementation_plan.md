# Benchmark 实验链路 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 实现一次启动只执行一个 trial 的真机 benchmark：在 home 冻结虚拟相机观测、施加预定义相机 frame 左乘偏置、发布绝对 approach -> final 轨迹，并按真实目标轴向误差和接触力给出可追溯的成功或失败结果。

**Architecture:** 在 `space_assembly_runtime` 新增纯 C++ benchmark library，集中处理严格配置解析、SE(3) 偏置计算、稳定目标采集和 trial 状态机；`benchmark_runner` 只负责 ROS topic 编排，`capture_benchmark_target` 只负责输出真实目标配置。`experiment_recorder` 订阅类型化终态消息并写 `benchmark_summary.yaml`，规划器、实时控制器和 FCI 链路保持不变。

**Tech Stack:** ROS1 Noetic、catkin、C++17、Eigen3、yaml-cpp、GoogleTest、rostest、Franka ROS messages。

## Global Constraints

- 正常控制时唯一 FCI 客户端仍是官方 `franka_control`；benchmark、记录器和目标采集工具不得创建 `franka::Robot`。
- 一次 `benchmark_runner` 启动只执行一个 trial，不自动 reset，不连续执行下一偏置。
- 所有 trial 必须从 `robot.yaml/home_joint_position` 开始，逐关节最大误差不得超过 `0.03 rad`。
- 虚拟相机固定为 `p_T_C=[-0.08,0,0.10] m`、`R_T_C=I`。
- 相机偏置使用 `T_C_H_est=DeltaT_C*T_C_H_true`；配置角采用 ZYX RPY，内部旋转为 `Rz(yaw)*Ry(pitch)*Rx(roll)`。
- 正式偏置 profile 的相机 z 平移全部为 `0`；实现仍允许非零 z 供敏感性分析。
- 成功条件固定为轴向误差不超过 `0.001 m`、力范数不超过 `15 N`，连续保持 `2 s`。
- 轨迹末点后最多等待 `5 s`；力范数超过 `30 N` 时发布 controller cancel，并标记软件紧急中止。
- `30 N` 不是认证实时硬停止；Franka collision behavior/reflex 仍是最终硬件保护。
- benchmark 运行节点全部使用 C++，不新增 Python 运行入口。
- `benchmark_runner` 不写实验文件；`experiment_recorder` 是 run directory 和 summary 的唯一写入者。

---

### Task 1: 新增类型化 Benchmark 状态接口

**Files:**
- Create: `src/space_assembly_msgs/msg/BenchmarkStatus.msg`
- Modify: `src/space_assembly_msgs/CMakeLists.txt`
- Modify: `src/space_assembly_common/include/space_assembly_common/ros_utils.h`
- Modify: `src/space_assembly_common/src/ros_utils.cpp`
- Create: `src/space_assembly_common/test/ros_utils_test.cpp`
- Modify: `src/space_assembly_common/CMakeLists.txt`

**Interfaces:**
- Produces: `space_assembly_msgs/BenchmarkStatus`
- Produces: `InterfaceNames::benchmark_status == {interface_namespace}/benchmark/status`
- Produces: `InterfaceNames::benchmark_cancel == {interface_namespace}/benchmark/cancel`

- [ ] **Step 1: 写失败测试，固定 benchmark topic 名称**

```cpp
#include <gtest/gtest.h>
#include <space_assembly_common/ros_utils.h>

TEST(RosUtils, BuildsBenchmarkStatusTopicFromInterfaceNamespace) {
  space_assembly_common::InterfaceNames names;
  std::string detail;
  ASSERT_TRUE(space_assembly_common::makeInterfaceNames(
      "/space_assembly", &names, &detail)) << detail;
  EXPECT_EQ("/space_assembly/benchmark/status", names.benchmark_status);
  EXPECT_EQ("/space_assembly/benchmark/cancel", names.benchmark_cancel);
}
```

- [ ] **Step 2: 运行测试并确认失败**

Run:

```bash
catkin build space_assembly_common
```

Expected: 编译失败，提示 `InterfaceNames` 没有 `benchmark_status` 成员。

- [ ] **Step 3: 定义消息和接口名**

`BenchmarkStatus.msg` 使用以下完整 schema：

```text
std_msgs/Header header

uint8 STATE_WAITING_READY=0
uint8 STATE_CHECKING_HOME=1
uint8 STATE_CAPTURING_OBSERVATION=2
uint8 STATE_EXECUTING=3
uint8 STATE_STABILIZING=4
uint8 STATE_SUCCESS=5
uint8 STATE_FAILED=6
uint8 STATE_ABORTED=7

string trial_id
string bias_id
uint32 repeat_index
uint8 state
bool terminal
bool success
string failure_reason

float64 elapsed_time
float64 axial_error
float64 force_norm
float64 peak_force_norm
float64 stable_elapsed_time
float64 home_camera_target_distance

geometry_msgs/Vector3 bias_translation_camera
geometry_msgs/Vector3 bias_rpy_camera_deg
geometry_msgs/Pose true_target_pose
geometry_msgs/Pose estimated_target_pose
```

同时：

```cpp
struct InterfaceNames {
  // existing members...
  std::string benchmark_status;
  std::string benchmark_cancel;
};
```

并在 `makeInterfaceNames()` 中设置：

```cpp
candidate.benchmark_status =
    joinInterface(canonical_namespace, "benchmark/status");
candidate.benchmark_cancel =
    joinInterface(canonical_namespace, "benchmark/cancel");
```

- [ ] **Step 4: 将消息加入生成列表并注册 common 测试**

在 `add_message_files(FILES ...)` 中加入 `BenchmarkStatus.msg`。在 common 的测试区增加 `space_assembly_common_ros_utils_test`，链接 `${PROJECT_NAME}` 和 `${catkin_LIBRARIES}`。

- [ ] **Step 5: 构建并运行测试**

Run:

```bash
catkin build space_assembly_msgs space_assembly_common
catkin run_tests space_assembly_common
catkin_test_results --verbose
```

Expected: 消息生成成功，`RosUtils.BuildsBenchmarkStatusTopicFromInterfaceNamespace` 通过，无失败测试。

- [ ] **Step 6: 提交**

```bash
git add src/space_assembly_msgs src/space_assembly_common
git commit -m "feat: add benchmark status interface"
```

---

### Task 2: 实现可单元测试的 Benchmark 核心库

**Files:**
- Create: `src/space_assembly_runtime/include/space_assembly_runtime/benchmark.h`
- Create: `src/space_assembly_runtime/src/benchmark.cpp`
- Create: `src/space_assembly_runtime/test/benchmark_test.cpp`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`

**Interfaces:**
- Consumes: `space_assembly_common::RobotKinematicsProfile`
- Produces: `parseBenchmarkConfiguration()`
- Produces: `computeBenchmarkTargets()`
- Produces: `computeAxialError()`
- Produces: `StableTcpPoseAccumulator`
- Produces: `BenchmarkTrialEvaluator`

- [ ] **Step 1: 写配置、变换和状态机失败测试**

测试至少包含以下精确行为：

```cpp
TEST(BenchmarkTransform, AppliesCameraBiasByLeftMultiplication) {
  BenchmarkBias bias;
  bias.translation_camera = Eigen::Vector3d(0.004, 0.0, 0.0);
  bias.rpy_camera_deg = Eigen::Vector3d(0.0, 0.0, 90.0);
  const Eigen::Matrix4d transform_base_camera = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_base_true = Eigen::Matrix4d::Identity();
  transform_base_true.block<3, 1>(0, 3) = Eigen::Vector3d(1.0, 0.0, 1.0);

  const BenchmarkTargets result = computeBenchmarkTargets(
      transform_base_camera, transform_base_true, bias, 0.1);

  EXPECT_NEAR(result.transform_base_estimated_target(0, 3), 0.004, 1e-12);
  EXPECT_NEAR(result.transform_base_estimated_target(1, 3), 1.0, 1e-12);
  EXPECT_NEAR(result.transform_base_estimated_target(2, 3), 1.0, 1e-12);
  EXPECT_NEAR(result.transform_base_approach(2, 3), 1.1, 1e-12);
}

TEST(BenchmarkEvaluation, RequiresContinuousTwoSecondStableWindow) {
  BenchmarkTrialEvaluator evaluator(criteria());
  ASSERT_TRUE(evaluator.startExecution(10.0));
  EXPECT_EQ(TrialState::kExecuting,
            evaluator.update(observation(9.9, 0.0005, 10.0)).state);
  EXPECT_EQ(TrialState::kStabilizing,
            evaluator.update(observation(10.0, 0.0005, 10.0)).state);
  evaluator.update(observation(11.0, 0.0020, 10.0));
  evaluator.update(observation(11.5, 0.0005, 10.0));
  const TrialDecision result =
      evaluator.update(observation(13.5, 0.0005, 10.0));
  EXPECT_TRUE(result.terminal);
  EXPECT_TRUE(result.success);
  EXPECT_EQ(TrialState::kSuccess, result.state);
  EXPECT_TRUE(result.request_cancel);
}

TEST(BenchmarkEvaluation, AbortsImmediatelyAboveForceLimit) {
  BenchmarkTrialEvaluator evaluator(criteria());
  ASSERT_TRUE(evaluator.startExecution(10.0));
  const TrialDecision result =
      evaluator.update(observation(2.0, 0.1, 30.001));
  EXPECT_EQ(TrialState::kAborted, result.state);
  EXPECT_EQ("force_limit_exceeded", result.failure_reason);
  EXPECT_TRUE(result.request_cancel);
}
```

另加测试：parser 接受 `approved=false` 但 execution validation 拒绝、未知 bias ID 拒绝、home 关节误差边界、轨迹末点后 5 s 超时、稳定条件失效清零、无效 state/wrench fail-closed、`abort("manual_abort")` 保留首次终态、四元数平均时符号翻转不改变均值。

- [ ] **Step 2: 运行测试并确认失败**

Run:

```bash
catkin build space_assembly_runtime
```

Expected: 编译失败，提示 `space_assembly_runtime/benchmark.h` 不存在。

- [ ] **Step 3: 定义核心数据类型**

在 `benchmark.h` 中定义以下接口：

```cpp
struct BenchmarkBias {
  std::string id;
  Eigen::Vector3d translation_camera = Eigen::Vector3d::Zero();
  Eigen::Vector3d rpy_camera_deg = Eigen::Vector3d::Zero();
};

struct BenchmarkCriteria {
  double axial_tolerance = 0.001;
  double stable_duration = 2.0;
  double success_force_limit = 15.0;
  double abort_force_limit = 30.0;
  double post_trajectory_timeout = 5.0;
};

struct BenchmarkConfiguration {
  bool true_target_approved = false;
  std::string true_target_frame_id;
  Eigen::Matrix4d transform_base_true_target = Eigen::Matrix4d::Identity();
  std::string camera_parent_frame_id;
  Eigen::Matrix4d transform_tcp_camera = Eigen::Matrix4d::Identity();
  Eigen::Vector3d nominal_translation_accuracy = Eigen::Vector3d::Zero();
  Eigen::Vector3d nominal_rpy_accuracy_deg = Eigen::Vector3d::Zero();
  double home_joint_tolerance = 0.03;
  double approach_distance = 0.10;
  double approach_duration = 20.0;
  double insertion_duration = 11.0;
  double wait_timeout = 30.0;
  double state_timeout = 0.10;
  double wrench_timeout = 0.10;
  double controller_status_timeout = 0.20;
  double planner_status_timeout = 1.50;
  double status_publish_rate = 20.0;
  double terminal_publish_duration = 1.0;
  BenchmarkCriteria criteria;
  std::map<std::string, BenchmarkBias> biases;
};

bool parseBenchmarkConfiguration(const XmlRpc::XmlRpcValue &value,
                                 BenchmarkConfiguration *configuration,
                                 std::string *detail);
bool validateBenchmarkExecutionConfiguration(
    const BenchmarkConfiguration &configuration,
    const space_assembly_common::RobotKinematicsProfile &robot_profile,
    std::string *detail);
const BenchmarkBias *findBias(const BenchmarkConfiguration &configuration,
                              const std::string &bias_id) noexcept;

struct BenchmarkTargets {
  Eigen::Matrix4d transform_camera_true_target = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_base_estimated_target = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_base_approach = Eigen::Matrix4d::Identity();
  double home_camera_target_distance = 0.0;
};

BenchmarkTargets computeBenchmarkTargets(
    const Eigen::Matrix4d &transform_base_camera,
    const Eigen::Matrix4d &transform_base_true_target,
    const BenchmarkBias &bias, double approach_distance);
double computeAxialError(const Eigen::Matrix4d &transform_base_true_target,
                         const Eigen::Matrix4d &transform_base_actual_tcp);
bool homeJointPositionMatches(const Eigen::Matrix<double, 7, 1> &actual,
                              const Eigen::Matrix<double, 7, 1> &home,
                              double tolerance);
```

为目标采集定义：

```cpp
class StableTcpPoseAccumulator {
 public:
  StableTcpPoseAccumulator(std::size_t sample_count,
                           double max_joint_speed);
  bool add(const Eigen::Matrix<double, 7, 1> &dq,
           const Eigen::Matrix4d &transform_base_tcp);
  bool ready() const noexcept;
  Eigen::Matrix4d meanTransform() const;
  void reset() noexcept;
};
```

为 trial 判定定义：

```cpp
enum class TrialState : std::uint8_t {
  kWaitingReady,
  kCheckingHome,
  kCapturingObservation,
  kExecuting,
  kStabilizing,
  kSuccess,
  kFailed,
  kAborted,
};

struct TrialObservation {
  double steady_time = 0.0;
  bool state_valid = false;
  bool wrench_valid = false;
  bool controller_valid = false;
  bool planner_valid = false;
  bool controller_fault = false;
  bool planner_error = false;
  double axial_error = 0.0;
  double force_norm = 0.0;
};

struct TrialDecision {
  TrialState state = TrialState::kWaitingReady;
  bool terminal = false;
  bool success = false;
  bool request_cancel = false;
  std::string failure_reason = "none";
  double stable_elapsed_time = 0.0;
};

class BenchmarkTrialEvaluator {
 public:
  explicit BenchmarkTrialEvaluator(BenchmarkCriteria criteria);
  void reset() noexcept;
  bool startExecution(double trajectory_end_steady_time) noexcept;
  TrialDecision update(const TrialObservation &observation) noexcept;
  TrialDecision abort(const std::string &failure_reason);
};
```

- [ ] **Step 4: 实现左乘偏置和目标计算**

核心公式必须直接写成：

```cpp
const Eigen::Matrix3d rotation_delta =
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix() *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()).toRotationMatrix();
Eigen::Matrix4d transform_camera_bias = Eigen::Matrix4d::Identity();
transform_camera_bias.block<3, 3>(0, 0) = rotation_delta;
transform_camera_bias.block<3, 1>(0, 3) = bias.translation_camera;

const Eigen::Matrix4d transform_camera_true_target =
    transform_base_camera.inverse() * transform_base_true_target;
const Eigen::Matrix4d transform_base_estimated_target =
    transform_base_camera * transform_camera_bias *
    transform_camera_true_target;
Eigen::Matrix4d transform_estimated_target_approach =
    Eigen::Matrix4d::Identity();
transform_estimated_target_approach(2, 3) = approach_distance;
const Eigen::Matrix4d transform_base_approach =
    transform_base_estimated_target * transform_estimated_target_approach;
```

`computeAxialError()` 必须使用：

```cpp
return std::abs((transform_base_true_target.inverse() *
                 transform_base_actual_tcp)(2, 3));
```

- [ ] **Step 5: 实现严格配置解析和状态机**

解析器必须事务式输出，并拒绝：未知键、缺失必需键、非有限数、非正 duration/threshold、`success_force_limit >= abort_force_limit`、非法四元数、重复 bias ID。`true_target_approved=false` 是合法配置；`validateBenchmarkExecutionConfiguration()` 必须拒绝该状态，并同时检查 true target frame 等于 base frame、camera parent frame 等于 TCP frame。

状态机使用 `std::chrono::steady_clock` 对应的秒值；ROS time 只用于消息时间戳。执行阶段始终检查 state、wrench、controller status、planner status 的 freshness 和 `abort_force_limit`，稳定阶段在条件失效时清空 `stable_start_time`，到达 `trajectory_end + post_trajectory_timeout` 后返回 `stability_timeout`。`abort("manual_abort")` 必须生成一次 `kAborted` 终态并设置 `request_cancel=true`；终态之后的 `update()` 和 `abort()` 不得改变首次失败原因。

- [ ] **Step 6: 注册 library 和测试 target**

新增 `space_assembly_runtime_benchmark` library，链接 `${catkin_LIBRARIES}`；测试 target 链接 benchmark library。将 library 加入 `catkin_package(LIBRARIES ...)`、`runtime_targets` 和安装列表。

- [ ] **Step 7: 运行测试**

Run:

```bash
catkin build space_assembly_runtime
catkin run_tests space_assembly_runtime
catkin_test_results --verbose
```

Expected: benchmark、trajectory、recording 三组测试全部通过。

- [ ] **Step 8: 提交**

```bash
git add src/space_assembly_runtime
git commit -m "feat: add benchmark transform and trial policy"
```

---

### Task 3: 实现真实目标位姿采集工具

**Files:**
- Create: `src/space_assembly_runtime/src/tools/capture_benchmark_target.cpp`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`

**Interfaces:**
- Consumes: `/franka_state_controller/franka_states`
- Consumes: `/space_assembly/config/robot`
- Produces: stdout 中可直接复制的 `benchmark.true_target` YAML

- [ ] **Step 1: 写节点入口，严格等待静止样本**

节点固定使用：

```cpp
constexpr std::size_t kSampleCount = 100U;
constexpr double kMaxJointSpeed = 0.01;
constexpr double kWaitTimeout = 10.0;
```

每个 state callback 执行：

```cpp
const Eigen::Matrix4d transform_base_ee =
    transformations::transformFromFrankaArray(message->O_T_EE);
const Eigen::Matrix4d transform_base_tcp = tcp_frame::transformBaseTcp(
    transform_base_ee, robot_profile.tcp.transform_ee_tcp);
accumulator.add(eigenDq(*message), transform_base_tcp);
```

速度超限时 accumulator 清空并重新累计。超时、state header 无效、机器人 error 或样本非有限时退出码为 1。

- [ ] **Step 2: 输出明确的 YAML**

ready 后使用 `transformations::poseFromTransform()`，输出：

```yaml
true_target:
  frame_id: panda_link0
  approved: true
  position: [0.400000000, -0.100000000, 0.250000000]
  orientation_xyzw: [0.000000000, 0.000000000, 0.000000000, 1.000000000]
```

数值使用 `std::fixed << std::setprecision(9)`；实际输出取平均结果，不写文件。

- [ ] **Step 3: 注册 executable 并构建**

将 `capture_benchmark_target` 加入 `add_executable`、`runtime_targets`，链接 `space_assembly_runtime_benchmark` 和 `${catkin_LIBRARIES}`。

Run:

```bash
catkin build space_assembly_runtime
```

Expected: executable 构建成功，无新增警告。

- [ ] **Step 4: 提交**

```bash
git add src/space_assembly_runtime
git commit -m "feat: add benchmark target capture tool"
```

---

### Task 4: 实现 Benchmark Runner ROS 编排节点

**Files:**
- Create: `src/space_assembly_runtime/src/nodes/benchmark_runner.cpp`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`

**Interfaces:**
- Consumes: `franka_states`, `InterfaceNames::contact_wrench`, `controller_status`, `planner_status`, `trajectory`, `benchmark_cancel`
- Produces: `planner_command`, `controller_cancel`, `benchmark_status`
- Uses: `space_assembly_runtime_benchmark`

- [ ] **Step 1: 构造节点并加载固定配置**

节点必须从以下固定根读取：

```text
/space_assembly/config/robot
/space_assembly/config/experiment/benchmark
```

只允许 private params 覆盖：

```text
interface_namespace
trial_id
bias_id
repeat_index
```

runner 启动时校验：trial ID 非空且可作为路径 token、bias ID 存在、真实目标 `approved=true`、真实目标 frame 等于 `robot_profile.base_frame_id`。

- [ ] **Step 2: 实现 preflight**

在 `wait_timeout=30 s` 内同时满足：

```text
Franka state receipt age <= state_timeout
contact wrench receipt age <= wrench_timeout
controller status receipt age <= controller_status_timeout
planner status receipt age <= planner_status_timeout
已收到 controller status，且 `hard_fault=false`、`stop_requested=false`
planner status 为 idle 或 ready
planner command publisher 有 subscriber
cancel publisher 有 subscriber
benchmark status publisher至少有 experiment_recorder subscriber
max(abs(q-home_q)) <= 0.03 rad
force_norm <= 15 N
```

任何 timeout 都发布 terminal `ABORTED`，failure reason 使用稳定字符串：`state_timeout`、`wrench_timeout`、`controller_unavailable`、`planner_unavailable`、`recorder_unavailable`、`home_mismatch` 或 `prestart_force_exceeded`。

- [ ] **Step 3: 冻结 home 相机并发布绝对多点命令**

```cpp
const Eigen::Matrix4d transform_base_tcp = currentTcpTransform(state);
const Eigen::Matrix4d transform_base_camera =
    transform_base_tcp * configuration.transform_tcp_camera;
const BenchmarkTargets targets = computeBenchmarkTargets(
    transform_base_camera, configuration.transform_base_true_target,
    *bias, configuration.approach_distance);
```

构造命令：

```cpp
space_assembly_msgs::TrajectoryCommand command;
command.header.stamp = ros::Time::now();
command.header.frame_id = robot_profile.base_frame_id;
command.command_id = trial_id;
command.mode = space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
command.target_type =
    space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE;
command.hold_last_point = true;
command.waypoints = {
    waypoint(targets.transform_base_approach,
             configuration.approach_duration),
    waypoint(targets.transform_base_estimated_target,
             configuration.insertion_duration)};
```

command 只发布一次。

- [ ] **Step 4: 对齐实际 ReferenceTrajectory 时间轴**

只接受 `trajectory_id == trial_id` 且点非空的轨迹。收到时计算：

```cpp
const ros::Time ros_end =
    trajectory.header.stamp + trajectory.points.back().time_from_start;
const double remaining = std::max(0.0, (ros_end - ros::Time::now()).toSec());
const double trajectory_end_steady = steadyNowSeconds() + remaining;
evaluator.startExecution(trajectory_end_steady);
```

planner status 对当前 command 返回 `error` 时，runner 进入 `ABORTED/planner_rejected`。

- [ ] **Step 5: 周期评估并发布取消**

20 Hz timer 中：

```cpp
TrialObservation observation;
observation.steady_time = steadyNowSeconds();
observation.state_valid = stateFresh();
observation.wrench_valid = wrenchFresh();
observation.controller_valid = controllerStatusFresh();
observation.planner_valid = plannerStatusFresh();
observation.axial_error = computeAxialError(
    configuration.transform_base_true_target, currentTcpTransform(state));
observation.force_norm = latestForceNorm();
observation.controller_fault = controllerHardFault();
observation.planner_error = plannerRejectedCurrentCommand();
const TrialDecision decision = evaluator.update(observation);
```

`decision.request_cancel` 时发布一次 `std_msgs/Empty`。runner 跟踪 `peak_force_norm`，每周期发布 status；terminal status 使用 latched publisher 并持续发布 `terminal_publish_duration=1 s` 后正常退出。

每条 status 都设置 `header.frame_id=robot_profile.base_frame_id`，并用 `static_assert` 保证 `TrialState` 与 `BenchmarkStatus::STATE_*` 数值逐项一致。

订阅 `/space_assembly/benchmark/cancel`，收到后进入 `ABORTED/manual_abort` 并发布 controller cancel。节点使用 `ros::init_options::NoSigintHandler` 和只设置 `volatile std::sig_atomic_t` 的自定义 SIGINT handler；timer 观察到该标志后走同一 `manual_abort` 路径，保证实验过程中第一次 Ctrl+C 先取消轨迹、发布终态，再退出。signal handler 内不得调用 ROS、分配内存或写日志。

- [ ] **Step 6: 注册 executable 并构建**

将 `benchmark_runner` 加入 `runtime_targets`，链接 benchmark library 和 `${catkin_LIBRARIES}`。

Run:

```bash
catkin build space_assembly_runtime
```

Expected: runner 构建成功；没有新增 libfranka 链接或 `franka::Robot` 符号。

- [ ] **Step 7: 提交**

```bash
git add src/space_assembly_runtime
git commit -m "feat: add benchmark trial runner"
```

---

### Task 5: 将 Benchmark 终态写入实验目录

**Files:**
- Modify: `src/space_assembly_runtime/include/space_assembly_runtime/recording.h`
- Modify: `src/space_assembly_runtime/src/recording.cpp`
- Modify: `src/space_assembly_runtime/src/nodes/experiment_recorder.cpp`
- Modify: `src/space_assembly_runtime/test/recording_test.cpp`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`

**Interfaces:**
- Consumes: `space_assembly_msgs::BenchmarkStatus`
- Produces: `recording::benchmarkSummaryYaml()`
- Produces: `{run_directory}/benchmark_summary.yaml`

- [ ] **Step 1: 写失败测试固定 summary schema**

```cpp
TEST(RecordingUtils, EmitsBenchmarkSummaryWithTraceableTransforms) {
  space_assembly_msgs::BenchmarkStatus status;
  status.trial_id = "benchmark_B03_r2";
  status.bias_id = "B03";
  status.repeat_index = 2U;
  status.state = space_assembly_msgs::BenchmarkStatus::STATE_SUCCESS;
  status.terminal = true;
  status.success = true;
  status.failure_reason = "none";
  status.axial_error = 0.0008;
  status.force_norm = 12.0;
  status.peak_force_norm = 14.0;
  status.stable_elapsed_time = 2.0;
  status.home_camera_target_distance = 0.5;

  const YAML::Node summary =
      YAML::Load(recording::benchmarkSummaryYaml(status));
  EXPECT_EQ("benchmark_B03_r2", summary["trial_id"].as<std::string>());
  EXPECT_TRUE(summary["success"].as<bool>());
  EXPECT_DOUBLE_EQ(14.0, summary["peak_force_norm"].as<double>());
  EXPECT_TRUE(summary["true_target"]["orientation_xyzw"].IsSequence());
  EXPECT_TRUE(summary["estimated_target"]["position"].IsSequence());
}
```

- [ ] **Step 2: 运行测试并确认失败**

Run:

```bash
catkin build space_assembly_runtime
```

Expected: 编译失败，提示 `benchmarkSummaryYaml` 未定义。

- [ ] **Step 3: 实现 YAML 生成函数**

在 `recording.h` 声明：

```cpp
std::string benchmarkSummaryYaml(
    const space_assembly_msgs::BenchmarkStatus &status);
```

使用 `YAML::Emitter` 输出以下固定根键；`state` 写可读字符串 `success`、`failed` 或 `aborted`，不写裸枚举数字：

```text
trial_id, bias_id, repeat_index, state, success, failure_reason
elapsed_time, axial_error, force_norm, peak_force_norm, stable_elapsed_time
home_camera_target_distance
bias.translation_camera
bias.rpy_camera_deg
true_target.frame_id
true_target.position
true_target.orientation_xyzw
estimated_target.frame_id
estimated_target.position
estimated_target.orientation_xyzw
```

`frame_id` 取 status header frame。所有四元数写 `xyzw`，所有数组保持固定顺序。

- [ ] **Step 4: 扩展 recorder 订阅和写入**

构造函数新增 benchmark status subscriber。回调只接受：

```cpp
message->terminal && !message->trial_id.empty()
```

同一 `trial_id` 只写一次。写入路径固定为：

```cpp
output_directory_ + "/benchmark_summary.yaml"
```

先写 `benchmark_summary.yaml.tmp`，成功 close 后使用 `std::rename()` 原子替换正式文件。失败时 `ROS_ERROR`，不得截断已有 summary。`metadata.yaml/topics` 增加 benchmark status topic。

- [ ] **Step 5: 链接 yaml-cpp 并运行测试**

`space_assembly_runtime_recording` 和 `experiment_recorder` 链接 `yaml-cpp`。

Run:

```bash
catkin build space_assembly_runtime
catkin run_tests space_assembly_runtime
catkin_test_results --verbose
```

Expected: recording 既有测试和 summary 新测试全部通过。

- [ ] **Step 6: 提交**

```bash
git add src/space_assembly_runtime
git commit -m "feat: record benchmark trial summary"
```

---

### Task 6: 增加 Benchmark 配置、launch 和用户入口

**Files:**
- Modify: `src/space_assembly_bringup/config/experiment.yaml`
- Create: `src/space_assembly_bringup/launch/benchmark.launch`
- Create: `tools/capture_benchmark_target.sh`
- Create: `tools/run_benchmark_trial.sh`

**Interfaces:**
- Produces: `/space_assembly/config/experiment/benchmark`
- Produces: `benchmark.launch action:=capture_target|trial`

- [ ] **Step 1: 在 experiment.yaml 加入完整 benchmark 配置**

新增以下结构；真实目标在采集前保持不可运行：

```yaml
benchmark:
  true_target:
    frame_id: panda_link0
    approved: false
    position: [0.0, 0.0, 0.0]
    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]

  virtual_camera:
    parent_frame_id: attachment
    position: [-0.08, 0.0, 0.10]
    rpy_deg: [0.0, 0.0, 0.0]

  nominal_accuracy:
    translation_camera_m: [0.002, 0.002, 0.005]
    rpy_camera_deg: [0.5, 0.5, 1.0]

  home_check:
    joint_tolerance: 0.03

  trajectory:
    approach_distance: 0.10
    approach_duration: 20.0
    insertion_duration: 11.0

  success:
    axial_tolerance: 0.001
    stable_duration: 2.0
    success_force_limit: 15.0
    abort_force_limit: 30.0
    post_trajectory_timeout: 5.0

  runtime:
    wait_timeout: 30.0
    state_timeout: 0.10
    wrench_timeout: 0.10
    controller_status_timeout: 0.20
    planner_status_timeout: 1.50
    status_publish_rate: 20.0
    terminal_publish_duration: 1.0

  bias_profiles:
    B00: {translation_camera: [0.0, 0.0, 0.0], rpy_camera_deg: [0.0, 0.0, 0.0]}
    B01: {translation_camera: [0.004, 0.0, 0.0], rpy_camera_deg: [0.0, 0.0, 0.0]}
    B02: {translation_camera: [-0.004, 0.0, 0.0], rpy_camera_deg: [0.0, 0.0, 0.0]}
    B03: {translation_camera: [0.0, 0.004, 0.0], rpy_camera_deg: [0.0, 0.0, 0.0]}
    B04: {translation_camera: [0.0, -0.004, 0.0], rpy_camera_deg: [0.0, 0.0, 0.0]}
    B05: {translation_camera: [0.0, 0.0, 0.0], rpy_camera_deg: [1.0, 0.0, 0.0]}
    B06: {translation_camera: [0.0, 0.0, 0.0], rpy_camera_deg: [-1.0, 0.0, 0.0]}
    B07: {translation_camera: [0.0, 0.0, 0.0], rpy_camera_deg: [0.0, 1.0, 0.0]}
    B08: {translation_camera: [0.0, 0.0, 0.0], rpy_camera_deg: [0.0, -1.0, 0.0]}
    B09: {translation_camera: [0.0, 0.0, 0.0], rpy_camera_deg: [0.0, 0.0, 2.0]}
    B10: {translation_camera: [0.0, 0.0, 0.0], rpy_camera_deg: [0.0, 0.0, -2.0]}
    B11: {translation_camera: [0.002, -0.002, 0.0], rpy_camera_deg: [0.5, -0.5, 1.0]}
    B12: {translation_camera: [-0.002, 0.002, 0.0], rpy_camera_deg: [-0.5, 0.5, -1.0]}
```

注释按 `control.yaml` 风格放在每个板块前，不在字段中间插入历史讨论。

- [ ] **Step 2: 创建统一 benchmark.launch**

launch 参数：

```text
action: capture_target | trial
bias_id: B00
repeat_index: 0
trial_id: benchmark_{bias_id}_r{repeat_index}
franka_state_topic: /franka_state_controller/franka_states
```

`capture_target` 只启动 `capture_benchmark_target`。`trial` include：

```xml
<include file="$(find space_assembly_bringup)/launch/experiment.launch">
  <arg name="recording" value="experiment" />
  <arg name="run_id" value="$(arg validated_trial_id)" />
</include>
```

然后启动 `benchmark_runner`，传入 trial/bias/repeat，remap `franka_states`。runner 使用 `required="true"`；其终态持续发布 1 s 后退出，roslaunch 随后关闭 recorder，确保文件流析构刷新。

benchmark 配置不重复提供 `trajectory_dt`；轨迹采样周期继续唯一取自 `trajectory.planner.trajectory_dt=0.005`，避免出现配置存在但 command 无法传递的失效字段。

- [ ] **Step 3: 创建两个 shell 入口**

两者都使用仓库已有的 ROS/workspace 加载模板和 `set -euo pipefail`：

```bash
# tools/capture_benchmark_target.sh
exec roslaunch space_assembly_bringup benchmark.launch \
  action:=capture_target "$@"
```

```bash
# tools/run_benchmark_trial.sh
exec roslaunch space_assembly_bringup benchmark.launch \
  action:=trial "$@"
```

- [ ] **Step 4: 静态检查**

Run:

```bash
bash -n tools/capture_benchmark_target.sh tools/run_benchmark_trial.sh
roslaunch --dump-params space_assembly_bringup benchmark.launch action:=capture_target
roslaunch --dump-params space_assembly_bringup benchmark.launch \
  action:=trial bias_id:=B03 repeat_index:=2
```

Expected: shell 无语法错误；capture 分支只含采集节点；trial 分支含 runner、contact detector 和 recorder，不含 hardware、controller 或 libfranka 工具。

- [ ] **Step 5: 提交**

```bash
git add src/space_assembly_bringup tools
git commit -m "feat: add benchmark launch and bias profiles"
```

---

### Task 7: 增加 C++ ROS 集成测试

**Files:**
- Create: `src/space_assembly_runtime/test/benchmark_fixture.yaml`
- Create: `src/space_assembly_runtime/test/benchmark_runner.test`
- Create: `src/space_assembly_runtime/test/benchmark_runner_rostest.cpp`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`
- Modify: `src/space_assembly_runtime/package.xml`

**Interfaces:**
- Exercises: runner command publication、trajectory time alignment、success terminal status、cancel publication

- [ ] **Step 1: 创建确定性的测试配置**

fixture 在 `/space_assembly/config` 下提供 `robot` 和 `experiment` 两个根。`robot` 使用 `panda_link0`、`panda_EE`、`attachment` 三个互异 frame、`panda_joint1..7`、zero home 和 identity `T_E_T`；`experiment.benchmark` 使用 identity virtual camera、`B00`、identity true target，并将：

```yaml
robot:
  schema_version: 1
  profile_name: benchmark_test
  arm_id: panda
  joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4,
                panda_joint5, panda_joint6, panda_joint7]
  base_frame_id: panda_link0
  ee_frame_id: panda_EE
  tcp:
    tcp_frame_id: attachment
    rotation_ee_tcp: [1.0, 0.0, 0.0,
                      0.0, 1.0, 0.0,
                      0.0, 0.0, 1.0]
    position_ee_tcp: [0.0, 0.0, 0.0]
  home_joint_position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

experiment:
  schema_version: 1
  benchmark:
    true_target:
      frame_id: panda_link0
      approved: true
      position: [0.0, 0.0, 0.0]
      orientation_xyzw: [0.0, 0.0, 0.0, 1.0]
    virtual_camera:
      parent_frame_id: attachment
      position: [0.0, 0.0, 0.0]
      rpy_deg: [0.0, 0.0, 0.0]
    nominal_accuracy:
      translation_camera_m: [0.002, 0.002, 0.005]
      rpy_camera_deg: [0.5, 0.5, 1.0]
    home_check:
      joint_tolerance: 0.03
    trajectory:
      approach_distance: 0.0
      approach_duration: 0.05
      insertion_duration: 0.05
    success:
      axial_tolerance: 0.001
      stable_duration: 0.10
      success_force_limit: 15.0
      abort_force_limit: 30.0
      post_trajectory_timeout: 0.50
    runtime:
      wait_timeout: 2.0
      state_timeout: 0.20
      wrench_timeout: 0.20
      controller_status_timeout: 0.20
      planner_status_timeout: 0.20
      status_publish_rate: 50.0
      terminal_publish_duration: 0.20
    bias_profiles:
      B00:
        translation_camera: [0.0, 0.0, 0.0]
        rpy_camera_deg: [0.0, 0.0, 0.0]
```

测试 fixture 不读取真机 `experiment.yaml`，避免真实目标和时间参数影响测试。

`benchmark_runner.test` 固定为：

```xml
<launch>
  <rosparam command="load"
            file="$(find space_assembly_runtime)/test/benchmark_fixture.yaml"
            ns="/space_assembly/config" />
  <node pkg="space_assembly_runtime"
        type="benchmark_runner"
        name="benchmark_runner"
        output="screen">
    <param name="interface_namespace" value="/space_assembly" />
    <param name="trial_id" value="benchmark_B00_r0" />
    <param name="bias_id" value="B00" />
    <param name="repeat_index" value="0" />
    <remap from="franka_states" to="/test/franka_states" />
  </node>
  <test test-name="benchmark_runner_rostest"
        pkg="space_assembly_runtime"
        type="space_assembly_runtime_benchmark_runner_rostest"
        time-limit="10.0" />
</launch>
```

- [ ] **Step 2: 编写 C++ ROS 测试代理**

测试进程周期发布：

```text
identity O_T_EE、q=dq=0 的 FrankaState
force=[0,0,0] 的 FtWrenchStamped
健康 ControllerStatus
idle PlannerStatus
```

收到一个 `TrajectoryCommand` 后，断言：

```text
command_id == benchmark_B00_r0
mode == MODE_MULTI_CARTESIAN
target_type == TARGET_TYPE_ABSOLUTE
waypoints.size() == 2
```

随后模拟 planner 发布同 ID、0.1 s 总时长的 `ReferenceTrajectory` 和 ready status。测试最终等待并断言：

```text
BenchmarkStatus.state == STATE_SUCCESS
terminal == true
success == true
failure_reason == "none"
controller cancel 收到且只需至少一次
TrajectoryCommand 只收到一次
```

- [ ] **Step 3: 注册 rostest**

在 testing block 中：

```cmake
find_package(rostest REQUIRED)
add_rostest_gtest(space_assembly_runtime_benchmark_runner_rostest
  test/benchmark_runner.test
  test/benchmark_runner_rostest.cpp
)
```

链接 `${catkin_LIBRARIES}`，并在 `package.xml` 增加 `<test_depend>rostest</test_depend>`。

- [ ] **Step 4: 运行 runtime 全部测试**

Run:

```bash
catkin build space_assembly_runtime
catkin run_tests space_assembly_runtime
catkin_test_results --verbose
```

Expected: pure unit tests和 benchmark runner rostest 全部通过；无失败或 skipped 测试。

- [ ] **Step 5: 提交**

```bash
git add src/space_assembly_runtime
git commit -m "test: cover benchmark runner integration"
```

---

### Task 8: 更新文档并完成全量验证

**Files:**
- Modify: `README.md`
- Modify: `docs/architecture.md`
- Modify: `docs/debugging.md`
- Modify: `docs/todo.md`
- Modify: `docs/benchmark.md`

**Interfaces:**
- Documents: 目标采集、单 trial 启动、FCI 边界、结果目录和失败原因

- [ ] **Step 1: 更新用户流程**

README 只增加两个正式入口和 benchmark 文档链接，不展开偏置数学：

```bash
tools/capture_benchmark_target.sh
tools/run_benchmark_trial.sh bias_id:=B03 repeat_index:=2
```

`docs/debugging.md` 增加：`approved=false`、home mismatch、wrench timeout、planner rejected、30 N cancel、`/space_assembly/benchmark/cancel` 人工中止、reset 与 FCI 冲突的排查命令。`docs/architecture.md` 增加 benchmark runner 属于非实时 runtime，且不连接 FCI。`docs/todo.md` 将“实现 benchmark trial 基础设施”标为完成，但不把 pilot 和正式实验标为完成。

- [ ] **Step 2: 同步设计文档中的实际接口名**

检查 [docs/benchmark.md](/home/lrb/Workspace/space_assembly_real/docs/benchmark.md) 中消息字段、脚本、topic、failure reason、YAML 键和最终实现一致；删除实现过程中未采用的接口描述。

- [ ] **Step 3: 全量静态检查**

Run:

```bash
rg -n "benchmark_runner|capture_benchmark_target|BenchmarkStatus" \
  README.md docs src tools
rg -n "franka::Robot" \
  src/space_assembly_runtime/src/nodes/benchmark_runner.cpp \
  src/space_assembly_runtime/src/tools/capture_benchmark_target.cpp
git diff --check
```

Expected: benchmark 入口和文档引用完整；第二条 `rg` 无输出；diff 无空白错误。

- [ ] **Step 4: 全量构建与测试**

Run:

```bash
catkin build
catkin run_tests
catkin_test_results --verbose
source devel/setup.bash
rosmsg show space_assembly_msgs/BenchmarkStatus
```

Expected: 6 个 package 构建成功，全部测试通过，消息字段与 Task 1 schema 一致。

- [ ] **Step 5: 无运动 launch 检查**

Run:

```bash
roslaunch --dump-params space_assembly_bringup benchmark.launch \
  action:=trial bias_id:=B00 repeat_index:=0
```

Expected: launch 不 include `hardware.launch` 或 `control.launch`；未连接现有 ROS master 时不执行任何运动。

- [ ] **Step 6: 真机分阶段验收**

严格按以下顺序执行：

```bash
tools/start_hardware.sh
tools/capture_benchmark_target.sh
# Ctrl+C 停止 hardware，将输出填写到 experiment.yaml 并设置 approved: true
tools/reset_home.sh
tools/start_hardware.sh
tools/start_control_stack.sh control_mode:=impedance impedance_algorithm:=se3
tools/start_ft_contact_publisher.sh
tools/run_benchmark_trial.sh bias_id:=B00 repeat_index:=0
```

确认 `B00` 完整输出 summary 后，再运行 `B01-B12` pilot。不得通过主动撞击验证 30 N；软件 cancel 只在受控手动加载或合成 ROS 测试中验证。

- [ ] **Step 7: 提交文档**

```bash
git add README.md docs
git commit -m "docs: add benchmark operation guide"
```

---

## Final Acceptance Checklist

- [ ] `approved=false` 时 runner 不发布轨迹。
- [ ] 非 home 位姿时 runner 不发布轨迹。
- [ ] `capture_benchmark_target` 输出的是 `{O}` 下 `attachment`，不是原始 `O_T_EE`。
- [ ] 每个 trial 只发布一条 `TrajectoryCommand`。
- [ ] runner 以实际 `ReferenceTrajectory` 的时间轴判断末点。
- [ ] 成功条件严格为 `1 mm + 15 N + 2 s`。
- [ ] 30 N、topic 超时、planner/controller fault 都发布 cancel。
- [ ] benchmark cancel topic 和第一次 Ctrl+C 都先取消控制轨迹，再退出 runner。
- [ ] `benchmark_summary.yaml` 与时序 CSV 位于同一 run directory。
- [ ] runner 和目标采集工具均不链接或调用 libfranka。
- [ ] `reset_home` 仍只在停止 `franka_control` 后运行。
