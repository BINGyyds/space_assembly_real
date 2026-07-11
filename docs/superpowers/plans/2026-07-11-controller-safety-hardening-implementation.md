# Controller Safety Hardening Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在再次上真机前，使 torque controller 对非有限量、旧命令、异常周期、持续饱和和失效模型采取确定且可测试的 fail-closed 行为。

**Architecture:** 新增纯 C++ `TorqueSafetyGuard` 和 trajectory validator；`ControllerRuntime` 用本地 generation 管理命令生命周期；`Controller` 维护 HOLD/TRACKING/FAULT_HOLD/HARD_FAULT，并让所有 torque 经过唯一安全出口。李群小角公式独立修正并做性质测试。

**Tech Stack:** C++17、Eigen、ROS Noetic、ros_control、realtime_tools、GoogleTest、catkin。

## Global Constraints

- 不在 1 kHz `update()` 中访问参数服务器、记录日志、阻塞或创建动态对象。
- `control_frame` 和算法类型仍保持现状；本计划不实现 frame adapter。
- measured-wrench torque feedback 从控制路径删除；旧 `external_wrench_feedback/enabled=true` 明确拒绝初始化。
- 软件 hard cap：关节 1–4 为 87 Nm、关节 5–7 为 12 Nm、torque rate 为 1000 Nm/s。
- 新 soft limit 默认 `[60,60,60,60,10,10,10]` Nm 和 `[800,800,800,800,800,800,800]` Nm/s。
- 正常模式同时满足 soft/hard absolute 与 slew 限制。HARD_FAULT 的 emergency-zero 模式只从已验证的最后命令出发，按 immutable hard rate 单调向零，不计算模型、不尝试跳进 soft 区间；若启动 `tau_J_d` 不可信则不写伪造力矩并立即请求 watchdog 停止。
- 本机无 ROS/catkin；所有 catkin 命令必须在 Ubuntu 20.04/ROS Noetic 容器或工控机复验。
- 每个 RED 步先把新测试登记到对应 `CMakeLists.txt`（需要 roscore 的测试用 `add_rostest_gtest`），并用具体 test target/`catkin_test_results` 确认测试确实被编译和执行。

---

### Task 1: Finite validation and torque safety guard

**Files:**
- Create: `src/space_assembly_control/include/space_assembly_control/torque_safety_guard.h`
- Create: `src/space_assembly_control/src/torque_safety_guard.cpp`
- Create: `src/space_assembly_control/test/torque_safety_guard_test.cpp`
- Modify: `src/space_assembly_control/CMakeLists.txt`
- Modify: `src/space_assembly_common/include/space_assembly_common/math_utils.h`
- Modify: `src/space_assembly_common/src/math_utils.cpp`

**Interfaces:**
- Produces: `TorqueSafetyLimits`, `TorqueSafetyResult`, `TorqueSafetyGuard::initialize()`, `TorqueSafetyGuard::applyNormal()` and `TorqueSafetyGuard::applyEmergencyZero()`.
- Produces: `bool clampAbsFinite(const Vector6d&, const Vector6d&, Vector6d*)` for FT callers.

- [ ] **Step 1: Write failing safety tests**

```cpp
TEST(TorqueSafetyGuard, RejectsNonFiniteDesiredTorque) {
  TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(math::Vector7d::Zero()));
  auto desired = math::Vector7d::Zero();
  desired[2] = std::numeric_limits<double>::quiet_NaN();
  const auto result = guard.applyNormal(desired, 0.001);
  EXPECT_EQ(result.status, TorqueSafetyStatus::kInvalidInput);
}

TEST(TorqueSafetyGuard, ProjectsIntoAbsoluteAndSlewIntersection) {
  TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(math::Vector7d::Zero()));
  const auto result =
      guard.applyNormal(math::Vector7d::Constant(100.0), 0.001);
  EXPECT_TRUE(result.command.isApprox(math::Vector7d::Constant(0.8)));
  EXPECT_TRUE(result.absolute_saturated);
  EXPECT_TRUE(result.rate_saturated);
}
```

- [ ] **Step 2: Run the focused test and confirm RED**

Run:

```bash
catkin build space_assembly_control --no-deps --catkin-make-args run_tests
catkin_test_results build/space_assembly_control
```

Expected: compile failure because `torque_safety_guard.h` and `clampAbsFinite()` do not exist.

- [ ] **Step 3: Implement fixed-size safety types**

```cpp
struct TorqueSafetyLimits {
  math::Vector7d absolute = (math::Vector7d() << 60, 60, 60, 60, 10, 10, 10).finished();
  math::Vector7d rate = math::Vector7d::Constant(800.0);
  double max_period = 0.005;
  double rate_period_cap = 0.002;
};

enum class TorqueSafetyStatus { kOk, kInvalidInput, kInvalidPeriod, kEmptyInterval };

struct TorqueSafetyResult {
  math::Vector7d command = math::Vector7d::Zero();
  TorqueSafetyStatus status = TorqueSafetyStatus::kInvalidInput;
  bool absolute_saturated = false;
  bool rate_saturated = false;
};
```

`initialize()` 只接受 finite 且位于 immutable hard absolute cap 内的 handoff torque，并返回成功/失败。`applyNormal()` 必须先 finite-check，再对每轴计算 soft absolute、hard absolute 和 soft slew 区间的交集；空交集返回 `kEmptyInterval`。`applyEmergencyZero(steady_dt)` 只在已有 trusted command 时可用，以 `min(max(steady_dt,0),2 ms)` 和 hard rate 计算朝零的单调步长；steady period 非有限或非正时保持上一 trusted command，超过 5 ms 时仍只用 2 ms cap。它不得放大绝对值，也不得越过零。`clampAbsFinite()` 必须在任何 `std::min/max` 前拒绝 NaN/Inf。

- [ ] **Step 4: Run tests and confirm GREEN**

Run the Task 1 command again. Expected: all safety tests pass, including NaN、Inf、`dt<=0`、`dt>5 ms`、untrusted handoff、previous 在 soft/hard 上限之间、空交集和 emergency monotonic-to-zero cases.

- [ ] **Step 5: Commit Task 1**

```bash
git add src/space_assembly_common src/space_assembly_control
git commit -m "fix: add fail-closed torque safety guard"
```

### Task 2: Transactional trajectory validation and startup generation

**Files:**
- Create: `src/space_assembly_control/include/space_assembly_control/trajectory_command_validator.h`
- Create: `src/space_assembly_control/src/trajectory_command_validator.cpp`
- Create: `src/space_assembly_control/test/trajectory_command_validator_test.cpp`
- Create: `src/space_assembly_control/include/space_assembly_control/trajectory_command_mailbox.h`
- Create: `src/space_assembly_control/src/trajectory_command_mailbox.cpp`
- Create: `src/space_assembly_control/test/trajectory_command_mailbox_test.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller_runtime.h`
- Modify: `src/space_assembly_control/src/controller_runtime.cpp`
- Modify: `src/space_assembly_runtime/src/nodes/cartesian_planner.cpp`
- Modify: `src/space_assembly_control/CMakeLists.txt`

**Interfaces:**
- Produces: `TrajectoryValidationLimits`, `ValidatedTrajectoryCommand` and `validateTrajectory(message, expected_frame, limits, ros_now, steady_now, output, detail)`.
- Produces a three-slot `TrajectoryCommandMailbox` whose slot states are `FREE/WRITING/READY/ACTIVE`; vectors are filled only in the non-RT callback and never copied, destroyed or resized by `update()`.
- `ValidatedTrajectoryCommand` stores `{trajectory, generation, receipt_steady, scheduled_start_steady, valid}`. The ROS header stamp is converted once at receipt into a bounded steady-clock start offset; subsequent sampling never depends on ROS clock progression.

- [ ] **Step 1: Add failing validator and generation tests**

```cpp
TEST(TrajectoryCommandValidator, RejectsWrongFrameAndNonFinitePoint) {
  auto trajectory = validTrajectory();
  trajectory.header.frame_id = "wrong_frame";
  EXPECT_FALSE(validateTrajectory(trajectory, "panda_link0", testLimits(), nullptr));
  trajectory = validTrajectory();
  trajectory.points[0].pose.position.x = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(validateTrajectory(trajectory, "panda_link0", testLimits(), nullptr));
}
```

Add mailbox/runtime tests that call `markStarted(generation)` and assert a buffered command with `generation <= start_generation` cannot become active. With one ACTIVE command, submit a statically valid but dynamically discontinuous READY preempt; RT rejection must free only the READY slot and leave ACTIVE unchanged. Race tests repeatedly interleave non-RT submit and RT accept/reject and assert the callback never writes an ACTIVE slot.

- [ ] **Step 2: Confirm RED**

Run the focused control tests. Expected: missing validator/generation APIs.

- [ ] **Step 3: Implement complete non-RT validation**

Validate non-empty points, exact base frame, finite stamp/time/pose/twist/acceleration/wrench, unit quaternion, strictly increasing times, bounded point count/duration/twist/acceleration/wrench and bounded old/future stamp using injected `ros_now`. Require `hardware/base_frame_id` during this stage (the config migration later moves it into `robot_config_ns`). Invalid callback messages never enter a READY slot.

Use a monotonic `std::atomic<std::uint64_t> receipt_generation_`; callback increments once after successful static validation. `starting()` snapshots the latest generation and only considers larger values. `update()` performs current-pose/current-twist continuity checks before READY→ACTIVE; rejected preempts preserve the prior ACTIVE slot. Sampling uses injected steady time and `scheduled_start_steady`, so a ROS clock rollback cannot reactivate or rewind a command.

- [ ] **Step 4: Disable latched trajectory output**

Change:

```cpp
trajectory_publisher_ = node_handle_.advertise<ReferenceTrajectory>(trajectory_topic_, 1, false);
```

- [ ] **Step 5: Confirm GREEN and commit**

Run control/runtime tests; expected all invalid inputs are rejected transactionally and controller restart ignores old hold trajectories.

```bash
git add src/space_assembly_control src/space_assembly_runtime
git commit -m "fix: reject stale and invalid trajectory commands"
```

### Task 3: Explicit controller state and fault handling

**Files:**
- Create: `src/space_assembly_control/include/space_assembly_control/controller_state_machine.h`
- Create: `src/space_assembly_control/src/controller_state_machine.cpp`
- Create: `src/space_assembly_control/include/space_assembly_control/controller_core.h`
- Create: `src/space_assembly_control/src/controller_core.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller.h`
- Modify: `src/space_assembly_control/src/controller.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller_runtime.h`
- Modify: `src/space_assembly_control/src/controller_runtime.cpp`
- Modify: `src/space_assembly_msgs/msg/ControllerStatus.msg`
- Create: `src/space_assembly_control/test/controller_state_test.cpp`
- Create: `src/space_assembly_control/test/controller_core_test.cpp`
- Modify: `src/space_assembly_control/CMakeLists.txt`
- Modify: `src/space_assembly_control/package.xml`

**Interfaces:**
- Produces: ROS-free `ControllerStateMachine`, `ControllerState::{kHold,kTracking,kTrackingHold,kFaultHold,kHardFault}` and fixed `ControllerFaultCode`.
- Produces `ReferenceEvent` and `ReferenceSelectionResult`; runtime no longer compresses command lifecycle into one `active_reference` boolean.
- Produces a ROS-free `ControllerCore` that combines state transitions and `TorqueSafetyGuard` and returns `{write_command, torque, state, fault, saturation}` from precomputed tracking/hold candidates. HARD_FAULT never reads a model-based candidate.
- Consumes: `TorqueSafetyGuard` and validated trajectory generation from Tasks 1–2.

- [ ] **Step 1: Add failing pure state-transition tests**

```cpp
enum class ControllerState : std::uint8_t {
  kHold = 0, kTracking = 1, kTrackingHold = 2,
  kFaultHold = 3, kHardFault = 4
};
enum class ReferenceEvent : std::uint8_t {
  kNone, kFreshTrajectory, kPreempt, kCompleted, kHoldRequested,
  kLeaseExpired, kCancelled, kReferenceFault
};
enum class ControllerFaultCode : std::uint16_t {
  kNone = 0, kInvalidHandoff = 1, kInvalidPeriod = 2,
  kInvalidModel = 3, kRobotError = 4, kLowCommandSuccessRate = 5,
  kInvalidReference = 6, kAlgorithmFailure = 7,
  kTorqueSafetyFailure = 8, kPersistentSaturation = 9
};

EXPECT_EQ(machine.state(), ControllerState::kHold);
machine.transition(ReferenceEvent::kFreshTrajectory, /*model_healthy=*/true,
                   /*steady_dt=*/0.001);
EXPECT_EQ(machine.state(), ControllerState::kTracking);
machine.transition(ReferenceEvent::kReferenceFault, /*model_healthy=*/true,
                   /*steady_dt=*/0.001);
EXPECT_EQ(machine.state(), ControllerState::kFaultHold);
machine.latchHardFault(ControllerFaultCode::kInvalidModel);
EXPECT_EQ(machine.state(), ControllerState::kHardFault);
EXPECT_FALSE(machine.onFreshTrajectory());
```

Also test transactional preempt, explicit cancel, 30 s tracking-hold lease, nonzero terminal wrench being forced to zero, and fault latching until restart. Inject elapsed steady time into transition methods so tests do not depend on ROS time or sleeping. `ReferenceSelectionResult` carries the desired state, event, command generation/age and fixed fault code.

- [ ] **Step 2: Confirm RED**

Expected: controller state/fault types do not exist.

- [ ] **Step 3: Implement state transitions and fallback split**

- HOLD uses current captured q.
- inactive→active calls only the selected algorithm's `reset()` before the first update.
- FAULT_HOLD is allowed only when q/dq/Coriolis/model are finite; capture current q once.
- HARD_FAULT never computes model-based hold; command last trusted torque toward zero through `TorqueSafetyGuard` and latch a non-RT stop request.
- `starting()` initializes handoff only; `stopping()` does not write torque.
- Absolute saturation over 100 ms or rate saturation over 500 ms enters FAULT_HOLD.

Replace `Controller`'s scalar `clampAbs()`/`saturateTorqueRate()` calls with `ControllerCore` as the only output path. Parse seven-element `absolute_torque_limit` and `max_torque_rate` arrays, reject values above immutable `[87,87,87,87,12,12,12]` Nm and 1000 Nm/s, and initialize the guard from `model_data.tau_commanded` in `starting()`. If handoff initialization fails, latch HARD_FAULT with `write_command=false`. No branch may call `setCommand()` except after a successful core result.

- [ ] **Step 4: Add cancel input and fixed status fields**

Subscribe to `std_msgs/Empty` cancel outside RT and pass an atomic/realtime flag. Add `std_msgs` to control CMake/package dependencies. Extend status with message constants plus fixed fields: `uint8 state`, `uint16 fault_code`, `uint64 command_generation`, `float64 command_age`, absolute/rate saturation flags and consecutive durations, control period, deadline-overrun count and command-success rate. Retain legacy `detail` only for compatibility, initialize it once outside RT, and never assign a `std::string` in update.

Remove the measured-wrench subscriber/buffer/scaling/clamping from the torque runtime. If the legacy key `external_wrench_feedback/enabled` is true, `init()` returns false; contact detection continues through its independent node.

- [ ] **Step 5: Confirm GREEN and commit**

```bash
catkin build space_assembly_msgs space_assembly_control --no-deps --catkin-make-args run_tests
catkin_test_results build/space_assembly_control
git add src/space_assembly_msgs src/space_assembly_control
git commit -m "fix: latch controller faults and safe hold transitions"
```

### Task 4: Stable SE(3) small-angle differential maps

**Files:**
- Modify: `src/space_assembly_common/src/lie_group.cpp`
- Modify: `src/space_assembly_common/test/geometry_test.cpp`

**Interfaces:**
- Preserves public `dexpTransform()`, `dexpInvTransform()` and `dexpDotTransform()` signatures.

- [ ] **Step 1: Add failing property tests**

For angles `{0,1e-9,1e-7,1e-6,1e-5,0.999e-3,1.001e-3}` and translation components `{0, 1e-6, 0.1, -0.3}`, assert:

```cpp
EXPECT_TRUE((dexpTransform(xi) * dexpInvTransform(xi))
                .isApprox(Matrix6d::Identity(), 1.0e-8));
EXPECT_TRUE(dexpTransform(xi).allFinite());
EXPECT_TRUE(dexpDotTransform(xi, xi_dot).allFinite());
```

For deterministic and randomized `tangent/tangent_dot`, compare `dexpDotTransform(xi, xi_dot)` to

```cpp
const double h = 1.0e-7 / std::max(1.0, xi_dot.norm());
const Matrix6d numerical =
    (dexpTransform(xi + h * xi_dot) -
     dexpTransform(xi - h * xi_dot)) / (2.0 * h);
```

using absolute tolerance `1e-9` plus relative tolerance `2e-7`. Assert the series/closed-form results on the two sides of the `1e-3` branch are continuous within `1e-8` for the same direction.

- [ ] **Step 2: Confirm current implementation fails near `1e-6`**

Run `space_assembly_common` tests. Expected: inverse/product or derivative property fails near the old branch boundary.

- [ ] **Step 3: Implement stable series branch**

For `A=littleAdjoint(tangent)` and `A_dot=littleAdjoint(tangent_dot)`, use the full 6x6 series below `1e-3` rad so rotation and translation coupling share one stable implementation:

```text
dexp(A) = I + A/2! + A^2/3! + ... + A^10/11!
dexpInv(A) = I - A/2 + A^2/12 - A^4/720
             + A^6/30240 - A^8/1209600 + 5*A^10/239500800
d/dt A^n = sum(k=0..n-1) A^k * A_dot * A^(n-1-k)
```

Keep the existing closed form above the threshold. Do not merely increase `kNearZero` and return an identity approximation. Check every result finite before returning it.

- [ ] **Step 4: Confirm GREEN and commit**

```bash
catkin build space_assembly_common --no-deps --catkin-make-args run_tests
catkin_test_results build/space_assembly_common
git add src/space_assembly_common
git commit -m "fix: stabilize SE3 differential maps near zero"
```

### Task 5: Health gate, final integration, and regression

**Files:**
- Create: `src/space_assembly_control/include/space_assembly_control/robot_health_gate.h`
- Create: `src/space_assembly_control/src/robot_health_gate.cpp`
- Create: `src/space_assembly_control/test/robot_health_gate_test.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/franka_model.h`
- Modify: `src/space_assembly_control/src/franka_model.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller.h`
- Modify: `src/space_assembly_control/src/controller.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller_runtime.h`
- Modify: `src/space_assembly_control/src/controller_runtime.cpp`
- Modify: `src/space_assembly_control/src/classical_impedance_algorithm.cpp`
- Modify: `src/space_assembly_control/src/se3_impedance_algorithm.cpp`
- Modify: `src/space_assembly_msgs/msg/ControllerStatus.msg`
- Modify: `src/space_assembly_control/test/control_algorithm_test.cpp`
- Create: `src/space_assembly_control/test/controller_integration_test.cpp`
- Create: `src/space_assembly_runtime/src/nodes/controller_watchdog.cpp`
- Create: `src/space_assembly_runtime/test/controller_watchdog_test.cpp`
- Create: `src/space_assembly_runtime/test/controller_watchdog.test`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`
- Modify: `src/space_assembly_runtime/package.xml`
- Modify: `src/space_assembly_bringup/launch/control_stack.launch`

- [ ] **Step 1: Add failing model-health tests**

Add `bool allFinite(const ModelData&)` and test NaN/Inf in q, dq, Coriolis, mass, base/body Jacobian, transform, base/body twist, tau_ext, tau_commanded and every new health scalar. Add finite validators for `DesiredState`, algorithm output and final command.

Define pure `RobotHealthGate::update(const RobotHealthData&, double steady_dt) noexcept`: active torque control requires Franka `kMove`, no current errors and finite success rate; a non-finite field or robot error faults immediately; success rate below 0.95 continuously for 100 ms faults, while a healthy sample before 100 ms resets the accumulator. Test exact 99/100/101 ms boundaries and latch behavior.

- [ ] **Step 2: Implement decomposition and final-output checks**

Check all LDLT results and intermediate matrices before returning true. Use named `Eigen::LDLT` objects, require `info()==Success`, positive pivots for positive-definite matrices, `min(abs(D))/max(abs(D)) >= 1e-10`, finite solve results and residual within `1e-8 * max(1, rhs.norm())`. Immediately before `setCommand()`, require the final command finite and a successful normal/emergency Guard result; no fallback branch may bypass this check.

Add a fixed hard-fault field to `ControllerStatus`. A separate non-real-time `controller_watchdog` subscribes to status and, after a HARD_FAULT indication, calls controller_manager `SwitchController` in STRICT mode to stop `space_assembly_controller`. Unit-test its decision logic and use fake service clients in rostest; never call controller-manager services from the 1 kHz update thread.

- [ ] **Step 3: Add controller-output integration and no-allocation tests**

Use a fake `RobotHW`/joint-handle fixture or the extracted `ControllerCore` seam to cover startup, HOLD, TRACKING, algorithm fault, model fault, cancel, persistent saturation and stopping. Assert `starting()` and one-shot `stopping()` write no torque; each normal update either writes exactly seven finite values from the single Guard result or explicitly sets `write_command=false` while requesting stop. With preallocated inputs, enable `EIGEN_RUNTIME_NO_MALLOC` and run at least 10,000 core/algorithm cycles without Eigen allocation.

- [ ] **Step 4: Run complete regression**

```bash
catkin build space_assembly_common space_assembly_msgs space_assembly_control space_assembly_runtime
catkin test space_assembly_common space_assembly_control space_assembly_runtime
catkin_test_results
roslaunch --dump-params space_assembly_bringup control_stack.launch start_controller:=false start_planner:=false
git diff --check
```

Expected: all tests pass; launch dump contains no enabled external wrench torque feedback; `git diff --check` is silent.

- [ ] **Step 5: Commit the integrated safety stage**

```bash
git add src docs
git commit -m "fix: harden controller command lifecycle and health checks"
```

## Stage Acceptance

- Controller restart cannot activate a pre-start trajectory.
- NaN/Inf never becomes a saturated positive command.
- Every torque path passes the same finite, absolute and slew checks.
- Invalid model state never enters model-based joint hold.
- inactive→active starts with `Jdot=0`.
- SE(3) differential maps are continuous and finite around zero.
- No true-robot safety claim is made until the catkin suite and graded hardware checks are executed on the Linux control machine.
