# Controller Strategy and Compliance Frame Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在不增加第二个 ROS-control 插件的前提下，让启动参数显式选择 classical/SE(3) 阻抗策略和 base/tool 柔顺轴，并统一两种算法的前馈 wrench 语义。

**Architecture:** `Controller` 只持有一个由 factory 在 `init()` 创建的 `ImpedanceAlgorithm`；固定大小的 `ImpedanceInput/Output` 隔离 ROS 与算法。纯数学 `ComplianceFrameAdapter` 每周期把 nominal K/D 和 desired-tool 前馈 wrench 转到各算法的原生 frame。算法内部保持既有误差定义，所有前馈 wrench 在算法动力学外只以 `+J^T F_ff` 追加一次。

**Tech Stack:** C++17、Eigen、ROS Noetic、ros_control、pluginlib、GoogleTest、catkin。

## Global Constraints

- `controller_profile`、`algorithm` 和 `control_frame` 只在 `Controller::init()` 读取，运行中不热切换。
- `control_frame=tool` 使用期望 TCP 姿态 `R_BTd`，不是受接触偏转影响的实际姿态。
- base/tool 切换只改变同一实际 TCP 原点上的坐标表达，不使用含平移项的 Adjoint/coadjoint。
- SE(3) `apparent_inertia` 始终表达在 current-body native frame，不做时变 congruence 旋转。
- trajectory wrench 表达在 desired-tool 轴、关于当前实际 TCP 点；两种策略均追加一次正号 `+J^T F_ff`。
- measured FT wrench 不进入 torque equation；旧配置显式请求该行为时初始化失败。
- 1 kHz 路径不分配、不读参数、不记录日志；strategy 和 adapter 均在启动时完成配置。
- 本计划建立在 `2026-07-11-controller-safety-hardening-implementation.md` 完成之后。
- 本机无 ROS/catkin；所有 catkin 命令必须在 Ubuntu 20.04/ROS Noetic 容器或工控机复验。

---

### Task 1: Add a pure compliance-frame adapter

**Files:**
- Create: `src/space_assembly_control/include/space_assembly_control/controller_types.h`
- Create: `src/space_assembly_control/include/space_assembly_control/compliance_frame_adapter.h`
- Create: `src/space_assembly_control/src/compliance_frame_adapter.cpp`
- Create: `src/space_assembly_control/test/compliance_frame_adapter_test.cpp`
- Modify: `src/space_assembly_control/CMakeLists.txt`

**Interfaces:**

```cpp
enum class ControllerType : std::uint8_t {
  kClassicalImpedance = 0, kSe3Impedance = 1
};
enum class ComplianceFrame : std::uint8_t { kBase = 0, kTool = 1 };

struct ComplianceFrameInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Matrix3d current_rotation_base_tcp = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d desired_rotation_base_tcp = Eigen::Matrix3d::Identity();
  math::Matrix6d nominal_stiffness = math::Matrix6d::Identity();
  math::Matrix6d nominal_damping = math::Matrix6d::Identity();
  math::Vector6d feedforward_wrench_desired_tool = math::Vector6d::Zero();
};

struct ComplianceFrameOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  math::Matrix6d native_stiffness = math::Matrix6d::Identity();
  math::Matrix6d native_damping = math::Matrix6d::Identity();
  math::Vector6d native_feedforward_wrench = math::Vector6d::Zero();
};

class ComplianceFrameAdapter {
 public:
  ComplianceFrameAdapter(ControllerType, ComplianceFrame) noexcept;
  bool adapt(const ComplianceFrameInput&, ComplianceFrameOutput*) const noexcept;
};
```

- [ ] **Step 1: Write failing identity and 90-degree rotation tests**

Cover all four combinations with anisotropic diagonal K/D, `R_current=Rz(30 deg)` and `R_desired=Rz(90 deg)` so an accidental identity result or use of current instead of desired axes cannot pass:

```cpp
TEST(ComplianceFrameAdapter, ToolToClassicalUsesDesiredRotation) {
  ComplianceFrameAdapter adapter(ControllerType::kClassicalImpedance,
                                 ComplianceFrame::kTool);
  ComplianceFrameOutput result;
  ASSERT_TRUE(adapter.adapt(validInput(R_current, R_desired_z90), &result));
  const Matrix6d Q = taskRotation(R_desired_z90);
  EXPECT_TRUE(result.native_stiffness.isApprox(Q * K * Q.transpose()));
  EXPECT_TRUE(result.native_damping.isApprox(Q * D * Q.transpose()));
  EXPECT_TRUE(result.native_feedforward_wrench.isApprox(Q * wrench));
}
```

Also assert:

- classical/base: K/D unchanged, wrench uses `Q(R_BTd)` regardless of `control_frame`;
- SE3/base: K/D use `Q(R_BT.transpose())`, wrench uses `Q(R_BT.transpose()*R_BTd)`;
- SE3/tool: K/D and wrench use `Q(R_BT.transpose()*R_BTd)`;
- no `p x f` moment is introduced for a pure force;
- isotropic K/D give equivalent physical results in base and tool;
- `F_N.transpose()*V_N == F_C.transpose()*V_C` and, for `J_N=Q*J_C`, `J_N.transpose()*F_N == J_C.transpose()*F_C`;
- SE(3) apparent inertia is not an adapter input or output and therefore cannot rotate with `control_frame`;
- non-orthonormal/non-finite rotations and non-finite K/D/wrench fail.

- [ ] **Step 2: Confirm RED**

```bash
catkin build space_assembly_control --no-deps --catkin-make-args run_tests
catkin_test_results build/space_assembly_control
```

Expected: missing adapter types/functions.

- [ ] **Step 3: Implement the exact rotation rules**

Use `Q(R)=diag(R,R)` and congruence `A_native=Q A_source Q^T`. Validate SO(3) with finite, determinant and orthogonality tolerances. Wrench conversion is determined by the strategy native frame and desired-tool semantics, not by the selected compliance frame.

- [ ] **Step 4: Confirm GREEN and commit**

```bash
git add src/space_assembly_control
git commit -m "feat: add compliance frame adapter"
```

### Task 2: Introduce a fixed-size impedance algorithm strategy interface

**Files:**
- Create: `src/space_assembly_control/include/space_assembly_control/impedance_algorithm.h`
- Create: `src/space_assembly_control/test/impedance_algorithm_interface_test.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/classical_impedance_algorithm.h`
- Modify: `src/space_assembly_control/include/space_assembly_control/se3_impedance_algorithm.h`
- Modify: `src/space_assembly_control/src/classical_impedance_algorithm.cpp`
- Modify: `src/space_assembly_control/src/se3_impedance_algorithm.cpp`
- Modify: `src/space_assembly_control/CMakeLists.txt`

**Interfaces:**

```cpp
struct ImpedanceInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  math::ModelData model;
  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  math::Matrix6d native_stiffness = math::Matrix6d::Identity();
  math::Matrix6d native_damping = math::Matrix6d::Identity();
  math::Vector6d native_feedforward_wrench = math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
  double dt = 0.001;
};

struct ImpedanceOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  math::Vector7d torque = math::Vector7d::Zero();
  math::Vector6d error = math::Vector6d::Zero();
  math::Vector6d error_dot = math::Vector6d::Zero();
  math::Vector7d task_torque = math::Vector7d::Zero();
  math::Vector7d nullspace_torque = math::Vector7d::Zero();
  math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
};

class ImpedanceAlgorithm {
 public:
  virtual ~ImpedanceAlgorithm() = default;
  virtual ControllerType type() const noexcept = 0;
  virtual void reset() noexcept = 0;
  virtual bool update(const ImpedanceInput&, ImpedanceOutput*) noexcept = 0;
};

struct NullspaceParameters {
  double stiffness = 1.0;
  double damping = 0.5;
};
struct ClassicalAlgorithmConfig {
  NullspaceParameters nullspace;
  double pseudoinverse_damping = 1.0e-4;
  double jacobian_dot_cutoff_hz = 10.0;
};
struct Se3AlgorithmConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  math::Matrix6d native_apparent_inertia = math::Matrix6d::Identity();
  NullspaceParameters nullspace;
  double pseudoinverse_damping = 1.0e-4;
  double operational_space_damping = 1.0e-4;
  double jacobian_dot_cutoff_hz = 10.0;
};
```

- [ ] **Step 1: Write failing interface-contract tests**

Instantiate both concrete algorithms without ROS. Assert `type()`, null output rejection, reset causing the next valid update to report `Jdot*qdot=0`, and every output field finite for a well-conditioned model fixture.

- [ ] **Step 2: Confirm RED**

Expected: common algorithm interface does not exist and current algorithms expose incompatible input/output types.

- [ ] **Step 3: Implement thin adapters over the existing algorithms**

- Derive `ClassicalImpedanceAlgorithm` and `Se3ImpedanceAlgorithm` directly from `ImpedanceAlgorithm`; do not add another wrapper layer.
- Move common per-cycle K/D and feedforward wrench into `ImpedanceInput`.
- Keep only algorithm-specific immutable parameters in each concrete object: nullspace and numerical parameters; SE(3) additionally stores fixed native-frame apparent inertia.
- Construct the concrete classes explicitly from `ClassicalAlgorithmConfig` or `Se3AlgorithmConfig`; both classes are `final`.
- Preserve classical world-geometric error/Jacobian and SE(3) current-body error/Jacobian.
- Reset only the selected concrete algorithm; do not retain a second live algorithm in `Controller`.
- Validate all fixed-size input/output fields inside each algorithm before returning true.
- Normalize decomposition for both algorithms: `task_torque` contains motion/impedance plus exactly one feedforward `J^T F`; Coriolis is never inside it, and `torque == task_torque + nullspace_torque + model.coriolis`.

- [ ] **Step 4: Confirm GREEN and commit**

```bash
git add src/space_assembly_control
git commit -m "refactor: unify impedance algorithm interface"
```

### Task 3: Add startup-only strategy factory and validated profile loader

**Files:**
- Create: `src/space_assembly_control/include/space_assembly_control/impedance_algorithm_factory.h`
- Create: `src/space_assembly_control/src/impedance_algorithm_factory.cpp`
- Create: `src/space_assembly_control/include/space_assembly_control/controller_profile.h`
- Create: `src/space_assembly_control/src/controller_profile.cpp`
- Create: `src/space_assembly_control/test/controller_profile_test.cpp`
- Create: `src/space_assembly_bringup/config/advanced/controller_numerics.yaml`
- Modify: `src/space_assembly_control/CMakeLists.txt`
- Modify: `src/space_assembly_control/package.xml`

**Interfaces:**

```cpp
struct AlgorithmProfile {
  ControllerType controller_type = ControllerType::kClassicalImpedance;
  math::Matrix6d nominal_stiffness = math::Matrix6d::Identity();
  math::Matrix6d nominal_damping = math::Matrix6d::Identity();
  NullspaceParameters nullspace;
  math::Matrix6d native_apparent_inertia = math::Matrix6d::Identity();
  ClassicalAlgorithmConfig classical_config;
  Se3AlgorithmConfig se3_config;
};

struct ResolvedControllerConfiguration {
  AlgorithmProfile algorithm_profile;
  ComplianceFrame compliance_frame = ComplianceFrame::kBase;
};

bool parseControllerConfiguration(const XmlRpc::XmlRpcValue& controller,
                                  const XmlRpc::XmlRpcValue& advanced,
                                  const XmlRpc::XmlRpcValue* scalar_overrides,
                                  ResolvedControllerConfiguration*,
                                  std::string* detail);
bool loadControllerConfiguration(const ros::NodeHandle& controller_config_nh,
                                 const ros::NodeHandle& advanced_config_nh,
                                 const ros::NodeHandle& override_nh,
                                 ResolvedControllerConfiguration*,
                                 std::string* detail);
std::unique_ptr<ImpedanceAlgorithm>
makeImpedanceAlgorithm(const AlgorithmProfile&, std::string* detail);
```

- [ ] **Step 1: Add failing parser/factory tests**

Test the pure `XmlRpcValue` parser without a ROS master. Assert exact accepted strings `classical|se3` and `base|tool`; canonical stiffness/damping/apparent-inertia accept exactly six diagonal values; reject unknown/case-varied strings, wrong lengths, missing gains, non-finite/negative K/D, non-positive SE(3) inertia and invalid numerical regularization. Assert an empty scalar override preserves profile `control_frame`, while a nonempty override wins and records its source.

Assert factory receives only `AlgorithmProfile` (never `control_frame`), returns one non-null algorithm of the requested type and never silently falls back. This type boundary prevents apparent inertia from being rotated by the frame adapter.

- [ ] **Step 2: Confirm RED**

Expected: loader and factory APIs do not exist.

- [ ] **Step 3: Implement strict startup parsing**

Controller profile keys are `schema_version`, `profile_name`, `algorithm`, `control_frame`, six-element `stiffness`, six-element `damping`, optional six-element `apparent_inertia` for SE(3), and `nullspace`. Numerical regularization/Jdot cutoff are read from the independent absolute `advanced_config_ns`; they are not nested in the controller profile. Report one actionable initialization error with both absolute config namespaces and offending key. Remove the dead `control_mode`, unused wrench/error-clip fields and canonical `wrench_feedforward_scale`; legacy handling belongs to the later config migration plan.

- [ ] **Step 4: Confirm GREEN and commit**

```bash
git add src/space_assembly_control
git commit -m "feat: add startup impedance strategy factory"
```

### Task 4: Normalize trajectory feedforward wrench semantics

**Files:**
- Modify: `src/space_assembly_common/include/space_assembly_common/reference_trajectory_sampler.h`
- Modify: `src/space_assembly_common/src/reference_trajectory_sampler.cpp`
- Modify: `src/space_assembly_common/test/reference_trajectory_sampler_test.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller_runtime.h`
- Modify: `src/space_assembly_control/src/controller_runtime.cpp`
- Modify: `src/space_assembly_control/src/classical_impedance_algorithm.cpp`
- Modify: `src/space_assembly_control/src/se3_impedance_algorithm.cpp`
- Modify: `src/space_assembly_control/test/control_algorithm_test.cpp`
- Modify: `src/space_assembly_msgs/msg/ReferenceTrajectoryPoint.msg`
- Modify: `src/space_assembly_msgs/msg/ControllerStatus.msg`

- [ ] **Step 1: Write failing sign, frame and separation tests**

For a zero-error/zero-velocity model with a nonzero trajectory wrench:

```cpp
EXPECT_TRUE((out_with_wrench.torque - out_without_wrench.torque)
                .isApprox(J_native.transpose() * F_native, 1.0e-9));
```

Use zero pose/velocity/acceleration error, zero K/D, zero Coriolis and a non-identity full-rank Jacobian. Run the assertion for both algorithms and require `delta(task_torque)==delta(torque)`. For SE(3), repeat with two anisotropic apparent inertias/operational-space inertias and require the same delta, proving no wrench remains in the generalized-force path. For both algorithms assert `torque == task_torque + nullspace_torque + model.coriolis`.

Add a compile/runtime test proving no measured `WrenchStamped` callback, buffer or field exists in `ControllerRuntime`, and contact-wrench topic changes cannot alter `DesiredState::feedforward_wrench_desired_tool` or commanded torque.

- [ ] **Step 2: Confirm RED against current behavior**

Expected: classical assumes a base wrench, SE(3) applies the opposite/double physical path, and runtime combines measured and trajectory wrench.

- [ ] **Step 3: Rename and separate the quantities end to end**

- Rename sample/runtime field to `feedforward_wrench_desired_tool`.
- Remove `ExternalWrenchFeedback`, its callback, subscriber, realtime buffer, scale and limit fields completely from `ControllerRuntime`; measurement remains available only to the separate contact-detector/sensor nodes.
- Classical appends `model.jacobian.transpose() * native_feedforward_wrench` once.
- SE(3) removes wrench from the virtual impedance generalized-force equation and appends `body_jacobian.transpose() * native_feedforward_wrench` once.
- Canonical control removes `wrench_feedforward_scale`; `native_feedforward_wrench` is already the final physical command. A non-unit legacy scale is handled explicitly by the later migration resolver, not hidden in the algorithm.
- Document `ReferenceTrajectoryPoint.wrench` as desired-TCP axes, about the current actual TCP control point, with actuator sign `+J^T F`. Rename status output to `feedforward_wrench_desired_tool`; do not retain the ambiguous `external_wrench` name.

- [ ] **Step 4: Confirm GREEN and commit**

```bash
git add src/space_assembly_common src/space_assembly_control
git commit -m "fix: unify trajectory feedforward wrench semantics"
```

### Task 5: Integrate the selected strategy into the single controller plugin

**Files:**
- Modify: `src/space_assembly_control/include/space_assembly_control/controller.h`
- Modify: `src/space_assembly_control/src/controller.cpp`
- Modify: `src/space_assembly_control/space_assembly_control_plugins.xml`
- Modify: `src/space_assembly_msgs/msg/ControllerStatus.msg`
- Modify: `src/space_assembly_msgs/msg/ControllerDiagnostics.msg`
- Create: `src/space_assembly_control/include/space_assembly_control/impedance_input_builder.h`
- Create: `src/space_assembly_control/src/impedance_input_builder.cpp`
- Create: `src/space_assembly_control/test/impedance_input_builder_test.cpp`
- Create: `src/space_assembly_control/test/controller_strategy_integration_test.cpp`
- Modify: `src/space_assembly_bringup/launch/control_stack.launch`
- Create: `src/space_assembly_bringup/config/controllers/classical_default.yaml`
- Create: `src/space_assembly_bringup/config/controllers/se3_default.yaml`
- Modify: `src/space_assembly_bringup/config/advanced/controller_numerics.yaml`
- Modify: `src/space_assembly_control/README.md`

- [ ] **Step 1: Add failing controller-seam tests for the four startup combinations**

Define a ROS-free reference and builder:

```cpp
struct ImpedanceReference {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  math::Vector6d feedforward_wrench_desired_tool = math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
};
bool buildImpedanceInput(const math::ModelData&, const ImpedanceReference&,
                         const math::Matrix6d& nominal_stiffness,
                         const math::Matrix6d& nominal_damping, double dt,
                         const ComplianceFrameAdapter&, ImpedanceInput*) noexcept;
```

Test `classical/base`, `classical/tool`, `se3/base`, and `se3/tool`; assert adapted K/D and desired-tool feedforward wrench. Separately drive the safety-stage state/core seam and assert inactive→active calls exactly one reset on the selected algorithm and gives first-cycle `Jdot*qdot=0`.

- [ ] **Step 2: Replace the enum switch and two algorithm members**

`Controller` owns:

```cpp
ResolvedControllerConfiguration configuration_;
std::unique_ptr<ComplianceFrameAdapter> frame_adapter_;
std::unique_ptr<ImpedanceAlgorithm> impedance_algorithm_;
```

Read absolute `controller_config_ns` and `advanced_config_ns`, resolve the optional startup scalar override, and create exactly one adapter and algorithm in `init()`. In `update()`, call the builder with current `R_BT`, desired `R_BTd`, nominal K/D and desired-tool wrench, then call only `impedance_algorithm_->update()`. Keep one plugin export named `space_assembly_control/Controller`.

- [ ] **Step 3: Add fixed diagnostics and startup launch args**

Publish numeric/string-at-init fields for selected algorithm and compliance frame without building strings in RT. Expose:

```xml
<arg name="controller_profile" default="se3_default" />
<arg name="control_frame" default="" />
```

Load exactly one unrooted controller profile into `/space_assembly/profiles/controllers/$(arg controller_profile)` and advanced numerics into `/space_assembly/profiles/advanced/controller_numerics`; pass those absolute namespaces to the controller. Only when `control_frame` is explicitly nonempty, write it under `/space_assembly/overrides/space_assembly_controller/control_frame` and resolve it ahead of the profile value; an empty default preserves provenance. Do not expose runtime services for switching.

- [ ] **Step 4: Run regression and static checks**

```bash
catkin build space_assembly_common space_assembly_msgs space_assembly_control space_assembly_runtime space_assembly_bringup
catkin test space_assembly_common space_assembly_control space_assembly_runtime
catkin_test_results
roslaunch --dump-params space_assembly_bringup control_stack.launch controller_profile:=classical_default control_frame:=base start_controller:=false start_planner:=false
roslaunch --dump-params space_assembly_bringup control_stack.launch controller_profile:=se3_default control_frame:=tool start_controller:=false start_planner:=false
rg -n -- "-\s*body_jacobian\.transpose\(\).*wrench|desired_external_wrench \+=" src/space_assembly_control
git diff --check
```

Expected: all tests pass; both launch dumps contain one plugin and the requested startup selection; the `rg` command has no matches; diff check is silent.

- [ ] **Step 5: Commit the integrated strategy stage**

```bash
git add src docs
git commit -m "feat: select impedance strategy and compliance frame at startup"
```

## Stage Acceptance

- 用户可在启动时独立选择 `classical|se3` 与 `base|tool`，运行中不可切换。
- 仓库仍只导出一个 ROS-control controller plugin。
- tool 柔顺轴跟随期望 TCP 姿态。
- K 和 D 始终使用相同 congruence rotation；SE(3) apparent inertia 不随 frame 切换。
- trajectory feedforward wrench 在两种算法中具有相同正号和一次 `J^T` 映射。
- measured FT wrench 不影响 torque；显式旧 feedback 配置 fail closed。
- 四种组合的纯数学/控制 seam 测试全部覆盖。
