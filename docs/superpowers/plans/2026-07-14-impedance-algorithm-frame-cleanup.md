# 阻抗算法拆分与柔顺坐标语义收口 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 删除 `force_frame:=base|tool` 选择，将刚度、阻尼和前馈 wrench 固定表达在期望 `attachment` 轴，并把传统阻抗与 SE(3) 阻抗恢复为独立、注释清晰的算法文件。

**Architecture:** `Controller` 仍在启动时选择 `classical` 或 `se3` 算法。`buildImpedanceInput()` 根据算法原生数学坐标，把固定的期望 attachment 轴参数分别转换到 base 或当前 TCP body；算法对象只消费 `native_*` 输入。ROS 消息和启动参数不再暴露柔顺 frame 选择。

**Tech Stack:** ROS Noetic、ros_control、franka_ros/libfranka、C++17、Eigen、catkin、GoogleTest。

## Global Constraints

- 不修改传统阻抗或 SE(3) 阻抗控制公式。
- 不修改 `src/space_assembly_bringup/config/control.yaml` 中用户当前刚度、阻尼、惯量和力矩限幅数值。
- 刚度、阻尼和 `ReferenceTrajectoryPoint.wrench` 固定表达在期望 `attachment` 坐标轴。
- 传统阻抗内部继续使用 base/world 几何量；SE(3) 阻抗内部继续使用当前 TCP body 量。
- 保留 `controller:=classical|se3`，删除 `force_frame`、`ComplianceFrame` 和相关消息字段。
- 不接入 FT sensor 闭环，不改变 FCI 占用规则、控制器插件名和已有 topic 名称。
- 1 kHz 路径继续满足 `EIGEN_RUNTIME_NO_MALLOC`。
- 工作区已有的 `control.yaml` 用户修改和 `controller.cpp` 编译修复必须保留。

---

## 文件结构

**Create:**

- `src/space_assembly_control/include/space_assembly_control/impedance_algorithm.h`：共享算法契约、配置和固定尺寸求解器。
- `src/space_assembly_control/include/space_assembly_control/classical_impedance_algorithm.h`：传统阻抗类声明。
- `src/space_assembly_control/include/space_assembly_control/se3_impedance_algorithm.h`：SE(3) 阻抗类声明。
- `src/space_assembly_control/src/classical_impedance_algorithm.cpp`：传统阻抗实现及中文阶段注释。
- `src/space_assembly_control/src/se3_impedance_algorithm.cpp`：SE(3) 阻抗实现及中文阶段注释。

**Modify:**

- `src/space_assembly_control/include/space_assembly_control/impedance_controller.h`：仅保留 reference、输入构造和算法工厂。
- `src/space_assembly_control/src/impedance_controller.cpp`：仅保留固定 desired-TCP 适配、输入构造和工厂。
- `src/space_assembly_control/CMakeLists.txt`：编译两个独立算法源文件。
- `src/space_assembly_control/include/space_assembly_control/controller*.h` 与对应 `.cpp`：删除 frame 配置/状态。
- `src/space_assembly_common/include/space_assembly_common/trajectory.h`、`src/space_assembly_common/src/trajectory.cpp`：统一前馈 wrench 字段名称。
- `src/space_assembly_msgs/msg/ReferenceTrajectoryPoint.msg`、`ControllerStatus.msg`、`ControllerDiagnostics.msg`：删除 frame 字段并固定语义。
- `src/space_assembly_bringup/launch/control.launch`：删除 `force_frame` 参数。
- README 和控制相关文档：删除旧启动方式，说明固定期望 attachment 轴。

---

### Task 1: 用测试锁定期望 attachment 轴适配行为

**Files:**
- Modify: `src/space_assembly_control/test/control_algorithm_test.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/impedance_controller.h`
- Modify: `src/space_assembly_control/src/impedance_controller.cpp`

**Interfaces:**
- Consumes: `math::ModelData`、`ImpedanceReference`、`ControllerType`。
- Produces:
  ```cpp
  bool buildImpedanceInput(
      const math::ModelData &model,
      const ImpedanceReference &reference,
      const math::Matrix6d &desired_tcp_stiffness,
      const math::Matrix6d &desired_tcp_damping,
      ControllerType controller_type,
      double dt,
      ImpedanceInput *output) noexcept;
  ```

- [ ] **Step 1: 写 classical 固定期望 TCP 轴的失败测试**

在 `control_algorithm_test.cpp` 中增加：

```cpp
TEST(ImpedanceInputBuilder, ClassicalRotatesDesiredTcpAxesIntoBase) {
  auto model = validInput().model;
  model.transform.topLeftCorner<3, 3>().setIdentity();

  control::ImpedanceReference reference;
  reference.desired_transform.setIdentity();
  constexpr double kHalfPi = 1.57079632679489661923;
  reference.desired_transform.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(kHalfPi, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  reference.feedforward_wrench_desired_tcp << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;

  control::math::Matrix6d stiffness = control::math::Matrix6d::Zero();
  stiffness.diagonal() << 10.0, 20.0, 30.0, 40.0, 50.0, 60.0;
  control::ImpedanceInput output;
  ASSERT_TRUE(control::buildImpedanceInput(
      model, reference, stiffness, stiffness,
      control::ControllerType::kClassicalImpedance, 0.001, &output));

  EXPECT_NEAR(output.native_stiffness(0, 0), 20.0, 1.0e-12);
  EXPECT_NEAR(output.native_stiffness(1, 1), 10.0, 1.0e-12);
  EXPECT_NEAR(output.native_stiffness(2, 2), 30.0, 1.0e-12);
  EXPECT_TRUE(output.native_feedforward_wrench.isApprox(
      (control::math::Vector6d() << -2.0, 1.0, 3.0, -5.0, 4.0, 6.0)
          .finished(),
      1.0e-12));
}
```

- [ ] **Step 2: 写 SE(3) 固定期望 TCP 轴的失败测试**

```cpp
TEST(ImpedanceInputBuilder, Se3RotatesDesiredTcpAxesIntoCurrentBody) {
  auto model = validInput().model;
  constexpr double kHalfPi = 1.57079632679489661923;
  model.transform.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(kHalfPi, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  control::ImpedanceReference reference;
  reference.desired_transform.setIdentity();
  reference.feedforward_wrench_desired_tcp << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;

  control::math::Matrix6d stiffness = control::math::Matrix6d::Zero();
  stiffness.diagonal() << 10.0, 20.0, 30.0, 40.0, 50.0, 60.0;
  control::ImpedanceInput output;
  ASSERT_TRUE(control::buildImpedanceInput(
      model, reference, stiffness, stiffness,
      control::ControllerType::kSe3Impedance, 0.001, &output));

  EXPECT_NEAR(output.native_stiffness(0, 0), 20.0, 1.0e-12);
  EXPECT_NEAR(output.native_stiffness(1, 1), 10.0, 1.0e-12);
  EXPECT_TRUE(output.native_feedforward_wrench.isApprox(
      (control::math::Vector6d() << 2.0, -1.0, 3.0, 5.0, -4.0, 6.0)
          .finished(),
      1.0e-12));
}
```

- [ ] **Step 3: 运行测试并确认 RED**

Run:

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin run_tests space_assembly_control'
```

Expected: 编译失败，指出 `feedforward_wrench_desired_tcp` 或新的 `buildImpedanceInput` 签名尚不存在。

- [ ] **Step 4: 实现最小固定 frame 输入构造**

将 `ImpedanceReference` 字段改为：

```cpp
math::Vector6d feedforward_wrench_desired_tcp = math::Vector6d::Zero();
```

删除 `ComplianceFrameInput/Output/Adapter`，在 `buildImpedanceInput()` 中用固定尺寸旋转块适配：

```cpp
const Eigen::Matrix3d current_rotation =
    model.transform.topLeftCorner<3, 3>();
const Eigen::Matrix3d desired_rotation =
    reference.desired_transform.topLeftCorner<3, 3>();

Eigen::Matrix3d native_rotation;
switch (controller_type) {
case ControllerType::kClassicalImpedance:
  native_rotation = desired_rotation;
  break;
case ControllerType::kSe3Impedance:
  native_rotation = current_rotation.transpose() * desired_rotation;
  break;
default:
  return false;
}

math::Matrix6d task_rotation = math::Matrix6d::Zero();
task_rotation.topLeftCorner<3, 3>() = native_rotation;
task_rotation.bottomRightCorner<3, 3>() = native_rotation;
candidate.native_stiffness =
    task_rotation * desired_tcp_stiffness * task_rotation.transpose();
candidate.native_damping =
    task_rotation * desired_tcp_damping * task_rotation.transpose();
candidate.native_feedforward_wrench =
    task_rotation * reference.feedforward_wrench_desired_tcp;
```

沿用现有旋转矩阵合法性和有限值检查。

- [ ] **Step 5: 运行测试并确认 GREEN**

Run:

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin build space_assembly_control --no-deps && catkin run_tests space_assembly_control && catkin_test_results'
```

Expected: `control_algorithm_test` 全部通过，0 failures。

- [ ] **Step 6: 提交该任务**

```bash
git add src/space_assembly_control/include/space_assembly_control/impedance_controller.h \
        src/space_assembly_control/src/impedance_controller.cpp \
        src/space_assembly_control/test/control_algorithm_test.cpp
git commit -m "refactor: fix impedance parameters to desired tcp axes"
```

---

### Task 2: 拆分传统阻抗与 SE(3) 阻抗算法文件

**Files:**
- Create: `src/space_assembly_control/include/space_assembly_control/impedance_algorithm.h`
- Create: `src/space_assembly_control/include/space_assembly_control/classical_impedance_algorithm.h`
- Create: `src/space_assembly_control/include/space_assembly_control/se3_impedance_algorithm.h`
- Create: `src/space_assembly_control/src/classical_impedance_algorithm.cpp`
- Create: `src/space_assembly_control/src/se3_impedance_algorithm.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/impedance_controller.h`
- Modify: `src/space_assembly_control/src/impedance_controller.cpp`
- Modify: `src/space_assembly_control/CMakeLists.txt`
- Modify: `src/space_assembly_control/test/control_algorithm_test.cpp`

**Interfaces:**
- Consumes: Task 1 的 `ImpedanceInput/Output` 与固定 desired-TCP 输入构造。
- Produces:
  ```cpp
  class ClassicalImpedanceAlgorithm final : public ImpedanceAlgorithm;
  class Se3ImpedanceAlgorithm final : public ImpedanceAlgorithm;
  std::unique_ptr<ImpedanceAlgorithm>
  makeImpedanceAlgorithm(const AlgorithmProfile &, std::string *);
  ```

- [ ] **Step 1: 先把测试 include 改成独立算法头并确认 RED**

```cpp
#include <space_assembly_control/classical_impedance_algorithm.h>
#include <space_assembly_control/impedance_controller.h>
#include <space_assembly_control/se3_impedance_algorithm.h>
```

Run:

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin run_tests space_assembly_control'
```

Expected: 找不到两个新算法头文件。

- [ ] **Step 2: 提取共享算法契约**

将以下内容从当前拼接头移到 `impedance_algorithm.h`，定义保持不变：

```text
math::Vector6d/Matrix6d/Matrix6x7d aliases
ControllerType
fixed_size_solver_checks::solvePositiveDefinite()
ImpedanceInput
ImpedanceOutput
ImpedanceAlgorithm
NullspaceParameters
ClassicalAlgorithmConfig
Se3AlgorithmConfig
```

所有 public 类型补中文 Doxygen，说明输入输出坐标由 input builder 适配为算法原生坐标。

- [ ] **Step 3: 提取传统阻抗算法并恢复连续注释**

把当前 `impedance_controller.cpp` 中 classical constructor、`type()`、`reset()`、`update()` 原样迁入 `classical_impedance_algorithm.cpp`。参考历史版本：

```bash
git show 93d4806:src/space_assembly_control/src/classical_impedance_algorithm.cpp
```

恢复阶段注释，但保留当前重构后公式、严格输入检查、固定尺寸 LDLT 和 no-malloc 行为。不要把计算阶段拆成额外 helper。

- [ ] **Step 4: 提取 SE(3) 阻抗算法并恢复连续注释**

把当前 SE(3) constructor、`type()`、`reset()`、`update()` 原样迁入 `se3_impedance_algorithm.cpp`。参考：

```bash
git show 93d4806:src/space_assembly_control/src/se3_impedance_algorithm.cpp
```

恢复 11 个阶段的中文注释，不修改 `logTransform/dexp`、操作空间动力学、零空间和前馈项公式。

- [ ] **Step 5: 收窄 impedance_controller 并更新 CMake**

`impedance_controller.h/.cpp` 只保留：

```text
ImpedanceReference
buildImpedanceInput()
makeImpedanceAlgorithm()
```

在 library source 中加入：

```cmake
src/classical_impedance_algorithm.cpp
src/se3_impedance_algorithm.cpp
```

- [ ] **Step 6: 运行算法与 no-malloc 回归**

Run:

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin build space_assembly_control --no-deps && catkin run_tests space_assembly_control && catkin_test_results'
```

Expected: 所有原有算法、非法输入、Jdot 边界和 10000-cycle no-malloc 测试通过。

- [ ] **Step 7: 提交该任务**

```bash
git add src/space_assembly_control/CMakeLists.txt \
        src/space_assembly_control/include/space_assembly_control/impedance_algorithm.h \
        src/space_assembly_control/include/space_assembly_control/classical_impedance_algorithm.h \
        src/space_assembly_control/include/space_assembly_control/se3_impedance_algorithm.h \
        src/space_assembly_control/include/space_assembly_control/impedance_controller.h \
        src/space_assembly_control/src/classical_impedance_algorithm.cpp \
        src/space_assembly_control/src/se3_impedance_algorithm.cpp \
        src/space_assembly_control/src/impedance_controller.cpp \
        src/space_assembly_control/test/control_algorithm_test.cpp
git commit -m "refactor: split impedance algorithm implementations"
```

---

### Task 3: 删除 controller 配置和运行时中的 force frame 链路

**Files:**
- Modify: `src/space_assembly_control/include/space_assembly_control/controller_configuration.h`
- Modify: `src/space_assembly_control/src/controller_configuration.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller.h`
- Modify: `src/space_assembly_control/src/controller.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller_runtime.h`
- Modify: `src/space_assembly_control/src/controller_runtime.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller_safety.h`
- Modify: `src/space_assembly_control/src/controller_safety.cpp`
- Modify: `src/space_assembly_bringup/launch/control.launch`

**Interfaces:**
- Consumes: Task 1 的 `buildImpedanceInput(..., ControllerType, ...)`。
- Produces: 只通过 controller namespace leaf 选择算法的启动链路。

- [ ] **Step 1: 先删除调用端的 force_frame 并确认 RED**

在 `controller.cpp` 中删除 `candidate_force_frame` 参数读取，改为：

```cpp
if (!loadControllerConfiguration(controller_config_nh, safety_config_nh,
                                 &candidate_configuration, &detail)) {
  // 保留现有错误日志和返回逻辑。
}
```

Run:

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin build space_assembly_control --no-deps'
```

Expected: `loadControllerConfiguration` 参数数量不匹配。

- [ ] **Step 2: 收窄配置解析接口**

三个接口删除 `const std::string &force_frame`：

```cpp
bool parseControllerConfiguration(
    const XmlRpc::XmlRpcValue &, const XmlRpc::XmlRpcValue &,
    const std::string &controller_leaf, const XmlRpc::XmlRpcValue *filters,
    ResolvedControllerConfiguration *, std::string *);

bool parseControlRootConfiguration(
    const XmlRpc::XmlRpcValue &, const XmlRpc::XmlRpcValue &,
    const std::string &controller_leaf,
    ResolvedControllerConfiguration *, std::string *);

bool loadControllerConfiguration(
    const ros::NodeHandle &, const ros::NodeHandle &,
    ResolvedControllerConfiguration *, std::string *);
```

删除 `ResolvedControllerConfiguration::compliance_frame` 和 base/tool 校验。

- [ ] **Step 3: 删除 controller/runtime frame 状态**

- 删除 `Controller::frame_adapter_`。
- `computeImpedanceCommand()` 直接传入 `impedance_algorithm_->type()`。
- `ControllerIdentity` 只保留 `controller_type`。
- 删除 runtime 对 `ComplianceFrame` 的 static_assert、有效性校验、status/diagnostics 字段赋值。
- 将内部前馈字段统一重命名为 `feedforward_wrench_desired_tcp`。

- [ ] **Step 4: 删除 launch 参数**

`control.launch` 删除：

```xml
<arg name="force_frame" ... />
<arg name="validated_force_frame" ... />
<param name="space_assembly_controller/force_frame" ... />
```

保留 `controller` 的严格 `classical|se3` 校验。

- [ ] **Step 5: 构建并检查 launch 参数**

Run:

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin build space_assembly_control space_assembly_bringup --no-deps && source devel/setup.bash && roslaunch --dump-params space_assembly_bringup control.launch controller:=se3 start_planner:=false'
```

Expected: 构建成功；dump 中不存在 `force_frame`，controller 配置仍加载成功。

- [ ] **Step 6: 静态检查并提交**

Run:

```bash
rg -n "force_frame|ComplianceFrame|compliance_frame" \
  src/space_assembly_control src/space_assembly_bringup/launch/control.launch
```

Expected: 无匹配。

```bash
git add src/space_assembly_control src/space_assembly_bringup/launch/control.launch
git commit -m "refactor: remove selectable compliance frame"
```

---

### Task 4: 精简消息并统一前馈 wrench 名称

**Files:**
- Modify: `src/space_assembly_msgs/msg/ReferenceTrajectoryPoint.msg`
- Modify: `src/space_assembly_msgs/msg/ControllerStatus.msg`
- Modify: `src/space_assembly_msgs/msg/ControllerDiagnostics.msg`
- Modify: `src/space_assembly_common/include/space_assembly_common/trajectory.h`
- Modify: `src/space_assembly_common/src/trajectory.cpp`
- Modify: `src/space_assembly_common/test/reference_trajectory_sampler_test.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller_safety.h`
- Modify: `src/space_assembly_control/src/controller_safety.cpp`
- Modify: `src/space_assembly_control/src/controller_runtime.cpp`

**Interfaces:**
- Produces: `feedforward_wrench_desired_tcp` 作为 common/control/status 唯一字段名。

- [ ] **Step 1: 先修改 common sampler 测试并确认 RED**

将测试字段和测试名称改为：

```cpp
TEST(ReferenceTrajectorySampler,
     InterpolatesDesiredTcpFeedforwardWrenchWhenBothPointsProvideIt) {
  // 保留现有测试数据和期望值。
  EXPECT_NEAR(sample.feedforward_wrench_desired_tcp[0], 4.0, 1.0e-12);
}
```

其余两个测试分别改成 `SelectsAvailableDesiredTcpWrench...` 和 `ReturnsZeroWhenNoDesiredTcpWrench...`。

Run:

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin run_tests space_assembly_common'
```

Expected: `TrajectorySample` 尚无 `feedforward_wrench_desired_tcp`。

- [ ] **Step 2: 重命名 common/control 内部字段**

全链路使用：

```cpp
feedforward_wrench_desired_tcp
```

更新 sampler 插值、controller safety finite check、hold endpoint 清零、runtime trajectory 选择和 status 发布。

- [ ] **Step 3: 精简 ROS 消息**

`ControllerStatus.msg` 删除四个 frame 常量和两个 frame 字段，保留：

```text
uint8 CONTROLLER_TYPE_CLASSICAL_IMPEDANCE=0
uint8 CONTROLLER_TYPE_SE3_IMPEDANCE=1
uint8 controller_type
float64[6] feedforward_wrench_desired_tcp
```

`ControllerDiagnostics.msg` 同样删除 frame 常量和字段。`ReferenceTrajectoryPoint.msg` 将 wrench 注释固定为：

```text
# 可选前馈命令，表达在该点期望 attachment 坐标轴，顺序为 [force, torque]。
# 执行器符号约定为 +J^T F；它是命令数据，不是 FT 测量值。
```

- [ ] **Step 4: 构建消息依赖链并运行测试**

Run:

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin build space_assembly_msgs space_assembly_common space_assembly_control && catkin run_tests space_assembly_common space_assembly_control && catkin_test_results'
```

Expected: 消息重新生成；common/control 测试 0 failures。

- [ ] **Step 5: 静态检查并提交**

```bash
rg -n "feedforward_wrench_compliance_frame|COMPLIANCE_FRAME_|ERROR_FRAME_|compliance_frame|error_frame" \
  src/space_assembly_msgs src/space_assembly_common src/space_assembly_control
```

Expected: 无匹配。

```bash
git add src/space_assembly_msgs src/space_assembly_common src/space_assembly_control
git commit -m "refactor: fix feedforward wrench frame semantics"
```

---

### Task 5: 更新配置注释、README 和控制文档

**Files:**
- Modify: `src/space_assembly_bringup/config/control.yaml`
- Modify: `README.md`
- Modify: `src/space_assembly_control/README.md`
- Modify: `docs/architecture.md`
- Modify: `docs/debugging.md`
- Modify: `docs/ft_sensor_calibration.md`
- Modify: `docs/remote_ssh_devcontainer.md`

**Interfaces:**
- Consumes: 固定期望 attachment 轴语义和新的启动接口。
- Produces: 与代码一致的用户说明，不再出现 base/tool 选择。

- [ ] **Step 1: 更新 control.yaml 注释且保留数值**

在控制器参数说明中明确：

```yaml
# 阻抗参数坐标说明：
# - stiffness/damping 六维顺序为 [x, y, z, rx, ry, rz]。
# - 参数轴固定在轨迹当前期望 attachment 坐标系。
# - classical 内部转换到 base/world；se3 内部转换到当前 TCP body。
# - 两种转换只属于算法实现，不是用户可选的控制模式。
```

编辑前后用 `git diff --word-diff` 确认所有数值保持用户当前版本。

- [ ] **Step 2: 更新正式启动命令**

README 只保留：

```bash
tools/start_control_stack.sh controller:=classical
tools/start_control_stack.sh controller:=se3
```

删除所有 `force_frame:=...` 示例和切换说明。

- [ ] **Step 3: 更新架构和调试语义**

- `architecture.md` 解释固定期望 attachment 轴及两种算法内部坐标。
- `debugging.md` 删除四组合启动矩阵和 status frame 字段说明。
- `ft_sensor_calibration.md` 明确前馈 wrench 与 FT contact wrench 相互独立。
- `remote_ssh_devcontainer.md` 更新 launch dump 命令。

- [ ] **Step 4: 静态扫描**

Run:

```bash
rg -n "force_frame|ComplianceFrame|compliance_frame|error_frame|feedforward_wrench_compliance_frame" \
  README.md docs src tools --glob '!docs/problems.md' --glob '!docs/superpowers/specs/*' --glob '!docs/superpowers/plans/*'
```

Expected: 无匹配。`docs/problems.md` 作为历史日志不批量改写。

- [ ] **Step 5: 文档检查并提交**

```bash
git diff --check
git add README.md docs src/space_assembly_bringup/config/control.yaml \
        src/space_assembly_control/README.md
git commit -m "docs: document fixed desired tcp compliance axes"
```

---

### Task 6: 全量验证和最终审查

**Files:**
- Verify only; 只在发现回归时修改对应任务文件。

**Interfaces:**
- Consumes: 前五个任务的完整变更。
- Produces: 可构建、可启动、无旧 frame 接口的六包工作区。

- [ ] **Step 1: 全量构建**

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin build'
```

Expected: 6/6 packages succeeded，无编译错误。

- [ ] **Step 2: 全量测试**

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && catkin run_tests && catkin_test_results'
```

Expected: 所有测试通过，0 failures。

- [ ] **Step 3: launch 静态检查**

```bash
docker exec space_assembly_real_dev bash -lc \
  'cd /home/developer/catkin_ws && source devel/setup.bash && \
   roslaunch --dump-params space_assembly_bringup control.launch controller:=classical start_planner:=false >/tmp/classical_params.yaml && \
   roslaunch --dump-params space_assembly_bringup control.launch controller:=se3 start_planner:=false >/tmp/se3_params.yaml && \
   ! grep -q force_frame /tmp/classical_params.yaml && \
   ! grep -q force_frame /tmp/se3_params.yaml'
```

Expected: 两种算法配置均可解析，dump 中无 `force_frame`。

- [ ] **Step 4: 检查变更范围和工作区用户修改**

```bash
git diff --check
git status --short
git diff -- src/space_assembly_bringup/config/control.yaml
```

Expected: 没有 whitespace 错误；`control.yaml` 的用户数值修改仍然存在且未被重写。

- [ ] **Step 5: 真机回归清单（不在自动执行中运行）**

按以下顺序分别测试，禁止同时加载两个 controller：

```bash
tools/start_hardware.sh
tools/start_control_stack.sh controller:=classical
tools/send_hold_command.sh
tools/send_trajectory_command.sh
```

停止 control stack 后再测试：

```bash
tools/start_control_stack.sh controller:=se3
tools/send_hold_command.sh
tools/send_trajectory_command.sh
```

验收：hold 与重构前一致；轨迹方向正确；无新增持续振荡；`torque_rate_saturated` 不因本次重构显著增加。
