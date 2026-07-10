# 传统阻抗动力学前馈实施计划

> **执行要求：** 实施时必须使用 `superpowers:test-driven-development`，每项行为先写失败测试，再编写最小实现。

**目标：** 在不改变传统阻抗刚度和阻尼物理单位的前提下，加入 `Lambda*(xdd_d-Jdot*dq)` 操作空间动力学前馈。

**架构：** `space_assembly_common` 负责 body/world 几何加速度转换；`ClassicalImpedanceAlgorithm` 内部维护 Jacobian 差分滤波状态并计算操作空间惯性前馈；`Controller` 只负责读取和传递参数。SE(3) 控制律、topic 和消息接口保持不变。

**技术栈：** C++17、Eigen、ROS Noetic、franka_ros、GoogleTest、catkin。

## 全局约束

- 保持 stiffness 单位为 N/m 和 N*m/rad。
- 保持 damping 单位为 N*s/m 和 N*m*s/rad。
- 不向 1 kHz update 添加 ROS 调用、日志或动态分配。
- 重力和摩擦继续由 Franka Control 补偿。
- Coriolis 在外部控制器中只叠加一次。
- external wrench feedback 继续默认关闭。

---

### 任务 1：增加几何加速度坐标转换

**文件：**
- 修改：`src/space_assembly_common/include/space_assembly_common/transformations.h`
- 修改：`src/space_assembly_common/src/transformations.cpp`
- 修改：`src/space_assembly_common/test/geometry_test.cpp`

**接口：**

```cpp
lie_group::Vector6d worldGeometricAccelerationFromBody(
    const Eigen::Matrix4d& transform_world_body,
    const lie_group::Vector6d& body_twist,
    const lie_group::Vector6d& body_acceleration);
```

- [ ] 增加失败测试。构造已知旋转矩阵、body 线速度、角速度和 body acceleration，验证：

```cpp
const Eigen::Vector3d expected_linear =
    rotation * (body_acceleration.head<3>() +
                body_twist.tail<3>().cross(body_twist.head<3>()));
const Eigen::Vector3d expected_angular =
    rotation * body_acceleration.tail<3>();
```

- [ ] 运行 `catkin build space_assembly_common --no-deps --catkin-make-args run_tests`，确认测试因函数不存在而失败。
- [ ] 在头文件增加中文 Doxygen 声明，在 `.cpp` 中实现旋转和对流项转换。
- [ ] 再次运行 common 测试并确认通过。

### 任务 2：为传统阻抗加入 Jacobian 导数状态和惯性前馈

**文件：**
- 修改：`src/space_assembly_control/include/space_assembly_control/classical_impedance_algorithm.h`
- 修改：`src/space_assembly_control/src/classical_impedance_algorithm.cpp`
- 修改：`src/space_assembly_control/test/control_algorithm_test.cpp`

**接口变化：**

```cpp
struct ClassicalImpedanceParameters {
  math::Matrix6d stiffness;
  math::Matrix6d damping;
  double jacobian_dot_filter_cutoff_hz = 10.0;
  // 其余参数不变
};
```

算法对象增加：

```cpp
math::Matrix6x7d previous_jacobian_;
math::Matrix6x7d filtered_jacobian_dot_;
bool has_previous_jacobian_ = false;
```

- [ ] 增加失败测试 `DesiredAccelerationProducesOperationalSpaceFeedforward`。使用 `M=I`、`J=[I6 0]`、零误差、零 K/D、非零期望 body acceleration，期望前六个关节力矩等于期望 world acceleration，且第七轴为零。
- [ ] 增加失败测试 `JacobianDerivativeCompensatesTcpAcceleration`。第一个周期缓存单位 Jacobian；第二周期令 `J(0,0)=2`、`dq[0]=1`、`dt=1`、cutoff 足够高、目标加速度为零，验证输出 `jacobian_dot_q_dot[0]` 和对应负任务力矩。
- [ ] 运行 `catkin build space_assembly_control --no-deps --catkin-make-args run_tests`，确认新增测试失败。
- [ ] 修改 `reset()`，清空上一周期 Jacobian 和滤波状态。
- [ ] 在 `update()` 中按照以下顺序实现：期望 world acceleration、Jdot 滤波、质量矩阵求逆、Lambda、惯性前馈 wrench、阻抗 wrench、wrench feedforward、任务力矩、零空间力矩、Coriolis 合成。
- [ ] 保持 `output.tau_task` 不包含零空间力矩，但包含任务惯性前馈和 Coriolis 之前的 `J^T` 任务项；最终 `output.torque` 只叠加一次 Coriolis。
- [ ] 运行 control 测试，确认新增测试和原测试全部通过。

### 任务 3：整理参数与配置

**文件：**
- 修改：`src/space_assembly_control/src/controller.cpp`
- 修改：`src/space_assembly_bringup/config/classical_impedance.yaml`
- 检查：`src/space_assembly_bringup/config/se3_impedance.yaml`

**参数行为：**

- `jacobian_dot_filter_cutoff_hz` 同时写入 classical 和 SE(3) 参数。
- `apparent_inertia` 只写入 SE(3) 参数。
- traditional stiffness、damping、nullspace、wrench 和 error clip 值不变。

- [ ] 修改参数结构前运行现有构建，记录基线。
- [ ] 删除 `ClassicalImpedanceParameters::apparent_inertia` 赋值。
- [ ] 将已读取的 `jacobian_dot_filter_cutoff_hz` 写入 classical 参数对象。
- [ ] 从 `classical_impedance.yaml` 删除 `apparent_inertia`，增加 `jacobian_dot_filter_cutoff_hz: 10.0` 和中文注释。
- [ ] 使用 `roslaunch --dump-params space_assembly_bringup control_stack.launch start_controller:=false start_planner:=false` 检查参数树。

### 任务 4：完整回归与静态检查

**文件：**
- 检查本计划涉及的全部文件。

- [ ] 运行：

```bash
catkin build space_assembly_common space_assembly_control space_assembly_bringup
catkin test space_assembly_common space_assembly_control
catkin_test_results
```

- [ ] 运行静态检查：

```bash
rg -n "apparent_inertia" \
  src/space_assembly_control/include/space_assembly_control/classical_impedance_algorithm.h \
  src/space_assembly_bringup/config/classical_impedance.yaml
git diff --check
```

- [ ] 确认 diagnostics 中 classical 的 `jacobian_dot_q_dot` 不再始终为零。
- [ ] 确认零误差静止测试仍只输出 Coriolis。
- [ ] 不在无真机环境中宣称真机跟踪效果已经改善。

## 真机验收

完成构建后，使用 10 mm 单轴、至少 8 s 的轨迹，保持 external wrench feedback 关闭并打开 diagnostics。对比改动前后的 RMS/峰值误差、任务力矩、`Jdot*qdot`、限幅前后力矩和 `torque_rate_saturated`；确认无新增振荡后再调整 K/D。

