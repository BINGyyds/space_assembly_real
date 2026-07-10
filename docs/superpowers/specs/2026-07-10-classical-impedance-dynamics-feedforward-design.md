# 传统阻抗动力学前馈设计

## 目标

为传统笛卡尔阻抗控制器增加操作空间动力学前馈，同时保持现有笛卡尔刚度和阻尼的物理意义及单位不变。

## 控制律

传统阻抗控制器按照下式计算任务力矩：

\[
\tau_{task}=J^T\left[\Lambda(q)(\ddot{x}_d-\dot{J}\dot{q})+K e+D\dot{e}+sF_{ff}\right]
\]

最终关节力矩为：

\[
\tau=\tau_{task}+C(q,\dot{q})+\tau_{null}
\]

操作空间惯量为：

\[
\Lambda(q)=\left(JM^{-1}J^T+\lambda I\right)^{-1}
\]

现有参数继续保持以下含义：

- 平移刚度：单位为 N/m。
- 旋转刚度：单位为 N*m/rad。
- 平移阻尼：单位为 N*s/m。
- 旋转阻尼：单位为 N*m*s/rad。
- `pseudoinverse_damping`：对 `J M^-1 J^T` 施加的正则化系数。
- `wrench_feedforward_scale`：只用于缩放显式给定的任务前馈 wrench。

本次实现不把刚度和阻尼改成归一化的加速度 PD 增益。

## 坐标语义

传统阻抗控制器继续使用按 `[linear, angular]` 排列的 world/base 几何量。

- 位姿误差表达在 world/base frame。
- 当前几何 twist 为 world/base frame 下的 `J * dq`。
- 期望 body twist 只通过旋转矩阵转换为 world geometric twist，不引入 screw twist 的平移耦合项。
- 期望 body acceleration 按照下式转换：

\[
\ddot p_W=R_{WB}(a_B+\omega_B\times v_B)
\]

\[
\dot\omega_W=R_{WB}\alpha_B
\]

该转换与 planner 当前使用的约定一致：

\[
a_B=R_{WB}^T\ddot p_W-\omega_B\times v_B
\]

## Jacobian 导数

`ClassicalImpedanceAlgorithm` 在对象内部维护估计 world geometric Jacobian 导数所需的历史状态：

```text
raw_Jdot = (J_current - J_previous) / dt
alpha = 1 - exp(-2*pi*cutoff_hz*dt)
filtered_Jdot = alpha*raw_Jdot + (1-alpha)*previous_filtered_Jdot
```

具体规则如下：

- `reset()` 后的第一个控制周期使用 `Jdot=0`。
- 当 `dt <= 1e-9` 时不执行数值差分。
- `jacobian_dot_filter_cutoff_hz > 0` 时启用一阶低通滤波。
- `jacobian_dot_filter_cutoff_hz <= 0` 时关闭 Jacobian 导数补偿，并将滤波状态清零。
- 现有 `jacobian_dot_filter_cutoff_hz` 参数由传统阻抗和 SE(3) 阻抗共用。

## 动力学与负载处理

- 使用 `FrankaModelHandle::getMass()` 返回的真实 Franka 质量矩阵构造 `Lambda`。
- 通过 `/franka_control/set_load` 配置的末端负载会影响控制器使用的质量矩阵和 Coriolis 向量。
- Coriolis 补偿只在外部控制器中叠加一次。
- 重力和电机摩擦继续由 Franka Control 内部补偿，外部控制器不重复添加。
- FT sensor 动态惯性残差补偿不属于本次改动范围。
- 实测接触 wrench 反馈继续默认关闭，本次不改变它的含义和符号。

删除 `ClassicalImpedanceParameters` 和 `classical_impedance.yaml` 中具有误导性的 `apparent_inertia`。传统阻抗使用随构型变化的真实操作空间惯量 `Lambda(q)`，SE(3) 阻抗继续保留可调的虚拟表观惯量。

## 代码改动

### `space_assembly_common`

在 `transformations.h/.cpp` 中新增 `worldGeometricAccelerationFromBody()`：

- 输入期望位姿、body twist 和 body acceleration。
- 输出 world/base frame 下的几何加速度。
- 输出顺序保持为 `[linear acceleration, angular acceleration]`。

### `space_assembly_control`

- 在 `ClassicalImpedanceParameters` 中增加 `jacobian_dot_filter_cutoff_hz`。
- 在 `ClassicalImpedanceAlgorithm` 中增加上一周期 Jacobian、滤波后的 Jacobian 导数和初始化状态。
- 在 `reset()` 中清空 Jacobian 导数状态。
- 在 `update()` 中按照固定顺序计算期望 world acceleration、滤波后的 `Jdot*qdot`、操作空间惯量、惯性前馈 wrench、阻抗 wrench、任务力矩、零空间力矩和最终关节力矩。
- 将 `Jdot*qdot` 写入现有 `ClassicalImpedanceOutput::jacobian_dot_q_dot`，供 diagnostics 使用。
- 将 `jacobian_dot_filter_cutoff_hz` 同时写入传统阻抗和 SE(3) 阻抗参数对象。
- `apparent_inertia` 只读取到 SE(3) 阻抗参数对象，不再进入传统阻抗参数对象。

### `space_assembly_bringup`

- 从 `classical_impedance.yaml` 删除 `apparent_inertia`。
- 在 `classical_impedance.yaml` 增加 `jacobian_dot_filter_cutoff_hz: 10.0`。
- 现有 stiffness、damping、wrench、nullspace 和 safety 参数保持不变。

## 异常与数值处理

- 继续使用阻尼操作空间逆，减小奇异构型附近的数值放大。
- 当 `dt <= 1e-9` 时跳过 Jacobian 数值差分。
- 算法输出出现 NaN 或 Inf 时，继续由现有 `Controller` fallback 切换到关节保持。
- 不在 1 kHz `update()` 路径中增加 ROS 操作、日志输出或动态内存分配。

## 测试

1. 验证 body acceleration 转换后能够恢复已知的 world 线加速度和角加速度。
2. 在单位质量矩阵、单位 Jacobian、零误差和非零期望加速度条件下，传统阻抗输出应等于惯性前馈力矩与 Coriolis 之和。
3. 连续两个周期改变 Jacobian 后，输出中应包含预期的 `-Lambda*Jdot*qdot` 补偿项。
4. 静止且零误差时，传统阻抗输出仍应只有 Coriolis。
5. 现有 twist frame、SE(3) 阻抗和力矩限幅测试继续通过。
6. `catkin build space_assembly_common space_assembly_control space_assembly_bringup` 构建成功。

## 真机验证

第一次真机测试使用以下条件：

- 只执行 10 mm 单轴轨迹。
- 轨迹时长不少于 8 s。
- 关闭 external wrench feedback。
- 打开 controller diagnostics。
- 不在同一次实验中同时调整 stiffness、damping 和动力学前馈实现。

重点比较以下数据：

```text
desired/current twist
Jdot*qdot
task torque
pre-limit torque
commanded torque
tracking error
torque-rate saturation
```

确认惯性前馈实现稳定后，再单独调整传统阻抗刚度和阻尼参数。

