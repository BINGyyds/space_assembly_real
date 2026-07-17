# 基于 SE(3)-se(3) 映射的导纳外环与关节位置内环设计

## 1. 目标与边界

新增一个独立的 `ros_control` 关节位置控制器插件，将补偿后的末端接触 wrench 转换为相对名义 TCP 轨迹的柔顺位姿偏移，再通过微分逆运动学生成连续关节位置参考。控制链路为：

```text
ReferenceTrajectory + contact wrench
  -> SE(3) 导纳虚拟动力学
  -> admitted attachment pose/twist
  -> body-frame differential IK
  -> joint reference limiter
  -> PositionJointInterface
  -> franka_control realtime loop
  -> Franka FCI
```

本方案同时支持固定名义位姿和移动名义轨迹。`franka_control` 仍是正常实验中唯一的 FCI 客户端；新控制器只是由 `controller_manager` 加载到该实时循环中的插件，不创建 `franka::Robot`。

现有 classical/SE(3) 力矩阻抗插件保留，启动时只能在力矩阻抗和位置导纳之间选择一种控制器，不能同时声明同一组关节资源。

## 2. 坐标系和状态定义

所有业务位姿使用 `attachment` TCP：

```text
T_O_attachment = T_O_EE * T_EE_attachment
```

定义：

- \(\{D\}\)：planner 当前给出的名义期望 attachment frame；
- \(\{A\}\)：导纳外环生成的虚拟 attachment frame；
- \(\{B\}\)：机器人实际 attachment frame；
- \(T_D,T_A,T_B\)：三者在机器人 base frame 下的位姿。

导纳偏移定义为名义期望到虚拟期望的右乘偏移：

\[
E=T_D^{-1}T_A,\qquad
\lambda=\operatorname{Log}(E)^\vee,\qquad
T_A=T_D\operatorname{Exp}(\widehat\lambda)
\]

六维顺序统一为 `[x, y, z, rx, ry, rz]`。虚拟惯量、阻尼、刚度、方向选择和 wrench 限值均沿当前名义期望 frame \(\{D\}\) 的轴定义。这样作业轴由 planner 目标决定，不会随实际 TCP 的接触抖动旋转。

FT contact publisher 输出的 wrench 表达在当前实际 attachment frame \(\{B\}\)。控制器每周期计算：

\[
T_{DB}=T_D^{-1}T_B,\qquad
F_D=\operatorname{Ad}_{T_{DB}}^{-T}F_B
\]

先统一测量符号并减去静态零点/期望力和轨迹点期望力，再形成导纳输入：

\[
F_{in}=S\,\operatorname{DZ}\!\left(
\rho(t)\left(W_{sign}F_D-F_{ref,config}-F_{ref,traj}\right)
\right)
\]

其中 \(S\) 为方向选择对角阵，\(W_{sign}\) 为可配置的逐轴符号，\(\rho(t)\) 为 wrench 新鲜度缩放。符号只作用于测量值，不作用于期望力。死区和绝对值限幅在坐标变换后、进入导纳方程前执行。

## 3. 导纳动力学

控制器提供两种启动期不可变模式，共用相同输入、状态、积分和限幅接口。

### 3.1 simplified 模式

\[
A\ddot\lambda+D\dot\lambda+K\lambda=F_{in}
\]

其中 \(A,D,K\) 为正对角矩阵。该模式用于首轮真机验证坐标、符号、死区、积分和 IK 链路，默认启用。

### 3.2 commutative 模式

完整模式沿用 SE(3)-se(3) commutative mapping：

\[
A_\lambda=\mathrm{dexp}_\lambda^T A\mathrm{dexp}_\lambda
\]

\[
D_\lambda=\mathrm{dexp}_\lambda^T
\left(D\mathrm{dexp}_\lambda+A\dot{\mathrm{dexp}}_\lambda\right)
\]

\[
\gamma=\mathrm{dexp}_\lambda^T F_{in}
\]

\[
A_\lambda\ddot\lambda+D_\lambda\dot\lambda+K\lambda=\gamma
\]

固定尺寸 `LDLT` 用于求解加速度。矩阵非有限、非正定或残差检查失败时，本周期不更新导纳状态并发布告警；不会因为单次求解失败立即停止插件。

### 3.3 数值积分和状态限制

采用半隐式欧拉：

\[
\dot\lambda_{k+1}=\dot\lambda_k+\Delta t\ddot\lambda_k
\]

\[
\lambda_{k+1}=\lambda_k+\Delta t\dot\lambda_{k+1}
\]

多毫秒控制周期按 `integration_max_step` 分成多个不超过 1 ms 的子步。过长或无效周期只冻结一个周期并计数，不触发类似 `FAULT_INVALID_PERIOD` 的硬停止。

每个子步依次限制：

1. `lambda_acceleration_limit`；
2. `lambda_velocity_limit`；
3. `lambda_position_limit`；
4. 到达位置边界且速度继续朝边界外侧时，将该方向速度置零；
5. 有限值检查。

## 4. 移动名义轨迹与重基准

控制器复用 `space_assembly_common::reference_trajectory::sample()`，从 `/space_assembly/control/trajectory` 得到 \(T_D,V_D^D,\dot V_D^D\)。无轨迹时捕获当前实际 attachment 位姿作为固定名义目标，允许在 HOLD 状态做手动导纳。

虚拟期望 body twist 为：

\[
V_A^A=\operatorname{Ad}_{E^{-1}}V_D^D
+\mathrm{dexp}_{-\lambda}\dot\lambda
\]

新轨迹抢占时不直接清零导纳偏移。为保持 \(T_A\) 连续，以旧虚拟位姿重基准：

\[
\lambda_{new}=\operatorname{Log}(T_{D,new}^{-1}T_{A,old})^\vee
\]

并根据旧虚拟 twist 与新名义 twist 恢复 \(\dot\lambda_{new}\)。若速度恢复数值条件不满足，则只将 \(\dot\lambda\) 置零，位姿连续性仍保留。

## 5. body-frame 微分逆运动学

实际到虚拟期望的 body error 为：

\[
e_{IK}=\operatorname{Log}(T_B^{-1}T_A)^\vee
\]

将虚拟期望 twist 转到当前实际 body frame 后形成任务速度：

\[
V_{cmd}^B=\operatorname{Ad}_{T_B^{-1}T_A}V_A^A+K_{IK}e_{IK}
\]

使用当前 attachment body Jacobian \(J_B\) 和阻尼最小二乘：

\[
J_B^\#=J_B^T(J_BJ_B^T+\mu^2I)^{-1}
\]

\[
\dot q_{cmd}=J_B^\#V_{cmd}^B+(I-J_B^\#J_B)K_q(q_{nom}-q)
\]

通过 Jacobian 最小奇异值连续调整 \(\mu\)。接近奇异位置时增大阻尼并缩放任务速度，只发布告警，不因一次阈值穿越停止控制。

## 6. 连续关节位置参考

控制器内部维护 \(q_r\)，启动时严格设置：

\[
q_r(0)=q_d(0)
\]

避免接管位置接口时产生阶跃。每周期先积分目标速度，再按顺序应用：

- 关节速度限制；
- 关节加速度限制；
- 关节 jerk 限制；
- 每周期位置增量限制；
- Panda 软关节位置限制；
- \(q_r-q\) 跟踪误差减速。

限制器只修改未来关节参考，不改变导纳状态。若 IK 或限制器本周期失败，则保持上一个合法 \(q_r\)。只有非有限命令、硬关节限位越界、限制器内部状态失效或硬件接口失败才进入不可自动恢复的硬故障。

## 7. 运行状态和软降级

运行状态分为：

- `HOLD`：无活动轨迹，固定名义位姿，可接受新鲜 wrench；
- `TRACKING`：采样移动名义轨迹并叠加导纳偏移；
- `WRENCH_DEGRADED`：wrench 短时过期，导纳输入平滑衰减；
- `WRENCH_FROZEN`：wrench 长时缺失，冻结名义轨迹时间并保持最后合法关节参考；
- `HARD_FAULT`：无法生成合法位置命令。

wrench 时效策略：

- `age <= wrench_fresh_timeout`：正常使用；
- wrench 超过 `fresh_timeout` 后，滤波后的 wrench error 平滑衰减到零，名义轨迹继续；
- wrench 恢复后重基准并自动继续。

高 wrench、导纳偏移达到限值、奇异值降低、关节跟踪误差增大和控制周期超时均采用“限幅/减速 + 告警 + 计数”，不直接锁死实验。Franka collision/reflex 仍作为最终硬件保护。

## 8. 软件结构与 ROS 接口

`space_assembly_control` 新增：

```text
se3_admittance_algorithm.h/.cpp
admittance_controller.cpp 内部固定阻尼微分 IK
joint_reference_limiter.h/.cpp
admittance_controller_configuration.h/.cpp
admittance_position_controller.h/.cpp
```

职责分别为纯导纳状态更新、body-frame DLS IK、连续关节参考限幅和 ROS/hardware 集成。核心三个类不依赖 ROS，便于使用合成输入测试。

插件注册名：

```text
space_assembly_control/AdmittanceController
```

插件声明：

```text
FrankaStateInterface
FrankaModelInterface
PositionJointInterface
```

订阅：

```text
/space_assembly/control/trajectory
/space_assembly/control/cancel
/space_assembly/ft_sensor/contact_wrench
```

发布：

```text
/space_assembly/control/status
/space_assembly/control/admittance_diagnostics
```

位置导纳插件继续发布兼容的 `ControllerStatus`，`controller_type` 增加 `ADMITTANCE_POSITION`，使 planner、benchmark 和现有 recorder 不依赖插件具体实现。新增 `AdmittanceDiagnostics` 只用于调试，不进入默认论文 CSV。

`control.launch` 支持：

```bash
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=simplified
```

`control_mode:=impedance` 加载力矩接口插件并由 `impedance_algorithm` 选择 classical/SE(3)；`control_mode:=admittance` 加载位置接口插件并由 `admittance_algorithm` 选择 simplified/commutative。planner 和命令入口不变。

## 9. 配置

`control.yaml/controllers/admittance` 包含：

- `mode: simplified|commutative`；
- `virtual_inertia/stiffness/damping`；
- `select`、`wrench_sign`、`wrench_reference`、`wrench_deadzone`、`wrench_limit`；
- `position_limit/velocity_limit/acceleration_limit`；
- `pose_error_gain`、`nullspace_gain`、DLS 参数；
- 关节位置、速度、加速度、jerk、step 和 tracking-error 限制；
- wrench 过期和积分子步参数；
- status/diagnostics 发布频率。

默认配置仅开放 attachment `+z` 方向导纳，先验证 wrench 符号后再逐轴开放。默认模式为 `simplified`；`commutative` 在相同限幅下单独回归。

## 10. 验证顺序

1. 纯算法测试：零力平衡、恒力稳态位移、卸载回零、限幅 anti-windup、两种模式有限输出。
2. IK 测试：零误差、单轴速度映射、奇异值降低时阻尼连续增加。
3. 限制器测试：速度/加速度/jerk/位置/跟踪误差边界和初始化连续性。
4. 真机无 FT：启动位置控制器，确认位置接口接管无跳变；只能 HOLD，不发送移动轨迹。
5. 真机单轴：启动 contact publisher，只开放 attachment z，确认推力方向与位移方向一致。
6. 真机自由空间小轨迹：10 mm 平移和 5 deg 旋转，验证零外力时导纳轨迹与名义轨迹一致。
7. 真机移动轨迹受力：沿慢速名义轨迹手推，确认轨迹运动与柔顺偏移可叠加。
8. 真机刚性接触：低速、小偏移，确认无持续振荡且释放后平稳回归。
9. 在相同输入、参数和限制下比较 `simplified` 与 `commutative`。

首轮不以“自动停止是否灵敏”为验收目标，而以参考连续、符号正确、状态有限、软降级可恢复和 Franka 无 reflex 为主。
