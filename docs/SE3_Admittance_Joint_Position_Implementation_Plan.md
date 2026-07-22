# 最小关节位置导纳控制实现

> 历史实施记录：当前导纳链路已移除 wrench、虚拟状态、任务速度和关节导数的重复裁剪。运行时行为以 `README.md`、`docs/architecture.md` 和当前配置为准。

## 1. 目标与边界

新增独立的 `ros_control` 关节位置控制器插件，将补偿后的末端接触 wrench 转换为相对启动 TCP 平衡点的柔顺位姿偏移，再通过微分逆运动学生成连续关节位置参考：

```text
启动 TCP 平衡点 + contact wrench
  -> 传统解耦式或 SE(3) 导纳
  -> 虚拟 attachment pose/twist
  -> body-frame 固定阻尼 DLS
  -> joint reference limiter
  -> PositionJointInterface
  -> franka_control 1 kHz realtime loop
  -> Franka FCI
```

第一阶段只支持固定启动位姿，不订阅轨迹或 cancel，也不发布 controller status/diagnostics。`franka_control` 仍是正常实验中唯一的 FCI 客户端；控制器插件不创建 `franka::Robot`。

现有 classical/SE(3) 力矩阻抗插件保留。启动时只能选择阻抗或导纳中的一种，不能同时声明同一组关节资源。

## 2. 坐标系和输入

所有业务位姿使用 `attachment` TCP：

```text
T_O_attachment = T_O_EE * T_EE_attachment
```

定义：

- \(\{D\}\)：controller 启动时锁存的固定 attachment 平衡 frame；
- \(\{A\}\)：导纳外环生成的虚拟 attachment frame；
- \(\{B\}\)：机器人实际 attachment frame；
- \(T_D,T_A,T_B\)：三者在机器人 base frame 下的位姿。

六维顺序统一为 `[x, y, z, rx, ry, rz]`。虚拟惯量、阻尼、刚度、方向选择和 wrench 限值均沿固定平衡 frame \(\{D\}\) 的轴定义。

FT contact publisher 输出的 wrench 表达在当前实际 attachment frame \(\{B\}\)。控制器每周期执行：

\[
T_{DB}=T_D^{-1}T_B,\qquad
F_D=\operatorname{Ad}_{T_{DB}}^{-T}F_B
\]

随后按顺序应用测量符号、配置参考值、轴选择和死区：

\[
F_{in}=S\,\operatorname{DZ}\!\left(
\rho(t)\left(W_{sign}F_D-F_{ref}\right)
\right)
\]

其中 \(\rho(t)\) 是由 wrench 新鲜度决定的 0/1 门控。有效输入直接进入导纳方程；输入失效后，上一次输入按独立时间常数连续衰减到零。消息 frame 必须严格等于 `robot.yaml` 中的 attachment frame，否则样本被拒绝。

## 3. 两种导纳算法

### 3.1 传统解耦式导纳

\[
A\ddot\lambda+D\dot\lambda+K\lambda=F_{in}
\]

\(A,D,K\) 为正对角矩阵，六个方向分别积分。平移直接使用 \(\lambda_{xyz}\)，旋转使用 SO(3) 指数重建。该模式用于首轮真机验证坐标、符号、积分和 IK，默认启用。

### 3.2 SE(3) 导纳

SE(3) 模式在相同状态和限幅接口上加入 SE(3)-se(3) dexp mapping：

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

固定尺寸 `LDLT` 用于求解加速度。矩阵非有限、非正定或残差检查失败时，控制器保持上一条合法关节位置命令。

### 3.3 积分和限幅

两种算法都采用半隐式欧拉：

\[
\dot\lambda_{k+1}=\dot\lambda_k+\Delta t\ddot\lambda_k
\]

\[
\lambda_{k+1}=\lambda_k+\Delta t\dot\lambda_{k+1}
\]

多毫秒控制周期按 `integration_max_step` 分成不超过 1 ms 的子步。每个子步依次限制加速度、速度和位移；到达位移边界且速度继续朝外时，将对应速度和加速度置零。过长或无效周期只冻结该周期。

## 4. 固定平衡点

控制器 `starting()` 时锁存当前 attachment 位姿为静态 \(T_D\)，并将导纳位移、速度和上一 wrench 输入清零。当前实现可用 `ReferenceTrajectory` 的 pose/twist 替换该 nominal，虚拟目标由时变 \(T_D(t)\) 和导纳偏移重建。

wrench 超过 `fresh_timeout` 后，上一次有效输入按 `loss_decay_time_constant` 衰减到零。虚拟目标随后回到 \(T_D\)。

## 5. body-frame 微分 IK

实际到虚拟目标的 body error 为：

\[
e_{IK}=\operatorname{Log}(T_B^{-1}T_A)^\vee
\]

任务速度为：

\[
V_{cmd}^B=\operatorname{Ad}_{T_B^{-1}T_A}V_A^A+K_{IK}e_{IK}
\]

使用当前 attachment body Jacobian \(J_B\) 和固定阻尼最小二乘：

\[
J_B^\#=J_B^T(J_BJ_B^T+\mu^2I)^{-1}
\]

\[
\dot q_{cmd}=J_B^\#V_{cmd}^B
\]

最小基线不加入零空间回 home 运动，也不执行 SVD、自适应阻尼或奇异值状态机。任务速度先按六轴限制，`6x6 LDLT` 求解失败时保持上一条合法命令。

## 6. 连续关节位置参考

控制器启动时从 Franka `q_d` 接管：

\[
q_r(0)=q_d(0)
\]

每周期对关节速度、关节加速度、位置单步、Panda 软关节位置和 \(q_r-q\) 跟踪误差进行限制。跟踪误差超限时重置 limiter 速度并冻结内部参考，等待实测关节追上。IK 或 limiter 失败时保持上一条合法 \(q_r\)。

停止控制器前应先释放外力并等待 TCP 回到平衡点，避免在仍有位置速度时直接切走 PositionJointInterface。

## 7. 失败回退

- `select` 全零时不订阅 wrench，虚拟目标恒等于启动平衡点。
- wrench 过期时输入平滑衰减为零，不冻结导纳恢复过程。
- 控制周期无效、Franka 不在 move 状态、存在 robot error、模型非有限、IK 求解失败或 limiter 失败时，保持上一条合法关节位置命令。
- wrench、导纳状态、任务速度和关节参考均有连续限幅。
- 最小控制器不发布运行状态；现场以 `franka_control` 日志、Franka state 和机械臂行为为准，collision/reflex 仍是最终硬件保护。

## 8. 软件结构与接口

```text
control_types.h
admittance_algorithm.h/.cpp
admittance_controller.h/.cpp
controller_config.h/.cpp
trajectory_command.h/.cpp
trajectory_runtime.h/.cpp
franka_kinematics.h/.cpp
hardware_startup_gate.h/.cpp
joint_reference.h/.cpp
```

- `admittance_algorithm`：纯导纳状态更新，提供 `decoupled` 和 `se3` 两个启动期固定分支。
- `admittance_controller`：ROS/hardware 集成、wrench 坐标变换和固定阻尼 DLS。
- `controller_config`：严格解析公共导纳配置。
- `trajectory_command` / `trajectory_runtime`：轨迹校验、邮箱和实时采样。
- `franka_kinematics`：Franka EE 状态到业务 TCP 的最小运动学适配。
- `hardware_startup_gate`：启动期 load ready 与机器人身份检查。
- `joint_reference`：连续关节位置参考和边界限制。

插件注册名为 `space_assembly_control/AdmittanceController`，声明 `FrankaStateInterface`、`FrankaModelInterface` 和 `PositionJointInterface`。仅在 `select` 至少启用一个轴时订阅 `/space_assembly/ft_sensor/contact_wrench`。

启动命令：

```bash
tools/start_control_stack.sh admittance_algorithm:=decoupled
tools/start_control_stack.sh admittance_algorithm:=se3
```

控制入口会启动 planner，并通过 `send_trajectory_command.sh` 发布轨迹。

## 9. 配置

公共参数根为 `/space_assembly/config/control/admittance`：

- `dynamics`：虚拟惯量、阻尼、刚度、方向选择、状态限幅和积分周期；
- `wrench`：符号、参考、死区、失效衰减时间常数和新鲜度；
- `differential_ik`：误差增益、任务速度限制和固定 DLS 阻尼；
- `joint_reference`：关节位置、速度、加速度、单步和跟踪误差限制。

算法由 launch 参数 `admittance_algorithm:=decoupled|se3` 选择，并映射到控制器私有参数 `algorithm`，不重复写入公共 YAML。默认配置仅开放 attachment Z 轴，先验证 wrench 符号后再逐轴开放。

## 10. 真机验证顺序

1. 以 `admittance_joint_hold_only:=true start_planner:=false` 启动 `control.launch`，确认 PositionJointInterface 接管无跳变。
2. 临时将 `select` 设为全零，启动 `decoupled`，确认固定平衡点和空载 IK 链路稳定。
3. 只开放 attachment Z 轴，在低外力下确认推力方向、TCP 位移方向和释放回零。
4. 在相同参数和限幅下切换 `admittance_algorithm:=se3`，重复 Z 单轴测试。
5. 单轴稳定后再逐轴开放；每次只增加一个方向。
6. 最后进行低速、小偏移刚性接触，确认没有持续振荡和 Franka reflex。

每一步都应手持急停、远离奇异位形和环境碰撞，并保存 `franka_control` 终端日志。第一阶段以接口连续、符号正确、状态有限、释放可回零和 Franka 无 reflex 为验收标准。
