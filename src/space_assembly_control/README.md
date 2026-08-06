# space_assembly_control

本包对外提供可切换的关节位置导纳和直接力矩阻抗控制器：

```text
space_assembly_control/AdmittanceController # PositionJointInterface
space_assembly_control/ImpedanceController  # EffortJointInterface
```

控制器由 `controller_manager` 加载到 `franka_control` 的 1 kHz 循环，不建立第二个 FCI 连接。导纳算法是启动期固定选项：

```bash
tools/start_control_stack.sh admittance_algorithm:=decoupled
tools/start_control_stack.sh admittance_algorithm:=se3
tools/start_control_stack.sh control_mode:=impedance
```

## 代码结构

```text
include/space_assembly_control/  控制器、算法和数据类型接口
src/                             与头文件同名的扁平化实现
```

`admittance_controller` 负责 ros_control 入口和链路编排，
`admittance_algorithm` 只实现传统解耦式与 SE(3) 导纳，
`impedance_controller` 实现 attachment body frame 下的直接笛卡尔阻抗，
`trajectory_command` / `trajectory_runtime` 负责轨迹校验、邮箱和采样，
`franka_kinematics` 是唯一直接整理 Franka model/state 的适配层。

最小导纳链路为：

```text
轻量运动学读取
  -> contact wrench 坐标变换
  -> decoupled / SE(3) 导纳
  -> 固定阻尼 DLS
  -> 关节参考连续限幅
  -> position command
```

阻抗链路直接由 reference pose/twist 计算笛卡尔阻抗 wrench，经 body
Jacobian 转成关节力矩并叠加 Coriolis；它不订阅外部 wrench，也不经过导纳偏移或 DLS。

## 实时路径

- 导纳只读取 TCP pose、body Jacobian 和 body twist；阻抗额外读取关节状态和 Coriolis。
- 微分 IK 使用固定阻尼 `6x6 LDLT`，不在每周期执行 SVD。
- wrench 依次经过 frame 校验、时效门控、符号、参考值、轴选择和死区；有效
  输入不在控制器内二次低通。
- 启动时从 `q_d` 连续接管，软件只保留合法关节位置范围，导数连续性交给 Franka `limit_rate`。
- wrench 超时后才按 `loss_decay_time_constant` 平滑衰减为零，虚拟 TCP 回到
  启动平衡点。
- 周期、模型、算法或 IK 异常时，清零 limiter 内部速度并保持上一条合法位置命令。
- 阻抗命令使用逐轴绝对力矩与力矩变化率限幅，控制周期异常时保持上一条合法命令。
- 控制器订阅轨迹与 cancel，不发布额外的实时状态或诊断；Franka collision/reflex 保护不受影响。

`admittance.dynamics.select` 全零时不会订阅 contact wrench，可用于验证固定 TCP 和位置接口。启用任一轴后，必须先启动补偿后的 `attachment` body wrench，并从单轴、小位移开始确认 `wrench.sign` 的方向。

仅排查 PositionJointInterface 和 FCI 实时链路时，可运行：

```bash
roslaunch space_assembly_bringup control.launch \
  admittance_joint_hold_only:=true start_planner:=false
```

该模式只重复下发启动时的 `q_d`，不会进入导纳或 IK 实时路径。

## 配置边界

控制器读取：

```text
/space_assembly/config/robot
/space_assembly/config/control/admittance
/space_assembly/config/control/impedance
```

未知键、缺失键或非法数值会使初始化失败。初始化还会等待 `/space_assembly/hardware/safety_status` 并校验机器人身份与 load ready；这些检查均不进入实时周期。

所有导纳参数顺序为 `[x, y, z, rx, ry, rz]`。静态导纳沿锁存的 attachment reference frame 定义；轨迹导纳沿当前时变 reference frame 定义。FT contact wrench 只驱动导纳外环。
