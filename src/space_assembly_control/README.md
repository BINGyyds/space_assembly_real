# space_assembly_control

本包对外提供最小关节位置导纳控制器：

```text
space_assembly_control/AdmittanceController # PositionJointInterface
```

控制器由 `controller_manager` 加载到 `franka_control` 的 1 kHz 循环，不建立第二个 FCI 连接。导纳算法是启动期固定选项：

```bash
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=decoupled
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=se3
```

## 代码层次

```text
src/controllers/     ros_control 入口、硬件 handle、输入组装和位置命令下发
src/algorithms/      传统解耦式和 SE(3) 导纳算法
src/configuration/   启动期参数解析与严格 schema 校验
src/safety/          关节参考限制和硬件安全握手
src/franka/          Franka state/model 到业务 TCP 数据的转换
```

最小导纳链路为：

```text
轻量运动学读取
  -> contact wrench 坐标变换
  -> decoupled / SE(3) 导纳
  -> 固定阻尼 DLS
  -> 关节参考连续限幅
  -> position command
```

## 实时路径

- 只读取当前关节位置、TCP pose、body Jacobian 和必要硬件状态。
- 微分 IK 使用固定阻尼 `6x6 LDLT`，不在每周期执行 SVD。
- wrench 依次经过 frame 校验、时效门控、符号、参考值、轴选择、死区、幅值限制和一阶低通。
- 启动时从 `q_d` 连续接管，并限制关节位置、速度、加速度和单周期位置增量。
- wrench 超时会平滑衰减为零，虚拟 TCP 回到启动平衡点。
- 周期、模型、算法或 IK 异常时，清零 limiter 内部速度并保持上一条合法位置命令。
- 控制器不订阅轨迹，不发布 status/diagnostics；Franka collision/reflex 保护不受影响。

`admittance.dynamics.select` 全零时不会订阅 contact wrench，可用于验证固定 TCP 和位置接口。启用任一轴后，必须先启动补偿后的 `attachment` body wrench，并从单轴、小位移开始确认 `wrench.sign` 的方向。

仅排查 PositionJointInterface 和 FCI 实时链路时，可运行：

```bash
tools/start_minimal_joint_position_hold.sh
```

该模式只重复下发启动时的 `q_d`，不会进入导纳或 IK 实时路径。

## 配置边界

控制器读取：

```text
/space_assembly/config/robot
/space_assembly/config/safety
/space_assembly/config/control/admittance
```

未知键、缺失键或非法数值会使初始化失败。初始化还会等待 `/space_assembly/hardware/safety_status` 并校验机器人和安全配置身份；这些检查均不进入实时周期。

所有导纳参数顺序为 `[x, y, z, rx, ry, rz]`，沿控制器启动时锁存的固定 TCP 坐标轴定义。FT contact wrench 只驱动导纳外环。
