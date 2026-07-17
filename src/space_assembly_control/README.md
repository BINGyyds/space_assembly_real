# space_assembly_control

本包提供两个互斥的 `ros_control` 插件：

```text
space_assembly_control/ImpedanceController  # EffortJointInterface
space_assembly_control/AdmittanceController # PositionJointInterface
```

二者都由 `controller_manager` 加载到 `franka_control` 的 1 kHz 循环，不建立第二个 FCI 连接。控制模式和算法均为启动期固定选项：

```bash
# 力矩阻抗：传统笛卡尔算法或 SE(3) 算法
tools/start_control_stack.sh control_mode:=impedance impedance_algorithm:=classical
tools/start_control_stack.sh control_mode:=impedance impedance_algorithm:=se3

# 位置导纳：简化二阶系统或 commutative SE(3) 动力学
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=simplified
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=commutative
```

## 代码层次

```text
src/controllers/     ros_control 入口、硬件 handle、输入组装和命令下发
src/algorithms/      classical 阻抗、SE(3) 阻抗和 SE(3) 导纳三个柔顺算法
src/configuration/   启动期参数解析与严格 schema 校验
src/safety/          力矩/关节参考限制、状态决策和硬件安全握手
src/franka/          Franka state/model 到业务 TCP 数据的转换
src/trajectory/      trajectory mailbox、校验与实时采样
```

柔顺控制公式只位于 `src/algorithms/`。阻抗插件执行“模型读取 -> 轨迹采样 -> 阻抗算法 -> 力矩限幅 -> effort command”；导纳插件执行“轻量运动学读取 -> 轨迹采样 -> SE(3) 导纳算法 -> controller 内固定阻尼 DLS -> 关节参考连续限幅 -> position command”。

## 导纳实时路径

- 只读取 `q/dq/tau_ext`、TCP pose 和一次 body Jacobian，不计算质量矩阵、Coriolis 或第二套 Jacobian。
- 微分 IK 使用固定阻尼的 `6x6` LDLT，不在每周期执行 SVD；diagnostics 中 `minimum_singular_value=-1` 表示未在线计算。
- wrench 只做符号统一、参考值扣除、轴选择、死区、幅值限幅和一阶低通。
- 启动时从 `q_d` 连续接管，运行中累计内部关节参考，并施加关节位置、速度、加速度和单步限制。
- wrench 超时会平滑衰减为零，不暂停名义轨迹；周期超限或单周期求解失败保持上一条合法命令并记录告警。
- 非有限机器人状态、非有限输出或位置命令交接失败仍是 hard fault。Franka collision/reflex 保护不受影响。

`admittance.dynamics.select` 全零时不会订阅 FT contact wrench，可用于单独验证名义轨迹和位置接口。启用任一轴后，必须先启动补偿后的 `attachment` body wrench，并用小范围 hold 实验确认该轴 `wrench.sign` 的方向。

## 配置边界

控制器读取：

```text
/space_assembly/config/robot
/space_assembly/config/safety
/space_assembly/config/control/impedance/algorithms/<classical|se3>
/space_assembly/config/control/admittance
```

未知键、缺失键或非法数值会使初始化失败。初始化还会等待 `/space_assembly/hardware/safety_status` 并校验机器人和安全配置身份；这些检查均不进入实时周期。

所有柔顺参数顺序为 `[x, y, z, rx, ry, rz]`，表达在当前 TCP body frame。trajectory wrench 是规划前馈量；FT contact wrench 只进入导纳插件，不进入力矩阻抗公式。
