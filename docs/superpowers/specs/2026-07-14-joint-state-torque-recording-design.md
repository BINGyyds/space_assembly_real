# 关节状态与力矩记录设计

## 目标

扩展 `trajectory_tracking_recorder`，在现有 attachment 期望、实际和误差轨迹
之外，同步记录真实关节运动与关节力矩，并由
`tools/analyze_trajectory_tracking.py` 生成独立的关节级综合图。

当前 planner 只生成笛卡尔 `ReferenceTrajectory`，controller 直接根据 TCP
误差计算关节力矩，系统中不存在唯一的期望关节轨迹 `q_ref(t)`。因此本次不把
`FrankaState::q_d - q` 定义为关节轨迹跟踪误差，也不为绘图引入 IK。

## 数据语义

每个 TCP 记录周期同时读取同一份最新 `FrankaState`，新增：

```text
joint_state_torque.csv
```

表头固定为：

```text
t,
q1...q7,
dq1...dq7,
tau_commanded_1...tau_commanded_7,
tau_measured_1...tau_measured_7
```

字段定义：

- `t`：相对当前 `ReferenceTrajectory.header.stamp` 的时间，单位 s，与三个 TCP
  CSV 使用同一时间轴。
- `q`：`FrankaState::q`，实际关节角，单位 rad。
- `dq`：`FrankaState::dq`，实际关节速度，单位 rad/s。
- `tau_commanded`：`FrankaState::tau_J_d`，Franka 当前期望的 link-side 关节
  力矩，单位 N·m。
- `tau_measured`：`FrankaState::tau_J`，关节力矩传感器测得的 link-side 关节
  力矩，单位 N·m。

不记录：

```text
q_d
q_d - q
tau_J_d - tau_J
tau_ext_hat_filtered
```

其中前两项不是当前 Cartesian planner 的关节参考；后两项可由已有列离线计算
或在专门的动力学诊断中记录，不扩张本次默认 CSV。

## Recorder 行为

`trajectory_tracking_recorder` 保持现有运行方式：

1. 启动后等待 `/space_assembly/control/trajectory`。
2. 收到合法轨迹后创建本次 run 目录和全部输出文件。
3. 按 `experiment.yaml/recording/trajectory_tracking/record_interval` 采样，默认
   `0.01 s`。
4. 每次 `writeSample()` 使用同一个 elapsed time 写入四份 CSV，保证 TCP 和关节
   数据按行对齐。
5. 到达轨迹总时长和可选 post-record duration 后关闭全部文件。

新增文件打开失败时，本次 trajectory recording 整体失败，不允许只写 TCP 文件
而静默缺失关节数据。老实验目录没有新增 CSV，不影响分析脚本处理。

## 绘图输出

分析脚本继续输出原有 TCP 综合图，并在存在 `joint_state_torque.csv` 时额外输出：

```text
trajectory_tracking_joints.png
```

关节图采用 IEEE/Elsevier 双栏宽度风格，包含三个纵向子图：

1. `Joint positions`：`q1...q7` 实际关节角。
2. `Joint velocities`：`dq1...dq7` 实际关节速度。
3. `Joint torques`：每个关节使用固定颜色，`tau_commanded` 为实线，
   `tau_measured` 为同色虚线。

图例分为关节颜色和力矩线型两层，放置在绘图区外侧或顶部，不遮挡曲线。
姿态/TCP 图的统计和布局保持不变。

## 向后兼容

- 新 run 必须生成 `joint_state_torque.csv`。
- 老 run 缺少该文件时，脚本只生成原 TCP 图，并给出简短提示，不报错。
- `--show` 在存在关节数据时同时显示两张图。
- 不修改 ROS topic、消息、controller、planner、FCI 通信或实验记录器。

## 测试

### C++ recording library

为关节行数据和 CSV writer 增加测试，验证：

- 表头列数和顺序固定。
- `q/dq/tau_J_d/tau_J` 按 7 维顺序写出。
- 非有限输入不会造成列错位。

### Python 分析脚本

使用合成 `joint_state_torque.csv` 验证：

- 正确读取 29 列。
- 能生成第二张 PNG。
- 老目录缺少该文件时仍成功生成 TCP 图。
- 命令力矩和测量力矩使用相同关节颜色、不同线型。

### 集成验证

运行：

```bash
tools/record_trajectory_tracking.sh run_id:=joint_record_test
tools/send_trajectory_command.sh trajectory:=single_test
```

确认 run 目录包含：

```text
desired_trajectory.csv
actual_trajectory.csv
tracking_error.csv
joint_state_torque.csv
```

并确认四个 CSV 的 `t` 列逐行一致。

