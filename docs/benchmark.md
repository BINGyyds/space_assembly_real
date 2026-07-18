# Benchmark 实验设计

## 1. 实验目标

Benchmark 用于验证：当末端手眼感知给出的目标先验位姿存在横向或姿态偏差时，直接使用该先验进行 approach -> insertion 轨迹规划，可能无法完成对接。

实验不模拟完整视觉算法。虚拟相机在固定 home 观察位姿下计算一次目标估计，随后冻结该估计直至本次 trial 结束。所有 trial 从 `robot.yaml` 定义的同一个 home 关节位姿开始。

## 2. 坐标系与真实目标

本文档使用以下坐标系：

- `{O}`：Franka base/world frame，配置中为 `panda_link0`。
- `{E}`：`FrankaState::O_T_EE` 对应的末端 frame。
- `{T}`：正式 TCP frame `attachment`。
- `{C}`：虚拟相机 frame `camera_optical`。
- `{H}`：任务目标 frame。完全对接时，`{H}` 与实际 `attachment` 重合。

虚拟相机固定在 `attachment` 上：

```text
p_T_C = [-0.08, 0.0, 0.10] m
R_T_C = I
```

相机 `+z` 轴与 `attachment +z` 轴同向。运行时相机位姿为：

```text
T_O_C = T_O_E * T_E_T * T_T_C
```

真实目标 `T_O_H_true` 由完全对接示教获得，并以 `{O}` 下的位置和 `xyzw` 四元数写入 `experiment.yaml`。成功判定始终使用真实目标，不使用带偏置的命令目标。

## 3. 真实目标采集

新增非实时工具 `capture_benchmark_target`，现场入口为：

```bash
tools/start_hardware.sh
# 使用 Franka Desk 示教到完全对接状态
tools/capture_benchmark_target.sh
```

工具订阅稳定的 `FrankaState::O_T_EE`，使用 `robot.yaml` 中的 `T_E_T` 计算 `T_O_T`，并输出可直接填写到 `experiment.yaml` 的配置：

```yaml
true_target:
  frame_id: panda_link0
  approved: true
  position: [x, y, z]
  orientation_xyzw: [qx, qy, qz, qw]
```

工具不连接 FCI、不移动机器人，也不自动改写配置文件。默认配置使用 `approved: false`；未确认真实目标时，benchmark 必须拒绝启动。

采集时机器人仍处于完全对接位姿。采集完成后必须停止 `franka_control`，将工具输出写入配置，再使用 `tools/reset_home.sh` 回到统一 home；不得从完全对接位姿直接启动 benchmark trial。

## 4. 相机偏置模型

在 home 位姿冻结相机观测：

```text
T_O_C_home = T_O_E_home * T_E_T * T_T_C
T_C_H_true = inverse(T_O_C_home) * T_O_H_true
```

偏置在相机 frame 下左乘：

```text
T_C_H_est = DeltaT_C * T_C_H_true
T_O_H_est = T_O_C_home * T_C_H_est
```

配置使用便于人工理解的平移和 ZYX RPY：

```yaml
translation_camera: [dx, dy, dz]
rpy_camera_deg: [roll, pitch, yaw]
```

内部构造：

```text
R_delta = Rz(yaw) * Ry(pitch) * Rx(roll)
DeltaT_C = [R_delta, translation_camera; 0, 1]
```

这里的 RPY 只用于配置，不直接当作 `se(3)` 旋转向量传给指数映射。

主 benchmark 假设插入深度由任务几何和轨迹规划给定，只研究横向平移及旋转先验误差。因此正式偏置 profile 均令 `translation_camera.z = 0`。实现仍允许非零 z，供后续敏感性分析使用。

## 5. 偏置矩阵

标称感知精度尺度为：

```yaml
nominal_accuracy:
  translation_camera_m: [0.002, 0.002, 0.005]
  rpy_camera_deg: [0.5, 0.5, 1.0]
```

Pilot 使用 13 组偏置，每组重复 3 次：

| ID | 相机 frame 偏置 |
|---|---|
| `B00` | 零偏置 |
| `B01/B02` | x 方向 `+/-4 mm` |
| `B03/B04` | y 方向 `+/-4 mm` |
| `B05/B06` | roll `+/-1 deg` |
| `B07/B08` | pitch `+/-1 deg` |
| `B09/B10` | yaw `+/-2 deg` |
| `B11` | `[+2, -2, 0] mm`，`[+0.5, -0.5, +1.0] deg` |
| `B12` | `[-2, +2, 0] mm`，`[-0.5, +0.5, -1.0] deg` |

Pilot 后选择 4-6 个有代表性的偏置条件，每个重复 5-10 次作为正式 benchmark。trial 顺序预先随机化，但不自动连续执行。

## 6. 轨迹生成

每个 trial 根据带偏置目标生成绝对多点笛卡尔轨迹：

```text
T_O_T_final = T_O_H_est
T_O_T_approach = T_O_T_final * Trans(0, 0, approach_distance)
```

轨迹顺序为：

```text
当前 attachment -> approach -> final -> hold final
```

`benchmark_runner` 发布类型化 `TrajectoryCommand`，由现有 `cartesian_planner` 生成 `ReferenceTrajectory`。runner 必须监听实际发布的轨迹，以该轨迹的 `header.stamp` 和最后一个点的 `time_from_start` 确定执行结束时间，不能根据发送命令的时刻自行推算。

## 7. 成功判定与安全语义

实际 attachment 相对真实目标的位姿为：

```text
T_H_T_actual = inverse(T_O_H_true) * T_O_T_actual
axial_error = abs(T_H_T_actual.translation.z)
force_norm = sqrt(Fx^2 + Fy^2 + Fz^2)
```

成功必须同时满足：

```text
axial_error <= 0.001 m
force_norm <= 15 N
连续稳定时间 >= 2 s
```

横向和姿态误差不参与成功判定，但继续记录用于论文分析。轨迹发布完成不等于对接成功。

轨迹到达末点后最多等待 5 s。稳定期间任一成功条件失效，稳定计时立即清零。

`force_norm > 30 N` 定义为软件紧急中止，不是经过认证的实时硬停止。runner 立即发布 `/space_assembly/control/cancel`，控制器取消当前轨迹并转入保持，同时将 trial 标记为 `force_limit_exceeded`。Franka collision behavior 和 reflex 仍是最终硬件保护。

Franka state 或 wrench 不可用、planner 拒绝、controller fault、Franka reflex 导致的无效 state 和人工中止均按 fail-closed 处理。实验运动期间的人工中止统一通过 `/space_assembly/benchmark/cancel` 或 runner 捕获的第一次 Ctrl+C 触发；runner 必须先发布 controller cancel 和终态，再退出。

## 8. Benchmark Runner

新增 `space_assembly_runtime/benchmark_runner`。它不连接 FCI，职责为：

1. 等待 Franka state、补偿后 wrench、controller 和 planner ready。
2. 校验真实目标已确认、当前关节角在 home 的 `0.03 rad` 范围内。
3. 冻结 `T_O_C_home` 并应用指定偏置 profile。
4. 发布绝对 approach/final `TrajectoryCommand`。
5. 监测真实轴向误差、接触力、轨迹状态和控制器状态。
6. 判定成功、超时、失败或中止。
7. 在终态发布 controller cancel 和 benchmark status，然后退出。

状态机为：

```text
WAITING_READY
-> CHECKING_HOME
-> CAPTURING_OBSERVATION
-> EXECUTING
-> STABILIZING
-> SUCCESS / FAILED / ABORTED
```

一次 runner 启动只执行一个 trial。runner 不负责 reset，也不自动开始下一组偏置。

## 9. 状态与结果记录

新增 `/space_assembly/benchmark/status`，消息包含：

```text
trial_id, bias_id, repeat_index
state, terminal, success, failure_reason
elapsed_time, axial_error, force_norm, peak_force_norm, stable_elapsed_time
home_camera_target_distance
bias_translation_camera, bias_rpy_camera_deg
true_target_pose, estimated_target_pose
```

`benchmark_runner` 只负责实验状态和判定。`experiment_recorder` 负责文件写入，并在收到终态 status 后生成：

```text
output/runs/{timestamp}_{trial_id}/
  metadata.yaml
  benchmark_summary.yaml
  robot_timeseries.csv
  contact_boundary_points.csv
```

`benchmark_summary.yaml` 保存真实目标、估计目标、相机偏置、home 相机目标距离、最终轴向误差、峰值力、实验结果和失败原因。`robot_timeseries.csv` 不重复写入 trial ID、bias ID 或状态字符串。

## 10. 现场流程

单次 trial 的推荐启动顺序为：

```bash
tools/start_hardware.sh
tools/start_control_stack.sh control_mode:=impedance impedance_algorithm:=se3
tools/start_ft_contact_publisher.sh
tools/run_benchmark_trial.sh bias_id:=B03 repeat_index:=2
```

trial 结束后：

```bash
# 停止 benchmark、control 和 hardware 相关进程
tools/reset_home.sh
```

下一次 trial 重新启动 hardware/control 链路，确保 load、Franka 原生 collision 设置、home 检查和相机观察位姿一致。`reset_home` 是 libfranka 直连工具，不能与 `franka_control` 同时运行。

## 11. 测试与验收

单元测试覆盖：

- `T_O_C_home` 和相机左乘偏置计算。
- RPY 到 `Rz * Ry * Rx` 的转换。
- approach/final waypoint 生成。
- 真实目标 frame 下的轴向误差。
- 连续 2 s 成功计时和条件失效清零。
- 轨迹末点后 5 s 超时。
- 30 N 软件中止、topic 断流和无效样本的 fail-closed 行为。

ROS 集成测试使用合成 state、wrench、planner status 和 trajectory 覆盖成功主链路：runner 只发布一次 command，接收匹配轨迹后成功终止并发布 controller cancel。topic 超时、无效观测、连续稳定窗口、30 N 中止和首次终态保持等失败语义由 benchmark 纯单元测试覆盖。

真机按以下顺序验收：

1. `approved: false` 时确认 runner 拒绝启动。
2. 只采集并核对真实目标，不发送轨迹。
3. 使用 `B00` 和较小 approach 距离验证完整链路。
4. 人工施加小于 30 N 的接触，验证成功计时重置。
5. 在受控条件下验证软件 cancel，不以主动撞击方式测试 30 N 阈值。
6. 依次执行 pilot 偏置，并检查每个 trial 都有完整 summary 和时序记录。
