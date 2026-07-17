# 末端六维力传感器标定

本仓库将末端六维力传感器作为独立传感器链路接入。HPS74B 通过 RS422 转串口读取，raw wrench 先发布为 ROS topic，标定与重力补偿在 `space_assembly_sensor` 中完成。补偿结果用于监测、接触检测和实验记录，不进入 `space_assembly_control` 的控制 torque。

controller 的 `controller` 参数只选择 classical 或 SE(3) 阻抗算法，不是 FT
feedback 开关。两种算法都保持 measured/contact wrench 与 torque 路径隔离；
只有 trajectory 自带、沿当前期望 attachment 轴表达的 wrench 作为正号前馈
命令进入算法。

## 参考方法

`ref/SingoriX/Core/singorix_tools` 的 `FT_sensor_calib` 使用多姿态静态标定，不是简单单点清零。它在多个静止姿态采集 wrench 均值，基于静力平衡同时估计传感器零偏、末端负载质量、质心和必要的安装外参。

本仓库第一版采用简化路线：

- `ft_sensor_raw_publisher` 使用厂商 SDK 读取 HPS74B 数据，并发布为 `space_assembly_msgs/FtWrenchStamped`。
- SDK 原始数据按手册视为 `kgf / kgf*m`，节点内部使用 `g = 9.80665` 转换为 `N / N*m`。
- 传感器相对正式 TCP `{T}=attachment` 的安装变换由 CAD 给出并固定。
- 标定只求解负载质量、质心、力零偏和力矩零偏。
- 补偿后的接触 wrench 发布到 topic，用于 Foxglove、接触检测和实验记录；控制器不订阅该 measured wrench。

## 坐标系

默认约定：

```text
{S}  六维力传感器坐标系
{E}  Franka O_T_EE，对应 Franka 硬件接口直接提供的末端坐标系
{T}  attachment，后续姿态采集、柔顺和 FT sensor 补偿统一使用的 TCP 坐标系
{O}  Franka base/world 坐标系
```

配置参数：

```text
frames.tcp.rotation_ee_tcp          R_E_T，将 TCP {T} 中的向量转到 Franka O_T_EE {E}
frames.tcp.position_ee_tcp          p_E_T，TCP 原点相对 {E} 原点的位置，表达在 {E}
frames.sensor.rotation_tcp_sensor   R_T_S，将 {S} 中的向量转到 {T}
frames.sensor.position_tcp_sensor   p_T_S，传感器测量原点相对 {T} 原点的位置，表达在 {T}
gravity.base                        {O} 中的重力向量，默认 [0, 0, -9.80665]
```

默认 `T_E_T` 来自 MuJoCo 模型中的 `attachment`：相对 `O_T_EE` 沿 z 平移 `0.107 m`，并绕 z 旋转约 `135 deg`。如果 CAD 给的是传感器相对法兰或其他工具系的安装值，需要先统一到 `{T}=attachment`。

## Topic 接口

读取节点输出：

```text
/space_assembly/ft_sensor/raw
space_assembly_msgs/FtWrenchStamped
frame_id = 传感器坐标系 {S}
source_frame_number = 厂商 SDK 的完整 64 位硬件帧号
```

补偿节点输出：

```text
/space_assembly/ft_sensor/contact_wrench
space_assembly_msgs/FtWrenchStamped
frame_id = attachment
source_frame_number = 对应 raw 样本的硬件帧号
```

ROS 1 的 `roscpp` 会在发布时重写 `Header.seq`，所以本仓库不再把它当作
传感器身份。raw 与 contact topic 都使用独立的 `source_frame_number`；
`header.stamp` 保留 raw publisher 收到该帧的时间（当前 SDK 不提供硬件采样
时间）。`space_assembly_msgs/ContactState` 也增加了相同的 64 位
`source_frame_number` 和显式 `valid` 状态，因此 raw、contact wrench 和 contact state 三条链路的
ROS 1 MD5 都发生变化。升级后必须整体重新编译 `space_assembly_msgs` 及全部
消费者并重启节点；旧 rosbag、未重新编译的订阅者，以及仍订阅
`geometry_msgs/WrenchStamped` 的外部工具均不兼容，需要同步迁移。
Foxglove 的通用消息/Plot 视图可以直接读取字段；只接受标准
`geometry_msgs/WrenchStamped` 的专用可视化需要在不同 topic 上增加显式转换桥。

## 数据读取检查

先确认传感器在线、噪声合理、符号没有明显反向。这里不做正式标定，只看 raw topic。

容器启动不要求提前插入 USB-RS422。需要读取传感器时，先确认串口存在，再授权并启动读取节点：

```bash
ls /dev/ttyUSB*
sudo chmod 666 /dev/ttyUSB0
tools/start_ft_raw_publisher.sh
```

如果设备不是 `/dev/ttyUSB0`，通过 launch 参数覆盖：

```bash
tools/start_ft_raw_publisher.sh serial_port:=/dev/ttyUSB1
```

另一个终端检查 raw topic：

```bash
rostopic echo -n1 /space_assembly/ft_sensor/raw
rostopic hz /space_assembly/ft_sensor/raw
```

## 示教静态采样

当前推荐使用示教采样入口：现场操作者用 Franka Desk / 示教模式手动摆到一个安全静止姿态，然后运行采样脚本。每次脚本只采集当前姿态的一行 raw wrench 均值并追加到 CSV，不自动控制机械臂运动。

先启动 Franka hardware，使 Franka state 可用。采样入口会自行启动唯一的 raw publisher：

```bash
tools/start_hardware.sh
```

每摆好一个静止姿态，运行一次采样：

```bash
tools/collect_ft_calibration_sample.sh
```

建议先采 4-6 个姿态。姿态数量越多，质量、质心和零偏估计越稳；第一版现场验证不强制 10-15 个姿态。每个姿态应尽量改变末端朝向，同时保持末端无接触、线缆不拉扯。

每次采样写入一行静态样本：

```text
index, raw 六维力均值, 当前 attachment TCP 旋转矩阵
```

默认输出：

```text
/tmp/space_assembly_ft_sensor_samples.csv
```

采样完成后，单独求解标定结果：

```bash
tools/solve_ft_calibration.sh
```

求解入口只依赖 CSV 以及自身加载的 robot/maintenance 配置快照，不要求 Franka state，也不启动 raw publisher，因此可在 hardware/control 停止后离线运行。

默认输入/输出：

```text
/tmp/space_assembly_ft_sensor_samples.csv
/tmp/space_assembly_ft_sensor_calibration.yaml
```

手动求解器输出一段未批准的标定 YAML。核对传感器序列号、残差、条件数、样本数和物理参数后，将整段复制到 `robot.yaml/ft_compensation_calibration`，再由审核人员把 `approved` 改为 `true`。不要只复制质量、质心和零偏而丢失身份及质量字段。

如果需要清空旧样本，直接删除旧 CSV 后重新采集：

```bash
rm -f /tmp/space_assembly_ft_sensor_samples.csv
```

`single_pose_bias` 只用于通电检查和方向/量纲确认，不作为正式标定结果。

## 关节目标自动采样

如果已经确认一组 4-6 个安全关节姿态，也可以使用 libfranka 直连工具自动完成“逐点运动、静止采样、求解标定”。这条链路类似 `reset_home`，直接占用 Franka FCI，不启动 `franka_control`、`control.launch` 或自研 controller。

配置文件：

```text
src/space_assembly_bringup/config/maintenance.yaml
```

重点配置：

```yaml
ft_calibration:
  sample_count: 100
  sample_rate_hz: 100.0
  settle_time: 1.0
  wait_timeout: 30.0
  calibration_path: /tmp/space_assembly_ft_sensor_calibration.yaml
  samples_csv: /tmp/space_assembly_ft_sensor_samples.csv

ft_joint_calibration:
  speed_factor: 0.10
  joint_targets:
    - [q1, q2, q3, q4, q5, q6, q7]
```

手动示教和自动关节姿态标定共用 `ft_calibration` 的采样质量与输出参数；
`ft_joint_calibration` 只保留自动运动真正特有的速度和关节目标。字段缺失、拼写
错误或超出代码内固定上限都会在启动时被拒绝，不会回退到隐藏默认值。

`joint_targets` 必须由现场确认安全。工具不会做 IK、碰撞检测或自动目标筛选。
启动前仍会按 Panda 官方硬关节位置限位内缩 `1 mrad` 做 fail-closed 校验；
`speed_factor` 只允许 `[0.01, 1.0]`。采样率、等待/稳定时间、样本数以及
轨迹的派生时长和每周期命令也有不可放宽的有限范围检查。官方位置限位与
FCI 轨迹必要条件见 [Franka robot specifications](https://frankarobotics.github.io/docs/robot_specifications.html)。

raw `frame_id` 必须与 `robot.yaml/sensor_extrinsics/sensor_frame_id` 完全一致。
正式求解前还必须在同一段配置中填写真实、稳定的 `sensor_id`。采样中若
硬件帧号重启/回绕、ROS/steady 时钟回拨，或 source/steady 数据间隔超过
50 ms，当前姿态已经累计的均值会清零并从新 epoch 重新采集，不会跨断流混样。

常规运行：

```bash
tools/calibrate_ft_joint_poses.sh
```

运行期间可以同时打开 Foxglove；不要再启动第二个 raw publisher：

```bash
tools/start_foxglove.sh
```

运行期间不要同时启动：

```bash
tools/start_hardware.sh
tools/start_control_stack.sh
```

自动工具输出路径与手动流程一致：

```text
/tmp/space_assembly_ft_sensor_samples.csv
/tmp/space_assembly_ft_sensor_calibration.yaml
```

`tools/calibrate_ft_joint_poses.sh` 在标定结果 `valid: true` 且 `sensor_id` 与 `robot.yaml` 一致时，会自动把结果写回 `src/space_assembly_bringup/config/robot.yaml` 的 `ft_compensation_calibration` 段，并将该结果标记为 `approved: true`。写回前会保存一份 `robot.yaml.bak` 备份。`maintenance.yaml` 只保存采样参数、输出路径和关节目标，不保存运行时补偿参数。


## 补偿发布

补偿入口默认会同时启动 raw publisher，所以标定完成后通常只需要运行：

```bash
tools/start_ft_contact_publisher.sh
```

`ft_sensor_contact_wrench_publisher` 仍然需要订阅 `/franka_state_controller/franka_states` 来计算当前 `attachment` 姿态。实际实验时，需要先由 `tools/start_hardware.sh` 提供 Franka state；补偿入口本身不启动 `franka_control`。

补偿入口会自行加载 robot/experiment 配置快照，不要求启动 torque controller 或 planner，也不要同时启动单独的 raw publisher。

补偿公式为：

```text
wrench_contact_T = wrench_raw_T - wrench_bias_T - wrench_gravity_T
```

其中重力 wrench 根据当前 `O_T_EE * T_EE_attachment`、标定质量和 `{T}` 中的质心实时计算。

补偿后的 contact wrench 会做一阶低通滤波，参数在 `experiment.yaml` 中配置：

```yaml
ft_contact:
  filter_cutoff_hz: 3.5514399210736487
```

`filter_cutoff_hz` 是连续时间一阶低通的物理截止频率，滤波系数会按相邻 raw
源时间戳间隔计算。示例值与 100 Hz 采样下的离散系数 0.2 等效。
`/space_assembly/ft_sensor/raw` 始终保持原始发布，不做滤波。

## 接触监测与控制隔离

确认补偿后的 contact wrench 在无接触时接近零、手动推力方向正确后，可将 `/space_assembly/ft_sensor/contact_wrench` 接入 Foxglove、`contact_detector`、实验 recorder 或位置导纳控制器。力矩阻抗控制器不订阅该信号，不会把 measured/contact wrench 与 trajectory 前馈 wrench 混合。

`contact_detector` 不会让去抖状态跨越超过 50 ms 的断流、硬件帧号重启或
时钟回拨；steady-time watchdog 在断流或输入被拒绝后主动发布一次
`ContactState.valid=false`，并将接触状态 fail closed。任何新增消费者都必须
同时检查 `valid` 与消息时间新鲜度，不能无限缓存最后一次 `in_contact=true`。
实验 recorder 也只记录 50 ms 内的 fresh wrench，并在 CSV 中写入
`contact_source_time`、`contact_source_frame_number` 和
`contact_source_age`；过期数据写为 `NaN`，不会用新的记录时间重复伪装旧值。
Franka 位姿同样使用 50 ms source/receipt TTL，并在 FT source stamp 两侧
20 ms 窗口内匹配最近状态。contact state、wrench 或 pose 跨 topic 乱序时，
容量受限的两级 pending 队列最多等待 50 ms；硬件 epoch/时钟/gap 变化会清除
旧 pending，边界点不会跨断流或 source frame 跳变插值。

当前控制器唯一的六维前馈输入来自 `ReferenceTrajectoryPoint.has_wrench/wrench`；采样后在 `/space_assembly/control/status` 中发布为 `feedforward_wrench_desired_tcp`。其数值沿当前期望 attachment/TCP 轴表达，是 trajectory 命令数据，不是 FT 测量值。

## 验证

- 无接触、多姿态下，`/space_assembly/ft_sensor/contact_wrench` 应接近零。
- 手动沿传感器已知轴向轻推，Foxglove 中显示的力方向必须和坐标系定义一致。
- 如果标定得到非正质量，优先检查 raw wrench 的符号、单位和 `R_T_S` 定义。
- contact wrench 只用于监测、检测和记录，不进入实时控制力矩路径。
