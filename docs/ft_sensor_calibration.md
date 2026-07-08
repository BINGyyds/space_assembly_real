# 末端六维力传感器标定

本仓库将末端六维力传感器作为独立传感器链路接入。HPS74B 通过 RS422 转串口读取，raw wrench 先发布为 ROS topic，标定与重力补偿在 `space_assembly_sensor` 中完成；确认坐标、符号和噪声后，可以显式打开 `space_assembly_control` 中的六维力反馈。

## 参考方法

`ref/SingoriX/Core/singorix_tools` 的 `FT_sensor_calib` 使用多姿态静态标定，不是简单单点清零。它在多个静止姿态采集 wrench 均值，基于静力平衡同时估计传感器零偏、末端负载质量、质心和必要的安装外参。

本仓库第一版采用简化路线：

- `ft_sensor_raw_publisher` 使用厂商 SDK 读取 HPS74B 数据，并发布为 `geometry_msgs/WrenchStamped`。
- SDK 原始数据按手册视为 `kgf / kgf*m`，节点内部使用 `g = 9.80665` 转换为 `N / N*m`。
- 传感器相对正式 TCP `{T}=attachment` 的安装变换由 CAD 给出并固定。
- 标定只求解负载质量、质心、力零偏和力矩零偏。
- 补偿后的接触 wrench 先发布到 topic，用于 Foxglove 和日志检查；需要力反馈时再显式接入控制器。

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
geometry_msgs/WrenchStamped
frame_id = 传感器坐标系 {S}
```

补偿节点输出：

```text
/space_assembly/ft_sensor/contact_wrench
geometry_msgs/WrenchStamped
frame_id = attachment
```

## 数据读取检查

先确认传感器在线、噪声合理、符号没有明显反向。这里不做正式标定，只看 raw topic。

容器启动不要求提前插入 USB-RS422。需要读取传感器时，先确认串口存在，再授权并启动读取节点：

```bash
ls /dev/ttyUSB*
sudo chmod 666 /dev/ttyUSB0
tools/run_ft_sensor_raw_publisher.sh
```

如果设备不是 `/dev/ttyUSB0`，通过 launch 参数覆盖：

```bash
tools/run_ft_sensor_raw_publisher.sh serial_port:=/dev/ttyUSB1
```

另一个终端检查 raw topic：

```bash
rostopic echo -n1 /space_assembly/ft_sensor/raw
rostopic hz /space_assembly/ft_sensor/raw
```

## 示教静态采样

当前推荐使用示教采样入口：现场操作者用 Franka Desk / 示教模式手动摆到一个安全静止姿态，然后运行采样脚本。每次脚本只采集当前姿态的一行 raw wrench 均值并追加到 CSV，不自动控制机械臂运动。

先启动 raw publisher 和 Franka hardware，使 raw wrench 与 Franka state 都可用：

```bash
tools/run_ft_sensor_raw_publisher.sh
tools/run_hardware.sh
```

每摆好一个静止姿态，运行一次采样：

```bash
tools/run_ft_sensor_collect_sample.sh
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
tools/run_ft_sensor_solve_calibration.sh
```

默认输入/输出：

```text
/tmp/space_assembly_ft_sensor_samples.csv
/tmp/space_assembly_ft_sensor_calibration.yaml
```

将生成 YAML 中 `ft_sensor_contact_wrench_publisher.calibration` 下的 `mass`、`center_of_mass_tcp`、`force_bias_tcp`、`torque_bias_tcp` 复制回 bringup 配置后，再启动补偿节点。

如果需要清空旧样本，直接删除旧 CSV 后重新采集：

```bash
rm -f /tmp/space_assembly_ft_sensor_samples.csv
```

`single_pose_bias` 只用于通电检查和方向/量纲确认，不作为正式标定结果。

## 关节目标自动采样

如果已经确认一组 4-6 个安全关节姿态，也可以使用 libfranka 直连工具自动完成“逐点运动、静止采样、求解标定”。这条链路类似 `reset_home`，直接占用 Franka FCI，不启动 `franka_control`、`control_stack` 或自研 controller。

配置文件：

```text
src/space_assembly_bringup/config/ft_sensor_joint_pose_calibration.yaml
```

重点配置：

```yaml
motion:
  speed_factor: 0.10
  joint_targets:
    - [q1, q2, q3, q4, q5, q6, q7]
sampling:
  settle_time: 1.0
  sample_count: 100
  sample_rate: 100.0
```

`joint_targets` 必须由现场确认安全。工具不会做 IK、碰撞检测或自动目标筛选。

常规运行：

```bash
tools/run_ft_sensor_joint_pose_calibration.sh
```

如果 raw publisher 已经单独启动：

```bash
tools/run_ft_sensor_joint_pose_calibration.sh start_raw_publisher:=false
```

运行期间可以同时打开：

```bash
tools/run_ft_sensor_raw_publisher.sh
tools/run_foxglove.sh
```

运行期间不要同时启动：

```bash
tools/run_hardware.sh
tools/run_control_stack.sh
```

自动工具输出路径与手动流程一致：

```text
/tmp/space_assembly_ft_sensor_samples.csv
/tmp/space_assembly_ft_sensor_calibration.yaml
```


## 补偿发布

补偿入口默认会同时启动 raw publisher，所以标定完成后通常只需要运行：

```bash
tools/run_ft_sensor_contact_wrench_publisher.sh
```

如果 raw publisher 已经在另一个终端运行：

```bash
tools/run_ft_sensor_contact_wrench_publisher.sh start_raw_publisher:=false
```

`ft_sensor_contact_wrench_publisher` 仍然需要订阅 `/franka_state_controller/franka_states` 来计算当前 `attachment` 姿态。实际实验时，需要先由 `tools/run_hardware.sh` 提供 Franka state；补偿入口本身不启动 `franka_control`。

补偿公式为：

```text
wrench_contact_T = wrench_raw_T - wrench_bias_T - wrench_gravity_T
```

其中重力 wrench 根据当前 `O_T_EE * T_EE_attachment`、标定质量和 `{T}` 中的质心实时计算。

补偿后的 contact wrench 会做一阶低通滤波，参数在 `ft_sensor_calibration.yaml` 中配置：

```yaml
ft_sensor_contact_wrench_publisher:
  publisher:
    filter_alpha: 0.2
```

`filter_alpha=1.0` 表示不滤波。`/space_assembly/ft_sensor/raw` 始终保持原始发布，不做滤波。

## 接入力反馈

确认补偿后的 contact wrench 在无接触时接近零、手动推力方向正确后，可以在控制入口中打开六维力反馈：

```bash
tools/run_control_stack.sh \
  external_wrench_feedback:=true \
  start_contact_wrench_publisher:=true
```

控制器订阅 `/space_assembly/ft_sensor/contact_wrench`，并把该 wrench 与 trajectory/reference 中自带的 wrench 相加后送入阻抗算法。默认配置在 `controller.yaml` 中：

```yaml
external_wrench_feedback:
  enabled: false
  topic: /space_assembly/ft_sensor/contact_wrench
  timeout: 0.05
  scale: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
  max_abs: [50.0, 50.0, 50.0, 5.0, 5.0, 5.0]
```

`/space_assembly/control/status` 中的 `external_wrench_feedback_active` 表示当前周期是否使用了这一路反馈，`external_wrench` 表示实际进入控制算法的六维 wrench。

## 验证

- 无接触、多姿态下，`/space_assembly/ft_sensor/contact_wrench` 应接近零。
- 手动沿传感器已知轴向轻推，Foxglove 中显示的力方向必须和坐标系定义一致。
- 如果标定得到非正质量，优先检查 raw wrench 的符号、单位和 `R_T_S` 定义。
- 符号、frame、噪声和延迟确认前，保持 `external_wrench_feedback:=false`。
