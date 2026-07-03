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

## 自动多姿态静态采样

当前推荐使用自动采样入口：节点按配置中的 `attachment` 相对目标列表逐点运动，到位静止后采集 raw wrench 均值并写入 CSV。运动链路使用官方 `position_joint_trajectory_controller`，不启动自研 torque controller。

启动自动采样。该入口会先采样写入 CSV，采样成功后自动读取 CSV 求解标定结果：

```bash
tools/run_ft_sensor_auto_sampling.sh
```

第一次真机验证时，先把 `src/space_assembly_bringup/config/ft_sensor_auto_sampling.yaml` 中的目标列表缩成 1-2 个小位姿。目标写法为：

```text
[x, y, z, rx, ry, rz]
```

单位为 `m` 和 `rad`，增量表达在启动时 `attachment` body frame 中。节点内部会执行：

```text
T_O_attachment_target = T_O_attachment_start * Exp(delta_body)
T_O_EE_target = T_O_attachment_target * inverse(T_EE_attachment)
```

然后用 `space_assembly_model::RobotModel` 基于 `franka_description` 无手爪 URDF 求解 `panda_link7` IK，并向 `/position_joint_trajectory_controller/command` 下发 7 维关节轨迹。

每个目标点会写入一行静态样本：

```text
index, raw 六维力均值, 当前 attachment TCP 旋转矩阵
```

默认输出：

```text
/tmp/space_assembly_ft_sensor_samples.csv
```

自动采样默认 `overwrite_samples: true`，每次启动会重新写 CSV 表头并覆盖旧样本。如果需要追加到已有 CSV，再在 `ft_sensor_auto_sampling.yaml` 中改为 `false`。

默认输入/输出：

```text
/tmp/space_assembly_ft_sensor_samples.csv
/tmp/space_assembly_ft_sensor_calibration.yaml
```

将生成 YAML 中 `ft_sensor_contact_wrench_publisher.calibration` 下的 `mass`、`center_of_mass_tcp`、`force_bias_tcp`、`torque_bias_tcp` 复制回 bringup 配置后，再启动补偿节点。

## 补偿发布

补偿入口默认会同时启动 raw publisher，所以标定完成后通常只需要运行：

```bash
tools/run_ft_sensor_contact_wrench_publisher.sh
```

如果 raw publisher 已经在另一个终端运行：

```bash
tools/run_ft_sensor_contact_wrench_publisher.sh start_raw_publisher:=false
```

`ft_sensor_contact_wrench_publisher` 仍然需要订阅 `/franka_state_controller/franka_states` 来计算当前 `attachment` 姿态。实际实验时，需要先由 `tools/run_cartesian_impedance_control.sh` 或硬件层提供 Franka state；补偿入口本身不启动 `franka_control`。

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
tools/run_cartesian_impedance_control.sh \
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
