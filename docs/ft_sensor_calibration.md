# 末端六维力传感器标定

本仓库将末端六维力传感器作为非实时链路接入。HPS74B 通过 RS422 转串口读取，raw wrench 先发布为 ROS topic，标定与重力补偿在 `space_assembly_sensor` 中完成；`space_assembly_control` 里的 1 kHz 控制器暂不直接读取该传感器。

## 参考方法

`ref/SingoriX/Core/singorix_tools` 的 `FT_sensor_calib` 使用多姿态静态标定，不是简单单点清零。它在多个静止姿态采集 wrench 均值，基于静力平衡同时估计传感器零偏、末端负载质量、质心和必要的安装外参。

本仓库第一版采用简化路线：

- `ft_sensor_reader` 使用厂商 SDK 读取 HPS74B 数据，并发布为 `geometry_msgs/WrenchStamped`。
- SDK 原始数据按手册视为 `kgf / kgf*m`，节点内部使用 `g = 9.80665` 转换为 `N / N*m`。
- 传感器相对 Franka 末端 `{E}` 的安装变换由 CAD 给出并固定。
- 标定只求解负载质量、质心、力零偏和力矩零偏。
- 补偿后的接触 wrench 先发布到 topic，用于 Foxglove 和日志检查。

## 坐标系

默认约定：

```text
{S}  六维力传感器坐标系
{E}  Franka O_T_EE 对应的末端控制坐标系，默认 frame_id 为 panda_EE
{O}  Franka base/world 坐标系
```

配置参数：

```text
rotation_ee_sensor   R_E_S，将 {S} 中的向量转到 {E}
position_ee_sensor   p_E_S，传感器测量原点相对 {E} 原点的位置，表达在 {E}
gravity_base         {O} 中的重力向量，默认 [0, 0, -9.80665]
```

如果 CAD 给的是法兰系、TCP 系或其他工具系，需要先统一到 `{E}`，不要混用 `panda_link8`、`panda_EE` 和实际 TCP。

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
frame_id = panda_EE
```

## 单姿态通电检查

单姿态平均值只用于检查传感器是否在线、噪声是否合理、符号是否明显反向。它不能作为正式接触力补偿结果。

先授权串口并启动读取节点：

```bash
sudo chmod 666 /dev/ttyUSB0
tools/run_ft_sensor_reader.sh
```

另一个终端检查 raw topic：

```bash
rostopic echo -n1 /space_assembly/ft_sensor/raw
rostopic hz /space_assembly/ft_sensor/raw
```

然后运行单姿态采样：

```bash
tools/run_ft_sensor_calibration.sh mode:=single_pose_bias
```

默认输出：

```text
/tmp/space_assembly_ft_sensor_calibration.yaml
```

## 多姿态静态标定

1. 先启动 Franka state 和 `ft_sensor_reader`。
2. 修改 `src/space_assembly_bringup/config/ft_sensor_calibration.yaml` 中的 CAD 外参。
3. 选择 10-15 个安全静态姿态，重点改变末端姿态方向，避免接触环境。
4. 每个姿态静止后按 Enter，节点会采集 100 个 raw wrench 样本取均值。

运行：

```bash
tools/run_ft_sensor_calibration.sh mode:=multi_pose_static
```

节点会生成：

```text
/tmp/space_assembly_ft_sensor_calibration.yaml
/tmp/space_assembly_ft_sensor_samples.csv
```

将生成 YAML 中的 `mass`、`center_of_mass_ee`、`force_bias_ee`、`torque_bias_ee` 复制回 bringup 配置后，再启动补偿节点。

## 补偿发布

```bash
tools/run_ft_sensor_compensation.sh
```

补偿公式为：

```text
wrench_contact_E = wrench_raw_E - wrench_bias_E - wrench_gravity_E
```

其中重力 wrench 根据当前 `O_T_EE` 姿态、标定质量和 `{E}` 中的质心实时计算。

## 验证

- 无接触、多姿态下，`/space_assembly/ft_sensor/contact_wrench` 应接近零。
- 手动沿传感器已知轴向轻推，Foxglove 中显示的力方向必须和坐标系定义一致。
- 如果标定得到非正质量，优先检查 raw wrench 的符号、单位和 `R_E_S` 定义。
- 符号、frame、噪声和延迟确认前，不要把该 wrench 接入力控闭环。
