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

## 数据读取检查

先确认传感器在线、噪声合理、符号没有明显反向。这里不做正式标定，只看 raw topic。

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

## Desk 分次静态采样

当前推荐使用 Franka Desk 摆姿态、每个姿态单独采样。Desk 摆姿态时不要同时运行会占用 FCI 控制权的 controller。

开始新一轮标定前，先清空旧样本：

```bash
rm -f /tmp/space_assembly_ft_sensor_samples.csv
```

每个姿态重复以下流程：

1. 用 Franka Desk 将机械臂移动到一个安全静态姿态。
2. 退出 Desk 示教/引导控制。
3. 启动 Franka state：
   ```bash
   tools/run_hardware.sh
   ```
4. 另一个终端采当前静态样本：
   ```bash
   tools/run_ft_sensor_collect_sample.sh
   ```
5. 采样完成后停止 `run_hardware.sh`，回到 Desk 摆下一个姿态。

每一行静态样本都同时包含：

```text
当前姿态下的 raw 六维力均值
当前 Franka O_T_EE 末端旋转矩阵
```

采集 10-15 个姿态后，离线求解标定结果：

```bash
tools/run_ft_sensor_solve_calibration.sh
```

默认输入/输出：

```text
/tmp/space_assembly_ft_sensor_samples.csv
/tmp/space_assembly_ft_sensor_calibration.yaml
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
