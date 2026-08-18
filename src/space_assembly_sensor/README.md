# space_assembly_sensor

本包负责 HPS74B 六维力传感器的原始采集、时间配对、静态标定、重力补偿和接触力发布。传感器链路与实时控制路径隔离。

## 进程

- `ft_sensor_raw_publisher`：唯一访问厂商 SDK 的进程，发布 SI 单位 raw wrench。
- `ft_sensor_contact_wrench_publisher`：配对 raw/state，执行一次标定补偿，并从同一补偿样本生成控制低带宽与检测高带宽两路 wrench。

正式标定只使用 `tools/calibrate_ft_joint_poses.sh`，由维护链路一次完成关节运动、静止采样、求解和配置写回。

公共处理代码只分为：

- `ft_sensor.h/.cpp`：安装配置、样本配对、连续时间低通和标定质量门。
- `ft_calibration.h/.cpp`：静态求解、运行时补偿和事务式结果写入。
- `kwcapture.h`：厂商 SDK 接口。

## 配置

节点只读取固定配置根：

```text
/space_assembly/config/robot
/space_assembly/config/experiment
```

`robot.yaml` 保存传感器安装外参、重力、物理 `sensor_id` 和经审核的补偿标定；`experiment.yaml` 分别保存控制与接触检测的滤波截止频率；`maintenance.yaml` 保存采样、输出路径和关节姿态标定参数。

标定结果默认写成 `approved: false` 的 YAML 片段。只有 `valid`、`approved`、传感器身份、版本、样本数、残差和条件数全部通过时，contact publisher 才会发布补偿 wrench。

## 时间与新鲜度

样本配对同时使用消息源时间戳和 steady receipt watermark。单个、重复、回退或超过 50 ms freshness 窗口的 raw 不会产生新输出；检测到新的硬件 epoch 后才清除源顺序并重置滤波器。

两路低通滤波都按相邻有效 raw 源时间戳计算连续时间系数，因此输出不依赖回调抖动或固定发布频率假设。两条消息共享源时间戳、硬件帧号和配对 TCP 位姿，只允许 wrench 数值因滤波带宽而不同：`contact_wrench` 供控制使用，`contact_detection_wrench` 供接触判定和流形采样门控使用。
