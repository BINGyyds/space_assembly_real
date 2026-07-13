# space_assembly_sensor

本包负责 HPS74B 六维力传感器的原始采集、时间配对、静态标定、重力补偿和接触力发布。传感器链路与 `space_assembly_control` 的 1 kHz 力矩路径隔离。

## 进程

- `ft_sensor_raw_publisher`：唯一访问厂商 SDK 的进程，发布 SI 单位 raw wrench。
- `ft_sensor_calibrator`：采集静态样本或求解多姿态标定。
- `ft_sensor_contact_wrench_publisher`：配对 raw/state，执行标定补偿和低通滤波。

公共处理代码只分为：

- `ft_sensor.h/.cpp`：安装配置、样本配对、连续时间低通和标定质量门。
- `ft_calibration.h/.cpp`：静态求解、运行时补偿和事务式结果写入。
- `kwcapture.h`：厂商 SDK 接口。

## 配置

节点只读取固定配置根：

```text
/space_assembly/config/robot
/space_assembly/config/experiment
/space_assembly/config/maintenance
```

`robot.yaml` 保存传感器安装外参、重力、物理 `sensor_id` 和经审核的补偿标定；`experiment.yaml` 保存接触力滤波截止频率；`maintenance.yaml` 保存采样、输出路径和关节姿态标定参数。

标定结果默认写成 `approved: false` 的 YAML 片段。只有 `valid`、`approved`、传感器身份、版本、样本数、残差和条件数全部通过时，contact publisher 才会发布补偿 wrench。

## 时间与新鲜度

样本配对同时使用消息源时间戳和 steady receipt watermark。单个、重复、回退或超过 50 ms freshness 窗口的 raw 不会产生新输出；检测到新的硬件 epoch 后才清除源顺序并重置滤波器。

低通滤波按相邻有效 raw 源时间戳计算连续时间系数，因此输出不依赖回调抖动或固定发布频率假设。
