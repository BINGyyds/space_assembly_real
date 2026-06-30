# space_assembly_sensor

本包放置末端六维力传感器的非实时工具代码，包括 HPS74B 读取、标定采样、静态标定求解和接触力补偿发布。

当前包不参与 `space_assembly_control` 的 1 kHz 实时闭环。补偿后的 wrench 先作为 topic 供 Foxglove 和日志检查，确认 frame、符号和噪声后，再接入后续力控 benchmark。

HPS74B SDK 原始数据按手册视为 `kgf / kgf*m`。`ft_sensor_raw_publisher` 内部使用 `g = 9.80665` 转换后发布 `N / N*m`。

## 坐标系约定

- `{S}`：六维力传感器坐标系，raw wrench 的 `header.frame_id` 应为该坐标系。
- `{E}`：Franka `O_T_EE`，只作为硬件接口直接提供的末端坐标系。
- `{T}`：`attachment`，当前正式 TCP frame，补偿后的 contact wrench 默认输出在该坐标系。
- `rotation_ee_tcp` / `position_ee_tcp`：固定的 `T_E_T`，用于把 `O_T_EE` 转到 `attachment`。
- `rotation_tcp_sensor`：`R_T_S`，把 `{S}` 中的向量转到 `{T}`。
- `position_tcp_sensor`：`p_T_S`，传感器测量原点相对 `{T}` 原点的位置，表达在 `{T}`。

## 节点

- `ft_sensor_raw_publisher`：通过厂商 SDK 从 RS422 串口读取 HPS74B，并发布 `/space_assembly/ft_sensor/raw`。
- `ft_sensor_calibrator`：分次采集静态样本，并按固定 CAD 外参离线求解质量、质心和等效 wrench 零偏。
- `ft_sensor_contact_wrench_publisher`：订阅 raw wrench 和 Franka state，扣除零偏与工具重力项后发布净接触 wrench，并对输出做一阶低通滤波。
