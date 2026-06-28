# space_assembly_sensor

本包放置末端六维力传感器的非实时工具代码，包括 HPS74B 读取、标定采样、静态标定求解和接触力补偿发布。

当前包不参与 `space_assembly_control` 的 1 kHz 实时闭环。补偿后的 wrench 先作为 topic 供 Foxglove 和日志检查，确认 frame、符号和噪声后，再接入后续力控 benchmark。

HPS74B SDK 原始数据按手册视为 `kgf / kgf*m`。`ft_sensor_reader` 内部使用 `g = 9.80665` 转换后发布 `N / N*m`。

## 坐标系约定

- `{S}`：六维力传感器坐标系，raw wrench 的 `header.frame_id` 应为该坐标系。
- `{E}`：Franka `O_T_EE` 对应的末端控制坐标系，默认输出 frame 为 `panda_EE`。
- `rotation_ee_sensor`：`R_E_S`，把 `{S}` 中的向量转到 `{E}`。
- `position_ee_sensor`：`p_E_S`，传感器测量原点相对 `{E}` 原点的位置，表达在 `{E}`。

## 节点

- `ft_sensor_reader`：通过厂商 SDK 从 RS422 串口读取 HPS74B，并发布 `/space_assembly/ft_sensor/raw`。
- `ft_sensor_calibrator`：分次采集静态样本，并按固定 CAD 外参离线求解质量、质心和等效 wrench 零偏。
- `ft_sensor_compensator`：订阅 raw wrench 和 Franka state，扣除零偏与工具重力项后发布净接触 wrench。
