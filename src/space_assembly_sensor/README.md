# space_assembly_sensor

本包放置末端六维力传感器的非实时工具代码，包括 HPS74B 读取、标定采样、静态标定求解和接触力补偿发布。

当前包不参与 `space_assembly_control` 的 1 kHz 实时闭环。补偿后的 wrench 先作为 topic 供 Foxglove 和日志检查，确认 frame、符号和噪声后，再接入后续力控 benchmark。

HPS74B SDK 原始数据按手册视为 `kgf / kgf*m`。`ft_sensor_raw_publisher` 内部使用 `g = 9.80665` 转换后发布 `N / N*m`。

raw 与 contact topic 使用 `space_assembly_msgs/FtWrenchStamped`。ROS 1
发布层会改写 `Header.seq`，因此 SDK 的完整 64 位帧号保存在独立的
`source_frame_number`；`header.stamp` 是 raw publisher 收到该 SDK 帧的时间。
raw/state 配对会等到 Franka state 的源时间水位线到达或越过 raw stamp，
再从 raw 前后窗口选择时间差最小的 state（等距时取更新的一侧）；水位线未到
且等待超过 50 ms 时丢弃 raw，不复用旧姿态。交互标定器还会严格检查 raw
`header.frame_id` 与机器人 profile 的 `sensor_frame_id` 完全一致，不匹配的样本不计入标定。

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
- `ft_sensor_contact_wrench_publisher`：用源时间匹配 fresh raw wrench 与 Franka state，扣除零偏与工具重力项后发布一次净接触 wrench，并按 `filter_cutoff_hz` 做连续时间一阶低通滤波。任一源超过 50 ms 不再输出。

## 配置迁移

FT calibration/contact launch 的旧 `config` 文件参数现在默认为空。未显式给出
文件时，物理安装、重力和批准标定只读 robot profile，采样/滤波等非物理参数使用
代码默认；显式旧文件会加载到 `/space_assembly/legacy/...`，mode、sensor id 等
启动 scalar 则独立放在 `/space_assembly/overrides/...`。legacy
`filter_alpha/publish_rate` 不会重新启用，非单位 wrench scale 会直接拒绝迁移。
未显式传入 `mode` 或 `sensor_id_override` 时不会创建 override，标定节点会使用
legacy（若明确选择）或代码默认值。
