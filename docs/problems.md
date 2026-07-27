# 真机实验问题

1. [x] 关节 PTP 已移除，benchmark 恢复为全程笛卡尔轨迹规划。
2. 导纳控制参数怎么调，现在接触的时候还是有点不太好，容易抖动跟踪的不柔顺，采集接触流形应该是尽量柔顺一些好点
3. [ ] 将 `/space_assembly/ft_sensor/contact_wrench` 的有效新源帧输出稳定到
   100 Hz。2026-07-26 两次采集均约为 56.35 Hz：debug 为 56.359 Hz，正式
   采集为 56.344 Hz；与此同时 `source_frame_number` 斜率约为 1000 Hz、相邻
   输出平均跳过 17.75 个源帧。这说明传感器原始采集没有慢到 56 Hz，丢帧更可能
   发生在 raw wrench 与 Franka state 配对/发布链路。按 56.35 Hz 计算，16轮×20 s
   最多只有约18,032个唯一输出帧，尚未经过接触/力阈值筛选，因此修好100 Hz之前
   正式profile不可能达到20,000个唯一接触样本。

## 调试记录

### FT 有效新帧 100 Hz

先在机器人静止、控制器不执行轨迹时，分别开终端连续观察至少 20 s：

```bash
rostopic hz /space_assembly/ft_sensor/raw_wrench
rostopic hz /franka_state_controller/franka_states
rostopic hz /space_assembly/ft_sensor/contact_wrench
rosparam get /franka_state_controller/publish_rate
```

按下面的分支定位，不要先改低通滤波截止频率；
`experiment.yaml/ft_contact/filter_cutoff_hz` 控制信号带宽，不决定消息发布频率。

- raw 约 1000 Hz、Franka state 约 100 Hz、contact 约 56 Hz：重点检查
  `FtSamplePairer`。它当前只有一个 `pending_raw_`，等待 state watermark 时新 raw
  会覆盖旧 raw；记录每秒“收到 raw / 收到 state / 配对成功 / pending 被覆盖 /
  stale 或 skew 拒绝”五个计数，确认是哪一项把 100 Hz 降成 56 Hz。
- Franka state 本身约 56 Hz：先检查 `publish_rate`、state controller 是否超载，
  以及同机 ROS callback 是否被长任务阻塞。目标是先让 state 稳定在 95--105 Hz。
- raw 本身约 56 Hz：检查力传感器 SDK 的输出模式、USB/串口链路、驱动轮询周期和
  进程调度；这时不要改配对器。
- 三个 topic 单独都达标、一起运行才下降：检查 CPU 占用、回调队列和日志/CSV
  同步刷盘造成的阻塞，并在关闭 recorder 后复测作对照。

修复后的验收条件：连续 60 s 内 raw 约 1000 Hz、state 约 100 Hz、contact
保持 95--105 Hz；`source_frame_number` 与源时间戳严格递增，无成段 stale/skew
拒绝，也没有相同源身份被重复当成新采样。正式采集前再跑一次
`spiral_collection_debug`，检查 `metadata.yaml` 中的
`duplicate_source_samples_rejected` 和 `offline_data.csv` 连续索引。
