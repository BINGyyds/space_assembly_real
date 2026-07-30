# 真机实验问题

1. [x] 关节 PTP 已移除，benchmark 恢复为全程笛卡尔轨迹规划。
2. [ ] 将 `/space_assembly/ft_sensor/contact_wrench` 的有效新源帧输出稳定到
   100 Hz。2026-07-26 两次采集均约为 56.35 Hz：debug 为 56.359 Hz，正式
   采集为 56.344 Hz；与此同时 `source_frame_number` 斜率约为 1000 Hz、相邻
   输出平均跳过 17.75 个源帧。这说明传感器原始采集没有慢到 56 Hz，丢帧更可能
   发生在 raw wrench 与 Franka state 配对/发布链路。按 56.35 Hz 计算，16轮×20 s
   最多只有约18,032个唯一输出帧，尚未经过接触/力阈值筛选，因此修好100 Hz之前
   正式profile不可能达到20,000个唯一接触样本。
3. [ ] 正式接触流形采集以16个、每个20 s的episode作为首批预算；不足时使用固定
   基础种子和连续全局episode编号确定性续批，最终写满20,000个唯一接触源帧后，
   在当前episode完成退出、回中和稳定段后安全停止。
4. [x] 修复长时间运行后约1 N热零漂越过接触阈值、使在线任务在approach阶段提前
   进入explore的问题。每轮任务先做100帧session tare并等待0.5 s无接触，approach
   只接受新的接触上升沿，触发切换的帧不写入配准观测。

## 调试记录

### 在线实验热零漂误触发

2026-07-30 复现确认：固定1.05 N空载残差在`on=1.0 N`、`on_duration=0.03 s`
下会稳定触发`in_contact=true`。去抖只能抑制短时噪声，不能消除直流热零漂；单纯
抬高阈值还会损失1--3 N轻接触样本。

当前补偿链路保留多姿态标定得到的质量、质心和长期bias，并新增显式session
tare：每次在线任务启动后、任何运动发布前，采集100个新的静止无接触补偿帧作为本轮
六维残差。任务等待校正后的`in_contact=false`连续0.5 s才进入approach；随后只用
`rising_edge`切换explore，并从下一帧开始采集流形观测。tare期间必须保持末端空载
静止，完成日志出现前不得触碰工具。

### FT 有效新帧 100 Hz

先在机器人静止、控制器不执行轨迹时，分别开终端连续观察至少60 s：

```bash
rostopic hz /space_assembly/ft_sensor/raw
rostopic hz /franka_state_controller/franka_states
rostopic hz /space_assembly/ft_sensor/contact_wrench
rostopic delay /franka_state_controller/franka_states
rostopic delay /space_assembly/ft_sensor/contact_wrench
rosparam get /franka_state_controller/publish_rate
```

按下面的分支定位，不要先改低通滤波截止频率；
`experiment.yaml/ft_contact/filter_cutoff_hz` 控制信号带宽，不决定消息发布频率。

- raw 约 1000 Hz、Franka state 约 100 Hz、contact 约 56 Hz：重点检查
  `FtSamplePairer`。2026-07-27 已将单个 `pending_raw_` 改为有界 raw 历史队列，
  并以 Franka state 为输出节拍选择最近且未使用的 raw；真机复测应确认 contact
  与 state 基本同频，且 `source_frame_number` 严格递增。
- Franka state 本身约 56 Hz：先检查 `publish_rate`、state controller 是否超载，
  以及同机 ROS callback 是否被长任务阻塞。目标是先让 state 稳定在 95--105 Hz。
- raw 本身约 56 Hz：检查力传感器 SDK 的输出模式、USB/串口链路、驱动轮询周期和
  进程调度；这时不要改配对器。
- 三个 topic 单独都达标、一起运行才下降：检查 CPU 占用、回调队列和日志/CSV
  同步刷盘造成的阻塞，并在关闭 recorder 后复测作对照。

`experiment.yaml/ft_contact/output_rate_hz: 94.0` 只是均匀发布器的启动周期估计；
后续周期会按 Franka state 的源时间间隔更新，它不是永久的94 Hz上限。仅把该参数
改成100不能修复配对丢帧。

如果 state 保持95--105 Hz且延迟正常，但 contact 延迟接近或超过50 ms，优先检查
contact发布器的预缓存。2026-07-29 已从两帧调整为一帧，以减少约10 ms等待并
保留均匀释放队列；不要先增大50 ms新鲜度阈值，否则会把陈旧力数据送入接触检测
和导纳控制。

同日正式采集复测发现，32帧paced queue会在系统短时高负载后保留约4帧积压：
topic频率仍约94 Hz，但源年龄平均44 ms并持续触发50 ms stale门限。输出队列现已
限制为2帧，满队列时丢弃最旧帧，并在发布前丢弃源年龄超过40 ms的帧。该策略保留
均匀输出，但以新鲜度优先；出现丢帧日志时应排查负载，不得重新加深队列。

2026-07-29 已进一步取消 recorder 对离线样本的100 Hz“最新值轮询”：contact
publisher 在 `FtWrenchStamped.paired_tcp_pose` 中携带实际参与补偿的 Franka state
时间戳和 attachment 位姿；recorder 按 `(source stamp, source frame number)` 将
wrench 与 `ContactState` 事件汇合后写入一次。`robot_timeseries.csv` 仍按100 Hz
记录诊断数据，但不再决定 `offline_data.csv` 是否漏帧或复用姿态。离线CSV改为
每100行或1 s批量刷新，避免逐帧同步刷盘阻塞单线程回调。

修复后的验收条件：连续 60 s 内 raw 约 1000 Hz、state 约 100 Hz、contact
保持 95--105 Hz；`source_frame_number` 与源时间戳严格递增，无成段 stale/skew
拒绝，也没有相同源身份被重复当成新采样。正式采集前再跑一次
`spiral_collection_debug`，检查 `metadata.yaml` 中的
`duplicate_source_samples_rejected`、`duplicate_robot_pose_samples_rejected`、
`expired_contact_wrench_joins`、`expired_contact_state_joins` 和
`pending_contact_join_evictions`；队列溢出应为0，`offline_data.csv` 索引应连续。

### 2026-07-27 正式采集复盘

数据目录：`output/output/20260727_195134_offline_collection_001`。本次文件在
20:01写完，而raw历史队列和均匀发布修复提交 `f557740` 在20:04才完成，所以该批
数据属于修复前链路，不能用于确认当前FT修复已经生效。

- 16轮共320 s探索只写入9,606个有效接触源帧，另拒绝438次重复源身份；距离
  20,000点目标还差10,394点。
- 探索窗口内共有25,833个有效新FT输出，平均80.73 Hz；第7--12轮降至平均
  63.2 Hz，并出现96次大于50 ms的源帧间隔。断流会重置接触去抖，因此这几轮中
  存在较多“力范数已经大于1 N、但 `in_contact=false`”的样本。
- contact源年龄中位数40.35 ms，95分位48.66 ms，已经紧贴50 ms新鲜度上限。
- 9,606行中有2,734行接触流形坐标与前一行完全相同，占28.5%。这些行的FT源身份
  不同，但复用了同一机器人位姿；当前定义满足“唯一FT源帧”，却会降低流形的有效
  位姿覆盖率。
- stage1写入2,823点，stage2写入6,783点，后者贡献70.6%的有效样本。即使FT稳定
  到100 Hz，仅靠16轮也大概率不能达到20,000点，不能用放宽力阈值或新鲜度阈值
  代替增加有效探索时间。

### 后续采集策略

1. 重新编译并重启当前FT节点，先完成60 s静止验收，再跑一次20 s的
   `spiral_collection_debug`；debug未通过前不再执行完整正式采集。
2. 正式采集保留首批16轮。首批结束仍不足20,000点时，在同一recorder进程和同一
   计数器下继续发送每批4--8轮的轨迹；随机参数使用固定基础种子和连续的全局
   episode编号生成，禁止每批重新从episode 0开始而重复同一组轨迹。
3. 以本次30.0个有效样本/s估算约需34轮；FT稳定后预计约需27--34轮。批次方式
   可以避免一次发送约40轮、超过当前25,000点和500 s控制器校验上限的大消息。
4. recorder达到20,000点后不再写入新行，并复用现有安全取消逻辑，在本轮恢复、
   回中和稳定段完成后取消控制器轨迹。
5. 2026-07-29 已把配对结果的机器人状态时间戳和 TCP 位姿直接放入 contact
   message；同一机器人状态最多接受一个接触样本。metadata记录重复身份、汇合超时
   和队列溢出；继续用debug复测，不使用浮点位姿直接判等作为主去重身份。
6. 下一批正式采集将每轮20 s探索从stage1/stage2的10/10 s调整为12/8 s；半径、
   姿态幅值和jitter上限不变。该调整把采样预算从重复较多的低Z区域移到当前单流形
   欠覆盖的下降/高Z接触区域，在线估计不再通过合并旧批次补覆盖。

正式数据验收：`accepted_contact_samples` 必须等于20,000；离线CSV索引连续且无
NaN/Inf；contact源身份严格唯一；重复机器人状态比例应足够低；全程无成段
stale/skew拒绝，且接触力和力矩不超过既定安全范围。
