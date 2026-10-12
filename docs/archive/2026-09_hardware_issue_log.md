> 历史记录：2026 年 9 月真机调试与问题排查日志，保留原始表述。文中的 NR-CMR、WGC/WGRA、
> `nr_cmr_wgc` 等早期方法名和变体均已退役；当前实验系统见根目录 README 的“实验”与
> “配置命名对照”。

# 真机实验问题

## 2026-09-02 B11 六组对照：最终对接成功，但配准偏差仍被 WGC 掩盖

状态：最终 `NR-CMR + WGC` 方法已经能稳定到达真实对齐位姿，阶段衔接修复也已
生效；当前主要问题收敛为配准本身的系统偏差。不能再用最终 WGC 对齐误差代替
配准误差评价。

### 实验与计算口径

0902 共完成 6 次 B11 对照，覆盖 `target_matrix` 和 `camera_conjugated` 两种
偏差模型，以及 `Hard-NN CMR`、`NR-CMR`、`NR-CMR + WGC` 三种方法：

- `output/trajectory_tracking/20260902_093604_hard_nn_cmr_target_matrix_B11`
- `output/trajectory_tracking/20260902_093811_nr_cmr_target_matrix_B11`
- `output/trajectory_tracking/20260902_094029_nr_cmr_wgc_target_matrix_B11`
- `output/trajectory_tracking/20260902_094347_nr_cmr_wgc_camera_conjugated_B11`
- `output/trajectory_tracking/20260902_094640_nr_cmr_camera_conjugated_B11`
- `output/trajectory_tracking/20260902_094857_hard_nn_cmr_camera_conjugated_B11`

六次实验都依次到达 approach、explore、register、direct_insert/wrench_guide、
hold，`final_contact_established` 均为 true。初始 approach 的计划时长均为
`30 s`，任务在 `29.61--30.35 s` 切换到 explore，说明初始阶段现在只到
female 局部 `+z` 预接近点，再由 `online_contact_probe` 执行唯一一次下降。

配准残差按真实变换组合计算，而不是直接把六维向量相加：

```text
T_residual = T_bias * Exp(applied_delta)
```

其中平移残差表达在示教 female 目标坐标系中，姿态使用 SO(3) rotation vector。
最终误差从 `task_phase=hold` 开始到记录结束，以
`aligned_attachment_pose.csv` 为真值计算位姿误差范数 RMS。整段
`benchmark_summary` 包含 0.10 m 预接近运动及不同初始位置，不能用其全程 RMS
比较最终对齐精度；例如第一组全程平移 RMS 为 `163.4 mm`，但 hold 段只有
`1.98 mm`。

### 配准与最终对齐结果

每个“偏差模型 + 方法”组合本次只有一次，下面结果可以定位系统性现象，但还不能
作为统计显著性结论。NR 和 NR+WGC 在配准完成前使用相同的 local-normal 后端与
流程，两者配准结果的差异属于不同次真机采样的重复性差异，不是 WGC 改善了配准。

| 偏差模型 | 方法 | 初始偏差 平移/旋转 | 配准后残差 平移/旋转 | hold 实际误差 RMS 平移/旋转 |
| --- | --- | ---: | ---: | ---: |
| target B11 | Hard-NN | 4.243 mm / 1.225 deg | **1.713 mm / 0.493 deg** | 1.983 mm / 0.495 deg |
| target B11 | NR | 4.243 mm / 1.225 deg | 2.079 mm / 1.226 deg | 3.220 mm / 1.234 deg |
| target B11 | NR + WGC | 4.243 mm / 1.225 deg | 1.826 mm / 1.232 deg | **0.318 mm / 0.090 deg** |
| camera B11 | Hard-NN | 7.546 mm / 1.227 deg | 2.779 mm / 1.872 deg | 2.033 mm / 1.863 deg |
| camera B11 | NR | 7.546 mm / 1.227 deg | **2.819 mm / 1.753 deg** | 2.124 mm / 1.749 deg |
| camera B11 | NR + WGC | 7.546 mm / 1.227 deg | 2.946 mm / 1.781 deg | **0.256 mm / 0.068 deg** |

两次 WGC 的 hold 段平均实际残差分别为：

- target B11：平移 `[-0.226, -0.135, -0.131] mm`，rotation vector
  `[+0.016, +0.007, +0.084] deg`。
- camera B11：平移 `[-0.156, +0.162, -0.099] mm`，rotation vector
  `[+0.012, +0.007, +0.064] deg`。

因此最终方法的物理对齐效果已经成立，但两组 WGC 在进入接触引导前的配准残差
仍有 `1.83--2.95 mm` 和 `1.23--1.78 deg`。最终小误差主要由接触约束和 WGC
继续修正得到，不能作为 NR 配准准确的证据。

### 主要配准偏差

1. 本批 `target_matrix/B11` 单次对照中，Hard-NN 的姿态修正明显优于 NR。
   已知初始 yaw 为
   `+1.000 deg`；Hard-NN 下发 `-0.633 deg`，剩余约 `+0.365 deg`，方向正确。
   NR 和 NR+WGC 却分别下发 `+0.054 deg`、`+0.087 deg`，使剩余 yaw 达到
   `+1.055 deg`、`+1.088 deg`。NR 在这组数据上几乎没有辨识 yaw，且微小修正
   方向错误。
2. `camera_conjugated/B11` 的初始 yaw 约为 `-1.008 deg`。Hard-NN、NR、
   NR+WGC 分别又下发约 `-0.600 deg`、`-0.572 deg`、`-0.616 deg`，最终 yaw
   残差扩大到 `-1.58--1.63 deg`。三种后端方向一致地错误，说明这不是简单的
   NR 权重问题，更像在线/离线接触分布或 camera 偏差到 female 坐标的目标函数
   不一致。
3. 横向平移虽然都有改善，但 female `y` 修正幅值持续不足。target B11 的
   `y=-3 mm` 最终仍残留约 `-1.3--1.9 mm`；camera B11 的 `y=-6.27 mm`
   仍残留约 `-2.78--2.87 mm`。这是跨后端存在的系统欠修正，不应靠增加 NR
   迭代次数解决。
4. NR 的数值诊断表面健康：处理后有 `912--954` 个观测，quality/inlier 比例
   较高，缩放 Jacobian rank 为 5，条件数约 `5.17--6.34`，robust loss 也下降。
   但真实姿态残差没有下降，再次证明 rank、condition、inlier 和 loss 只能说明
   优化问题数值可求，不能证明修正方向物理正确。

### 接触与数据质量旁证

- 每次探索得到 `1069--1191` 个有效接触点，当前失败不是简单的“样本数量太少”；
  但数量充足不等于空间方向与轨迹相位覆盖充分。
- 全程最大力模为 `10.48--10.92 N`，高于采样有效区间上限 `5 N`；这些尖峰没有
  进入配准样本，但仍需作为真机接触安全与轨迹平滑性指标监控。
- hold 段平均力模只有 `0.28--0.36 N`，平均 `Fz` 约 `-0.20--0.29 N`。
  `final_contact_established=true` 仍只表示曾建立接触，不表示记录结束时持续保持
  `-2 N`。这不影响本次位姿残差比较，但不能用于“持续目标力已收敛”的结论。

### 下一步

1. 冻结当前能够成功的 WGC、导纳参数、预接近和在线探索轨迹；后续只改配准算法
   或离线流形，避免控制效果与配准效果混在一起。
2. 把 `T_bias * Exp(applied_delta)` 的真值残差作为离线回放和真机实验的第一验收
   指标。WGC 前报告配准残差，WGC 后单独报告最终物理对齐误差。
3. 先对 `B00、B09、B10、B11` 各重复至少 3 次，区分固定系统偏差和重复性噪声。
   参数确定后冻结标定集，再使用独立测试集，不能用同一批数据同时拟合和报结果。
4. 优先解决 yaw：保留 0901 提出的分阶段 yaw 粗搜索和方向约束，并要求
   target/camera 两套 B09/B10 离线回放都能给出正确正负方向。当前 camera B11
   三种方法同向错误，不能仅靠调 rotation 权重处理。
5. 对照在线与离线相同 episode、相同轨迹相位及相同 `1--5 N` 接触区间，定位
   female `y` 欠修正和 camera yaw 同向错误来自数据分布还是坐标映射。

## 2026-09-01 CMR yaw 配准方向与幅值异常

状态：未解决。当前证据不支持“底层统一把 yaw 符号写反”，更符合在线/离线
接触分布不一致以及五维联合优化耦合导致的错误极小值。

### 复现实验

使用同一份当前离线流形，分别执行纯 yaw 正负偏置：

- B09：相机 yaw 偏置 `+1 deg`，在 female 局部坐标中的理想修正约为
  `+0.9997 deg`。
- B10：相机 yaw 偏置 `-1 deg`，在 female 局部坐标中的理想修正约为
  `-0.9997 deg`。
- 在线结果目录：
  `output/trajectory_tracking/20260901_093619_hard_nn_cmr_B09` 和
  `output/trajectory_tracking/20260901_093905_hard_nn_cmr_B10`。

在线观测本身保留了正确的正负差异：B09 原始观测平均 `rz=-0.963 deg`，
B10 为 `rz=+0.735 deg`。因此 Franka state、attachment 到 male 外参以及在线
观测写入链路没有表现出统一 yaw 反号。

Hard-NN 对两组数据却都给出负 yaw 修正：

| 偏置 | 理想 yaw 修正 | Hard-NN yaw 修正 | 最终位置误差 | 最终姿态误差 |
| --- | ---: | ---: | ---: | ---: |
| B09 | +1.000 deg | -0.623 deg | 2.411 mm | 1.781 deg |
| B10 | -1.000 deg | -0.776 deg | 3.147 mm | 0.622 deg |

B09/B10 都是纯旋转偏置，理论平移修正接近零，但 Hard-NN 分别产生约
`2.82 mm` 和 `3.23 mm` 的平移修正。两组修正后的观测被拉向相近的正 yaw
区域，说明 Hard-NN 主要在拟合在线/离线数据的共同系统偏差，没有可靠辨识
注入的 yaw 正负。

### NR-CMR 离线回放

使用上述 B09/B10 的全部处理后在线观测，分别对比：

- 当前流形：`src/space_assembly_estimation/lib/offline_data.csv`，19,345 点，
  来源为 `output/runs/20260831_224127_offline_collection_002`。
- 旧流形：
  `output/runs/20260831_212313_offline_collection_001/offline_data.csv`，
  15,893 点。

原生五维 NR-CMR 回放结果：

| 流形 | 偏置 | 理想 yaw 修正 | NR yaw 修正 | 剩余 yaw | 剩余旋转范数 |
| --- | --- | ---: | ---: | ---: | ---: |
| 当前 | B09 | +1.000 deg | -0.216 deg | -1.216 deg | 1.302 deg |
| 当前 | B10 | -1.000 deg | -0.083 deg | +0.917 deg | 0.917 deg |
| 212313 | B09 | +1.000 deg | +0.003 deg | -0.997 deg | 0.997 deg |
| 212313 | B10 | -1.000 deg | +0.000 deg | +1.000 deg | 1.000 deg |

四组回放均通过现有 quality/inlier 门控，缩放 Jacobian rank 均为 5，条件数约
`6.3--8.8`。因此现有质量指标只能说明数值系统可求，不能判断估计是否具有正确
的物理方向。

212313 流形基本不修正两种 yaw；当前流形至少包含一定双向 yaw 信息，不应直接
回退到 212313，但当前五维 NR 对 B09 会把结果进一步带向错误方向。

### Yaw 损失扫描

使用全部在线观测，在 `[-2 deg, +2 deg]` 内以 `0.125 deg` 间隔扫描与 NR-CMR
相同的局部法向 robust loss。

固定其他修正为零时：

| 流形 | B09 最低损失 yaw | B10 最低损失 yaw |
| --- | ---: | ---: |
| 当前 | +0.50 deg | -0.50 deg |
| 212313 | 0.00 deg | -0.75 deg |

当前流形能正确区分 B09/B10 的 yaw 方向，但倾向于只恢复真实幅值的一半；物理
真值 `+/-1 deg` 的 robust loss 反而高于 `+/-0.5 deg`。这说明真实位姿不是当前
在线数据与离线流形构成的目标函数最低点，仅增加迭代次数或调整 LM damping
不能解决该问题。

固定 NR 已估计的 x/y/roll/pitch 后重新扫描，当前流形的 B09 最低点从
`+0.50 deg` 变为 `-0.125 deg`，B10 保持在 `-0.50 deg`。B09 的 yaw 反向由
x/y/roll/pitch、最近邻选择、局部法向和裁剪门控的耦合共同产生，不是单独 yaw
数值雅可比的固定符号错误。

以 yaw 扫描最低点作为 NR 初值后，当前流形 B09 保持 `+0.50 deg`，剩余 yaw
约 `0.50 deg`；B10 最终总修正约 `-0.382 deg`，剩余约 `0.618 deg`。分阶段
初始化优于直接五维 NR，但尚不能恢复完整偏置。

### 同批实验的接触问题

两次实验的笛卡尔跟踪误差较小，最终误差主要来自错误配准目标，而非控制器没有
跟上目标。但最终 `-2 N` 轴向接触没有保持到记录结束：B09/B10 最后一次达到
`0.8 N` 分别在 `81.79 s` 和 `82.03 s`，记录均在 `88.60 s` 结束；最后 5 s
平均力模只有 `0.092 N` 和 `0.084 N`。`final_contact_established: true` 目前只
表示曾经建立过接触，不能作为最终持续接触的验收条件。

### 后续处理

1. 保留当前 19,345 点流形，不回退到 212313 流形。
2. 在继续真机实验前增加可重复的离线回放验收：B09/B10 必须分别输出正、负 yaw
   修正，并报告相对已知偏置的残差，而不能只检查 loss、rank 和 inlier 数。
3. 将配准改为分阶段求解：先做一维 yaw 粗搜索，再固定 yaw 优化
   x/y/roll/pitch；后续 yaw 微调不得跨越粗搜索确认的方向。该方案只能先消除
   五维耦合反向，不能替代流形数据问题的修复。
4. 检查在线以首次接触 male 位姿为 probe frame、离线以示教 female 位姿为
   probe frame 的差异。应优先验证相同确定性 episode、相同阶段和相同接触力区间
   下的对应观测，必要时采用按轨迹阶段/相位匹配的流形，而不是无条件混合全部点。
5. 单独修正最终轴向接触保持逻辑：任务结束条件必须验证接触力持续收敛，不能只
   依赖曾经越过建立接触阈值。
