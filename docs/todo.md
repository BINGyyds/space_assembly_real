1. [x] FT sensor 示教采样标定，并确认补偿后的 contact wrench 可以稳定用于后续 benchmark 观测。
2. [x] 扩展笛卡尔轨迹规划流程：新增 planner command 入口和两段式 approach -> final trajectory。
3. [x] 真机验证 runtime/planner trajectory：先零增量，再 5-10 mm 小位移，确认 controller status 和 Foxglove 数据。 轨迹跟踪会有抖动情况
4. [x] 控制器调参：基于 hold、单段 trajectory、两段 trajectory 分别记录误差、力矩和限幅状态。
5. [ ] 完成 benchmark：使用 `planner.yaml/default_command/options_yaml` 中的 `multi_cartesian` 轨迹，评估无法完成对接时的接触力、位姿误差和停止条件。
6. [ ] 进一步开展 experiment：采集离线构性空间接触边界点云数据，构建流形，再做在线实验。


## 真机数据采集与接触边界点云

后续 benchmark / experiment 需要先把真机数据采集链路补齐。第一版目标是稳定记录机器人状态、轨迹状态、力传感器数据、接触判定结果和有效接触点；暂不做在线 estimator 闭环。

规划新增 C++ 包 `space_assembly_data`：

- `contact_detector`：订阅 `/space_assembly/ft_sensor/contact_wrench`，基于补偿后的 force norm 输出接触状态。
- `experiment_recorder`：订阅 Franka state、joint state、controller status、planner status、raw/contact wrench、contact state，按固定频率写 CSV。
- `contact_manifold_builder`：C++ 离线工具，从接触点 CSV 整理接触边界数据。

第一版接触判断策略：

- 使用补偿后的 `contact_wrench.force` 范数作为主判据。
- 使用 `contact_on_threshold` / `contact_off_threshold` 双阈值，避免阈值附近反复跳变。
- 增加持续时间判定，过滤瞬时噪声和轨迹抖动。
- torque 先只记录，不作为主接触判据。

数据输出：

- `robot_data.csv`：完整时序数据，包括 q、dq、O_T_EE、O_T_attachment、controller status、planner status、raw wrench、contact wrench、force norm、contact flag。
- `contact_boundary_points.csv`：只保存接触成立时的 attachment 位姿、contact wrench、force norm、command 信息。
- `metadata.yaml`：保存本次实验时间、配置路径、阈值、planner/controller/FT calibration 参数。

现场流程：

```bash
tools/run_hardware.sh
tools/run_control_stack.sh
tools/run_ft_sensor_contact_wrench_publisher.sh
tools/run_data_collection.sh
tools/run_hold_current_pose.sh
tools/run_trajectory_runtime.sh
```

C++ 优先原则：

- 真机实验主链路的 ROS node、接触判定、数据记录和离线接触点整理都优先使用 C++。
- 暂不新增 Python 作为正式实验入口。
- 后续如果需要绘图、训练 MLP 或复杂统计分析，再作为 `tools/analysis/` 下的离线可选工具处理。

真机多轮采集 reset 约束：

- 真机不采用仿真式自动状态 reset；每轮实验结束后应停止 `control_stack` 和 `hardware/franka_control`。
- `tools/run_reset_home.sh` 是 libfranka 直连工具，必须在 `franka_control` 停止后单独运行，避免抢 FCI。
- recorder / planner / estimator 不自动调用 reset，回位作为人工确认后的独立步骤。
- 多轮数据采集时，每轮新建独立 run 目录，并在 `metadata.yaml` 记录 homepos、配置路径和采集时间。

在线 estimator 边界：

- 在线目标位姿估计只作为非实时 ROS 节点运行，不进入 `ros_control` 的 1 kHz update。
- estimator 不直接连接 libfranka，不直接下发力矩，只订阅数据并低频发布 planner command 或 target correction。
- estimator 第一阶段先只记录状态和估计结果，不触发轨迹修正；确认离线 registration 合理后再打开在线修正。
- 在线修正必须限幅，例如限制单次平移和旋转修正，并通过 planner 生成下一段轨迹，不能直接改 controller 当前 reference。
- 如果 estimator 计算较重，需要控制运行频率，并避免占用 `franka_control` 实时线程所在 CPU 资源。

benchmark 与螺旋探索轨迹：

- benchmark 第一版直接使用 `tools/run_trajectory_runtime.sh` 发送 `planner.yaml` 中的 `multi_cartesian` command。
- 当前默认 benchmark 轨迹为当前 attachment -> approach waypoint -> final waypoint；waypoint 用当前 attachment body-frame 相对位姿表达。
- 离线接触流形采集新增 `spiral_exploration` planner 模式，手动触发，不做接触自动触发状态机。
- `spiral_exploration` 参考仿真 `PegSpiralPoseTrajectory`：stage1/stage2 两段半径和 z 深度变化，并叠加 roll/pitch/yaw 正弦姿态振荡。
- 真机首测螺旋探索时先使用小半径、零姿态振荡，确认接触力和轨迹无异常后再接近仿真默认参数。

验证目标：

- 无接触时 `contact=false`。
- 手动推力超过阈值后 `contact=true`。
- 运行轨迹时 `robot_data.csv` 连续记录。
- 接触时 `contact_boundary_points.csv` 追加有效点。
- 所有数据采集节点不连接 FCI，不影响 `franka_control` 和 torque controller。


# 面向特定空间望远镜模块化对接接口的接触构型流形实验与论文执行方案

## 0. 总目标

本文不再主张“适用于任意复杂几何的通用接触流形方法”，而是聚焦一个任务指定的空间望远镜模块化对接接口。核心问题定义为：

> 对于一个已知 CAD、具有复杂几何和紧间隙的模块化对接接口，如何利用仿真生成的接触构型流形，并通过少量真实接触边界观测进行校准，从而在真实机器人上实现低力、可信、可重复的终端对接？

这条主线的优势是明确：你不需要和 Negi 的多几何实验正面对比，而是把工作定位成 **contact manifold 的 sim-to-real deployment**。你的论文应强调三个关键词：**少样本校准、可信插入、空间模块接口地面验证**。

---

## 1. 论文定位与边界

推荐题目可以先定为：

> Few-Shot Sim-to-Real Calibration of Contact Configuration Manifolds for Modular Space Assembly Interfaces

中文表述为：

> 面向空间模块化装配接口的接触构型流形少样本仿真到真机校准方法

论文不应宣称解决自由漂浮空间机器人装配问题，也不应宣称方法已在多种几何上泛化。更稳妥的边界是：本文关注空间望远镜模块化装配中的**终端接口对准与插入阶段**，该阶段可抽象为固定基地面验证平台上的复杂紧间隙接触装配任务。自由漂浮基座控制、远距离相对导航、在轨热变形等问题不在本文范围内。

你需要反复强调：本文的创新不是重新提出 contact manifold，而是解决已有 contact manifold 方法在真实任务接口部署时的一个关键缺口：**仿真流形和真实接触边界存在系统偏差，而完整真实流形采集成本高。**

---

## 2. 整体技术流程

最终系统建议按照下面的闭环组织：

```text
CAD / MuJoCo 接口模型
        ↓
仿真生成参考接触构型流形 M_sim
        ↓
少量真实接触边界点 O_calib
        ↓
估计 sim-to-real 校准参数 θ
        ↓
得到校准后的接触流形 M_calib
        ↓
在线低力接触探索，采集 O_contact
        ↓
SE(3) 接触流形配准，估计接口相对位姿 T_hat
        ↓
计算 confidence / uncertainty
        ↓
可信：SE(3) 阻抗控制对齐并插入
不可信：继续探测或安全回退
```

Kim 等人的 SE(3) 阻抗控制框架建议放在最底层，作为所有方法共享的执行层。它的作用是保证接触探索和插入过程中的低力、稳定和几何一致控制，但不要写成独立贡献。论文里可以说：所有 baseline 与本文方法均使用相同的 SE(3)-consistent impedance controller，因此实验差异主要来自位姿估计和流形校准，而不是控制器调参。

---

## 3. 实验对象与坐标定义

实验对象只做一个特定对接接口是可以的，但这个接口必须被做深。你需要把它定义成一个真实任务接口，而不是一个随手设计的 peg-in-hole 样件。

建议在实验开始前固定以下内容：

| 项目 | 要求 |
|---|---|
| 接口几何 | 使用空间望远镜模块化装配背景下的等效接口，例如异形导向销、限位槽、防错键、定位凸台等 |
| CAD 模型 | 仿真和论文中使用同一套 CAD，明确 peg frame、hole frame、TCP frame |
| 间隙 | 尽量给出名义 clearance；如果能做不同间隙样件更好，但不是必须 |
| 倒角/导向结构 | 保持真实装配接口合理性，避免无倒角导致完全不可插 |
| 真机夹具 | 保证孔端固定可靠，同时允许“重新装夹”实验来验证校准作用 |
| 初始误差 | 统一随机误差范围，例如 x/y ±5 mm，roll/pitch/yaw ±3° 或 ±5° |
| 控制器 | 所有实验组使用同一底层 SE(3) 阻抗控制配置 |

如果只有一个接口，建议至少增加“重新装夹”或“不同样件”作为变化源。这样审稿人不会觉得你只是对一个固定装置调参。

---

## 4. 数据采集闭环

真机阶段的首要目标不是马上插入成功，而是把数据链路跑通。每次实验都应完整记录时序数据、接触判定、接触边界点和元数据。

建议数据目录如下：

```text
runs/
  2026_xx_xx_run_001/
    metadata.yaml
    robot_timeseries.csv
    contact_boundary_points.csv
    registration_result.yaml
    insertion_result.yaml
```

核心字段建议如下：

| 文件 | 内容 |
|---|---|
| `metadata.yaml` | 接口编号、样件编号、装夹状态、控制器参数、FT 标定参数、接触阈值、实验组别 |
| `robot_timeseries.csv` | 时间戳、实际 TCP 位姿、期望 TCP 位姿、跟踪误差、compensated wrench、force norm、contact flag |
| `contact_boundary_points.csv` | 用于校准和配准的真实接触边界点，包含阈值穿越插值得到的 TCP 位姿、wrench 和 force norm |
| `registration_result.yaml` | 配准结果、残差、多初值分散度、confidence、是否触发插入 |
| `insertion_result.yaml` | 成功/失败、峰值力、峰值力矩、插入时间、失败类型 |

这里最关键的是 `contact_boundary_points.csv`。不要直接把 `contact=true` 之后的所有点都当作接触边界，因为这些点可能已经有压入、柔顺变形和滤波延迟。更好的做法是在 contact flag 从 0 到 1 时，取阈值前后两个位姿进行 SE(3) 插值：

\[
T_c = T^- \exp\left(\alpha \log\left((T^-)^{-1}T^+\right)\right)
\]

\[
\alpha = \frac{F_{th}-F^-}{F^+-F^-}
\]

这样得到的点更接近几何接触边界，也更适合和仿真接触流形对齐。

---

## 5. 仿真参考流形生成

仿真阶段需要生成参考接触构型流形 \(\mathcal{M}_{sim}\)。这一部分不要只保存点云，还要保存生成条件，否则后续无法解释 sim-to-real gap。

建议输出：

```text
sim_manifold/
  interface_v1/
    M_sim.npy
    M_sim_downsampled.npy
    normals.npy
    generation_config.yaml
    visualization.html / png
```

生成时需要注意三件事。第一，采样点不要过度集中在大面积平坦或重复区域，否则配准会偏向无辨识度区域。第二，流形点的姿态和平移尺度要统一，例如平移以 mm 为单位、旋转以 rad 或 deg 统一加权。第三，必须保留 downsampling 前后的版本，后续可以做“采样密度是否影响配准”的小消融。

如果你已经做了 SE(3) 几何一致度量，那么这里可以把每个 contact pose 都保存为齐次矩阵，同时额外保存李代数坐标用于 k-d tree 或近邻查询。

---

## 6. 少样本真机校准

第一版不要一上来校准太多参数。建议从低维参数开始：

\[
\theta = [\Delta x, \Delta y, \Delta \psi]
\]

也就是校准孔/夹具相对于仿真模型的平面偏移和 yaw 偏移。这个选择更稳定，也更符合插入任务中最关键的误差来源。如果三维校准效果明确，再扩展到：

\[
\theta = [\Delta x,\Delta y,\Delta z,\Delta roll,\Delta pitch,\Delta yaw]
\]

校准目标函数可以写成：

\[
\min_{\theta}
\sum_{i\in C}
\rho\left(
 d_{SE(3)}\left(q_i(\theta),\Pi_{\mathcal{M}_{sim}}(q_i(\theta))\right)^2
\right)
+ \lambda \|\theta\|^2
\]

其中 \(C\) 是少量真实接触边界点，\(q_i(\theta)\) 是经过校准参数变换后的真实接触位姿，\(\Pi_{\mathcal{M}_{sim}}\) 是投影到仿真流形的最近邻或 learned projection。

建议设置不同校准样本数：

| 校准点数 | 目的 |
|---:|---|
| 0 | sim-only baseline |
| 5 | 极少样本是否有效 |
| 10 | 推荐主结果之一 |
| 20 | 稳定少样本结果 |
| 40 | 接近饱和性能 |

最终论文里最重要的一张图应当是：横轴为真实校准样本数，纵轴为位姿残差、插入成功率或峰值力。你要证明性能随着少量真实点加入快速提升，并在较少样本数后趋于饱和。

---

## 7. 在线配准与可信度判断

在线阶段输入是接触探索得到的 \(\mathcal{O}_{contact}\)，输出是估计位姿 \(\hat{T}\) 和可信度 \(c\)。不要把可信度做得过于复杂，第一版可以用三个量组合。

| 指标 | 含义 |
|---|---|
| 配准残差 \(r\) | 在线观测与校准流形的平均 SE(3) 距离 |
| 多初值分散度 \(\sigma_T\) | 从多个初始扰动配准后，结果是否一致 |
| 观测覆盖度 \(s_{cov}\) | 在线接触点是否覆盖足够多的方向，而不是集中在局部平面或单一边缘 |

可信插入规则可以先写成：

\[
\text{insert if } r < \tau_r,\quad \sigma_{xy}<\tau_{xy},\quad \sigma_R<\tau_R,\quad s_{cov}>\tau_{cov}
\]

阈值不要在最终测试集上调。建议用一小组 validation trials 冻结阈值，然后在 final test trials 上报告结果。

可信度实验的目标不是证明 covariance 完美，而是证明：高 confidence 的 trial 实际成功率更高、峰值力更低；低 confidence 的 trial 更容易失败或需要继续探测。

---

## 8. 插入策略与控制器使用方式

插入策略建议保持简单，不要一开始做复杂控制律。把它设计成 planner-level state machine：

| 状态 | 行为 |
|---|---|
| Approach | 根据初始粗定位到达部分插入或接近接触区域 |
| Probe | 执行低力螺旋/姿态振荡探索，采集接触边界点 |
| Register | 使用校准后的接触流形估计接口位姿和可信度 |
| Insert | 若可信，先小幅回退，再对齐，最后沿插入轴插入 |
| Re-probe / Abort | 若不可信或力过大，追加探测或安全停止 |

Kim 风格的 SE(3) 阻抗控制可以放在 Approach、Probe 和 Insert 的执行层中。建议使用三组固定阻抗参数：低刚度探测、高刚度对齐、中等刚度插入。关键是所有方法组都使用同一组参数，不要让控制器成为不可控变量。

论文中可以这样表述：

> The SE(3)-consistent impedance controller is used as a common execution layer for all methods. The proposed contribution lies in contact-manifold calibration, registration, and confidence-gated insertion rather than in low-level impedance control.

---

## 9. 实验矩阵

只做一个接口时，实验矩阵必须做深。建议最终至少包含下面五组。

| 实验组 | 说明 | 作用 |
|---|---|---|
| Direct insertion | 不做接触流形估计，直接按初始位姿或粗定位插入 | 证明任务难度 |
| Sim-only manifold | 使用仿真流形，不做真机校准 | 暴露 sim-to-real gap |
| Sim + few-shot calibration | 使用少量真实接触点校准仿真流形 | 主贡献 |
| Sim + calibration + confidence gating | 不可信时不盲插，继续探测或停止 | 证明安全性 |
| Dense real manifold upper bound | 可选，用较多真机点构建真实参考流形 | 证明少样本校准接近完整真机采样 |

每组测试建议至少覆盖多种随机初始误差。为了 RA-L 级别的说服力，最终测试集最好达到 30–50 次有效 trial；如果时间允许，完整实验总量达到 100 次以上会更稳。

建议初始误差设置为：

\[
x,y \sim U(-5,5)\text{ mm}
\]

\[
roll,pitch,yaw \sim U(-3^\circ,3^\circ)
\]

如果你的接口对姿态误差更敏感，可以额外设置一个 difficult split，例如 yaw 或 pitch 扩大到 \(5^\circ\)。

---

## 10. 评价指标与图表

主指标不要只看成功率。对于空间模块化装配背景，低力和可信失败同样重要。

| 指标 | 解释 |
|---|---|
| Success rate | 是否最终插入到目标深度 |
| Peak force / torque | 是否降低损伤风险 |
| Mean contact force during insertion | 插入过程是否平稳 |
| Online probing time | 终端操作效率 |
| Calibration sample count | 少样本价值 |
| Registration residual | 流形对齐质量 |
| Estimated pose error | 如果能获得真值或高精度近似，应报告 |
| Confidence-success correlation | 可信度是否有实际意义 |
| Failure mode | 卡滞、过力、安全停止、估计不可信 |

论文建议准备以下图：

| 图 | 内容 |
|---|---|
| Fig. 1 | 空间模块化接口和实验平台总览 |
| Fig. 2 | 方法 pipeline，从仿真流形到真机校准再到可信插入 |
| Fig. 3 | 仿真流形、真实少样本点、校准前后对齐效果 |
| Fig. 4 | 校准样本数 vs 成功率/残差/峰值力 |
| Fig. 5 | direct、sim-only、calib、calib+confidence 的成功率和峰值力对比 |
| Fig. 6 | confidence 与实际失败率/位姿误差关系 |
| Fig. 7 | 典型成功和失败 trial 的力曲线 |

如果篇幅有限，Fig. 3、Fig. 4、Fig. 5 是最关键的三张。

---

## 11. 阶段性执行顺序

不要同时推进所有模块。建议按下面顺序做，每一阶段都有明确产出。

### Phase A：冻结实验对象和数据格式

目标是固定接口几何、坐标系、控制器参数和数据 schema。产出包括接口 CAD、frame 定义图、metadata 模板、CSV 字段模板和一次无接触/手动接触数据采集结果。

判断标准是：任意一次实验都能被完整记录，并且能从 CSV 还原 TCP 位姿、contact wrench 和 contact flag。

### Phase B：仿真流形与 sim-only baseline

目标是生成 \(\mathcal{M}_{sim}\)，并在真机上直接使用仿真流形做在线接触配准，不做校准。产出包括仿真流形可视化、sim-only 的配准残差、成功率和失败案例。

这一阶段很重要，因为如果 sim-only 已经非常好，论文就不能主打 sim-to-real gap，需要转向“少样本替代完整真实流形”或“可信度降低失败风险”。

### Phase C：少样本校准

目标是采集少量真实接触边界点，优化 \(\theta\)，并证明校准后残差下降。产出包括校准前后流形对齐图、不同样本数的校准曲线，以及 validation set 上的性能提升。

判断标准是：校准后在独立验证数据上的接触流形距离明显下降，并且插入实验趋势改善。

### Phase D：在线配准与 confidence gating

目标是将校准流形用于在线接触观测，输出 \(\hat{T}\)、残差、多初值分散度和 coverage，并用 validation set 冻结 confidence 阈值。产出包括 high/low confidence 分组统计。

判断标准是：high confidence trial 的成功率明显高于 low confidence trial，或者 low confidence 能提前发现潜在失败。

### Phase E：最终测试与论文图表

目标是在冻结参数后完成最终测试。不要再根据 test result 改阈值和参数。产出包括最终表格、主要图、失败案例分析和实验视频素材。

判断标准是：至少能清楚证明 calib 优于 sim-only，calib+confidence 优于盲插入或盲执行。

---

## 12. 风险与转向方案

| 风险 | 现象 | 转向方案 |
|---|---|---|
| sim-only 已经很好 | 校准提升不明显 | 把重点改为少样本替代 dense real manifold，并强调 confidence gating 和低力安全 |
| 校准不稳定 | 不同初值优化出不同 θ | 先降维到 \([\Delta x,\Delta y,\Delta yaw]\)，并加正则项和参数边界 |
| contact flag 噪声大 | 接触点漂移明显 | 使用滞回阈值、持续时间过滤和阈值穿越插值 |
| 位姿真值难获取 | 无法报告绝对误差 | 用插入成功率、峰值力、流形残差、重复装夹一致性作为主要指标 |
| 插入失败过多 | 随机初始误差太大或控制太硬 | 先缩小误差范围验证 pipeline，再逐步扩大 difficulty split |
| 论文显得太应用 | 方法贡献不突出 | 强调 sim-to-real contact manifold calibration 和 confidence-gated insertion 的算法闭环 |

---

## 13. RA-L 论文结构建议

RA-L 版本需要压缩，不能把所有背景都展开。建议结构如下：

```text
I. Introduction
   - 复杂紧间隙装配与空间模块化接口背景
   - 现有 contact manifold 方法的部署缺口
   - 本文贡献

II. Problem Formulation
   - 接触构型流形定义
   - 仿真流形与真实观测之间的校准问题

III. Method
   A. Simulation-generated contact configuration manifold
   B. Few-shot real contact boundary calibration
   C. SE(3) registration and confidence estimation
   D. Impedance-based probing and insertion execution

IV. Experiments
   - interface and real-robot setup
   - baselines
   - sample-efficiency calibration result
   - insertion success and force comparison
   - confidence analysis

V. Conclusion
```

贡献建议写成三条：

1. 提出针对任务指定模块化对接接口的仿真接触构型流形少样本真机校准方法。
2. 提出 SE(3) 一致的接触流形配准与可信度评估，用于判断接触观测是否足以支持安全插入。
3. 在空间望远镜模块化对接接口地面验证平台上验证该方法，相比 direct insertion 和未校准仿真流形，提高成功率并降低峰值接触力，同时减少真实离线采样需求。

Kim 的 SE(3) 阻抗控制只放在 Method D 和实验设置中，用一小段说明，不作为贡献。

---

## 14. 最小可发表版本

如果时间有限，最小可发表版本只需要完成下面四件事：

| 必须完成 | 说明 |
|---|---|
| 一个真实任务接口 | 明确空间模块化接口背景、CAD、坐标系和间隙 |
| sim-only vs sim+calib | 证明少样本校准确实缩小 sim-to-real gap |
| direct insertion vs calibrated manifold | 证明插入成功率和峰值力改善 |
| confidence 分析 | 证明估计是否可靠可以被提前判断 |

只要这四件事数据扎实，一个接口也可以支撑一篇方法型短文。不要为了追求“通用性”临时加几个质量不高的几何样件，那样反而会削弱论文主线。

---

## 15. 最终写作口径

最推荐的摘要口径是：

> Existing contact-manifold-based insertion methods assume that the reference contact manifold can be reliably obtained for the real assembly system. However, for modular space assembly interfaces, collecting a dense real contact manifold is costly and potentially risky, while a purely simulated manifold suffers from sim-to-real mismatch. This paper proposes a few-shot sim-to-real calibration method for contact configuration manifolds. A reference manifold is generated from simulation, calibrated using a small number of real contact boundary observations, and used for SE(3) pose refinement during online contact probing. A confidence-gated insertion policy prevents blind insertion when the estimate is unreliable. Experiments on a modular space assembly interface demonstrate improved insertion success and reduced peak contact forces compared with direct insertion and uncalibrated simulation manifolds.

这段话准确、克制，而且能把你的工作和 Negi 原文区分开。
