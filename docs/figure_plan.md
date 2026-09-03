# 论文图表最终生产规范

> 状态：2026-07-30，与 [`paper_plan.md`](paper_plan.md) 的粗到细故事同步。
> 本文档定义投稿版 Fig. 1–Fig. 6、补充图、视觉语义、统计口径和交付门槛。
> 当前 `output/paper_figures` 中的文件仅是候选图或诊断图，不等于已经获得投稿证据。
>
> **当前真机边界**：正式实验固定为Benchmark、single-start Symmetric CMR、
> NR-CMR和NR-CMR+WGRA。三种CMR系统共用19,345点离线流形、同一在线探索及
> $K=80$；任何“缩短探索”结论仍需独立budget sweep，不能由当前真机结果推出。
>
> **Archived pre-freeze design：** 下文凡将3 s、matched $2\times2$、60+40、8:2、
> `basic`、`proposed`或wrench-only作为当前正式实验的要求，均为冻结前历史候选，
> 不属于本轮四组证据。单纯表示子图布局的`2×2`不受此说明影响。

## 1. 图表要服务的唯一故事

整套图只证明一条主线：

> **有限时长的接触流形配准负责把系统送入局部捕获域；正常对接接触中的任务相关
> residual wrench 负责消除剩余对准误差。二者互补，使主动探索可以缩短，而不是要求
> 短配准本身直接产生最终精确位姿。**

图表顺序必须对应六个连续问题：

| 主文图 | 唯一问题 | 证据角色 | 当前状态 |
| --- | --- | --- | --- |
| Fig. 1 | 任务是什么，误差和可用信息在哪里？ | 任务定义 | `fig01_task_overview` 为候选构图 |
| Fig. 2 | 两阶段方法如何分工并形成闭环？ | 方法定义 | `fig02_method_framework` 为候选构图 |
| Fig. 3 | 缩短探索是否形成更好的预算—任务性能折中？ | 效率主证据 | **缺失：budget Pareto + 重复试验** |
| Fig. 4 | 短配准与 wrench 修正是否具有因果互补性？ | 核心消融 | `figP01_preliminary_component_evidence` 仅为不完整候选 |
| Fig. 5 | 组合方法是否在随机扰动下扩大局部可用域？ | 仿真鲁棒性与边界 | **缺失：二维捕获域 + 随机统计** |
| Fig. 6 | 固定基地面实验是否复现核心趋势？ | 端到端外部有效性 | **缺失：真机汇总与物理完成证据** |

主文不再使用单一 B11 柱状 dashboard 或单一 pitch sweep 代替统计结论。代表性时序、
分量响应和单维敏感性均属于诊断或补充证据。

---

## 2. Fig. 1 — Task definition and three-stage challenge

### 单一命题

空间模块终端对接的困难来自已知接口几何下的未知任务相关位姿误差；系统只能使用有偏
先验、机器人状态和接触 wrench，真实目标 frame 只用于离线评价。

### 最终版式

- 全双栏，建议宽 `7.16 in`、高 `2.8–3.2 in`。
- **(a) Application and frames**：机器人、服务模块、target module、male/female interface，
  只保留必要的 $\{\mathrm B\}$、$\{\mathrm S\}$、$\{\mathrm M\}$、$\{\mathrm F\}$。
- **(b) Interface close-up**：展示复杂导向接触、横向/姿态误差和独立轴向任务进度，目标
  写成 ${}^{\mathrm F}_{\mathrm M}T\rightarrow{}^{\mathrm F}_{\mathrm M}T^\star$；若显示
  离线评价误差，则写 ${}^{\mathrm G}_{\mathrm M}T\rightarrow I$，并把
  $\{\mathrm G\}$ 明确标为 `evaluation only`。
- **(c) Task chronology**：biased approach → fixed-budget low-force probing → task-coupled
  docking。仿真与真机只作为 validation domains 小标识，不在此图报告结果。

### 所需素材

- 实际接口 CAD 的简化矢量轮廓；
- 仿真/真机一致的 male、female、sensor、Base frame 定义；
- 有偏视觉先验 $\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,v}$；
- 独立标定并冻结的评价真值来源说明。

### 图中必须明确

- 规划箭头指向估计目标，不指向评价真值；
- evaluation-only 信息用灰色虚线或锁形图标隔离；
- 当前任务为 task-relevant 5-DoF refinement，$z$ 是独立任务进度；
- 论文场景是 terminal modular docking，不暗示已完成在轨验证。

### 图注要点

- 说明接口几何已知而目标位姿先验有偏；
- 列出在线可用信号；
- 说明真值只用于离线指标；
- 说明仿真与地面实验代表相同终端对接阶段。

### 不能作出的主张

- 不把固定基地面平台称为自由漂浮或在轨验证；
- 不把任务图中的真值 frame 暗示为控制器输入；
- 不宣称完整 6-DoF 接触位姿估计；
- 不在概念图中加入成功率、精度或低力结论。

### 当前候选图的处理

`fig01_task_overview` 可保留其三 panel 构图，但投稿前必须消除标题、公式、图例和模块文字
之间的重叠；减少句子式标签；用图注承担解释。候选图不是可直接投稿的终稿。

---

## 3. Fig. 2 — Coarse-to-fine method architecture

### 单一命题

短时流形模块只输出局部捕获初始化，随后 residual-wrench 外层在正常对接中连续生成参考
修正；平台柔顺执行层是所有方法共享的非贡献组件。

### 最终版式

- 全双栏，建议宽 `7.16 in`、高 `2.7–3.1 in`。
- 顶部窄带：**Prior / offline reference**，仅放参考接触流形 $\mathcal M$。
- 左侧浅蓝区：**I. Short contact initialization**：
  biased prior → fixed-budget probe → raw/deduplicated/coverage-selected observations
  $\mathcal O_{N_r}$ → manifold registration → coarse estimate
  $\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,0}$。
- 中间浅绿区：**II. Residual interaction refinement**：

  $$
  {}^{\mathrm M}\widetilde F_a
  =E_a({}^{\mathrm M}F_{\mathrm{ext}}-{}^{\mathrm M}F^{\star}),
  \qquad E_a\in\mathbb R^{5\times6},
  $$

  $$
  \widetilde f_{xy}\rightarrow v_{r,xy},
  \qquad
  \widetilde n_{xyz}\rightarrow\omega_r,
  \qquad
  z_r(t)\text{ independently planned}.
  $$

- 右侧灰区：**Shared execution**，明确区分 simulation impedance 与 hardware
  admittance/inner servo，但不展开两套控制推导。真机外层若消费 $x,y,\mathrm{rpy}$
  wrench，内层必须关闭相同通道的 wrench 注入，避免双环重复消费。
- 绿色粗线表示外层物理 wrench 闭环；深灰细线表示共享执行反馈。

### 所需数据/模型信息

- $N_r$ 必须是最终 selected registration poses，不是全部 contact detections；
- wrench 从 $\{\mathrm S\}$ 到实际 male 对接中心 $\{\mathrm M\}$ 的完整对偶伴随变换：
  ${}^{\mathrm M}F_{\mathrm{ext}}=
  \operatorname{Ad}_{{}^{\mathrm M}_{\mathrm S}T}^{-\top}
  {}^{\mathrm S}F_{\mathrm{ext}}$；
- 若参考率采用 reference-male body frame，则继续画出
  ${}^{\mathrm M_r}F_{\mathrm{ext}}=
  \operatorname{Ad}_{{}^{\mathrm M_r}_{\mathrm M}T}^{-\top}
  {}^{\mathrm M}F_{\mathrm{ext}}$；当前实现若仍使用小跟踪误差近似，图注必须明示；
- 输出止于平台无关的 $T_r,V_r$；
- 共享执行层增益、限幅和终止规则在图注或参数表中冻结。

### 图中必须明确

- 继承的 contact-manifold initialization 与本文 task-coupled refinement 使用不同视觉层级；
- 当前仿真是无接触 tare 后 ${}^{\mathrm M}F^\star=0$ 的理想特例，不把尚未实现的
  非零/深度调度正确接触基线画成当前贡献；真机若采用非零基线须预标定并冻结；
- $f_z$ 不进入目标修正或轴向进度调节；
- proposed 固定包含 60 个主动观测与 40 个任务接触观测的 8:2 锚定式再配准。

### 图注要点

- 给出两阶段职责分工；
- 说明 3 s / 60 是当前主配置而非普适最优值；
- 说明所有 baseline 在同一平台共享执行层；
- 标明二次更新复用正常任务接触，不增加第二段搜索动作。

### 不能作出的主张

- 不把 contact-manifold registration 或 SE(3) impedance 写成本文原创；
- 不写 `zero-wrench equilibrium guarantees alignment`；
- 不把 60 个 selected poses 写成系统只感知了 60 次接触；
- 不把 60/40 点数比例误写成 8:2 数据权重。

### 当前候选图的处理

`fig02_method_framework` 只作为信息结构候选。终稿必须减少框内文字、取消大标题与分区标题
重叠、避免箭头交叉，并将核心信息压缩为“输入—变换—输出”。

---

## 4. Fig. 3 — Exploration-budget Pareto

### 单一命题

与把精度全部前置到长时间探索相比，短时粗初始化加任务中精修在主动信息成本、总任务
时间、完成能力和交互载荷之间形成更好的折中。

### 最终版式

- 全双栏，建议 `2×2` 或 `1×3`，不超过四个 panel。
- **(a) Information budget**：探索时长对 raw detections、deduplicated observations、
  selected poses 和 registration latency；selected poses 用独立 marker，不能与原始点数混淆。
- **(b) Task performance**：探索时长对 completion probability/Wilson CI，以及末段
  translation/rotation error 的中位数和 IQR。
- **(c) Efficiency**：time-to-completion 或 total task time；主文选择一种公平协议，另一种
  放补充材料。
- **(d) Interaction load**：探索阶段和完整任务阶段的 wrist-force/torque peak、P95 或
  impulse。主文最多选两个预注册指标，避免指标挑选。

如版面有限，优先保留 `(b)` 和一个真正的 Pareto scatter：横轴 active probing time，
纵轴 task completion/final error，marker 大小表示 full-task wrench impulse。

### 所需数据

- 探索时长至少 `1/2/3/4/6/8/10/20 s`；
- 每个预算使用相同测试偏差和多个随机 seed；
- 同时记录 fixed-total-time 与 fixed-post-estimation-time 两种协议；
- 对比至少包含 manifold-only/fixed-reference 与 Ours(primary)；
- raw、deduplicated、selected pose counts 和 registration latency；
- measured wrist wrench 的明确积分窗口。

### 统计编码

- 连续指标：中位数 + IQR，必要时显示全部 trial 淡点；
- completion：比例 + Wilson 95% CI；
- 同一初始偏差采用连线或 paired difference；
- 明确每个预算的 trial 数 $n$ 和 seed 数；
- 不以平滑样条掩盖离散预算点。

### 图注要点

- 写明预算集合、每点 $n$、偏差分布和随机化范围；
- 写明主图采用 fixed-total-time 还是 fixed-post-estimation-time；
- 写明 wrench 是腕部测量/估计量及统计窗口；
- 说明 3 s / 60 是数据支持的折中点，而非理论最优。

### 不能作出的主张

- 当前只有 B11 的 3 s 与 10 s 单例，不能称 Pareto；
- 当前 12.1 N 对 4.8 N 使用不同探索轨迹幅值，不能归因于算法本身；
- 不从两个预算点推断单调性或饱和点；
- 不把 active exploration time 等同于 total task time。

### 当前缺口

本图尚未生成。旧的 B11 六柱图不得作为 Fig. 3 替代品。

---

## 5. Fig. 4 — Matched factorial ablation

### 单一命题

在相同 3 s 探索动作和共享执行层下，短流形配准与 residual-wrench 参考修正具有互补作用；
任何一个组件单独存在都不能解释组合方法的性能。

### 最终版式

- 全双栏，建议宽 `7.16 in`、高 `2.7–3.2 in`。
- 左侧：严格的 $2\times2$ component matrix：

  | Matched 3 s probe | Registration | Wrench adaptation |
  | ---: | ---: | ---: |
  | yes | off | off |
  | yes | on | off |
  | yes | off | on |
  | yes | on | on |

- 中间：每个格的 completion、precision 与连续误差分布；优先用 paired dot/interval plot，
  不只显示均值柱。
- 右侧：组合相对两个单组件方法的 paired improvement，可标出 B08 等失败 case。
- `direct wrench-only` 作为附加捕获域对照，不得替代 matched-probe 因子格。

### 所需数据

- 当前缺失的 `matched 3 s probe + discard registration + fixed reference`；
- 四组完全相同的探索轨迹、初始偏差、执行时限、内层增益、饱和和停止判据；
- 多随机 seed，而非每个 B00–B12 单次确定性运行；
- physical completion、final pose error、total time 和 wrist-wrench load；
- 若使用 B00–B12，必须同时给出实际任务 frame 初始误差。

### 统计编码

- completion 使用比例与 Wilson CI；
- 连续误差使用 paired median difference 和区间；
- 可报告 interaction effect，但需明确模型/检验与重复单位；
- B00–B12 单次结果只写 prescribed-case coverage。

### 图注要点

- 明确 matched probe 的动作即使丢弃数据也完全执行；
- 明确二次配准是固定方法步骤，且四格因子实验共享该步骤的开关定义；
- 写明 success/precision 的独立判据和末段窗口；
- 写明 trial/seed 数及公平时限协议。

### 不能作出的主张

- 当前四行 `direct / probe / fixed / primary` 不是完整 $2\times2$ 因子设计；
- 不能由单次 12/13 推断成功概率或统计显著性；
- 不能从 B00–B12 证明全局收敛；
- 不能把 B08 隐藏或从汇总中删除。

### 当前候选图的处理

`figP01_preliminary_component_evidence` 的分类矩阵比旧数值热图更适合作为主文，但它应
映射到最终 Fig. 4，
且必须在补齐缺失因子格和随机重复后重算。当前图只能作为 preliminary prescribed-case
coverage，不得使用标题中的 `causal` 作为已完成结论。

---

## 6. Fig. 5 — Randomized simulation robustness and local capture region

### 单一命题

粗几何初始化在传感器、接触和模型不确定性下扩大 residual-wrench 修正的局部可用域，
但该域仍是有限的，并存在如 B08 的局部错误平衡。

### 最终版式

- 全双栏，建议 `1×3` 或 `2×2`。
- **(a) $(x,y)$ capture map**：使用实际任务 frame 初始误差作为横纵轴；颜色表示成功
  概率或 normalized performance，叠加试验数量/不确定区间。
- **(b) $(roll,pitch)$ capture map**：与 `(a)` 使用相同概率尺度和采样密度。
- **(c) Method difference map**：Ours(primary) 相对 wrench-only 或 short-reg+fixed 的
  completion probability difference；零差异使用中性色。
- **(d) Nuisance randomization aggregate**（版面允许时）：噪声/零偏、摩擦、接触刚度、
  间隙和模型偏差下的完成率与误差分布。

### 所需数据

- 二维规则网格或明确的随机采样，不能用相机系配置值替代任务 frame 初始误差；
- 每个网格点多个随机 seed；
- 随机化至少覆盖传感器噪声/零偏、摩擦、接触刚度、间隙和目标模型偏差；
- 使用与真机一致的 wrench threshold + hysteresis + dwell 接触判据；
- 记录 jam、timeout、over-force、false equilibrium 等失败类型。

### 视觉编码

- 概率图使用感知均匀、色盲友好的顺序色图；
- 方法差值图使用以零为中心的发散色图；
- 失败类型使用符号或边框，不只依赖红/绿色；
- 捕获域边界只在有足够二维采样和重复试验后绘制；否则显示离散点。

### 图注要点

- 写明网格范围、步长、每点 seed 数和 nuisance 分布；
- 写明局部捕获域的操作性定义；
- 标出 B08 对应区域和接触模式；
- 明确这是固定接触模型/接口下的经验区域，不是理论全局域。

### 不能作出的主张

- 当前 9 点单维 pitch sweep 不能建立连续捕获边界；
- 不把 MuJoCo contact count/penetration oracle 当作可部署传感证据；
- 不从单一接口推断任意复杂几何的泛化；
- 不以仿真随机化代替真机外部有效性。

### 当前缺口

本图尚未生成。`figS03_pitch_bias_slice` 只保留为离散诊断图。

---

## 7. Fig. 6 — Ground-based real-robot validation

### 单一命题

冻结参数后，固定基地面真机实验检验：在相同20 s接触流形观察后，任务中
residual-wrench精修是否比直接执行配准目标提高物理完成能力，并保持可接受的腕部载荷。

### 最终版式

- 全双栏，建议宽 `7.16 in`、高 `3.4–4.0 in`。
- **(a) Hardware setup**：平台照片、interface close-up、$\{\mathrm B\}$、$\{\mathrm S\}$、
  $\{\mathrm M\}$、$\{\mathrm F\}$；标出独立完成传感/插入深度测量。
- **(b) Trial sequence**：approach、20 s probe、docking、hold/lock 四张等尺度关键帧。
- **(c) Physical completion**：各方法 success rate + Wilson 95% CI，显示成功/卡滞/
  over-force/timeout 构成。
- **(d) Accuracy and efficiency**：paired final error、time-to-completion 和 total time；
  不成功试验不能从连续指标中静默删除。
- **(e) Interaction load**：full-task wrist force/torque peak 或 impulse 的 trial 分布；
  一个代表性时序只作为小 inset。

### 所需数据

- No correction、`basic`、wrench-only、`proposed`；
- 冻结参数、成对初始偏差、独立测试集，每个主要方法建议 15–20 次；
- 跨日期或重新装夹的目标接口；
- 独立物理完成判据：插入深度/机械到位或锁合 + 保持时间 + 无过载；
- 若真机启用非零 residual baseline：其独立标定数据、实现版本和冻结时间；
- task frame 来源和冻结时间的 provenance。

### 统计编码

- 完成率：Wilson CI 与原始计数；
- 连续指标：全部 trial 淡点 + 中位数/IQR；
- 成对偏差使用 paired line 或 paired difference；
- 失败试验在时间和载荷图中按预先定义的 censor/failure 规则处理；
- 仿真与真机若同图比较，使用相同指标定义但不同填充样式。

### 图注要点

- 称为 `ground-based validation representative of terminal modular docking`；
- 写明控制平台差异，但说明同一平台内执行层和参数公平；
- 写明在线信号不含评价 oracle；
- 写明样本数、日期/装夹层级、成功判据，以及实际采用的 tare/baseline 语义；
- 清楚区分无二次配准对照与采用 60+40、8:2 锚定式更新的完整方法。

### 不能作出的主张

- 不称在轨验证、自由漂浮验证或航天等级认证；
- 不以 pose oracle 单独定义装配完成；
- 不要求真机原始 wrench 达到绝对零；
- 不只展示成功视频而缺失失败分布和重复统计；
- 不把仿真参数直接称为真机同参数，除非单位、执行层和映射均已验证。

### 当前缺口

本图尚未生成；实验正在进行，不能放占位统计或预填结论。

---

## 8. 补充图生产规范

### Fig. S1 — Representative B11 full-run diagnostic

- **单一命题**：展示一条代表性 B11 中误差、腕力与方法事件如何随时间演化。
- 当前 `figS01_representative_B11` 可保留为 B11 诊断。
- 必须注明 proposed 在固定时刻执行 60+40 点、8:2 组权重的锚定式再配准；三种方法的
  专门探索时长不同，因此该图不构成严格的时间/载荷公平比较。
- 不得从该图得出总体完成率、低力或预算最优结论。

### Fig. S2 — Signed residual-wrench and reference-rate components

- **单一命题**：实现确实按选定的有符号 wrench 分量生成相应参考率。
- 当前 `figS02_guidance_mechanism_B11` 可保留；它已共享时间轴且不使用双 y 轴，投稿版还应
  标明限幅区间。
- 必须使用 $f_x,f_y,n_x,n_y,n_z$，不把 moment 与 joint torque 混写为同一个 $\tau$。
- 该图只能验证信号链，不证明闭环因果有效性或收敛。

### Fig. S3 — Discrete pitch sensitivity

- **单一命题**：当前单维离散 sweep 揭示局部性和 B08 错误平衡。
- 当前 `figS03_pitch_bias_slice` 保留离散 marker，不连接为连续捕获边界。
- 图注写明 deterministic sweep、无随机重复、不能推断全局 capture region。

### Fig. S4 — Prescribed-case details

- B00–B12 的实际任务 frame 初始误差表；
- translation/rotation 数值热图和 completion/precision 分类矩阵；
- 每格数值只在补充材料出现；主文 Fig. 4 不同时使用连续色、数字和多种成功编码。

### Fig. S5 — Anchored re-registration design

- 比较无二次更新、9:1、8:2、6:4 组权重；
- 报告 active/task-contact raw/selected poses、额外 latency 和有界修正幅度；
- 权重在开发集选定后冻结，在独立仿真和真机测试集上只使用 8:2。

### Fig. S6 — Wrench-channel ablations

- $f_{xy}$ only、moment only、二者组合；
- 统一轴向轨迹和停止条件；
- 只讨论各通道对当前接口任务的作用，不宣称通用自由度重要性排序。

### Fig. S7 — Observation accounting and registration latency

- raw detections → hysteresis/dwell filtering → deduplication → coverage selection → selected poses；
- 按 budget 报告每级数量和计算时间；
- 用于防止“60 个点等于全部在线接触”的误读。

### Fig. S8 — Failure contact modes

- B08、jam、timeout、over-force 和 false equilibrium 的接口局部图/关键帧；
- 每种失败给出 residual wrench、参考修正和最终 task error；
- 将局部失败用于界定适用域，而不是作为可删除的异常值。

---

## 9. 统一视觉与排版语义

### 9.1 尺寸和导出

- IEEE 双栏宽：`7.16 in`；单栏宽：约 `3.5 in`；
- 最终缩放后正文/刻度不小于 `7–7.5 pt`，轴标题约 `8 pt`；
- 主交付：矢量 PDF；预览：600 dpi PNG；只有期刊工作流明确需要时再补 SVG；
- 字体嵌入，PDF 不使用 Type 3 字体；
- 数据图从源 CSV 确定性生成，不在绘图软件中手改数值；
- 保留输入/输出 SHA-256、脚本版本和数据语义 manifest。

### 9.2 颜色、marker 和线型

方法身份：

| 方法/角色 | 颜色 | 线型/marker |
| --- | --- | --- |
| Ours(primary) | 蓝 `#0072B2` | 实线、圆点 |
| Long manifold | 橙 `#D55E00` | 点划线、菱形 |
| No correction/shared | 灰 `#666666` | 虚线、叉号 |
| Wrench-only | 青绿 `#009E73` | 实线、方形 |
| Short-reg + fixed | 紫 `#CC79A7` | 点线、三角 |

结果状态：

- precision：绿色圆点；
- completion only：蓝色三角；
- failure：红色叉号；
- 每个状态同时使用形状，不能只依赖红绿；
- completion threshold：黑色长虚线；precision threshold：黑色点线；
- method color 和 success color 在同一 panel 中不得承担两种含义。

### 9.3 信息层级

- 图内不放论文式大标题；标题信息由 caption 承担；
- panel label 固定左上角 `(a)`, `(b)`, ...；
- 每个 panel 只回答一个子问题，legend 尽量全图共享；
- 不使用双 y 轴；不同单位拆成相邻 panel；
- 不在主文热图每格打印小数；只标关键失败或统计摘要；
- 事件用顶部 phase ribbon 或小 marker，不用多条贯穿所有 panel 的竖线；
- threshold 可使用浅色背景区间，但必须保留线型或文字以适应灰度打印；
- 机器人/接口示意采用简化矢量轮廓，不让星空、碰撞网格或装饰背景抢占视觉层级。

### 9.4 统一符号

- 物理 frame：$\{\mathrm B\}$、$\{\mathrm S\}$、$\{\mathrm A\}$、$\{\mathrm M\}$、
  $\{\mathrm F\}$；
- 目标估计：$\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,v}$ 与
  $\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,0}$；
- contact set：$\mathcal O_{N_r}$；reference manifold：$\mathcal M$；
- residual wrench：${}^{\mathrm M}\widetilde F_a=
  [\widetilde f_x,\widetilde f_y,\widetilde n_x,\widetilde n_y,
  \widetilde n_z]^\top$；
- 平台无关输出：$T_r,V_r$；
- moment 使用 $n$，$\tau$ 留给关节力矩；
- `mother_dock11_task_frame` 只在图注/方法中的 evaluation-only 说明出现。

---

## 10. 统计、指标和图注共同规则

### 10.1 成功和精度

- 投稿版 `task completion` 必须包含物理插入/锁合、保持时间和无过载，不能只靠 pose；
- pose completion/precision 可作为离线二级指标，阈值和统计窗口在测试前冻结；
- 不成功 trial 不得从连续指标中静默删除；
- B00–B12 单次结果称 prescribed-case coverage，不称 success probability。

### 10.2 Wrench

- `simulation_data.csv` 和真机传感数据统一称 measured/estimated wrist wrench；
- 若变换到 male 中心，图注写明补偿、参考点平移和 frame；
- 当前仿真 ${}^{\mathrm M}F^\star=0$ 是理想特例；真机只有在相应功能实现并冻结后，
  才使用预标定的非零正确接触 baseline；
- peak、P95、impulse 必须写明时间窗口和是否包含 approach/probe/docking。

### 10.3 时间与信息成本

- 区分 active probing、registration latency、task-contact collection、post-estimation execution
  和 total task time；
- 所有时序比较说明时间零点；
- 比较精度时优先使用相同 post-alignment horizon；比较效率时使用相同 total-time protocol；
- 同时记录 raw、deduplicated 和 selected contact poses。

### 10.4 图注最小模板

每张结果图图注至少回答：

1. 比较了哪些方法和版本；
2. 试验平台、初始误差和随机化条件；
3. trial/seed 数量；
4. 时间零点、统计窗口和成功判据；
5. 线、阴影、marker、阈值和误差条的含义；
6. wrist-wrench 与 evaluation oracle 的语义；
7. 该图是 aggregate、prescribed-case coverage 还是 representative diagnostic。

---

## 11. 当前产物映射与下一步

| 当前文件 | 最终地位 | 允许用途 | 仍需修改/补充 |
| --- | --- | --- | --- |
| `fig01_task_overview.*` | Fig. 1 候选 | 任务、frames 与三阶段 | 冻结 evaluation-frame provenance |
| `fig02_method_framework.*` | Fig. 2 候选 | 方法信息层级与平台分工 | 落地 actual-M/reference-M 精确变换后再冻结公式 |
| `figP01_preliminary_component_evidence.*` | 最终 Fig. 4 的 preliminary 候选 | B00–B12 prescribed-case coverage | 补完整 matched $2\times2$、随机重复和统计区间 |
| `figS01_representative_B11.*` | Fig. S1 诊断 | 代表性 full-run 误差/腕力 | 不升级为公平总体性能结论 |
| `figS02_guidance_mechanism_B11.*` | Fig. S2 诊断 | 有符号信号链检查 | 标限幅；不宣称收敛 |
| `figS03_pitch_bias_slice.*` | Fig. S3 诊断 | 单维离散局部性 | 不称连续 capture boundary |

当前明确缺失：

1. **Fig. 3 budget Pareto**：1–20 s、多 seed、两种公平时限协议；
2. **Fig. 4 完整因子数据**：缺 matched probe + no registration + fixed reference；
3. **Fig. 5 随机统计**：二维 capture map、噪声/摩擦/刚度/模型扰动；
4. **Fig. 6 真机汇总**：成对 trial、物理完成、时长、误差和载荷；
5. 锚定式二次配准的全偏差/真机独立消融。

生成顺序固定为：

1. 先冻结成功判据、task-frame 来源、primary 版本和公平协议；
2. 补完整因子实验；
3. 跑 budget sweep；
4. 跑二维捕获域与随机扰动；
5. 完成真机 paired trials；
6. 最后重绘 Fig. 3–Fig. 6、冻结 caption 数值和摘要。

任何缺失数据都不得用示意柱、占位误差条或单一 B11 数值补齐。

---

## 12. 投稿前图表验收清单

- [ ] 每张主文图只证明一个命题；
- [ ] Fig. 1 中 evaluation oracle 与在线信息明确隔离；
- [ ] Fig. 2 清楚区分 inherited initialization、proposed refinement 和 shared execution；
- [ ] Fig. 3 包含 1–20 s 多点预算与重复试验，而非两个单例；
- [ ] Fig. 4 是完整 matched $2\times2$，而非当前近似四组；
- [ ] Fig. 5 使用任务 frame 的二维真实初始误差并含多个 seed；
- [ ] Fig. 6 使用独立物理完成判据、成对偏差和 Wilson CI；
- [ ] proposed 在所有图和图注中统一为固定 60+40 点、8:2 锚定式再配准版本；
- [ ] measured wrist wrench 未被称为纯接触力或绝对零目标；
- [ ] 连续指标显示分布/区间，完成率显示计数与置信区间；
- [ ] 主文没有双 y 轴、数字密集热图、重叠文字或仅靠颜色编码；
- [ ] 所有 PDF/SVG 字体可编辑/嵌入，PNG 为 600 dpi；
- [ ] 数据、脚本、manifest 和图注中的统计口径一致；
- [ ] 灰度打印和常见色觉缺陷条件下仍能辨认方法与结果。
