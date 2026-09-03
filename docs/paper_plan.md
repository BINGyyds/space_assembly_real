# 论文故事、验证与图表总方案

> 状态：2026-07-30 重构版。旧版“仿真流形少样本真机校准 + confidence gating”
> 故事已废弃，因为当前仓库没有实现流形 sim-to-real 校准、置信度估计或门控决策。
> 本文只围绕当前已经实现、且能够由仿真与后续真机实验共同验证的科学问题展开。
>
> **当前真机实现边界**：正式实验固定为Benchmark、single-start Symmetric CMR、
> NR-CMR和NR-CMR+WGRA。三种CMR系统执行同一20 s probe，使用同一19,345点离线
> 流形、$K=80$及去重后的全部有效观测。两个NR-CMR变体使用同一配准器。三个CMR
> 系统配准后共享相同的
> 有界轴向接触力保持，只有NR-CMR+WGRA额外叠加横向力与三轴力矩参考偏移。
> 所有probe围绕当前有偏目标估计生成，并与离线采集统一使用2 s浅接触建立段、8+12 s
> 两阶段探索和1--5 N有效力区间；在线断触暂停取样。当前真机对比不再验证探索时长
> 缩短，短时预算结论必须由后续独立budget sweep支持。
> 60+40点、8:2加权的锚定式二次配准
> 保留为后续研究候选，不属于当前真机算法或本轮实验输出。

> **Archived pre-freeze design：** 下文凡把3 s、matched $2\times2$、60+40、8:2、
> `basic`、`proposed`或wrench-only写成当前正式协议的段落，均为2026-08-30前的历史
> 候选，不作为本轮实现、实验或论文证据。当前可执行协议以本页上方边界、`README.md`
> 与`architecture.md`为准；这些历史段落保留仅用于追溯，后续应整体重写而非机械改名。

## 0. 先给结论

### 0.1 推荐的核心故事

高精度对接不一定要求专门的多轴接触观测持续到获得可直接执行的最终精度。有限时长
的接触流形配准只需要把系统送入局部接触反馈的捕获域；随后停止 spiral/oscillatory
搜索，在单调轴向对接过程中利用横向力与三轴力矩残差连续修正柔顺参考，从而把一部分
信息利用从“专门 probing”转移到“本来就要发生的任务接触”中。

一句话版本：

> **Short probing for coarse geometric capture, followed by task-coupled residual-wrench refinement during docking.**

本文要回答的研究问题是：

> 当短时接触探索不足以产生可直接执行的高精度位姿估计时，能否把该估计作为局部
> 捕获初始化，再利用正常对接中的任务相关 wrench 残差消除剩余误差，从而缩短主动
> 探索，同时保持对接精度、完成能力和可接受的接触载荷？

### 0.2 这篇论文不是什么

本文不是：

- 新的接触流形表示或配准算法；
- Negi 等接触流形方法的严格复现或直接性能超越；
- 新的 SE(3) 阻抗控制理论；
- 首次使用横向力和三轴力矩修正插入参考；
- 寻找绝对“零 wrench 位姿”的方法；
- 完整六自由度目标位姿估计方法；
- sim-to-real 流形校准或 confidence-gated insertion 方法。

最可辩护的增量是：**在主动接触预算受限时，重新分配几何估计与任务中接触反馈的
职责，并用严格消融证明二者互补。**

### 0.3 推荐题目

机器人期刊版本：

> **Probing-Efficient Coarse-to-Fine Alignment via Short-Horizon Contact-Manifold Initialization and Residual-Wrench Refinement**

航天应用版本：

> **Probing-Efficient Precision Docking for Modular In-Orbit Assembly: Short-Horizon Manifold Initialization with Residual-Wrench Refinement**

暂不建议在标题中写 `SE(3) pose estimation`、`zero wrench`、`safe`、`guaranteed` 或
`in-orbit validation`。

### 0.4 将原始想法改写成审稿可接受的故事

你的直觉可以保留，但论文中的证据层级必须更严格：

1. **任务起点**：机器人面对已知接口几何和有偏目标位姿先验，需要在有限在线接触预算
   下完成物理对接，而不只是降低一个位姿误差指标。
2. **Tracy 路线是相邻方法，不是已被证明失败的反例**：其原文在 C13 plug/socket 上证明
   工程特征到六维 wrench 的线性映射足以支持控制。复杂导向接口可能因多点接触、摩擦
   和接触模式切换而使单一准静态模型更难拟合，但在完成忠实复现、分接触模式预测误差
   和任务结果对比前，只能把这一点写成研究动机或待检验假设，不能写成既成结论。
3. **Negi 路线给出本文最直接的出发点**：其方法证明 contact manifold 能从部分插入时
   的结构化接触观测恢复接口位姿；原文最低使用 6 s，且报告 7–11 s 的部分插入至完全
   插入时间主要消耗在观测。本文不否定其准确性，而是研究更紧在线时间预算下，是否
   还有必要让专门 probing 独自承担最终精度。
4. **本文的转折**：把短时配准降格为 coarse capture initializer。停止专门
   spiral/oscillatory search 后，让单调轴向对接中本来就会产生的横向力和力矩残差，
   有界地修正参考位姿。
5. **Kim 与空间装配文献提供执行和场景依据**：Kim 的 SE(3) 工具以及本文已有阻抗/
   导纳执行层是共享基础，不是创新点；Shi、Ren–Shan 和任启明的工作说明场景和执行
   约束，但它们大多假设任务路径或目标已知，不解决本文的“有偏目标 + 在线信息预算”。

因此正文不能用“已有方法都不行—我们能行”的对立叙事，而应使用更可验证的逻辑：

> **已有工作分别证明了接触流形估计和 force-guided insertion 的价值；本文研究二者在
> 有限主动观测预算下如何分工，并验证这种分工是否改善任务级时间—精度—载荷折中。**

---

## 1. 科学矛盾与核心洞察

### 1.1 任务矛盾

面向空间模块终端对接，视觉先验可能具有毫米级平移和角度级姿态误差。紧间隙、
复杂几何接口对姿态误差尤其敏感：

1. 在本文接口、偏差范围和固定参考设置下，普通 SE(3) impedance 尚不能可靠消除
   系统性目标偏差；该结论不泛化到所有自适应阻抗或 force-guided reference 方法；
2. Negi 等在固定下采样点数时报告，6/8/10 s 观测带来的更高样本变化度通常改善姿态
   估计和插入成功率，说明其设置下存在专门观测预算—任务性能折中；
3. 直接缩短探索会留下配准残差，固定参考柔顺对接仍可能卡滞；
4. 仅依靠 wrench 的局部修正又可能受多平衡点、摩擦和初始捕获域限制。

### 1.2 核心洞察

无需让同一个模块同时解决所有尺度的不确定性：

- **短时流形配准**负责粗几何捕获，处理较大的平移/姿态偏差及几何歧义；
- **锚定式任务接触再配准**把前 60 个宽覆盖主动观测与对接中新增的 40 个局部接触
  观测按 8:2 组权重融合，在不增加第二段搜索的条件下更新一次目标位姿；
- **任务相关 wrench 残差修正**作为修正目标轨迹上的有界偏移，在正常对接中消除
  粗估计残差；
- **完整目标运动**由五次轨迹规定；三个CMR系统共享有界 $F_z$ 轴向接触层，
  $F_z$ 不进入WGC的五自由度横向/姿态修正；
- **平台执行层**不承担论文创新；同一平台内所有方法共享相同执行器。当前仿真为
  torque-level SE(3) impedance，真机可使用 SE(3) admittance 与内层运动伺服。

这构成一个“粗尺度几何信息 + 局部交互信息”的粗到细架构。论文的贡献不是两个模块
简单相加，而应通过因子实验说明：几何初始化扩大 wrench 修正的捕获域，wrench 修正
补偿有限探索留下的估计残差。

### 1.3 当前实现对应的准确自由度口径

当前 `ContactManifoldEstimator._limited_delta()` 明确令轴向修正为零：

```python
limited[2] = 0.0
```

外层使用 $f_x,f_y,n_x,n_y,n_z$，轴向 $z$ 由五次轨迹给定，$f_z$ 只用于门控。
因此论文应写成：

> **task-relevant 5-DoF alignment refinement with independently planned axial insertion**

可以说参考位姿属于 $SE(3)$，但不能说系统通过接触完成了完整 6-DoF 位姿估计与修正。

---

## 2. 与参考论文的关系

| 文献 | 可借鉴思想 | 不能声称的内容 | 本文区别 |
|---|---|---|---|
| Negi et al., *Accurate Pose Estimation Using Contact Manifold Sampling...* (2025) | 离线接触流形、部分插入状态下的 spiral/oscillatory 在线观测、6/8/10 s 预算、位姿估计与插入结果联动 | 真机`single-start Symmetric CMR`作为相同输入和初值下的算法基线；不把五自由度任务约束或20 s观察设定归因于原文 | Negi使用在线侧与参考侧局部法向的对称投影；本文NR-CMR仅使用稳定的参考侧法向，并在`nr_cmr_wgc`中由WGRA继续消除残差 |
| Negi et al., *Learning the Contact Manifold...* (2025) | 学习投影加速配准，区分采集时间、计算时间和总任务时间 | 当前 KD-tree/单初值均值更新不是新的学习配准 | 本文研究观测预算与任务中精修的协同，不研究投影计算加速 |
| Tracy et al., *Efficient Online Learning of Contact Force Models...* (2024；arXiv 初稿 2023) | 10 s calibration、由工程特征到六维传感 wrench 的准静态线性映射、优化目标中的 $S_w=\operatorname{diag}(1,1,0,1,1,1)$ | 不能声称首次使用横向力/三轴力矩或首次屏蔽 $F_z$；该选择矩阵属于学习模型后的优化目标，不是直接 wrench-to-reference admittance | Tracy 不依赖 plug 几何先验但在线拟合力模型并优化控制；本文依赖几何相关离线流形，不在线拟合力模型，而直接做局部 residual-wrench reference adaptation |
| Shi et al., *空间机器人在轨组装多模块单元的对接力控制与地面实验* (2024) | 在轨组装全过程仿真、多类地面验证、按力误差调整顺应轨迹 | 柔顺对接实验为固定基座；气浮平台主要验证自由飞行动力学耦合，不能合并称为自由漂浮硬件对接 | 其目标是沿规定轨迹跟踪期望力/力矩；本文关注不确定目标坐标系与专门 probing 预算 |
| Kim et al., *Impedance Control Design Framework Using Commutative Map Between SE(3) and se(3)* (2025) | SE(3) 误差、`dexp`、空间/本体 twist 与 wrench 的一致表达及稳定性基础 | 不能把 SE(3) 阻抗写成本文贡献；引用公式时须转换双方相反的位姿误差方向 | 本文仅把它作为共享内层执行工具，不研究接触位姿估计或复杂接口插入阻抗理论 |
| Ren and Shan, *A Unified Framework for Compliant Control and Trajectory Planning in Robotic In-Orbit Assembly* (2026) | SE(3)-TOPP、HQP adaptive control、自由漂浮 MuJoCo 中的约束执行 | 期刊论文只报告仿真，且 docking waypoints 围绕真实目标位姿构造；不能归入本文真机依据 | 其问题是已知目标下的轨迹可执行性和硬件约束；本文问题是目标不确定性与接触信息预算 |
| 任启明硕士论文 | 几何阻抗/导纳、HQP、SE(3)-TOPP 与固定基座 Franka 地面实验 | 任务使用预设的基座系目标路径点，不解决目标位姿估计 | 作为真机执行层与地面实验先例，不作为本文接触估计贡献 |

本节使用的原文为
[`Accurate Pose Estimation Using Contact Manifold Sampling...`](<../ref/Negi 等 - 2025 - Accurate Pose Estimation Using Contact Manifold Sampling for Safe Peg-in-Hole Insertion of Complex G.pdf>)。
两篇Negi工作属于同一接触流形研究路线，但必须作为独立论文分别引用：
*Learning the Contact Manifold...* 重点解决投影/配准计算加速，
*Accurate Pose Estimation...* 重点评估6/8/10 s观测预算与插入表现；不能把二者
当成同一论文的不同版本互换引用。

### 2.1 原论文实验结果（外部参照，不与本平台数据直接合并）

原文对5种几何体的每个设置至少执行25次，初始xyz与rpy误差分别独立采样于
$[-5\text{ mm},5\text{ mm}]$ 和 $[-5^\circ,5^\circ]$，以最终z误差不超过2 mm定义
成功。论文报告的跨几何平均结果为：

| 原论文方法 | 观测时长 | 成功率 | XY位置MAE | 姿态MAE |
|---|---:|---:|---:|---:|
| Direct insertion | 10 s | 17.2% | — | — |
| Contact manifold | 6 s | 81.6% | 0.33 mm | 0.85 deg |
| Contact manifold | 8 s | 92.5% | 0.32 mm | 0.73 deg |
| Contact manifold | 10 s | 96.7% | 0.33 mm | 0.60 deg |

原文还报告成功案例的peak average insertion force由20.0 N降至6.5 N，失败案例由
34.0 N降至12.5 N。由于几何体、机器人、配准器、z处理和成功判据均与本平台不同，
这些值只作为文献参照；正式对比表必须把本平台的 `basic` 与 `proposed` 实测结果
单独报告，不能把原论文数字拼入同一统计总体。

### 2.2 最接近工作与 novelty 风险

严格审稿人最可能给出的评价是：

> “This appears to combine Negi-inspired contact-manifold registration with a conventional residual-wrench reference adaptation. How does it differ from Tracy's learned force-model and optimization-based controller?”

回应不能靠文字，应靠以下证据：

1. 完整 $2\times2$ 因子消融；
2. 探索预算 Pareto；
3. wrench-only 与 short-registration-only 的捕获域；
4. 冻结参数后的多次真机成对试验；
5. 一个克制的局部接触迁移率/稳定性解释。

本文所称 **probing-efficient/contact-efficient**，只指在已知、几何相关的离线流形条件下
减少在线专门 probing 时间和注册观测预算；不核销离线流形构建成本，也不声称比 Tracy
更少依赖接口先验。

---

## 3. 建议的方法表述

### 3.1 任务与可用信息

机器人携带 male 接口 $\{\mathrm M\}$，目标模块包含 female 接口
$\{\mathrm F\}$。虚拟相机或视觉系统给出有偏先验
$\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,v}$。离线已知接口接触流形
$\mathcal M$。在线可观测 robot-base 下的 male 位姿、接触事件与 male 对接中心处
的补偿腕部 wrench。

评价真值只用于离线指标计算，不进入规划、估计或控制。

必须区分两个目标：控制中使用的 nominal planning goal
$^{\widehat{\mathrm F}}_{\mathrm M}T_n=I$，以及由独立计量定义的真实完成构型
$^{\mathrm F}_{\mathrm M}T^\star$。冻结评价 frame 满足
$^{\mathrm B}_{\mathrm G}T={}^{\mathrm B}_{\mathrm F}T\,{}^{\mathrm F}_{\mathrm M}T^\star$；
它不能反向进入规划或由 proposed run 的末态拟合。当前 identity guidance goal 与约
1.538 mm 的评价偏移并不矛盾，但正文和代码注释必须明确这是“nominal reference”与
“independent docked truth”的区别。

### 3.2 阶段 I：短时主动接触初始化

系统执行有限时长的低刚度接触探索，持续记录原始接触检测；经去重和覆盖度选择后，
选取 $N_r$ 个接触位姿用于流形配准，得到粗 female 位姿

$$
\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,0}.
$$

当前主配置为 3 s 探索、60 个**选中配准位姿**。必须同时报告：

- 原始 contact detections；
- 去重后的有效 observations；
- 最终 selected registration poses；
- 配准计算时间。

`contact_peg_poses.csv` 当前可包含上千行，因此不能把“60 个选中点”写成“系统仅感知
60 次接触”。

离线流形还必须给出来源闭环：碰撞几何、male/female frame、尺度、采样脚本以及 mesh/XML
hash。当前 NPZ 元数据指向旧 `model/space_robot/scene.xml`/`offline_data.csv`，而运行模型
为 `assembly_scene_effort.xml`；投稿前必须验证两者几何与 frame 完全一致，否则重建流形。

### 3.3 阶段 II：任务相关 residual-wrench 参考修正

将传感器读数补偿并变换到实际 male 对接中心，定义任务相关参考基线
${}^{\mathrm M}F^\star$。为避免把被屏蔽的轴向分量留在“正定”控制律中，直接用
五维提取矩阵

$$
E_a=
\begin{bmatrix}
1&0&0&0&0&0\\
0&1&0&0&0&0\\
0&0&0&1&0&0\\
0&0&0&0&1&0\\
0&0&0&0&0&1
\end{bmatrix}
\in\mathbb R^{5\times6}
$$

提取用于外层参考修正的任务相关 residual wrench：

$$
{}^{\mathrm M}\widetilde F_a
=E_a\left({}^{\mathrm M}F_{\mathrm{ext}}-{}^{\mathrm M}F^\star\right)
=[\widetilde f_x,\widetilde f_y,\widetilde n_x,\widetilde n_y,
\widetilde n_z]^\top.
$$

只有在与 Tracy 的六维选择矩阵比较时，才写
$S_w=E_a^\top E_a=\operatorname{diag}(1,1,0,1,1,1)$。

论文使用“task-relevant residual wrench”，不用“absolute zero wrench”。当前仿真
实现只扣除了启动时无接触传感器零偏，随后采用 ${}^{\mathrm M}F^\star=0$ 的理想特例；
它尚未实现随插入深度变化的正确接触基线，不能把非零 baseline 写成当前贡献。真机若
需要 ${}^{\mathrm M}F^\star\ne0$，必须在测试前实现、预标定并冻结其来源，再单独消融。

配准完成后，先用五次时间律从当前接触构型生成到修正后目标构型的完整SE(3)
名义轨迹 $T_g(t)$。wrench不再单独决定参考位姿，而只生成叠加在名义轨迹上的
有界偏移。横向偏移率写成

$$
\dot d_{xy}=\operatorname{sat}\!\left(A_f\widetilde f_{xy}\right),
\qquad
\omega_d=\operatorname{sat}\!\left(A_n\widetilde n\right),
$$

并分别限制 $d_{xy}$ 和 $\Log(R_d)$ 的幅值。最终参考由名义目标轨迹和偏移组合：

$$
p_r(t)=p_g(t)+[d_x,d_y,0]^\top,
\qquad
R_r(t)=R_g(t)R_d(t).
$$

这里 $F_{\mathrm{ext}}$ 统一定义为环境作用在机器人male端上的外部wrench。真机
`contact_wrench` 采用该约定，因此迁移率取正号；若仿真传感器输出相反的
robot-on-environment wrench，应在仿真输入边界先翻转为同一约定，不能把仿真传感器
符号直接复用到真机参考生成器。

完整名义位姿由同一五次时间律给定；$f_z$ 不产生横向或姿态参考修正，也不调节
轨迹进度。外层算法的跨平台输出止于 $T_r,V_r$。仿真由 torque-level SE(3)
impedance 直接跟踪 $T_r$。真机架构必须在实验前冻结：若外层消费 $x,y,\mathrm{rpy}$
wrench，则内层 admittance 必须关闭相同通道的 wrench 注入（可仅保留独立轴向/安全
通道），再生成 $T_c,V_c$ 交给运动伺服；否则必须显式建模双环耦合。所有真机对照组
共享同一冻结执行层。

真机实现已将attachment wrench依次精确变换到实际male与参考male，并在参考male系
生成body rate；仿真实现仍存在“横向力经参考旋转、力矩直接使用”的小跟踪误差近似。
跨平台对比前应统一仿真语义，或明确标注该差异。

### 3.4 建议增加的局部理论解释

不应声称全局收敛。先从六维量中提取真正参与修正的五维向量

$$
w_a=[f_x,f_y,n_x,n_y,n_z]^\top,
\qquad
\delta x_a=[\delta x,\delta y,\delta\phi,\delta\theta,\delta\psi]^\top.
$$

在固定接触模式、小跟踪误差下采用局部准静态近似

$$
w_a \approx -K_c\,\delta x_a,
$$

其中 $\delta x_a$ 的正方向定义为“当前参考相对局部正确参考的误差”，$K_c$ 是任务
子空间内的局部接触刚度，$A=\operatorname{blkdiag}(A_f,A_n)$。若固定接触模式下
$K_c=K_c^\top\succ0$、$A=A^\top\succ0$，且实现符号与该误差方向一致，则

$$
\dot{\delta x}_a=Aw_a.
$$

定义局部接触能量

$$
U=\frac{1}{2}\delta x_a^\top K_c\delta x_a,
\qquad
\dot U=-w_a^\top A w_a\le0.
$$

因此只可在上述固定接触模式的局部邻域内讨论能量非增。该分析支撑“局部精修”和
“需要粗捕获初始化”。B08 目前只能称为 suspected contact-mode/local-equilibrium trap；
在没有局部势能或接触模式证据前，不能断言它是数学意义上的局部极小值。
它不构成跨接触模式或全局收敛证明。

### 3.5 锚定式任务接触再配准

对齐阶段固定收集 40 个正常任务接触位姿，不执行第二段 spiral/oscillatory probing。
将短时主动探索集合 $\mathcal O_a$ 与任务接触集合 $\mathcal O_t$ 分别归一化，以固定
8:2 组权重定义第二次流形目标：

$$
J_2(T)=
0.8\frac{1}{60}\sum_{i\in\mathcal O_a}d_{\mathcal M}^2(T^{-1}T_i)
+0.2\frac{1}{40}\sum_{j\in\mathcal O_t}d_{\mathcal M}^2(T^{-1}T_j).
$$

两组共 100 个观测全部参与计算，不随机重采样。主动观测保持宽覆盖锚点，任务接触只
提供局部增量信息；所得 5-DoF 修正经过固定平移/旋转信赖域和更新系数后执行。该更新
是最终方法的固定步骤，不再区分两套方法版本。当前开发集上
8:2 优于 9:1 和 6:4，但尚未修复 B08，正式结论仍须由冻结后的独立测试集验证。

---

## 4. 论文贡献写法

建议贡献保持三条，而且每条都能被实验直接验证：

1. **Probing-budgeted coarse-to-fine architecture.** 将短时接触流形配准从最终高精度
   估计器重新定位为局部 wrench 精修的捕获初始化，从而把部分信息获取转移到正常
   对接接触中。
2. **Task-selective local reference refinement.** 在统一坐标语义下，将横向力与三轴
   力矩残差映射为有界参考速度，轴向插入独立规划，再交给平台对应的柔顺执行层。
   该条强调与粗初始化的协同，不宣称 wrench 映射本身首次提出。
3. **Matched simulation and hardware validation（完成后才成立）.** 通过匹配探索动作、
   轴向参考、门控和底层执行的因子消融，以及预算—精度 Pareto、捕获域与固定基地面
   实验，验证专门 probing 时间、任务完成、最终对齐和接触载荷之间的权衡。当前四组
   数据的执行轨迹和有效时长尚未完全匹配，只能称 preliminary component evidence。

若最终没有完成完整因子消融、Pareto 和真机验证，第一与第三条贡献不成立，稿件不宜
投 RA-L。

---

## 5. 假设驱动的验证矩阵

### H1：所研究设置下的固定参考柔顺不能可靠消除有偏目标

- No correction + fixed reference；
- 多个任务系初始偏差；
- 指标：真实插入深度/锁合、卡滞、末段位姿误差、腕部 wrench。

### H2：有限探索后的粗配准不足以直接作为最终目标

- 相同 3 s 探索；
- `registration + fixed reference` 对比 `discard data + fixed reference`；
- 结论只允许写“当前短预算配准不足以可靠直接执行”，不能泛化为所有短探索方法。

### H3：粗几何初始化与 residual-wrench 修正互补

必须完成相同探索动作下的 $2\times2$ 因子设计：

| 3 s matched probe | 使用短配准 | Wrench 修正 | 作用 |
|---:|---:|---:|---|
| 是 | 否 | 否 | 探索动作本身是否机械预对齐 |
| 是 | 是 | 否 | 短配准单独贡献 |
| 是 | 否 | 是 | Wrench 修正单独贡献 |
| 是 | 是 | 是 | 组合方法及交互作用 |

当前数据中的 `direct` 可作为无探索 wrench-only 附加组，但不能替代上述 matched-probe
因子实验。当前还缺“matched 3 s probe + discard registration + fixed reference”这一格。

旧版 `fixed_compliance` 直接跳到固定目标，而 wrench-guided 分支从当前位姿生成
5 s 五次轴向轨迹，两者的参考瞬态、轴向生成器和有效执行时间不同，因此旧版CSV
不能支持 registration/wrench 的严格因果归因。当前三个CMR变体已共享同一起始状态、
五次名义轨迹、有界 $F_z$ 接触层、终止规则和post-alignment时限，仅WGC变体额外开放
五自由度wrench修正；正式数据必须使用这一冻结实现重新采集。

### H4：方法改善探索预算—任务性能折中

建议探索时长：1/2/3/4/6/8/10 s；每个时长同步报告：

- raw/deduplicated/selected pose counts；
- registration latency；
- fixed-total-time 下的完成率和误差；
- fixed-post-estimation-time 下的完成率和误差；
- time-to-success；
- 探索阶段与全任务阶段的 peak/P95/impulse wrist wrench。

三个CMR变体已冻结相同的接触建立段、20 s两阶段轨迹、有效力区间和固定标准轨迹。
`symmetric_cmr`与`nr_cmr`只比较配准后端；`nr_cmr`与`nr_cmr_wgc`
使用同一NR-CMR输入和求解器，只比较后续任务内wrench引导。

### H5：粗初始化扩大局部修正捕获域

至少生成两张二维捕获域图：

- $(x,y)$ 初始任务误差；
- $(roll,pitch)$ 初始任务误差。

横轴必须使用施加扰动后在任务 frame 中计算的真实初始误差，不使用相机系配置值直接
代替；同时记录 Stage II 开始时的 post-registration residual。前者回答视觉先验捕获范围，
后者回答 wrench 精修的局部捕获范围，不能混为一张“全局捕获域”。B08 应保留为
suspected local-equilibrium/contact-mode trap，并分析其接触模式与恢复策略；在补充证据
前不称局部极小值。

### H6：趋势能够从仿真迁移到固定基地面实验

真机至少包含：

- Benchmark（无接触流形配准）；
- single-start Symmetric CMR + 轴向力保持对接；
- NR-CMR + 轴向力保持对接；
- NR-CMR + 轴向力保持 + WGC。

采用成对初始偏差、冻结参数和独立测试集。建议主方法与主要 baseline 每组 15–20 次，
跨日期或重新装夹目标接口。真机无需复刻全部仿真消融，但必须检验“相同20 s接触
观测后，任务中wrench精修是否比直接执行配准目标更稳”。

---

## 6. 仿真与实验的职责分工

### 6.1 仿真负责因果和边界

仿真应完成：

- 完整因子消融；
- 探索预算 Pareto；
- 捕获域扫描；
- $F_{xy}$-only、torque-only、二者组合；
- 锚定式二次配准的数据权重与更新时机消融；
- 传感器噪声/零偏、摩擦、接触刚度、间隙、目标模型偏差、基座惯量扰动；
- 失败接触模式可视化。

随机试验连续指标报告中位数和四分位区间；单方法完成率可报告 Wilson 置信区间，
成对方法比较采用 paired bootstrap，并对二元完成结果使用 McNemar 检验。B00–B12 只能
称为 prescribed-case coverage，不能称总体成功概率。

当前仿真接触样本使用 MuJoCo body contact count 和 penetration oracle。投稿版本应改为
与真机一致的 wrench threshold + hysteresis + dwell 判据；MuJoCo contact oracle 仅用于
离线真值检查，否则审稿人会认为方法使用 privileged simulator information。

### 6.2 真机负责端到端可信度

真机负责证明：

- 所有信号都来自真实可用传感器；
- 方法不依赖仿真接触 oracle；
- 相同参数能够覆盖多次初始偏差；
- 接触载荷和完整任务时长可接受；
- 插入/锁合确实完成。

固定基地面平台只能称为：

> ground-based validation representative of terminal modular docking

不能称为在轨验证。若面向 Acta Astronautica，还应在仿真中加入自由漂浮基座耦合、
基座扰动或航天任务约束，否则容易被认为是普通插装方法换了航天背景。

---

## 7. 评价指标与公平性

### 7.1 任务成功判据

位姿 oracle 不能单独定义“装配完成”。最终成功至少同时满足：

1. 达到规定插入深度或机械到位/锁合；
2. 无卡滞并保持规定时间；
3. 腕部 force/torque 不超过安全阈值；
4. 若有独立测量，末段任务位姿误差满足容差。

`mother_dock11_task_frame` 只可用于离线评价。其相对 nominal frame 存在约 1.538 mm
固定偏移，必须证明来自独立 CAD、示教或预先标定，并在测试前冻结。如果它由 proposed
run 的最终姿态后验拟合，当前 0.065 mm 结果会构成循环评价，不能使用。

### 7.2 必须统一的实验条件

- 同一平台内柔顺执行层的增益和阻尼；
- 同一有界 $F_z$ 轴向参考生成器、目标力、首次接触状态和 post-alignment 时限；
- 速度/角速度/力矩饱和限制；
- 接触检测与停止判据；
- 初始任务系误差；
- 总任务时间或估计后执行时间；
- short/extended probing 使用同一选点策略；探索时长与 selected count 分开控制；
- 同一归一化探索轨迹族、最大幅值、频率与首次接触条件；
- 模型、摩擦、噪声与传感器处理；
- 各方法在同一验证集和相同调参预算下优化其方法特有参数，再冻结到最终测试集；
- 成对随机种子/common random numbers、相同真实初始误差和失败计数规则；
- 由视觉误差或接口公差预先定义并冻结初始偏差分布；
- 由机械间隙/锁合公差预先定义 completion/precision 阈值。

“全部参数数值相同”不必然公平，“相同底层增益”也不等于完整公平；若探索轨迹、
轴向门控、可用执行时间或终止规则不同，必须分别解释。五维对准方法应分开报告横向
误差、姿态误差和轴向插入深度，而不是只报告三维平移范数。

### 7.3 信息与时间核算

每次试验记录：

| 类别 | 指标 |
|---|---|
| 主动信息成本 | probing duration、raw detections、deduplicated poses、selected poses |
| 任务接触信息成本 | task-contact collection window、raw/selected poses |
| 计算成本 | registration latency、outer-loop runtime |
| 任务效率 | time-to-first-contact、time-to-alignment、time-to-completion、total time |
| 精度 | translation error、SO(3) geodesic rotation error、insertion depth |
| 交互载荷 | measured wrist force/torque peak、P95、impulse |
| 可靠性 | success、jam、over-force、timeout、recovery |

`simulation_data.csv` 的 wrench 应标注为 measured/estimated wrist wrench，不称为纯接触力。
保持 `contact_peg_poses.csv` 现有表头不变；另写版本化 summary JSON/CSV 持久化各阶段
raw/deduplicated/selected counts、registration latency、超力退出、缺少 60 点和运行异常。
这些异常必须计为失败，不能从统计中静默删除。

---

## 8. 图表体系

### Fig. 1 — Task definition and three-stage challenge

左侧画空间模块、机器人基座、机械臂、sensor/attachment/male/female frames，以及有偏
视觉先验与真实接口之间的任务误差；右侧按时间画三阶段：biased approach、short active
probing、task-coupled compliant docking。图中真值必须标注 evaluation only，规划箭头只
指向估计目标。

这张图只回答“任务是什么、误差在哪里、三阶段如何演进”，不塞控制框图和公式。

### Fig. 2 — Three-layer method architecture

采用三层两闭环：

1. 上层：短时接触采样、覆盖度选择、流形粗配准；
2. 中层：本文 residual-wrench reference adaptation；
3. 下层：平台对应且对组内方法完全共享的 compliant execution 与
   robot–interface contact；图中分支注明仿真 SE(3) impedance 与真机 SE(3)
   admittance/inner servo。

绿色粗反馈只表示外层 wrench 修正；深灰细反馈表示内层位姿跟踪；锚定式任务接触
再配准由任务接触观测回连至流形估计器，并明确标注 60+40 点和 8:2 组权重。

### Fig. 3 — Exploration-budget Pareto（最终主结果）

完成全部实验后画探索时长/选中点数对完成率、末段误差、总时间和腕部载荷的 Pareto。
当前数据不足，不能用单一 B11 的六柱 dashboard 代替。

### Fig. 4 — Matched factorial ablation（完成后才是主文核心）

主面板为 matched 3 s probe 下 registration on/off × wrench adaptation on/off 的
$2\times2$ 因子图；每格报告 completion/precision coverage 与误差分布。右侧用 paired
case plot 展示 short-reg+fixed 到 Ours(primary) 的误差变化，并保留 B08。

逐 B00–B12 数字热图放补充材料；主文不要同时用连续色、格内数字和联合成功三套编码。
当前由 `wrench_only_ablation.csv` 生成的图只能命名为 **preliminary component evidence**，
必须显式标注 execution not fully matched，不能称 causal/factorial 结果。

### Fig. 5 — Randomized robustness and local capture region

用任务 frame 中的 $(x,y)$ 与 $(roll,pitch)$ 初始误差绘制二维局部捕获图，并加入
传感器噪声/零偏、摩擦、接触刚度、间隙和模型误差随机化。每个网格点使用多个 seed，
报告完成概率与不确定区间；B08 作为错误平衡边界保留。该图只描述当前接口下的经验
局部可用域，不声称全局收敛。

### Fig. 6 — Real-robot validation

实验平台照片与接口局部放大、各方法完成率/时长/载荷统计、一个代表性成功和失败时序。
真机图是 RA-L 版本是否成立的决定性证据。

若六页版面不足，优先把 Fig. 4 与 Fig. 5 合并为“matched component ablation + 捕获域”
双栏图，不删除
真机主结果。

### Supplementary figures

- B11 代表性 pose/wrench 时序；
- wrench input–reference-rate 机理图；
- B00–B12 分类热图与原始数值表；
- 无二次配准 vs 9:1 vs 8:2 vs 6:4 锚定式更新；
- 失败接触模式与 B08；
- $F_{xy}$-only、torque-only 与二者联合消融。

### 统一视觉语义

- Ours：蓝色 `#0072B2`；
- long manifold：橙色 `#D55E00`；
- no correction/shared component：灰色 `#666666`；
- success：绿色 `#009E73`；
- failure：红色 `#C73E1D`；
- completion threshold：黑色长虚线；precision threshold：黑色点线。

方法身份同时使用颜色与 marker/线型，保证灰度打印可辨。

---

## 9. RA-L 六页叙事结构

RA-L 当前要求 Letter 采用双栏六页（含图和参考文献），最多付费增加两页。因此正文只能
保留一条故事线，详细推导和逐 case 数值进入数据仓库/视频，不依赖传统附录。

### I. Introduction（约 0.8 页）

1. 空间模块终端对接需要在视觉偏差下实现紧间隙、低载荷装配；
2. 在所研究接口和固定有偏参考下，普通 SE(3) impedance 不能可靠完成对接；
3. Negi 路线在部分插入状态使用 6/8/10 s 专门 spiral/oscillatory 观测；本文问题是
   能否缩短这段专门多轴 probing，而不是笼统否定其完整流程；
4. 核心洞察：短 probing 只需进入局部捕获域，停止搜索后的单调轴向对接可承担剩余精修；
5. 三条克制贡献。

### II. Related Work and Problem Formulation（约 0.8 页）

- contact-manifold pose estimation；
- force/moment-guided compliant insertion；
- space docking and SE(3) compliant execution；
- 定义先验误差、主动预算、任务相关 5-DoF 子空间和成功判据。

### III. Method（约 1.5 页）

- A. Problem formulation and overview
- B. Short-horizon manifold initialization
- C. Anchored task-contact re-registration and residual-wrench-guided docking

### IV. Simulation and Hardware Experiments（约 2.2 页）

不要按脚本文件组织，而按问题组织：

- Q1：所研究设置下的固定参考柔顺与短配准能否直接完成？
- Q2：短配准和 wrench 修正是否互补？
- Q3：探索预算—精度—时间—载荷折中如何？
- Q4：捕获域、噪声和模型扰动下是否保持趋势？
- Q5：固定基地面实验是否复现核心趋势？

### V. Discussion and Conclusion（约 0.5 页）

主动讨论局部性、B08、多 wrench 平衡、摩擦/预紧、单一接口、接触 oracle 和固定基地面
验证边界。克制讨论比隐藏失败更能增加可信度。

---

## 10. 摘要草案

> Precision docking of modular space interfaces is challenging under residual visual pose errors. Contact-manifold registration can refine the target pose, but dedicated multi-axis contact probing consumes task time and its performance depends on observation diversity. We investigate whether accurate docking instead requires only a coarse contact-based capture initialization. The proposed coarse-to-fine framework first performs short-horizon probing and task-relevant manifold registration. It then stops spiral/oscillatory search and, during monotonic axial docking, uses projected transverse-force and moment residuals to adapt the compliant reference. This separates coarse geometric disambiguation from local interaction refinement. The planned evaluation comprises execution-matched simulation studies, exploration-budget and capture-region analyses, and paired ground-based robot trials on a representative modular docking interface. Results will be reported in terms of physical task completion, final alignment, total execution time, and measured wrist-wrench load, with explicit characterization of local failure modes.

上段是实验尚未完成阶段的摘要骨架，故意使用 `planned/will be reported`。只有仿真矩阵、
真机实验和统计全部冻结后，才能改成现在时并填数值；不提前写 12/13 或 B11 单例结果。

---

## 11. 严格审稿预演与 go/no-go

### 会导致直接拒稿的问题

1. 把 10 s baseline 写成 Negi 方法，或声称优于 Negi；
2. 把 60 个选中配准点写成全部在线接触观测；
3. 把 5-DoF task refinement 写成完整 SE(3) pose estimation；
4. 使用“零 wrench 保证对齐”；
5. 用 MuJoCo contact oracle 支撑真机可部署性；
6. 只用单一 B11 证明低力和高效率；
7. 未说明固定的 60/40 点来源、8:2 组权重或二次估计时刻；
8. 用后验拟合的 task frame 评价 proposed run；
9. 缺失完整因子消融与多次真机；
10. 航天期刊版本没有任何自由漂浮/基座扰动/任务约束证据。

### 投稿 RA-L 的最低通过条件

- 完整 matched-probe $2\times2$ 因子实验；
- 1–10 s 探索预算 Pareto，至少包含 6 s baseline；
- 二维捕获域与 B08 解释；
- 仿真接触检测改为可部署传感判据；
- 冻结参数、多随机种子和置信区间；
- 真机至少四组关键方法、成对偏差、每组 15–20 次；
- 独立任务完成判据与 task-frame provenance；
- 固定并报告锚定式任务接触再配准的 60/40 点、8:2 权重和信赖域。

如果只能完成仿真或真机样本很少，优先考虑 Acta Astronautica 的应用型路线，但需要补
空间动力学相关性；如果航天相关证据仍不足，则将论文定位为机器人精密装配方法，避免
过度航天包装。

---

## 12. 接下来按此顺序执行

1. 验证三个CMR组共享的有界 $F_z$ 轴向参考、起始状态、终止规则和
   post-alignment时限；
2. 冻结 60+40 点、8:2 组权重和有界二次更新；
3. 决定当前投稿算法使用零参考 compensated wrench，还是引入独立标定的
   $F^\star(z)$；不得在文档里超前声明尚未实现的 baseline；
4. 选择统一 interaction frame，并修正 wrench/twist 伴随映射后重跑结果；
5. 冻结 task-frame provenance、物理成功定义、偏差分布和所有阈值；
6. 补齐 matched-probe $2\times2$，再执行 1/2/3/4/6/8/10/20 s budget sweep；
7. 生成 $(x,y)$、$(roll,pitch)$ 捕获域，并将仿真 contact detection 对齐真机传感判据；
8. 加随机噪声/摩擦/刚度/模型误差，冻结参数后完成真机 paired trials；
9. 最后才冻结摘要数值和主结果图。

这篇论文的成败不取决于把框图画得多复杂，而取决于能否用数据证明这一句话：

> **有限主动接触只负责进入捕获域；高精度由粗几何初始化与正常任务接触中的局部精修共同实现。**

---

## 13. 投稿渠道判断

- **IEEE Robotics and Automation Letters (RA-L)**：适合简洁、及时的机器人创新与应用
  结果；当前官方规则为双栏六页、最多增加两页。必须有强真机、清晰增量和紧凑因果
  证据。官方说明：<https://www.ieee-ras.org/publications/ra-l/ra-l-information-for-authors/>。
- **Acta Astronautica**：空间任务语境更自然，篇幅更适合展开仿真与地面验证；但需要
  证明自由漂浮/基座扰动或航天任务约束的相关性。官方期刊页：
  <https://www.sciencedirect.com/journal/acta-astronautica>。
- **Journal of Field Robotics**：只有在真机数据量充分、系统在代表性不确定环境中经过
  扩展验证时才合适；该刊强调实际部署中“学到了什么”，不只展示一次成功。
