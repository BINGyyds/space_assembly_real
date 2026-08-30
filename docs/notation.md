# 坐标系与符号约定

> 状态：统一符号基线。本文规定论文、设计文档和后续实现应采用的记号；
> `O_T_EE`、ROS `Wrench.torque`、`pig`/`hole` frame id 及历史 CSV 的
> `H_T_P`/`xi_*` 属于明确保留的外部兼容名称；仓库内部语义使用本文约定。

## 1. 参考体系与取舍

本文综合以下资料，但不直接混用彼此冲突的记号：

1. John J. Craig，《机器人学导论：机构与控制》：坐标系描述、齐次变换的
   上下标方向、变换复合与求逆。
2. Kevin M. Lynch 和 Frank C. Park，*Modern Robotics: Mechanics,
   Planning, and Control*：`SE(3)`、伴随变换、空间/本体运动旋量和任务空间
   跟踪误差。
3. Kim 等，*Impedance Control Design Framework Using Commutative Map
   Between SE(3) and se(3)*：指数坐标、`dexp` 以及 `SE(3)` 与 `se(3)`
   之间的阻抗参数映射。
4. 任启明，《面向空间在轨装配的几何柔顺控制与轨迹规划方法研究》：线分量
   在前的六维排列、几何导纳离散实现、参考轨迹与柔顺参考的区分。

冲突按以下规则处理：

- 齐次变换采用 Craig 的上下标语义；
- 六维运动和广义力采用仓库现有的“线在前、角在后”排列，不采用
  *Modern Robotics* 的“角在前、线在后”排列；
- `dexp` 公式采用 Kim 等论文，但必须先核对本文定义的误差方向；
- 规划参考、柔顺参考和实际状态采用三个不同符号，不复用“目标位姿”。

## 2. 排版约定

- 具体坐标系使用花括号和直立体：$\{\mathrm B\}$、$\{\mathrm A\}$。
- 旋转矩阵、齐次变换和参数矩阵分别使用 $R$、$T$、$M,D,K$。
- 三维向量使用小写字母，如 $p,v,\omega,f,n,\eta,\xi$。
- 六维运动旋量和广义力分别使用 $V$ 和 $F$。
- 六维位姿指数坐标通用符号使用 $\lambda$；$\eta$、$\xi$ 分别表示其三维平移、
  旋转指数分量。同一控制链路出现多组指数坐标时使用语义下标，例如导纳偏移
  $\lambda_\Delta$ 和 DLS 跟踪误差 $\lambda_{\mathrm{trk}}$。
- $(\cdot)^\wedge$ 和 $(\cdot)^\vee$ 分别表示帽算子和逆帽算子。
- 下标 $s$、$b$ 表示空间表示和本体表示，不表示物理坐标系
  $\{\mathrm S\}$、$\{\mathrm B\}$。
- 上标 $(\cdot)^\star$ 表示标定或定义得到的对准真值，帽号
  $\widehat{(\cdot)}$ 表示估计量。

坐标系字母与普通物理量依靠排版区分。例如：

- $\{\mathrm M\}$：male-interface frame；
- $M$：虚拟惯量矩阵；
- $\{\mathrm F\}$：female-interface frame；
- $F$：六维 wrench。

代码和配置字段不使用单字母 `M`、`F` 指代接口，而使用完整单词
`male`、`female`。

## 3. 物理坐标系

| 符号 | 名称 | 仿真对象 | 真机对象 |
| --- | --- | --- | --- |
| $\{\mathrm B\}$ | robot Base frame | `robot_base_site`（固连于 MuJoCo body `link0`） | `panda_link0` |
| $\{\mathrm E\}$ | Franka end-effector/flange frame | Franka `EE` | Franka `EE` |
| $\{\mathrm A\}$ | attachment/TCP/compliance-center frame | `attachment` | `attachment` |
| $\{\mathrm S\}$ | force/torque sensor frame | configured sensor site | `sensor_frame_id` |
| $\{\mathrm C\}$ | virtual camera frame | 虚拟手眼相机 | 上游视觉/导航 frame（若启用） |
| $\{\mathrm M\}$ | male-interface frame | 当前 `pig`/peg 端 | male docking interface |
| $\{\mathrm F\}$ | female-interface frame | 当前 `hole` 端 | female docking interface |
| $\{\mathrm G\}$ | frozen docked-goal/evaluation frame | `mother_dock11_task_frame`（provenance 待独立确认） | 独立测量/标定目标（计划） |

male/female 描述接口几何属性，不与 active/passive 混用。当前系统中机械臂携带
male 端、目标模块携带 female 端；如果后续机构角色改变，应分别说明几何属性和
主动/被动角色。

$\{\mathrm G\}$ 表示 male interface 完成对接时应达到的评价 frame。投稿实验中它必须
由独立 CAD、示教或预先标定获得，并在测试前冻结；规划、流形配准和外层参考修正不得
读取该 frame。当前仿真对象已经存在，但其独立 provenance 尚需记录，不能在此阶段把
“independently calibrated”写成已完成事实。它不是另一个 physical female interface，
也不能由 proposed run 的最终位姿后验拟合。

## 4. Craig 齐次变换记号

齐次变换

$$
{}^{X}_{Y}T
$$

表示坐标系 $\{Y\}$ 相对于坐标系 $\{X\}$ 的位姿，也表示把 $Y$ 系坐标
转换到 $X$ 系的映射。对于点 $p$，有

$$
{}^{X}p = {}^{X}_{Y}T\,{}^{Y}p.
$$

变换复合遵循中间坐标系消去规则：

$$
{}^{X}_{Z}T
=
{}^{X}_{Y}T\,{}^{Y}_{Z}T.
$$

逆变换满足

$$
\left({}^{X}_{Y}T\right)^{-1}
=
{}^{Y}_{X}T.
$$

例如，实际 attachment 位姿为

$$
{}^{\mathrm B}_{\mathrm A}T
=
{}^{\mathrm B}_{\mathrm E}T
{}^{\mathrm E}_{\mathrm A}T.
$$

libfranka 的 `O_T_EE` 在本文中解释为

$$
\texttt{O\_T\_EE}
\equiv
{}^{\mathrm B}_{\mathrm E}T.
$$

`O` 仅保留在厂商 API 边界，不作为仓库理论层的机器人基座符号。

C++ 变量使用 `transform_<reference>_<body>`，例如：

```text
transform_base_attachment       <=>  ^B_A T
transform_attachment_sensor     <=>  ^A_S T
transform_attachment_male       <=>  ^A_M T
```

这里的 `<reference>_<body>` 顺序与 Craig 记号的上标、下标顺序一致。

## 5. `SE(3)`、运动旋量和广义力

位姿写成

$$
T=
\begin{bmatrix}
R & p\\
0 & 1
\end{bmatrix}
\in SE(3).
$$

仓库统一使用“线分量在前、角分量在后”的六维排列：

$$
V=
\begin{bmatrix}
v\\
\omega
\end{bmatrix},
\qquad
F=
\begin{bmatrix}
f\\
n
\end{bmatrix}.
$$

六维位姿指数坐标统一写成

$$
\lambda
=
\begin{bmatrix}
\eta\\
\xi
\end{bmatrix}
=
\operatorname{Log}(T)^\vee.
$$

其中 $\eta\in\mathbb R^3$ 是平移指数分量，不应直接等同于齐次变换中的平移列
$p$；$\xi\in\mathbb R^3$ 是旋转指数分量。本文不再使用 $\xi$ 表示六维 twist。

对应的李代数矩阵为

$$
V^\wedge=
\begin{bmatrix}
\omega^\wedge & v\\
0 & 0
\end{bmatrix}.
$$

空间运动旋量与本体运动旋量定义为

$$
V_s=\left(\dot T T^{-1}\right)^\vee,
\qquad
V_b=\left(T^{-1}\dot T\right)^\vee.
$$

对 $T=(R,p)$，与本文排列一致的伴随矩阵为

$$
\operatorname{Ad}_T=
\begin{bmatrix}
R & p^\wedge R\\
0 & R
\end{bmatrix},
\qquad
V_s=\operatorname{Ad}_T V_b.
$$

广义力按对偶伴随变换，并保持机械功率不变：

$$
F_s=\operatorname{Ad}_T^{-\top}F_b,
\qquad
F_s^\top V_s=F_b^\top V_b.
$$

### 5.1 与 *Modern Robotics* 的排列差异

*Modern Robotics* 使用

$$
V_{\mathrm{MR}}=
\begin{bmatrix}
\omega\\
v
\end{bmatrix},
\qquad
F_{\mathrm{MR}}=
\begin{bmatrix}
m\\
f
\end{bmatrix}.
$$

其中 *Modern Robotics* 使用 $m$ 表示力矩分量；本文为对齐 Kim 等论文和
当前仓库约定，统一改用 $n$，但物理含义相同。

定义交换矩阵

$$
\Pi=
\begin{bmatrix}
0&I_3\\
I_3&0
\end{bmatrix},
$$

则

$$
V=\Pi V_{\mathrm{MR}},
\qquad
F=\Pi F_{\mathrm{MR}},
\qquad
\operatorname{Ad}_T
=
\Pi\operatorname{Ad}^{\mathrm{MR}}_T\Pi^\top.
$$

在 *Modern Robotics* 的刚体位姿指数坐标定义中，统一的六维量不记作
$\lambda$、$\zeta$ 或 $\xi$，而是写成

$$
[S]\theta=\log(T),
\qquad
S\theta=
\begin{bmatrix}
\omega\theta\\
v\theta
\end{bmatrix},
$$

其中 $S=[\omega;v]$ 是单位螺旋轴；$\theta$ 是标量运动量，在转动情形下为
转角，在纯平移情形下为移动距离。转换到本文的“线在前、角在后”排列后，有

$$
\lambda
=
\Pi(S\theta)
=
\begin{bmatrix}
v\theta\\
\omega\theta
\end{bmatrix}
=
\begin{bmatrix}
\eta\\
\xi
\end{bmatrix}.
$$

因此，本文的 $\lambda$ 与 *Modern Robotics* 的 $S\theta$ 表示同一个李代数
元素，只是总符号与分量排列不同。采用 $\lambda=[\eta;\xi]$ 是为了对齐 Kim 等
论文的 `dexp` 推导，同时保留仓库的线分量在前约定。从该书引用六维矩阵公式时
必须执行上述排列转换，不能直接复制矩阵块。

### 5.2 Kim 等论文图 2 的交换映射

Kim 等论文图 2 描述的是同一个时变位姿 $T(t)\in SE(3)$ 在三种表示之间的
对应关系：

1. $SE(3)$ 上的位姿 $T$；
2. $se(3)$ 的指数坐标 $\lambda=\operatorname{Log}(T)^\vee$；
3. 分别由左平移和右平移得到的 body twist $V_b$ 与 spatial twist $V_s$。

图中的 $T$ 是任意相对变换，不必是机器人相对于 Base 的绝对位姿。对于当前
导纳实现，取

$$
T_\Delta
\triangleq
{}^{\mathrm A_r}_{\mathrm A_c}T
=
T_r^{-1}T_c
=
\operatorname{Exp}(\lambda_\Delta^\wedge).
$$

其中 $T_\Delta$ 表示从规划参考到柔顺参考的导纳偏移变换。因此，图中的通用
$T$、$\lambda$ 在当前导纳实现中分别对应 $T_\Delta$、$\lambda_\Delta$：

$$
T\longleftrightarrow T_\Delta,
\qquad
\lambda\longleftrightarrow\lambda_\Delta.
$$

#### 5.2.1 中间列：位姿与指数坐标

中间列给出

$$
\lambda=\operatorname{Log}(T)^\vee,
\qquad
T=\operatorname{Exp}(\lambda^\wedge).
$$

在当前实现中对应

$$
\lambda_\Delta
=
\operatorname{Log}(T_\Delta)^\vee
=
\operatorname{Log}(T_r^{-1}T_c)^\vee,
\qquad
T_c
=
T_rT_\Delta
=
T_r\operatorname{Exp}(\lambda_\Delta^\wedge).
$$

这里的 $\dot\lambda_\Delta$ 和 $\ddot\lambda_\Delta$ 分别是指数坐标的一阶、二阶时间导数，
不是 twist 和 twist derivative。对应到代码：

| 图中符号 | 本文符号 | 当前实现 |
| --- | --- | --- |
| $T$ | $T_\Delta=T_r^{-1}T_c$ | `transform_reference_compliant` |
| $\lambda$ | $\lambda_\Delta$ | `lambda_delta_` |
| $\dot\lambda$ | $\dot\lambda_\Delta$ | `lambda_delta_dot_` |
| $\ddot\lambda$ | $\ddot\lambda_\Delta$ | `candidate_acceleration` |

#### 5.2.2 左侧：left translation 与 body twist

图左侧通过 left translation 把 $T$ 上的切向量搬运到单位元：

$$
V_b^\wedge=T^{-1}\dot T.
$$

body twist 与指数坐标导数之间满足

$$
V_b
=
\operatorname{dexp}_{-\lambda}\dot\lambda,
\qquad
\dot\lambda
=
\operatorname{dexp}_{-\lambda}^{-1} V_b.
$$

对时间求导得到

$$
\dot V_b
=
\operatorname{dexp}_{-\lambda}\ddot\lambda
+
\left(
\frac{d}{dt}\operatorname{dexp}_{-\lambda}
\right)\dot\lambda,
$$

反过来有

$$
\ddot\lambda
=
\operatorname{dexp}_{-\lambda}^{-1}
\left[
\dot V_b
-
\left(
\frac{d}{dt}\operatorname{dexp}_{-\lambda}
\right)\dot\lambda
\right].
$$

代入当前导纳相对变换后：

$$
V_{c/r,b}
=
\operatorname{dexp}_{-\lambda_\Delta}\dot\lambda_\Delta.
$$

该量是 $T_\Delta$ 的 body twist，表达在 compliant frame
$\{\mathrm A_c\}$。当前代码在构造 compliant body twist 时执行
`dexpTransform(-lambda_delta) * lambda_delta_dot`，正是图左侧的映射。

#### 5.2.3 右侧：right translation 与 spatial twist

图右侧通过 right translation 得到

$$
V_s^\wedge=\dot T T^{-1}.
$$

spatial twist 与指数坐标导数之间满足

$$
V_s
=
\operatorname{dexp}_{\lambda}\dot\lambda,
\qquad
\dot\lambda
=
\operatorname{dexp}_{\lambda}^{-1} V_s.
$$

对时间求导得到

$$
\dot V_s
=
\operatorname{dexp}_{\lambda}\ddot\lambda
+
\left(
\frac{d}{dt}\operatorname{dexp}_{\lambda}
\right)\dot\lambda,
$$

反过来有

$$
\ddot\lambda
=
\operatorname{dexp}_{\lambda}^{-1}
\left[
\dot V_s
-
\left(
\frac{d}{dt}\operatorname{dexp}_{\lambda}
\right)\dot\lambda
\right].
$$

代入当前导纳相对变换后：

$$
V_{c/r,s}
=
\operatorname{dexp}_{\lambda_\Delta}\dot\lambda_\Delta.
$$

该量是 $T_\Delta$ 的 spatial twist，表达在 reference frame
$\{\mathrm A_r\}$。当前导纳输入 wrench 也表达在 reference frame，因此导纳
动力学采用图右侧的 $\operatorname{dexp}_{\lambda_\Delta}$ 映射。

#### 5.2.4 两侧之间的关系

body 与 spatial 描述表示同一个相对运动，满足

$$
V_s=\operatorname{Ad}_T V_b.
$$

由此可得图中两个 `dexp` 的关系：

$$
\operatorname{dexp}_{\lambda}
=
\operatorname{Ad}_T
\operatorname{dexp}_{-\lambda}.
$$

对应当前实现：

$$
V_{c/r,s}
=
\operatorname{Ad}_{T_\Delta} V_{c/r,b},
$$

$$
\operatorname{dexp}_{\lambda_\Delta}
=
\operatorname{Ad}_{T_\Delta}
\operatorname{dexp}_{-\lambda_\Delta}.
$$

#### 5.2.5 为什么当前代码同时使用正、负 `dexp`

当前导纳动力学的参数和输入 wrench 都定义在 reference frame
$\{\mathrm A_r\}$。与该 wrench 功率配对的是图右侧的 relative spatial twist：

$$
V_{c/r,s}
=
\operatorname{dexp}_{\lambda_\Delta}\dot\lambda_\Delta.
$$

根据虚功不变性，指数坐标对应的等效广义力为

$$
\gamma
=
\operatorname{dexp}_{\lambda_\Delta}^{\top}F_{r,\mathrm{ext}},
$$

因为

$$
F_{r,\mathrm{ext}}^\top V_{c/r,s}
=
F_{r,\mathrm{ext}}^\top
\operatorname{dexp}_{\lambda_\Delta}\dot\lambda_\Delta
=
\gamma^\top\dot\lambda_\Delta.
$$

相应的指数坐标等效惯量和阻尼为

$$
M_{\lambda_\Delta}
=
\operatorname{dexp}_{\lambda_\Delta}^{\top}
M
\operatorname{dexp}_{\lambda_\Delta},
$$

$$
D_{\lambda_\Delta}
=
\operatorname{dexp}_{\lambda_\Delta}^{\top}
\left(
D\operatorname{dexp}_{\lambda_\Delta}
+
M\frac{d}{dt}\operatorname{dexp}_{\lambda_\Delta}
\right).
$$

因此，当前 `se3` 导纳动力学中使用：

```text
dexpTransform(lambda_delta)
dexpDotTransform(lambda_delta, lambda_delta_dot)
```

即图右侧的 $\operatorname{dexp}_{\lambda_\Delta}$ 和
$\frac{d}{dt}\operatorname{dexp}_{\lambda_\Delta}$。

另一方面，DLS 接口需要 compliant frame 下的 body twist，因此重建
输出时使用：

```text
dexpTransform(-lambda_delta) * lambda_delta_dot
```

即图左侧的 $\operatorname{dexp}_{-\lambda_\Delta}\dot\lambda_\Delta$。两处正负号对应的是同一
相对运动在 reference frame 和 compliant frame 下的两种表达，不是重复计算，也
不是符号冲突。

#### 5.2.6 “translation”与离散更新方向不要混淆

图中的 left/right translation 表示如何把 $T$ 处的切向量搬运到单位元；它与
离散积分时指数增量乘在位姿左边还是右边不是同一个术语：

| 切向量表示 | 图中的平移操作 | 速度定义 | 与之匹配的离散更新 |
| --- | --- | --- | --- |
| body | left translation | $T^{-1}\dot T$ | $T_{k+1}=T_k\operatorname{Exp}((V_b\Delta t)^\wedge)$ |
| spatial | right translation | $\dot T T^{-1}$ | $T_{k+1}=\operatorname{Exp}((V_s\Delta t)^\wedge)T_k$ |

因此，“left translation 得到 body twist”与“body twist 使用右乘更新”同时
成立，并不矛盾。

## 6. 名义参考、交互参考、柔顺参考与实际状态

为避免把本文的外层 wrench-guided reference 与真机导纳内部的 compliant
reference 混为一谈，控制链路区分四个 attachment frame：

| 符号 | 含义 |
| --- | --- |
| $\{\mathrm A_n\}$ | 规划器在不使用接触残差时给出的 nominal attachment frame |
| $\{\mathrm A_r\}$ | 外层交互适配后、交给执行层的 reference attachment frame |
| $\{\mathrm A_c\}$ | 导纳生成的 compliant attachment frame |
| $\{\mathrm A\}$ | Franka 正运动学得到的实际 attachment frame |

为简化公式，定义

$$
T_n(t)\equiv{}^{\mathrm B}_{\mathrm A_n}T(t),
\qquad
T_r(t)\equiv{}^{\mathrm B}_{\mathrm A_r}T(t),
\qquad
T_c(t)\equiv{}^{\mathrm B}_{\mathrm A_c}T(t),
\qquad
T(t)\equiv{}^{\mathrm B}_{\mathrm A}T(t).
$$

本文方法对应的高层链路为

$$
T_n
\xrightarrow{\text{selected-wrench adaptation}}
T_r
\xrightarrow{\text{execution layer}}
T_c\ \text{(if admittance is enabled)}
\longrightarrow T.
$$

仿真 torque-level SE(3) impedance 直接把 $T_r$ 作为平衡参考，不单独维护
$T_c$；真机 SE(3) admittance 则以 $T_r$ 为输入并生成 $T_c$。同一 wrench 不得
在 $T_n\rightarrow T_r$ 和 $T_r\rightarrow T_c$ 的同一自由度中被重复消费，除非
论文显式建模并分析双环耦合。

真机当前实现已冻结为互补通道：外层只消费 $x,y,\mathrm{rpy}$ wrench 并生成
$T_r,V_r$；内层 admittance 在这些通道关闭 wrench 注入，只保留独立的 $z$ 通道。
接近与probe期间仍使用原六轴内层导纳；只有`nr_cmr_wgc`的在线参考激活后才动态
切换通道分工。`hard_nn_cmr`与`nr_cmr`在配准后继续使用原六轴内层导纳。

### 6.1 导纳偏移

导纳偏移采用任启明论文的当前相对参考方向：

$$
T_\Delta
\triangleq
{}^{\mathrm A_r}_{\mathrm A_c}T
=
T_r^{-1}T_c
=
\operatorname{Exp}(\lambda_\Delta^\wedge),
$$

即

$$
T_c=T_rT_\Delta
=T_r\operatorname{Exp}(\lambda_\Delta^\wedge),
\qquad
\lambda_\Delta=
\operatorname{Log}(T_\Delta)^\vee
=
\begin{bmatrix}
\eta_\Delta\\
\xi_\Delta
\end{bmatrix}.
$$

$\dot\lambda_\Delta$ 是指数坐标的时间导数，不是 body twist。对应的相对 body
twist 为

$$
V_{c/r,b}
=
\operatorname{dexp}_{-\lambda_\Delta}\dot\lambda_\Delta.
$$

柔顺参考的完整 body twist 为

$$
V_{c,b}
=
\operatorname{Ad}_{T_\Delta^{-1}} V_{r,b}
+
\operatorname{dexp}_{-\lambda_\Delta}\dot\lambda_\Delta.
$$

### 6.2 DLS 跟踪误差

DLS 使用从实际 attachment 到柔顺参考的跟踪变换：

$$
T_{\mathrm{trk}}
\triangleq
{}^{\mathrm A}_{\mathrm A_c}T
=
T^{-1}T_c
=
\operatorname{Exp}(\lambda_{\mathrm{trk}}^\wedge),
$$

其指数坐标为

$$
\lambda_{\mathrm{trk}}
=
\operatorname{Log}(T_{\mathrm{trk}})^\vee
=
\operatorname{Log}(T^{-1}T_c)^\vee.
$$

交给 DLS 的 body-frame 末端速度为

$$
V_{\mathrm{cmd},b}
=
\operatorname{Ad}_{T_{\mathrm{trk}}} V_{c,b}
+
K_{\mathrm{IK}}\lambda_{\mathrm{trk}}.
$$

必须区分：

- $\lambda_\Delta=\operatorname{Log}(T_\Delta)^\vee$：导纳内部柔顺偏移；
- $\lambda_{\mathrm{trk}}=\operatorname{Log}(T_{\mathrm{trk}})^\vee$：实际机器人跟踪误差。

二者都是六维位姿指数坐标，但来自不同的相对变换，不能共用同一个无下标的
$\lambda$。在无导纳偏移但存在跟踪滞后时，可以有 $\lambda_\Delta=0$ 而
$\lambda_{\mathrm{trk}}\ne0$；在机器人准确跟踪已经偏移的柔顺目标时，则可以有
$\lambda_\Delta\ne0$ 而 $\lambda_{\mathrm{trk}}=0$。

### 6.3 与 Kim 等论文阻抗模型的误差方向

第 5.2 节令图 2 中的通用位姿 $T$ 对应
$T_\Delta=T_r^{-1}T_c$，所以图中的 $\lambda$ 对应本文 $\lambda_\Delta$。
下面比较的是 Kim 等论文进入阻抗模型后对“当前 frame—期望平衡 frame”的
特定定义，两者不是同一层次的符号代入。

Kim 等定义

$$
\widetilde T=T^{-1}T_d,
\qquad
\lambda_{\mathrm{Kim}}=\operatorname{Log}(\widetilde T)^\vee.
$$

若将论文中的当前位姿对应为 $T_c$、平衡位姿对应为 $T_r$，则

$$
\lambda_{\mathrm{Kim}}
=
\operatorname{Log}(T_c^{-1}T_r)^\vee
=
-\lambda_\Delta.
$$

因此，涉及 `dexp`、等效惯量、阻尼和 wrench 的公式必须先完成
$\lambda_{\mathrm{Kim}}=-\lambda_\Delta$ 的变量替换与符号核对，不能直接把论文
阻抗模型中的 $\lambda_{\mathrm{Kim}}$ 与本文导纳偏移 $\lambda_\Delta$ 当成同一变量。

## 7. Wrench 链路

FT 传感器读数首先在 $\{\mathrm S\}$ 中表达，经过零偏、工具重力和安装外参
补偿后，转换为作用在 attachment 柔顺中心、并在 $\{\mathrm A\}$ 中表达的外部
wrench：

$$
F_{\mathrm A,\mathrm{ext}}
=
\operatorname{Ad}_{{}^{\mathrm A}_{\mathrm S}T}^{-\top}
F_{\mathrm S,\mathrm{ext}}.
$$

该变换同时改变力和力矩的表达方向，并把力矩参考点从传感器原点换到
attachment 原点；不能简称为“只旋转 wrench”。

本文外层在实际 male 对接中心 $\{\mathrm M\}$ 中使用 wrench。由固定安装外参
${}^{\mathrm A}_{\mathrm M}T$ 得到

$$
{}^{\mathrm M}_{\mathrm A}T
=
\left({}^{\mathrm A}_{\mathrm M}T\right)^{-1},
\qquad
{}^{\mathrm M}_{\mathrm S}T
=
{}^{\mathrm M}_{\mathrm A}T\,{}^{\mathrm A}_{\mathrm S}T,
$$

因此完整链路为

$$
{}^{\mathrm M}F_{\mathrm{ext}}
=
\operatorname{Ad}_{{}^{\mathrm M}_{\mathrm A}T}^{-\top}
{}^{\mathrm A}F_{\mathrm{ext}}
=
\operatorname{Ad}_{{}^{\mathrm M}_{\mathrm S}T}^{-\top}
{}^{\mathrm S}F_{\mathrm{ext}}.
$$

当前仿真实现把横向力经参考旋转变换、并直接将实际 male 表达下的力矩用于参考
body 角速度；这只在实际 male 与 reference male 跟踪误差较小时近似一致。投稿实现
应将实际 male wrench 精确变换到参考率采用的同一 frame，或明确该小误差假设并验证
其误差范围。

若外层参考率采用 reference-male frame $\{\mathrm M_r\}$ 的 body 表示，则定义

$$
{}^{\mathrm B}_{\mathrm M_r}T
=T_r{}^{\mathrm A}_{\mathrm M}T,
\qquad
{}^{\mathrm M_r}_{\mathrm M}T
=
\left({}^{\mathrm B}_{\mathrm M_r}T\right)^{-1}
{}^{\mathrm B}_{\mathrm M}T,
$$

并在进入映射律前使用

$$
{}^{\mathrm M_r}F_{\mathrm{ext}}
=
\operatorname{Ad}_{{}^{\mathrm M_r}_{\mathrm M}T}^{-\top}
{}^{\mathrm M}F_{\mathrm{ext}}.
$$

当前代码相当于在力矩/参考率链路中采用
${}^{\mathrm M_r}_{\mathrm M}T\approx I$。这一近似不能与上式的精确实现混称。

数据阶段名称统一为：

- `raw`：厂商传感器原始读数；
- `contact` 或 `ext`：完成标定补偿的外部接触 wrench；
- `ref`：期望或参考 wrench；
- `in`：经过符号、参考值、轴选择和死区后的导纳输入。

## 8. 轨迹与估计量

离散路径点和连续参考轨迹沿用

$$
\{T_i\}_{i=0}^{N-1},
\qquad
T_n(t),
\qquad
T_r(t),
\qquad
V_{r,b}(t),
\qquad
\dot V_{r,b}(t).
$$

其中 $T_i$ 和 $T_n(t)$ 是 Base 下的名义 attachment 参考位姿，$T_r(t)$ 是
接触交互适配后的执行参考。没有启用外层适配时取 $T_r=T_n$。路径参数及其导数
使用

$$
s(t),\qquad\dot s(t),\qquad\ddot s(t).
$$

示教标定并批准使用的对准 attachment 位姿写为

$$
{}^{\mathrm B}_{\mathrm A}T^\star,
$$

若需要在兼容接口处表示由视觉 female 先验导出的 attachment 对准目标，统一写为

$$
\widehat{{}^{\mathrm B}_{\mathrm A}T}^{\,v}
=
\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,v}
{}^{\mathrm F}_{\mathrm M}T^\star
\left({}^{\mathrm A}_{\mathrm M}T\right)^{-1}.
$$

所有基于视觉估计生成的 benchmark 或接近轨迹，应明确由
${\widehat{{}^{\mathrm B}_{\mathrm A}T}}^{\,v}$ 构造，而不能把估计目标继续命名为
`ground_truth_target`。配置字段使用 `aligned_attachment_pose`，代码变量使用
`transform_base_aligned_attachment` 和
`transform_base_estimated_aligned_attachment`。

> **Future-work notation：** 以下`60+40`锚定式二次配准没有进入2026-08-30冻结的
> 四组真机协议，仅保留为历史/后续研究记号，不得用于解释当前实验。

对于历史候选“有偏先验—短探索粗估计—执行期锚定式更新”的故事，female interface
目标位姿统一写为

$$
{}^{\mathrm B}_{\mathrm F}T,
\qquad
\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,v},
\qquad
\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,0},
\qquad
\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,r}.
$$

其中无帽号的 ${}^{\mathrm B}_{\mathrm F}T$ 是独立标定/评价意义下的真实目标；
$\widehat T^{v}$ 是视觉或上游导航先验；$\widehat T^{0}$ 是固定预算短时接触流形
配准得到的 coarse estimate；$\widehat T^{r}$ 是融合 60 个主动探索锚点与
40 个任务接触点得到的执行期锚定式二次配准结果。
帽号后不再附加 $\star$，避免把估计量写成真值。

## 9. Male/Female 接口与接触流形

male interface 固连在 attachment 上，其安装外参为

$$
{}^{\mathrm A}_{\mathrm M}T.
$$

female interface 固连在目标模块上。离线接触流形统一描述 male interface 相对
female interface 的位姿：

$$
{}^{\mathrm F}_{\mathrm M}T.
$$

完全对接时的 male--female 相对构型定义为

$$
{}^{\mathrm F}_{\mathrm M}T^\star.
$$

当前 guidance 使用的 nominal planning goal 另记为

$$
{}^{\widehat{\mathrm F}}_{\mathrm M}T_n=I.
$$

它是估计 female frame 中的控制约定，不自动等于独立评价的真实完成构型
${}^{\mathrm F}_{\mathrm M}T^\star$。只有在数据、接口模型和评价 frame 已经通过独立
标定显式规范化时，才允许取

$$
{}^{\mathrm F}_{\mathrm M}T^\star=I.
$$

一般情况下，可由示教对准 attachment 位姿定义固定 female interface 位姿：

$$
{}^{\mathrm B}_{\mathrm F}T
=
{}^{\mathrm B}_{\mathrm A}T^\star
{}^{\mathrm A}_{\mathrm M}T
\left({}^{\mathrm F}_{\mathrm M}T^\star\right)^{-1}.
$$

评价 goal frame 满足

$$
{}^{\mathrm B}_{\mathrm G}T
=
{}^{\mathrm B}_{\mathrm F}T
{}^{\mathrm F}_{\mathrm M}T^\star,
$$

实际任务误差为

$$
{}^{\mathrm G}_{\mathrm M}T(t)
=
\left({}^{\mathrm B}_{\mathrm G}T\right)^{-1}
{}^{\mathrm B}_{\mathrm M}T(t).
$$

仿真中的 `mother_dock11_frame` 对应规划/估计使用的 $\{\mathrm F\}$，
`mother_dock11_task_frame` 对应仅用于离线评价的 $\{\mathrm G\}$。后者相对前者的
固定变换必须具有独立、预先冻结的来源记录。

实际采样时，male interface 位姿为

$$
{}^{\mathrm B}_{\mathrm M}T(t)
=
{}^{\mathrm B}_{\mathrm A}T(t)
{}^{\mathrm A}_{\mathrm M}T,
$$

从而

$$
{}^{\mathrm F}_{\mathrm M}T(t)
=
\left({}^{\mathrm B}_{\mathrm F}T\right)^{-1}
{}^{\mathrm B}_{\mathrm M}T(t).
$$

仿真流形文件保存的原始接口位姿仍为 ${}^{\mathrm F}_{\mathrm M}T_i$。当前仿真
KD-tree 并不直接对 $\operatorname{Log}({}^{\mathrm F}_{\mathrm M}T_i)^\vee$ 建树；
它先以 NPZ 文件中的
`reference_pose` 定义 ${}^{\mathrm F}_{\mathrm M}T_{\mathrm{ref}}$，再构造
reference-centered 局部特征

$$
\xi_{\mathcal M,i}
=
\operatorname{Log}\!\left[
\left({}^{\mathrm F}_{\mathrm M}T_{\mathrm{ref}}\right)^{-1}
{}^{\mathrm F}_{\mathrm M}T_i
\right]^\vee
\in\mathbb R^6.
$$

令

$$
D_{\mathcal M}=\operatorname{diag}(s_1,\ldots,s_6),
$$

其中 $s_j$ 是各特征维标准差与代码下限 `MIN_FEATURE_SCALE` 的逐维最大值，则实际
KD-tree 坐标为

$$
q_{\mathcal M,i}=D_{\mathcal M}^{-1}\xi_{\mathcal M,i}.
$$

因此必须区分原始接口位姿 ${}^{\mathrm F}_{\mathrm M}T_i$、局部特征
$\xi_{\mathcal M,i}$ 和归一化特征 $q_{\mathcal M,i}$。除非数据生成过程明确声明，
${}^{\mathrm F}_{\mathrm M}T_{\mathrm{ref}}$ 不是完全装配目标
${}^{\mathrm F}_{\mathrm M}T^\star$，两者不能混用。

上式准确描述当前**仿真 NPZ** 的内部特征。真机为兼容既有 CSV，当前采用另一种
identity-centered 坐标：

$$
\xi^{\mathrm{raw}}_{\mathrm{FM},i}
=\operatorname{Log}\!\left({}^{\mathrm F}_{\mathrm M}T_i\right)^\vee,
\qquad
q^{\mathrm{real}}_{\mathcal M,i}
=\left(D^{\mathrm{real}}_{\mathcal M}\right)^{-1}
\xi^{\mathrm{raw}}_{\mathrm{FM},i}.
$$

其中 $D^{\mathrm{real}}_{\mathcal M}$ 同样由逐维标准差和代码下限构造。两端都使用
female-relative male pose 和标准化六维最近邻，但“是否以数据内
`reference_pose` 居中”不同。在统一数据格式或验证数值等价前，论文不得把两者描述为
逐项相同的投影器；真机结果必须明确使用哪一种表示。

### 9.1 配准原始估计与实际施加修正

流形配准首先返回不受轴选择和限幅约束的 full-6D female pose
$\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,\mathrm{reg}}$。设更新前先验为
$\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,-}$，则代码计算

$$
\delta\lambda_{\mathrm{raw}}
=\operatorname{Log}\!\left[
\left(\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,-}\right)^{-1}
\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,\mathrm{reg}}
\right]^\vee.
$$

实际送入控制目标的修正则为

$$
\begin{aligned}
P_a&=\operatorname{diag}(1,1,0,1,1,1),\\
\delta\lambda_{\mathrm{lim}}
&=\operatorname{clip}_{\bar p,\bar\theta}
\!\left(P_a\delta\lambda_{\mathrm{raw}}\right),\\
\delta\lambda_{\mathrm{app}}&=\alpha\,\delta\lambda_{\mathrm{lim}},\\
\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,+}
&=\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,-}
\operatorname{Exp}\!\left(\delta\lambda_{\mathrm{app}}^\wedge\right).
\end{aligned}
$$

$\operatorname{clip}_{\bar p,\bar\theta}$ 表示分别限制平移和旋转向量范数。论文报告
估计精度时必须注明使用 raw registration estimate 还是 applied target；评价实际执行方法
时应使用后者。当前主流程的 $\widehat{{}^{\mathrm B}_{\mathrm F}T}^{\,0}$ 对应首次
更新后的 applied target，而不是未经约束的 registration 输出。

### 9.2 五自由度对准与轴向任务进度

当前任务把横向平移和三轴姿态作为 alignment subspace，把轴向平移作为 task
progress。定义五维提取矩阵

$$
E_a=
\begin{bmatrix}
1&0&0&0&0&0\\
0&1&0&0&0&0\\
0&0&0&1&0&0\\
0&0&0&0&1&0\\
0&0&0&0&0&1
\end{bmatrix}
\in\mathbb R^{5\times6},
\qquad
S_w=E_a^\top E_a=\operatorname{diag}(1,1,0,1,1,1).
$$

经坐标变换、偏置和任务基线补偿后的五维外层输入记为

$$
{}^{\mathrm M}\widetilde F_a
=
E_a\left({}^{\mathrm M}F_{\mathrm{ext}}-{}^{\mathrm M}F^\star\right)
=
[\widetilde f_x,\widetilde f_y,\widetilde n_x,\widetilde n_y,\widetilde n_z]^\top
\in\mathbb R^5.
$$

若公式需要重新嵌入六维空间，才写
$^{\mathrm M}\widetilde F=E_a^\top{}^{\mathrm M}\widetilde F_a$。不能一方面保留
$f_z$ 的零行，另一方面又把六维矩阵写成正定。

当前仿真实现采用启动时无接触 tare 后的理想特例
${}^{\mathrm M}F^\star=0$，尚未实现随插入深度变化的
${}^{\mathrm M}F^\star(z)$。若真机采用非零或深度调度基线，必须在实验前明确其
标定数据、插值规则和冻结时间，不能把尚未实现的扩展写成当前方法。

$F_z$ 不进入五自由度对准律，但当前仿真实际用它门控轴向速度，并可能决定最终轴向
停止位置；因此它必须作为共享轴向执行机制或单独消融因素，而不能被描述为与结果无关
的可选装饰。当前仿真还将 registration 的 $z$ 修正置零，因此在加入相应观测和实验前，
不能声称方法恢复任意 full-SE(3) 目标误差。

### 9.3 现有名称的兼容关系

当前仿真和历史数据中的名称按下表解释：

| 现有名称 | 统一语义 |
| --- | --- |
| `P`、`peg`、`pig` | $\{\mathrm M\}$，male-interface frame |
| `H`、`hole` | $\{\mathrm F\}$，female-interface frame |
| `H_T_P` | ${}^{\mathrm F}_{\mathrm M}T$ |
| `aligned_h_T_p` | 对准状态 ${}^{\mathrm F}_{\mathrm M}T^\star$ |

真机 `offline_data.csv` 为直接兼容 `ref/pose_estimation`，仍写出
`index,xi_x,...,xi_rz`；这里整组六维 `xi_*` 数值就是上文的
$\xi^{\mathrm{raw}}_{\mathrm{FM}}$。`metadata.yaml` 使用 canonical male/female 名称
说明该别名。在 `contact_manifold_builder`、仿真数据和历史 CSV 完成兼容迁移之前，
不删除这些外部字段。

仿真 `contact_peg_poses.csv` 记录的是 robot-base 下的 male pose。若以李代数坐标
保存，应记为

$$
\xi^{\mathrm{raw}}_{\mathrm{BM}}
=
\operatorname{Log}\left({}^{\mathrm B}_{\mathrm M}T\right)^\vee,
$$

不能把它直接称为 female-relative 接触流形坐标
$\xi^{\mathrm{raw}}_{\mathrm{FM}}$。只有经过
$({}^{\mathrm B}_{\mathrm F}T)^{-1}{}^{\mathrm B}_{\mathrm M}T$ 变换后，才得到 female
frame 下的流形观测。

### 9.4 代码与接口边界

- C++ 变换变量统一使用 `transform_<reference>_<body>`；局部上下文不足时不得只写
  `target_transform` 或 `error_transform`。
- 配置字段使用 `attachment`、`male`、`female` 完整名称；实际 frame id 继续为
  `attachment`、`pig`、`hole`。
- `O_T_EE` 只在 libfranka 消息/API 边界出现，进入仓库后解释为
  `transform_base_ee`。
- ROS `geometry_msgs/Wrench.torque` 是固定消息字段；进入六维向量和新 CSV 后解释为
  $n$，顺序为 `[fx, fy, fz, nx, ny, nz]`。
- 旧 benchmark 的 `ground_truth_target.csv` 只读兼容；新记录写
  `aligned_attachment_pose.csv`。

schema v2 的配置迁移如下：

| schema v1 | schema v2 |
| --- | --- |
| `pose_error_gain` | `tracking_error_gain` |
| `ground_truth_target` | `aligned_attachment_pose` |
| `parent_frame_id` | `attachment_frame_id` |
| `peg_frame_id` | `male_frame_id` |
| `hole_frame_id` | `female_frame_id` |
| `rotation_attachment_peg` | `rotation_attachment_male` |
| `position_attachment_peg` | `position_attachment_male` |

## 10. 实施检查项

后续修改代码、配置或数据格式时，至少检查以下恒等关系：

1. 坐标变换闭合：

   $$
   {}^{X}_{Z}T
   =
   {}^{X}_{Y}T\,{}^{Y}_{Z}T.
   $$

2. 导纳零偏移：

   $$
   \lambda_\Delta=0
   \Longleftrightarrow T_\Delta=I
   \Longleftrightarrow T_c=T_r.
   $$

3. 跟踪零误差：

   $$
   \lambda_{\mathrm{trk}}=0
   \Longleftrightarrow T_{\mathrm{trk}}=I
   \Longleftrightarrow T=T_c.
   $$

4. 接口对准：

   $$
   {}^{\mathrm F}_{\mathrm M}T
   =
   {}^{\mathrm F}_{\mathrm M}T^\star
   \Longleftrightarrow
   {}^{\mathrm G}_{\mathrm M}T=I.
   $$

5. wrench/twist 功率不变：

   $$
   F_s^\top V_s=F_b^\top V_b.
   $$

6. 所有六维数组均明确声明采用
   `[x, y, z, rx, ry, rz]` 或 `[fx, fy, fz, nx, ny, nz]` 顺序。

## 11. 参考资料

- John J. Craig, [*Introduction to Robotics: Mechanics and Control*](https://www.pearson.com/en-us/subject-catalog/p/nonlinear-systems/P200000003304/9780130673893),
  Pearson.
- Kevin M. Lynch and Frank C. Park, [*Modern Robotics: Mechanics, Planning,
  and Control*](https://hades.mech.northwestern.edu/images/0/0c/MR-tablet-v2.pdf).
- [Kim 等，*Impedance Control Design Framework Using Commutative Map Between
  SE(3) and se(3)*](<../ref/ref_paper/Kim 等 - Impedance Control Design Framework Using Commutative Map Between SE(3) and se(3).pdf>).
- [任启明，《面向空间在轨装配的几何柔顺控制与轨迹规划方法研究》](<../ref/ref_paper/任启明论文终稿.pdf>).
