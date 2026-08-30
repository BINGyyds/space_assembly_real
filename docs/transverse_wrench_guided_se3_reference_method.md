# 基于横向力与三轴力矩引导的 SE(3) 柔顺参考位姿生成方法

> **论文迁移说明（2026-07-30）**：本文档主体仍保留早期 `$A/H/P$` 记号，不能
> 直接复制到论文。论文与新图统一以 `paper/notation.md` 的 `$B/F/M$` 记号为准；
> 当前实验主公式按 `lateral_error_gain=0`、`rotation_error_gain=0` 的纯
> selected-wrench 版本书写。`$F_z$` 不进入五自由度对准律，但由三个CMR变体共享的
> 独立有界轴向接触层使用。
> 真机采用补偿wrench下的 `$F^\star=0$`，按attachment→实际male→参考male完整变换，
> 并已把内外层冻结为互补通道：外层统一消费轴向wrench，WGC变体再消费
> $x,y,\mathrm{rpy}$；在线参考激活时内层不重复注入wrench。
> 当前仿真仍有启动tare和小跟踪误差近似；非零/深度调度接触baseline尚未实现。
> 当前冻结的真机协议使用20 s标准probe；下文“短时探索”是方法概念或未来budget
> sweep对象，不能据此声称本轮实验已经证明缩短探索时间。

## 1. 方法定义

在短时接触探索完成并得到目标接口粗位姿估计后，在估计接口坐标系中生成柔顺参考位姿。不同自由度采用不同的生成方式：

$$
z:\ \text{由当前轴向位置到目标轴向位置进行五次多项式规划}
$$

$$
x,y:\ \text{由横向目标误差与 }F_x,F_y\text{ 联合生成}
$$

$$
roll,pitch,yaw:\ \text{由姿态误差与 }\tau_x,\tau_y,\tau_z\text{ 联合生成}
$$

$$
F_z:\ \text{不参与五自由度WGC，由共享轴向接触层生成有界z偏移}
$$

生成的参考位姿作为底层 SE(3) 阻抗控制器的柔顺平衡位姿。

---

## 2. 坐标系与变量

定义：

- $\{A\}$：机器人基座坐标系；
- $\{\hat H\}$：粗估计得到的目标接口坐标系；
- $\{P\}$：peg 对接中心坐标系；
- $\{S\}$：六维力传感器坐标系。

当前 peg 位姿：

$$
{}^{A}T_P\in SE(3)
$$

目标接口粗估计：

$$
{}^{A}\hat T_H\in SE(3)
$$

完全对接时的目标相对构型：

$$
{}^{H}T_{P,g}
=
\begin{bmatrix}
R_g&p_g\\
0&1
\end{bmatrix}
$$

其中：

$$
p_g=
\begin{bmatrix}
x_g&y_g&z_g
\end{bmatrix}^{T}
$$

当前 peg 在估计接口坐标系中的位姿：

$$
{}^{\hat H}T_P
=
\left({}^{A}\hat T_H\right)^{-1}{}^{A}T_P
=
\begin{bmatrix}
R_P&p_P\\
0&1
\end{bmatrix}
$$

$$
p_P=
\begin{bmatrix}
x_P&y_P&z_P
\end{bmatrix}^{T}
$$

外层生成器维护的参考位姿为：

$$
{}^{\hat H}T_r
=
\begin{bmatrix}
R_r&p_r\\
0&1
\end{bmatrix}
$$

$$
p_r=
\begin{bmatrix}
x_r&y_r&z_r
\end{bmatrix}^{T}
$$

最终发送给底层控制器的参考位姿为：

$$
{}^{A}T_r
=
{}^{A}\hat T_H{}^{\hat H}T_r
$$

---

## 3. wrench 变换与预处理

传感器输出：

$$
w_S=
\begin{bmatrix}
F_x^S&F_y^S&F_z^S&
\tau_x^S&\tau_y^S&\tau_z^S
\end{bmatrix}^{T}
$$

先将 wrench 变换到 peg 对接中心：

$$
w_P
=
\operatorname{Ad}_{{}^{P}T_S}^{-T}w_S
$$

得到：

$$
w_P=
\begin{bmatrix}
F_x&F_y&F_z&
\tau_x&\tau_y&\tau_z
\end{bmatrix}^{T}
$$

随后完成零偏补偿、工具重力补偿、低通滤波、死区和限幅，得到：

$$
\bar w_P=
\begin{bmatrix}
\bar F_x&\bar F_y&\bar F_z&
\bar\tau_x&\bar\tau_y&\bar\tau_z
\end{bmatrix}^{T}
$$

用于参考位姿生成的分量为：

$$
\bar w_u
=
S_w\bar w_P
$$

$$
S_w
=
\operatorname{diag}(1,1,0,1,1,1)
$$

即：

$$
\bar w_u=
\begin{bmatrix}
\bar F_x&\bar F_y&0&
\bar\tau_x&\bar\tau_y&\bar\tau_z
\end{bmatrix}^{T}
$$

因此，$F_z$ 不进入上述五自由度WGC公式；它单独进入三个CMR变体共享的轴向
接触力保持律。

---

## 4. 修正目标的完整SE(3)名义轨迹

配准完成时刻记为 $t_0$，当前接触构型和修正后的目标构型分别为
${}^{\hat H}T_0$ 与 ${}^{\hat H}T_\star$。定义

$$
s=\operatorname{clamp}\!\left(\frac{t-t_0}{T_m},0,1\right),
\qquad
h(s)=10s^3-15s^4+6s^5.
$$

完整名义位姿为

$$
{}^{\hat H}T_g(t)
=\operatorname{Interp}\!\left({}^{\hat H}T_0,
{}^{\hat H}T_\star,h(s)\right),
$$

其中位置线性插值、姿态使用四元数球面插值。于是接管时
$T_g(t_0)=T_0$，运动结束时 $T_g(t_0+T_m)=T_\star$；没有wrench偏移时，
完整六维参考都会到达修正目标。

---

## 5. 有界横向wrench偏移

定义

$$
f_{xy}=[\bar F_x,\bar F_y]^\top,
\qquad
v_d=\operatorname{sat}(s_fA_ff_{xy}).
$$

偏移 $d_{xy}$ 表达在估计接口坐标系中，离散更新为

$$
d_{xy,k+1}=\operatorname{clamp}\!\left(
d_{xy,k}+\Delta t\,
P_{xy}R_{r,k}[v_{d,x},v_{d,y},0]^\top,
-d_{xy,\max},d_{xy,\max}\right).
$$

这里 $s_f=+1$ 对应环境作用在机器人male端上的外部wrench约定；速度先限幅，
累计偏移再按x/y逐轴限幅。

---

## 6. 有界姿态wrench偏移

定义三轴残余力矩 $\tau=[\bar\tau_x,\bar\tau_y,\bar\tau_z]^\top$，

$$
\omega_d=\operatorname{sat}(s_\tau A_\tau\tau).
$$

姿态偏移更新为

$$
R_{d,k+1}=R_{d,k}\operatorname{Exp}(\Delta t\,\widehat\omega_{d,k}),
$$

随后对 $\Log(R_d)^\vee$ 的三个分量分别施加
$\theta_{x/y/z,\max}$ 限制。真机外部wrench约定下 $s_\tau=+1$。

---

## 7. 名义轨迹与wrench偏移组合

最终参考为

$$
p_r(t)=p_g(t)+[d_x,d_y,d_z]^\top,
\qquad
R_r(t)=R_g(t)R_d(t),
$$

$$
{}^AT_r(t)={}^A\hat T_H{}^{\hat H}T_r(t).
$$

$d_z$ 由共享轴向接触层生成，并受速度、累计偏移和总力阈值约束；$d_x,d_y,R_d$
只在WGC变体中启用。这样，配准结果仍是名义参考中心，wrench只能在给定边界内修正。

---

## 8. 参考twist

实现使用相邻参考位姿计算body twist：

$$
V_{r,k}=\frac{1}{\Delta t}\operatorname{Log}
\left(T_{r,k-1}^{-1}T_{r,k}\right)^\vee.
$$

因此发布的twist同时包含名义五次轨迹和wrench偏移的变化率；运动结束进入hold后
将其置零。

---

## 9. 初始化

在粗估计完成时刻 $t_0$：

$$
{}^{\hat H}T_P(t_0)
=
\left({}^{A}\hat T_H\right)^{-1}
{}^{A}T_P(t_0)
$$

将参考位姿初始化为当前实际相对位姿：

$$
{}^{\hat H}T_r(t_0)
=
{}^{\hat H}T_P(t_0)
$$

即：

$$
x_r(t_0)=x_P(t_0)
$$

$$
y_r(t_0)=y_P(t_0)
$$

$$
z_r(t_0)=z_P(t_0)
$$

$$
R_r(t_0)=R_P(t_0)
$$

完整名义目标轨迹取：

$$
{}^{\hat H}T_g(t)
=\operatorname{Interp}\!\left(
{}^{\hat H}T_P(t_0),{}^{\hat H}T_{P,\mathrm{goal}},h(t)\right),
$$

其中 $h(t)$ 为五次时间律。wrench平移和旋转偏移均初始化为零：

$$
d_{xy}(t_0)=0,
\qquad
R_d(t_0)=I.
$$

从而保证探索阶段切换到参考生成阶段时参考位姿连续。

---

## 10. 离散实现流程

```text
输入：
    当前 peg 位姿 T_A_P
    目标接口粗估计 T_A_H_hat
    完全对接相对构型 T_H_P_goal
    传感器 wrench w_S
    完整目标轨迹时长 T_m
    更新周期 dt

初始化：
    T_Hhat_P0 = inverse(T_A_H_hat) * T_A_P

    T_start = T_Hhat_P0
    T_goal  = T_H_P_goal
    d_xy    = [0, 0]
    R_d     = I

    t0 = current_time

循环：

    # wrench 转换与预处理
    w_P = transform_wrench_to_peg_center(w_S)
    w_bar = compensate_filter_deadzone_saturate(w_P)

    Fx   = w_bar.Fx
    Fy   = w_bar.Fy
    taux = w_bar.taux
    tauy = w_bar.tauy
    tauz = w_bar.tauz

    # Fz 仅进入共享的有界轴向接触层，不进入五自由度WGC

    # 修正目标的完整SE(3)五次轨迹
    s = clamp((time - t0) / T_m, 0, 1)
    h = 10*s^3 - 15*s^4 + 6*s^5
    T_nominal = interpolate_SE3(T_start, T_goal, h)

    # 横向wrench偏移率
    vx_offset = sf * ax * Fx
    vy_offset = sf * ay * Fy

    vx_offset = clamp(vx_offset, -vx_max, vx_max)
    vy_offset = clamp(vy_offset, -vy_max, vy_max)

    d_xy = componentwise_clamp(
        d_xy + dt * head2(rotate_to_Hhat([vx_offset, vy_offset, 0])),
        d_xy_max
    )

    # 姿态wrench偏移率
    wx_offset = stau * ataux * taux
    wy_offset = stau * atauy * tauy
    wz_offset = stau * atauz * tauz

    omega_offset = componentwise_clamp(
        [wx_offset, wy_offset, wz_offset],
        omega_max
    )

    R_d = R_d * Exp(dt * hat(omega_offset))
    R_d = clamp_rotation_vector(R_d, theta_offset_max)

    p_ref = position(T_nominal) + [d_xy.x, d_xy.y, 0]
    R_ref = rotation(T_nominal) * R_d
    T_Hhat_ref = homogeneous_transform(R_ref, p_ref)

    T_A_ref = T_A_H_hat * T_Hhat_ref

    publish_reference_pose(T_A_ref)
```

---

## 11. 参数

完整目标轨迹规划：

$$
T_m
$$

横向力引导：

$$
a_x,\quad a_y
$$

力矩引导：

$$
a_{\tau x},\quad
a_{\tau y},\quad
a_{\tau z}
$$

横向速度上限：

$$
v_{x,\max},\quad v_{y,\max}
$$

姿态角速度上限：

$$
\omega_{x,\max},\quad
\omega_{y,\max},\quad
\omega_{z,\max}
$$

横向与姿态偏移上限：

$$
d_{x,\max},\quad d_{y,\max},
\qquad
\theta_{x,\max},\quad\theta_{y,\max},\quad\theta_{z,\max}
$$

wrench 死区：

$$
F_{x,d},\quad F_{y,d}
$$

$$
\tau_{x,d},\quad
\tau_{y,d},\quad
\tau_{z,d}
$$

其中：

$$
a_x,a_y
$$

的单位为：

$$
\mathrm{m/(N\cdot s)}
$$

而：

$$
a_{\tau x},a_{\tau y},a_{\tau z}
$$

的单位为：

$$
\mathrm{rad/(N\cdot m\cdot s)}
$$

---

## 12. 建议调试顺序

首先令：

$$
a_x=a_y=0
$$

$$
a_{\tau x}=a_{\tau y}=a_{\tau z}=0
$$

仅验证从当前接触构型到修正后完整SE(3)目标的五次轨迹。

随后依次加入：

$$
F_x,F_y
$$

$$
\tau_x,\tau_y
$$

$$
\tau_z
$$

最后联合运行：

$$
F_x,F_y,\tau_x,\tau_y,\tau_z
$$

并逐步增加对应引导增益。
