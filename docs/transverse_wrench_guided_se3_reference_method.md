# 基于横向力与三轴力矩引导的 SE(3) 柔顺参考位姿生成方法

> **论文迁移说明（2026-07-30）**：本文档主体仍保留早期 `$A/H/P$` 记号，不能
> 直接复制到论文。论文与新图统一以 `paper/notation.md` 的 `$B/F/M$` 记号为准；
> 当前实验主公式按 `lateral_error_gain=0`、`rotation_error_gain=0` 的纯
> selected-wrench 版本书写。`$F_z$` 不进入五自由度对准律，也不调节轴向任务进度。
> 真机采用补偿wrench下的 `$F^\star=0$`，按attachment→实际male→参考male完整变换，
> 并已把内外层冻结为互补通道：外层消费$x,y,\mathrm{rpy}$，内层只保留$z$。
> 当前仿真仍有启动tare和小跟踪误差近似；非零/深度调度接触baseline尚未实现。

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
F_z:\ \text{不参与外层参考位姿生成}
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

因此，$F_z$ 不进入参考位姿生成公式。

---

## 4. 轴向五次多项式规划

### 4.1 边界条件

粗估计完成时刻记为 $t_0$。此时当前轴向位置为：

$$
z_0=z_P(t_0)
$$

目标轴向位置为：

$$
z_f=z_g
$$

规划时长为：

$$
T_z>0
$$

要求：

$$
z_r(t_0)=z_0,\qquad z_r(t_0+T_z)=z_f
$$

$$
\dot z_r(t_0)=\dot z_r(t_0+T_z)=0
$$

$$
\ddot z_r(t_0)=\ddot z_r(t_0+T_z)=0
$$

### 4.2 轨迹表达式

定义归一化时间：

$$
s=
\frac{t-t_0}{T_z},
\qquad 0\le s\le1
$$

五次时间缩放函数为：

$$
h(s)=10s^3-15s^4+6s^5
$$

轴向参考位置：

$$
\boxed{
z_r(t)
=
z_0+(z_f-z_0)
\left(
10s^3-15s^4+6s^5
\right)
}
$$

轴向参考速度：

$$
\boxed{
\dot z_r(t)
=
\frac{z_f-z_0}{T_z}
\left(
30s^2-60s^3+30s^4
\right)
}
$$

轴向参考加速度：

$$
\boxed{
\ddot z_r(t)
=
\frac{z_f-z_0}{T_z^2}
\left(
60s-180s^2+120s^3
\right)
}
$$

当 $t\ge t_0+T_z$ 时：

$$
z_r(t)=z_f,\qquad
\dot z_r(t)=0,\qquad
\ddot z_r(t)=0
$$

该轴向轨迹完全由 $z_0,z_f,T_z$ 决定。

---

## 5. 横向参考位置生成

### 5.1 横向目标误差

定义：

$$
e_{xy}
=
\begin{bmatrix}
e_x\\e_y
\end{bmatrix}
=
\begin{bmatrix}
x_g-x_r\\
y_g-y_r
\end{bmatrix}
$$

目标位姿引导项：

$$
v_{xy}^{g}
=
K_{xy}e_{xy}
$$

$$
K_{xy}
=
\operatorname{diag}(k_x,k_y)
$$

即：

$$
v_{xy}^{g}
=
\begin{bmatrix}
k_x(x_g-x_r)\\
k_y(y_g-y_r)
\end{bmatrix}
$$

### 5.2 横向力引导项

定义：

$$
f_{xy}
=
\begin{bmatrix}
\bar F_x\\
\bar F_y
\end{bmatrix}
$$

横向力映射矩阵：

$$
A_f
=
\operatorname{diag}(a_x,a_y)
$$

横向力引导速度：

$$
v_{xy}^{f}
=
s_fA_ff_{xy}
$$

其中 $s_f\in\{-1,+1\}$ 根据力传感器符号约定确定，必须保证该项能够使参考位置向减小横向接触载荷的方向移动。本文统一把输入定义为环境作用在机器人male端上的外部wrench；真机 `contact_wrench` 在变换到male端后满足该约定，因此取 $s_f=+1$。

### 5.3 合成与更新

最终横向参考速度：

$$
\boxed{
v_{xy,r}
=
K_{xy}e_{xy}
+
s_fA_ff_{xy}
}
$$

展开为：

$$
\boxed{
\dot x_r
=
k_x(x_g-x_r)+s_fa_x\bar F_x
}
$$

$$
\boxed{
\dot y_r
=
k_y(y_g-y_r)+s_fa_y\bar F_y
}
$$

离散更新：

$$
x_{r,k+1}
=
x_{r,k}
+
\Delta t\,\dot x_{r,k}
$$

$$
y_{r,k+1}
=
y_{r,k}
+
\Delta t\,\dot y_{r,k}
$$

速度限幅：

$$
|\dot x_r|\le v_{x,\max}
$$

$$
|\dot y_r|\le v_{y,\max}
$$

可进一步限制横向参考位置：

$$
|x_r-x_g|\le d_{x,\max}
$$

$$
|y_r-y_g|\le d_{y,\max}
$$

---

## 6. 姿态参考生成

### 6.1 姿态误差

当前参考姿态为 $R_r$，目标姿态为 $R_g$。采用：

$$
e_R
=
\operatorname{Log}
\left(
R_r^TR_g
\right)^\vee
$$

写为：

$$
e_R=
\begin{bmatrix}
e_\phi&e_\theta&e_\psi
\end{bmatrix}^{T}
$$

目标姿态引导角速度：

$$
\omega^{g}
=
K_Re_R
$$

$$
K_R
=
\operatorname{diag}
(k_\phi,k_\theta,k_\psi)
$$

### 6.2 三轴力矩引导项

定义：

$$
\tau=
\begin{bmatrix}
\bar\tau_x&
\bar\tau_y&
\bar\tau_z
\end{bmatrix}^{T}
$$

力矩映射矩阵：

$$
A_\tau
=
\operatorname{diag}
(a_{\tau x},a_{\tau y},a_{\tau z})
$$

力矩引导角速度：

$$
\omega^\tau
=
s_\tau A_\tau\tau
$$

其中 $s_\tau\in\{-1,+1\}$ 根据传感器力矩符号确定。在上述外部wrench约定下，真机取 $s_\tau=+1$；符号相反的仿真传感器应先在输入边界完成归一化。

### 6.3 合成与更新

最终参考角速度：

$$
\boxed{
\omega_r
=
K_Re_R
+
s_\tau A_\tau\tau
}
$$

展开为：

$$
\boxed{
\omega_{x,r}
=
k_\phi e_\phi
+
s_\tau a_{\tau x}\bar\tau_x
}
$$

$$
\boxed{
\omega_{y,r}
=
k_\theta e_\theta
+
s_\tau a_{\tau y}\bar\tau_y
}
$$

$$
\boxed{
\omega_{z,r}
=
k_\psi e_\psi
+
s_\tau a_{\tau z}\bar\tau_z
}
$$

逐分量限幅：

$$
|\omega_{x,r}|\le\omega_{x,\max}
$$

$$
|\omega_{y,r}|\le\omega_{y,\max}
$$

$$
|\omega_{z,r}|\le\omega_{z,\max}
$$

姿态更新：

$$
\boxed{
R_{r,k+1}
=
R_{r,k}
\operatorname{Exp}
\left(
\Delta t\,\widehat{\omega}_{r,k}
\right)
}
$$

---

## 7. 完整参考速度

按照：

$$
\xi_r=
\begin{bmatrix}
v_{x,r}&v_{y,r}&v_{z,r}&
\omega_{x,r}&\omega_{y,r}&\omega_{z,r}
\end{bmatrix}^{T}
$$

定义完整参考 twist：

$$
\boxed{
\xi_r
=
\begin{bmatrix}
k_x(x_g-x_r)+s_fa_x\bar F_x\\
k_y(y_g-y_r)+s_fa_y\bar F_y\\
\dot z_r(t)\\
k_\phi e_\phi+s_\tau a_{\tau x}\bar\tau_x\\
k_\theta e_\theta+s_\tau a_{\tau y}\bar\tau_y\\
k_\psi e_\psi+s_\tau a_{\tau z}\bar\tau_z
\end{bmatrix}
}
$$

其中：

$$
\boxed{
F_z\notin \xi_r
}
$$

---

## 8. 参考位姿更新

由于轴向位置由显式五次多项式给出，位置与姿态分别更新。

位置：

$$
p_{r,k+1}
=
\begin{bmatrix}
x_{r,k}+\Delta t\,v_{x,r,k}\\
y_{r,k}+\Delta t\,v_{y,r,k}\\
z_r(t_{k+1})
\end{bmatrix}
$$

姿态：

$$
R_{r,k+1}
=
R_{r,k}
\operatorname{Exp}
\left(
\Delta t\,\widehat{\omega}_{r,k}
\right)
$$

估计接口坐标系中的参考位姿：

$$
{}^{\hat H}T_{r,k+1}
=
\begin{bmatrix}
R_{r,k+1}&p_{r,k+1}\\
0&1
\end{bmatrix}
$$

转换到机器人基座坐标系：

$$
\boxed{
{}^{A}T_{r,k+1}
=
{}^{A}\hat T_H
{}^{\hat H}T_{r,k+1}
}
$$

将 ${}^{A}T_{r,k+1}$ 作为底层 SE(3) 阻抗控制器的期望位姿。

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

五次多项式取：

$$
z_0=z_P(t_0)
$$

$$
z_f=z_g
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
    五次多项式时长 T_z
    更新周期 dt

初始化：
    T_Hhat_P0 = inverse(T_A_H_hat) * T_A_P

    x_ref = x(T_Hhat_P0)
    y_ref = y(T_Hhat_P0)
    z0    = z(T_Hhat_P0)
    R_ref = R(T_Hhat_P0)

    x_goal = x(T_H_P_goal)
    y_goal = y(T_H_P_goal)
    z_goal = z(T_H_P_goal)
    R_goal = R(T_H_P_goal)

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

    # Fz 不进入参考位姿生成

    # 轴向五次多项式
    s = clamp((time - t0) / T_z, 0, 1)
    h = 10*s^3 - 15*s^4 + 6*s^5
    z_ref = z0 + (z_goal - z0) * h

    # 横向参考速度
    ex = x_goal - x_ref
    ey = y_goal - y_ref

    vx_ref = kx * ex + sf * ax * Fx
    vy_ref = ky * ey + sf * ay * Fy

    vx_ref = clamp(vx_ref, -vx_max, vx_max)
    vy_ref = clamp(vy_ref, -vy_max, vy_max)

    vx_ref = low_pass(vx_ref)
    vy_ref = low_pass(vy_ref)

    # 姿态参考角速度
    eR = Log(transpose(R_ref) * R_goal)

    wx_ref = kroll  * eR.x + stau * ataux * taux
    wy_ref = kpitch * eR.y + stau * atauy * tauy
    wz_ref = kyaw   * eR.z + stau * atauz * tauz

    omega_ref = componentwise_clamp(
        [wx_ref, wy_ref, wz_ref],
        omega_max
    )

    omega_ref = low_pass(omega_ref)

    # 更新参考位姿
    x_ref = x_ref + dt * vx_ref
    y_ref = y_ref + dt * vy_ref

    R_ref = R_ref * Exp(dt * hat(omega_ref))

    p_ref = [x_ref, y_ref, z_ref]
    T_Hhat_ref = homogeneous_transform(R_ref, p_ref)

    T_A_ref = T_A_H_hat * T_Hhat_ref

    publish_reference_pose(T_A_ref)
```

---

## 11. 参数

轴向规划：

$$
T_z
$$

横向目标引导：

$$
k_x,\quad k_y
$$

横向力引导：

$$
a_x,\quad a_y
$$

姿态目标引导：

$$
k_\phi,\quad k_\theta,\quad k_\psi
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

仅验证目标误差引导和轴向五次多项式。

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
