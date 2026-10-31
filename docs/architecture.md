# 架构总览

仓库按接口、公共库、实时控制、传感器、非实时运行时和系统集成划分。1 kHz
控制器可在关节位置导纳与直接力矩阻抗之间启动期切换；规划、记录、标定和硬件维护
均位于非实时进程。

## 依赖边界

```text
space_assembly_msgs
        |
space_assembly_common
   +-- space_assembly_control
   +-- space_assembly_sensor
   +-- space_assembly_runtime
              +-- space_assembly_estimation

space_assembly_bringup -> 集成以上全部包
```

- `space_assembly_common`：几何、机器人配置、公共 ROS 接口名和轨迹采样。
- `space_assembly_control`：位置导纳、直接力矩阻抗、参数校验、共享轨迹邮箱和 Franka 运动学。
- `space_assembly_sensor`：FT 采样、标定和补偿后的 contact wrench。
- `space_assembly_runtime`：Cartesian planner、命令发送、记录、回位和负载设置。
- `space_assembly_estimation`：PCF/CMR 配准、RAC 参考修正和在线任务状态机；配准在任务节点内直接计算。
- `space_assembly_bringup`：4 个 YAML 和 7 个 launch 入口。

`space_assembly_control` 不依赖 runtime。planner、CSV 记录和 libfranka 维护工具不会进入控制器依赖链。

## 控制链路

```text
planner_command_sender
  -> /space_assembly/planner/command
  -> cartesian_planner
  -> /space_assembly/control/trajectory
  -> AdmittanceController -> PositionJointInterface
     或 ImpedanceController -> EffortJointInterface
  -> franka_control realtime loop
  -> Franka FCI
```

两个控制器共用轨迹校验、邮箱、采样和在线 `ContactManifoldReference`。导纳路径每周期
执行 wrench 坐标变换、导纳、固定阻尼 DLS 和关节位置积分；阻抗路径直接计算

$$
\tau=J_b^T\left(K\operatorname{Log}(T^{-1}T_d)+D(V_d-V)\right)+\tau_{null}+c,
$$

并执行逐轴绝对力矩与力矩变化率限幅。阻抗不使用外部 wrench 反馈。

导纳分支具体为：

1. 读取 `q_d`、TCP pose、body Jacobian 和 body twist。
2. 采样当前 reference 轨迹；无轨迹时使用锁存的静态 attachment 位姿作为参考。
3. 选择规划轨迹参考或在线接触流形参考，并将补偿后的 contact wrench 转换到当前
   reference attachment frame。
4. 执行启动时选定的 `decoupled` 或 `se3` 导纳算法。
5. 用固定阻尼 DLS 计算关节速度并积分关节位置参考。
6. 通过 `PositionJointInterface` 下发位置命令。

```bash
tools/start_control_stack.sh admittance_algorithm:=decoupled
tools/start_control_stack.sh admittance_algorithm:=se3
tools/start_control_stack.sh control_mode:=impedance
```

控制模式是启动期固定选项，同一时刻只申领 Position 或 Effort 中的一种关节命令接口。
阻抗读取 Coriolis，但不使用质量矩阵、外部关节力矩或 FT wrench。

## 轨迹语义

业务 TCP 默认为 attachment frame $\{\mathrm A\}$：

```text
transform_base_attachment
  = transform_base_ee * transform_ee_attachment
```

controller、planner、FT 补偿和 recorder 都读取 `robot.yaml/tcp`。轨迹点包含 TCP pose、body twist 和 body acceleration；这些运动学量表达在 TCP 坐标系。导纳把轨迹作为时变 reference：

```text
transform_base_compliant_attachment
  = transform_base_reference_attachment * transform_reference_compliant
```

即 $T_c=T_rT_\Delta$。柔顺偏移只由补偿后的 FT contact wrench 驱动。
未收到轨迹、轨迹取消或不保持末点的轨迹结束后，当前实际 attachment 位姿会成为
新的静态 reference。

正式实验由在线任务节点调度，planner 生成预接近、探索和复位轨迹；捕获阶段通过在线参考接口下发目标。五种方法共用捕获时序和轴向控制，PCF/CMR 改变估计目标，RAC 进一步调整横向与姿态参考。`registration` 变体不捕获：以示教目标为中心探索，用同一组观测分别求解 PCF 与 CMR 后退回预接近点，用于六边形和十字接口的配准对比。

离线接触流形使用独立的物理接口坐标：

```text
B = panda_link0
A = attachment
M = male interface，当前 frame id 为 pig
F = female interface，当前 frame id 为 hole

transform_base_male(t)
  = transform_base_attachment(t) * transform_attachment_male
transform_female_male(t)
  = inverse(transform_base_female) * transform_base_male(t)
```

`benchmark.aligned_attachment_pose`（`interfaces/<接口>/experiment.yaml`）是对准状态下的
$^{\mathrm B}_{\mathrm A}T^\star$，不是 female interface 位姿。真机把示教对准
状态定义为 $^{\mathrm F}_{\mathrm M}T^\star=I$。benchmark profile 的
`command_offset_base` 只修改控制目标，不修改这个真实位姿或绘图基准，因此系统通过

$$
{}^{\mathrm B}_{\mathrm F}T
=
{}^{\mathrm B}_{\mathrm A}T^\star
{}^{\mathrm A}_{\mathrm M}T
$$

定义固定 female frame。离线轨迹在接口坐标中规划，再转换到 attachment；记录器从实际 attachment FK 恢复 $^{\mathrm F}_{\mathrm M}T$。位姿和 wrench 的转换共用安装外参，离线采集命令为 `run_offline_collection.sh`。

在线目标来自同一个视觉先验：`target_matrix` 直接指定目标局部偏差，`camera_conjugated` 将唯一相机偏差经外参换算（论文用 [2, -2, 0] mm、[-1.5, -1.5, -1.5]°，目标系 15.646 mm/2.609°，与仿真相同）。两类结果分别统计。PCF 与 CMR（`cmr_rac`）共用先验加 7 个固定右乘扰动的 8 个初值：PCF（六自由度、K60）保留先验初值的估计，除非另一初值把最终损失至少减半，此时取损失最小者；CMR 在共同先验坐标中取 SE(3) 均值。相机案例只比较 Compliance、PCF+Comp.、RAC only 与 PCF+RAC。完整采用原始估计，RAC 的累计修正限制独立生效。

三类测试都按探索块共享探索（矩阵：每轮每个 bias；相机：每轮；倍率：每轮每个倍率）。Compliance 直接捕获；之后采集一段 20 秒探索并保存观测，再供其余方法复用。复用方法不重复探索，各自用同一组观测配准；PCF/CMR 求解是确定性的，两个 PCF 分支得到相同目标。RAC-only 使用先验；RAC 信息矩阵由同一观测分别在各自采用的目标处构建。共享文件只属于本组，复用时核对视觉先验一致。

矩阵每次执行先抬升卸载，再返回共同先验上方 30 mm 的预对接位姿。捕获从最终下降开始计时：名义运动 5 秒，接触时提前进入调整，最晚 5 秒启动调整；18 秒冻结参考，再保持 2 秒。探索准备阶段不计入捕获评价。

`short_preparation:=true` 只改捕获前的准备：抬升卸载和到预对接位姿的接近各为一段五次多项式，参数在 `online_contact_manifold/short_preparation`（最短 1 s，限速 0.05 m/s、0.30 rad/s，到位后稳定 0.25 s）。复用观测的四种方法接近后已停在共同预对接位姿，在此配准后直接开始最终下降。探索、捕获和评价窗口不变。

配准后的目标通过固定外参换回 attachment：

$$
{}^{\mathrm B}_{\mathrm A}T_{goal}
=
{}^{\mathrm B}_{\mathrm F}T_{corrected}
{}^{\mathrm F}_{\mathrm M}T_{goal}
({}^{\mathrm A}_{\mathrm M}T)^{-1}.
$$

捕获阶段，轴向进给单独处理；RAC 接收统一坐标及作用原点的接触 wrench，生成受约束的横向/姿态参考修正。任务节点发布 `/space_assembly/estimation/contact_manifold_reference`，内层导纳不重复注入外层已经消费的 wrench。配准、任务调度和参考修正位于非实时路径，1 kHz 控制器负责跟踪。

具体入口、续跑方法见 [README](../README.md#experiment)。各次实际参数以配置快照和任务记录为准。

## 实时边界

- 轨迹 ROS 回调只校验并提交完整命令；实时线程只切换已就绪邮箱并采样。
- 微分 IK 使用固定尺寸 `6x6 LDLT`，不在控制周期执行动态尺寸分配或 SVD。
- wrench 使用 frame 和 freshness 门控；有效输入不在控制器内二次滤波，超时后
  上一次输入按时间常数平滑衰减到零。
- 周期、模型、算法或 IK 单周期失败时，保持上一条合法位置命令。
- 关节位置保持在合法范围，速度、加速度和 jerk 连续性由 Franka `limit_rate` 处理。
- 阻抗单周期失败时保持上一条合法力矩命令，并保留编译期认可上限以内的逐轴力矩与
  力矩变化率限制。
- Franka collision/reflex 仍由官方硬件和 `franka_control/libfranka` 负责。

## 传感器链路

```text
HPS74B SDK
 -> /space_assembly/ft_sensor/raw
 -> 一次时间配对和标定补偿
    -> 3.55 Hz 控制低通 -> /space_assembly/ft_sensor/contact_wrench
       -> AdmittanceController（导纳模式）/ recorder
    -> 25 Hz 检测低通 -> /space_assembly/ft_sensor/contact_detection_wrench
       -> contact_detector -> ContactState -> 流形样本门控 / 在线估计
```

raw publisher 是唯一访问厂商 SDK 的进程。两路输出共享相同源帧身份与精确配对位姿，避免检测结果和控制 wrench 因异步配对而错位。补偿加载采用 fail-closed：标定未批准、传感器身份不匹配或参数非法时不发布 contact wrench。

## 硬件就绪

正常控制时 `franka_control` 是唯一 FCI 客户端。`set_franka_load` 在启动阶段严格校验当前接口 `interfaces/<接口>/robot.yaml` 中的 `franka_load`，只调用 Franka load 服务，并在成功后发布包含机器人身份的 ready 状态。控制器必须观察到同一机器人身份和 `ready=true` 才能加载。

`reset_home` 和 FT 关节姿态标定会直连 libfranka，只能在 `franka_control` 停止后运行。

## 配置与入口

正式全局配置根：

```text
/space_assembly/config/robot
/space_assembly/config/control
/space_assembly/config/experiment
/space_assembly/config/maintenance
```

| Launch | 职责 |
| --- | --- |
| `hardware.launch` | 加载 robot，启动 `franka_control`、设置 load 并发布硬件 ready |
| `control.launch` | 加载 control/experiment，启动所选导纳/阻抗控制器和可选 planner |
| `sensor.launch` | 启动 raw 或 contact FT 链路 |
| `command.launch` | 发送命名轨迹命令 |
| `experiment.launch` | 启动接触检测和实验/轨迹记录 |
| `maintenance.launch` | 独占 FCI 执行回位或一次性 FT 标定 |

sensor、command 和 recorder 使用各自命名空间下的只读配置快照，避免依赖其他 launch 遗留的 ROS 参数。配置快照不消除真实数据依赖：contact 仍需要 Franka state，command 仍需要 controller/planner。

`experiment.launch` 默认只写实验时序。传入
`contact_manifold_collection:=true` 后额外按 0.01 s 记录两个螺旋profile每个episode
的stage1/stage2内接触力绝对范数处于 `[1.0, 5.0] N` 的有效接触状态下的
$\lambda_{\mathrm{FM}}=\operatorname{Log}({}^{\mathrm F}_{\mathrm M}T)^\vee$
到 `offline_data.csv`；其中示教对准状态固定为
$^{\mathrm F}_{\mathrm M}T=I$。CSV 为直接兼容 `ref/pose_estimation`，继续使用
`xi_*` 历史列名；其数值就是本文的 $\lambda_{\mathrm{FM}}$。流形构建仍由参考仓库负责。
