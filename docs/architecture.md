# 架构总览

仓库按接口、公共库、实时导纳控制、传感器、非实时运行时和系统集成划分。1 kHz 路径只保留运动学读取、轨迹采样、导纳、微分 IK 和关节位置命令；规划、记录、标定和硬件维护均位于非实时进程。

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
- `space_assembly_control`：导纳控制器入口、两种导纳算法、参数校验、轨迹邮箱、关节参考和 Franka 运动学。
- `space_assembly_sensor`：FT 采样、标定和补偿后的 contact wrench。
- `space_assembly_runtime`：Cartesian planner、命令发送、记录、回位和负载设置。
- `space_assembly_estimation`：离线流形 KDTree、SE(3) 配准和在线任务状态机。
- `space_assembly_bringup`：4 个 YAML 和 7 个 launch 入口。

`space_assembly_control` 不依赖 runtime。planner、CSV 记录和 libfranka 维护工具不会进入控制器依赖链。

## 控制链路

```text
planner_command_sender
  -> /space_assembly/planner/command
  -> cartesian_planner
  -> /space_assembly/control/trajectory
  -> space_assembly_control/AdmittanceController
  -> Franka PositionJointInterface
  -> franka_control realtime loop
  -> Franka FCI
```

控制器每周期执行：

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
```

算法是启动期固定选项。控制器不申领 Effort interface，也不读取质量矩阵、Coriolis 或外部关节力矩。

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

benchmark 由两段笛卡尔五次轨迹组成：当前 attachment 位姿到世界 +z 高位
预接近点，以及预接近点到估计目标。两段都作为普通
`ReferenceTrajectory.points`，统一经过导纳、DLS 和关节参考积分。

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

`benchmark.aligned_attachment_pose` 是对准状态下的
$^{\mathrm B}_{\mathrm A}T^\star$，不是 female interface 位姿。真机把示教对准
状态定义为 $^{\mathrm F}_{\mathrm M}T^\star=I$。benchmark profile 的
`command_offset_base` 只修改控制目标，不修改这个真实位姿或绘图基准，因此系统通过

$$
{}^{\mathrm B}_{\mathrm F}T
=
{}^{\mathrm B}_{\mathrm A}T^\star
{}^{\mathrm A}_{\mathrm M}T
$$

定义固定 female frame。两个 `spiral_collection_*` profile 在 female/male frame
中规划后换算为 attachment 轨迹；`experiment_recorder` 则从实际 attachment FK
恢复 $^{\mathrm F}_{\mathrm M}T$，保证 CSV 与仿真采集程序规范化后的离线输出
使用同一坐标语义。离线与在线probe都先从局部接触面用2 s居中压入5 mm，再在
固定z下执行同半径、同姿态幅值的单阶段探索，并共用1--5 N有效样本区间。离线
正式episode探索20 s；proposed复用其前10 s，`paper_20s`复用完整单轮，所有profile
共享10 s五次幅值包络，10 s后保持满幅并按原频率继续探索。安装平移外参为空时，
仅这两条正式采集路径 fail closed。

在线任务只加载一个 $^{\mathrm F}_{\mathrm M}T$ 流形，并去除文件内的精确重复位姿。
初值直接复用benchmark的Bxx相机偏差到base左乘变换；所有模式固定取60点完成一次
配准，保留六维 `raw_delta`，但应用修正时固定令插入轴
`applied_delta.z=0`。`proposed` 当前执行10 s probe并做六维最远点覆盖选择；
`paper_6s/paper_8s/paper_10s/paper_20s` 共用同一20 s probe轨迹，在对应时刻做时间均匀
选择。在线观察从2 s接触建立段结束时开始；短时断触仅暂停取样，恢复接触后继续累计。
所有方法都要求至少60个唯一位姿，并达到配置的平移和旋转覆盖范围。`proposed`满足
点数和覆盖要求后可以提前配准；论文流程组仍严格等待各自固定观察时长。窗口结束时
数据集不达标才终止本轮，不延长probe。

`proposed` 单次修正后，估计节点从当前实际male位姿连续生成参考male位姿。
attachment原点的补偿wrench先精确变换到实际male中心，再由当前实际male变换到
参考male：

```text
wrench_A -> wrench_M -> wrench_Mr
```

外层只使用 $F_x,F_y,N_x,N_y,N_z$ 生成有界横向/姿态body rate；z参考由独立5 s
五次轨迹给出，$F_z$ 不参与外层。参考male再通过固定安装外参换回在线attachment
参考，并发布到 `/space_assembly/estimation/contact_manifold_reference`。

控制器收到新generation时只清零一次导纳状态。在线阶段x/y/姿态由外层参考负责，
内层导纳动态屏蔽这些wrench通道、只保留z；DLS和关节位置积分保持不变。在线消息
间隔内控制器按body twist外推，超过100 ms则保持最近参考。任务结束后保持最终参考。

所有在线probe在首次接触后从当前位姿连续起步，不重复预接近和接近。论文流程对照
不发布活动在线参考；它在单次配准后直接生成固定深度插入目标，并继续使用共享的
六轴内层导纳。该分支保留论文观测时长和时间降采样对照，但不再复现其回撤、平面内
对齐动作，也没有复现法向量对称点到面、多初值配准或动态阻抗切换。

配准后的目标构型仍定义为：

$$
{}^{\mathrm B}_{\mathrm A}T_{goal}
=
{}^{\mathrm B}_{\mathrm F}T_{corrected}
{}^{\mathrm F}_{\mathrm M}T_{goal}
({}^{\mathrm A}_{\mathrm M}T)^{-1}.
$$

`proposed` 由在线参考消息接入1 kHz控制器；论文流程对照则发布普通多路点插入轨迹。
ROS回调、配准和wrench参考生成均位于非实时路径。

## 实时边界

- 轨迹 ROS 回调只校验并提交完整命令；实时线程只切换已就绪邮箱并采样。
- 微分 IK 使用固定尺寸 `6x6 LDLT`，不在控制周期执行动态尺寸分配或 SVD。
- wrench 使用 frame 和 freshness 门控；有效输入不在控制器内二次滤波，超时后
  上一次输入按时间常数平滑衰减到零。
- 周期、模型、算法或 IK 单周期失败时，保持上一条合法位置命令。
- 关节位置保持在合法范围，速度、加速度和 jerk 连续性由 Franka `limit_rate` 处理。
- Franka collision/reflex 仍由官方硬件和 `franka_control/libfranka` 负责。

## 传感器链路

```text
HPS74B SDK
 -> /space_assembly/ft_sensor/raw
 -> 时间配对、标定补偿和连续时间低通滤波
 -> /space_assembly/ft_sensor/contact_wrench
 -> AdmittanceController / contact_detector / recorder
```

raw publisher 是唯一访问厂商 SDK 的进程。补偿加载采用 fail-closed：标定未批准、传感器身份不匹配或参数非法时不发布 contact wrench。

## 硬件就绪

正常控制时 `franka_control` 是唯一 FCI 客户端。`set_franka_load` 在启动阶段严格校验 `robot.yaml/franka_load`，只调用 Franka load 服务，并在成功后发布包含机器人身份的 ready 状态。控制器必须观察到同一机器人身份和 `ready=true` 才能加载。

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
| `control.launch` | 加载 control/experiment，启动导纳控制器和可选 planner |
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
