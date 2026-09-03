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
- `space_assembly_estimation`：离线流形 KDTree、SE(3) 配准和在线任务状态机。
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

benchmark 由两段笛卡尔五次轨迹组成：当前 attachment 位姿到世界 +z 高位
预接近点，以及预接近点到估计目标。两段都作为普通
`ReferenceTrajectory.points`，统一经过导纳、DLS 和关节参考积分。
在阻抗 A/B 模式下，相同轨迹改由直接力矩阻抗跟踪。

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
使用同一坐标语义。离线与在线probe都先执行2 s居中接触建立，再从`z=-3 mm`
开始“浅层展开、深层收缩”的两阶段探索，并共用1--5 N有效样本区间。离线正式episode
与三个在线CMR变体均以8+12 s完成两阶段。阶段深度、半径和姿态振幅均通过
五次曲线连续变化。安装平移外参为空时，
仅这两条正式采集路径fail closed。

在线任务只加载一个 $^{\mathrm F}_{\mathrm M}T$ 流形，并去除文件内的精确重复位姿。
初值直接复用benchmark所选bias set换算后的female目标系右乘偏差；
`target_matrix`用于解耦主矩阵，`camera_conjugated`用于相机系误差验证，两者不合并统计。
配准保留六维 `raw_delta`，
但应用修正时固定令插入轴`applied_delta.z=0`。三个CMR变体共用同一20 s probe轨迹、
19,345点离线流形、$K=80$与完整观察窗口。Symmetric CMR和NR-CMR均对观测做位姿
阈值去重并使用全部有效点；前者采用single-start双侧法向对称投影，后者采用参考侧
法向残差与鲁棒LM/SVD求解。NR-CMR与NR-CMR+WGRA使用同一NR-CMR结果。
在线观察从2 s接触建立段结束时开始；短时断触仅暂停取样，恢复接触后继续累计。
窗口结束时数据集不达标才终止本轮，不提前配准或延长probe。

`nr_cmr_wgc`单次修正后，估计节点从当前实际male位姿连续生成参考male位姿。
attachment原点的补偿wrench先精确变换到实际male中心，再由当前实际male变换到
参考male：

```text
wrench_A -> wrench_M -> wrench_Mr
```

三个CMR变体的最终10 s先以名义轨迹捕获接触；轴向压缩力连续达到阈值后冻结名义z，
再使用 $F_z$ 生成有界轴向参考，并从捕获力渐进过渡到设定接触力；
`nr_cmr_wgc`再使用 $F_x,F_y,N_x,N_y,N_z$ 生成有界横向/姿态body rate。参考male
通过固定安装外参换回在线attachment参考，并发布到
`/space_assembly/estimation/contact_manifold_reference`。

导纳模式收到新generation时只清零一次导纳状态。在线最终阶段的wrench由外层参考
统一消费，内层导纳动态屏蔽全部wrench通道；DLS和关节位置积分保持不变。阻抗模式
直接跟踪同一在线pose/twist参考，不使用内层wrench。两种模式均在消息间隔内按body
twist外推，超过100 ms则保持最近参考。

所有在线probe均围绕本轮有偏female目标估计生成；首次接触只触发接触状态，
不重新定义探索中心。
`symmetric_cmr`与`nr_cmr`在单次配准后发布只含轴向力保持的活动在线参考。
`nr_cmr_wgc`使用与`nr_cmr`相同的观测预处理、配准和轴向力保持，只额外开放
横向与姿态wrench引导。

配准后的目标构型仍定义为：

$$
{}^{\mathrm B}_{\mathrm A}T_{goal}
=
{}^{\mathrm B}_{\mathrm F}T_{corrected}
{}^{\mathrm F}_{\mathrm M}T_{goal}
({}^{\mathrm A}_{\mathrm M}T)^{-1}.
$$

`nr_cmr_wgc`由在线参考消息接入1 kHz控制器；其余两个CMR变体发布普通插入轨迹。
ROS回调、配准和wrench参考生成均位于非实时路径。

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
