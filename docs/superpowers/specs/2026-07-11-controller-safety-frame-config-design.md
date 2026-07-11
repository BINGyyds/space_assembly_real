# 控制器安全、柔顺坐标系与配置收敛设计

## 背景与已确认决策

当前仓库使用一个 `ros_control` torque controller 插件，在插件内部选择传统笛卡尔阻抗或 SE(3) 阻抗算法。现有实现已经具备基础分层，但算法选择依赖配置文件路径，算法类型与任务坐标语义耦合，TCP 等设备参数存在多份来源，且实时安全审查发现旧轨迹复用、非有限量处理、FT 数据新鲜度和碰撞阈值等上机风险。

本设计采用以下已确认决策：

- 保留一个 `space_assembly_control/Controller` ROS-control 插件。
- 在插件内部使用算法策略接口和启动期工厂选择实现。
- `controller_profile` 与 `control_frame` 只在 controller 初始化时读取；运行中不热切换。
- 当前目标是位置阻抗控制，不实现期望接触力闭环 `F_d - F_m`。
- `control_frame=tool` 时，柔顺轴跟随期望 TCP 姿态，而不是受接触偏转影响的实际 TCP 姿态。
- 真机安全修复先于参数精简和控制器扩展。

## 目标

1. 用清晰的启动接口选择 classical 或 SE(3) controller profile，以及 base 或 tool 柔顺轴。
2. 将算法选择、坐标适配、ROS 运行时和力矩安全拆成可独立测试的组件。
3. 消除 TCP、home、Franka load、FT compensation calibration 和传感器外参的重复事实来源，并统一业务 topic 的解析方式。
4. 日常实验只暴露少量 profile 与 run id；数值实现细节使用受版本控制的默认值或 advanced profile。
5. 在再次进行高刚度真机实验前修复非有限量、旧命令、FT 新鲜度、力矩限制和碰撞阈值问题。
6. 保持 1 kHz 路径无 ROS 参数访问、日志、阻塞锁和动态对象创建。

## 非目标

- 不实现运行中的 controller 或 control frame 热切换。
- 不实现闭环力跟踪、混合位置/力控制、admittance controller 或能量罐。
- 不把 classical 改写成新的动力学控制律，也不把 SE(3) body error 改写成 spatial/left-invariant error。
- 不在线调整增益；后续若需要在线调参，必须另行设计无扰切换和实时缓冲。
- 不在无真机验证的情况下宣称控制性能或接触稳定性已经改善。

## 分阶段实施顺序

### 阶段 0：上机安全阻断项

- 非有限输入和最终 torque gate。
- controller 启动 epoch、旧 trajectory 失效和故障锁存。
- 逐关节 torque/torque-rate 限制及 `period` 语义。
- FT source timestamp、新鲜度和 raw/state 时间一致性。
- 默认不覆盖 Franka collision behavior；显式配置时使用逐轴数组和范围校验。
- inactive 到 active 时重置算法的 Jacobian 导数历史。
- 修复 SE(3) dexp 小角度数值消差。

### 阶段 1：算法策略与柔顺坐标系

- 引入统一算法输入输出和内部 factory。
- 引入 `ComplianceFrameAdapter`。
- controller 只调用选中的算法实例，不再保存并配置所有算法。
- 统一 `tau_task`、Coriolis 和 diagnostics 的含义。

### 阶段 2：配置单一来源与兼容迁移

- 引入 canonical robot/tool profile。
- 日常控制入口改为 controller profile 与 control frame。
- topic 使用相对默认名和 ROS remap；固定 service timeout、publish rate、数值正则移入代码默认或 advanced profile。
- 保留旧参数兼容读取一个迁移周期，并输出一次弃用警告。

## 目标架构

```text
ROS trajectory / Franka model / optional FT monitor
                  |
                  v
         ControllerRuntime
   command validation + state machine
                  |
                  v
          ControllerInput
                  |
                  v
       ComplianceFrameAdapter
   selected-frame gains -> native frame
                  |
                  v
      ImpedanceAlgorithm interface
       |                       |
       v                       v
 classical strategy       SE(3) strategy
       |                       |
       +-----------+-----------+
                   v
             ControllerOutput
                   |
                   v
               SafetyGuard
     finite + per-joint abs/rate + fault
                   |
                   v
             effort setCommand
```

组件职责：

- `Controller`：获取 hardware handles，连接 runtime、算法和 safety，执行固定顺序的数据流。
- `ControllerRuntime`：接收和验证命令、维护启动 epoch 和控制状态、提供当前期望状态、发布低频状态。
- `ImpedanceAlgorithm`：无 ROS 依赖；接收完整且已验证的模型与期望量，返回未限幅 torque 和诊断量。
- `AlgorithmFactory`：只在 `init()` 中解析 controller profile 并创建一个算法对象。
- `ComplianceFrameAdapter`：只做同一 TCP 原点上的坐标表达与二阶张量转换。
- `SafetyGuard`：拥有最终 torque 命令的唯一出口；任何算法都不能绕过它。

## 统一算法接口

算法层使用固定大小 Eigen 类型，不持有 ROS 对象：

```cpp
enum class ControllerType {
  kClassicalImpedance,
  kSe3Impedance,
};

enum class ComplianceFrame {
  kBase,
  kTool,
};

struct ImpedanceInput {
  math::ModelData model;
  Eigen::Matrix4d desired_transform;
  math::Vector6d desired_body_twist;
  math::Vector6d desired_body_acceleration;
  math::Matrix6d native_stiffness;
  math::Matrix6d native_damping;
  math::Vector6d native_feedforward_wrench;
  math::Vector7d q_nominal;
  double dt;
};

struct ImpedanceOutput {
  math::Vector7d torque;
  math::Vector7d task_torque;
  math::Vector7d nullspace_torque;
  math::Vector6d error;
  math::Vector6d error_dot;
  math::Vector6d jacobian_dot_q_dot;
};

class ImpedanceAlgorithm {
public:
  virtual ~ImpedanceAlgorithm() = default;
  virtual ControllerType type() const noexcept = 0;
  virtual void reset() noexcept = 0;
  virtual bool update(const ImpedanceInput& input,
                      ImpedanceOutput* output) noexcept = 0;
};
```

虚函数只发生一次固定的 1 kHz 调用，不产生堆分配。算法实例、数值正则、零空间参数和 nominal task gains 在 `init()` 中完成创建。`ComplianceFrameAdapter` 每周期把 nominal K/D 与 trajectory feedforward wrench 转为算法原生 frame，写入固定大小的 `ImpedanceInput`；`update()` 不访问参数服务器。

## 柔顺坐标系定义

`control_frame` 只表示同一实际 TCP 原点上的刚度和阻尼表达轴。trajectory feedforward wrench 使用固定消息语义，不随 `control_frame` 改变；SE(3) 表观惯性固定在算法原生 current-body frame。

定义：

\[
\mathcal{Q}(R)=\operatorname{diag}(R,R)
\]

若六维运动量从坐标系 C 表达到 N：

\[
V_N=\mathcal{Q}(R_{NC})V_C
\]

同一 TCP 原点上的 wrench 使用相同旋转：

\[
F_N=\mathcal{Q}(R_{NC})F_C
\]

二阶参数矩阵转换为：

\[
K_N=\mathcal{Q}(R_{NC})K_C\mathcal{Q}(R_{NC})^T
\]

`D` 使用同一规则。由于 `Q` 正交，转换保持瞬时功率：

\[
F_N^TV_N=F_C^TV_C
\]

只有 EE 到 TCP 这类同时改变刚体原点的变换才使用完整 Adjoint 或 wrench coadjoint；base/tool 柔顺轴切换不引入 `p x f` 项。

### Classical 原生 frame

Classical 算法继续使用 base 表达的几何误差、twist 和 zero Jacobian。

- `control_frame=base`：`K`、`D` 直接使用 profile 值。
- `control_frame=tool`：以期望姿态 `R_BTd` 旋转：

\[
K_B=\mathcal{Q}(R_{BT_d})K_T\mathcal{Q}(R_{BT_d})^T
\]

前馈 wrench 从期望 tool frame 以同一 `R_BTd` 转到 base 后再乘 `J_B^T`。

### SE(3) 原生 frame

SE(3) 算法继续使用 current TCP body error 和 body Jacobian。`control_frame` 不改变 `Log(T^{-1}T_d)` 的定义，只改变控制器参数所对齐的物理轴。

- `control_frame=base`：用 `R_TB=R_BT^T` 将 base 参数旋转到 current body。
- `control_frame=tool`：柔顺轴跟随期望 TCP；用 `R_TTd=R_BT^T R_BTd` 将 desired-tool 参数旋转到 current body。

刚度和阻尼必须使用同一旋转，避免只旋转一部分参数或只切换 Jacobian。SE(3) 的 `apparent_inertia` 固定表达在 current-body native frame，不随 `control_frame` 做时变 congruence 旋转；否则还必须推导并实现遗漏的 `Q_dot` frame-connection 项。首版 profile 要求表观惯性为 native-frame 对角正定矩阵。

## Wrench 语义

本阶段明确区分两类量：

1. `feedforward_wrench_desired_tool`
   - 来自 trajectory point 的可选 wrench。
   - 表示最终以正号 `+J^T F_ff` 加入 actuator torque 的 controller-command wrench；若上层使用相反的 robot-on-environment 符号，必须在发布前取反。
   - wrench 关于当前实际 TCP 控制点，仅使用期望 TCP 姿态轴表达；不表示关于期望 TCP 空间位置的 wrench，因此 base/tool 表达切换不产生 moment-arm 项。
   - 消息语义与 `control_frame` 无关。Classical 使用
     `F_B = Q(R_BTd) F_ff`；SE(3) 使用
     `F_T = Q(R_BT^T R_BTd) F_ff`。
   - Classical 与 SE(3) 均只追加一次正向 `J^T F_ff`。

2. `measured_external_wrench_current_tool`
   - 来自 FT sensor。
   - 表示环境作用于机器人末端的测量量，表达在 current TCP frame。
   - 本阶段只进入 diagnostics 和接触检测，不进入 impedance torque 计算。

原有把两者相加为 `desired.external_wrench` 的行为删除。SE(3) 虚拟阻抗 generalized-force 方程中不再放入 trajectory feedforward wrench，同时删除旧的 `-J^T F` 路径；最终只追加一次 `+J_body^T F_ff_native`。旧配置若尝试开启 measured-wrench torque feedback，controller 初始化失败并说明该模式需要独立的力控制设计，防止静默改变物理行为。

## ControllerRuntime 状态机

```text
STARTING -> HOLD
HOLD + fresh valid trajectory -> TRACKING
TRACKING + fresh valid trajectory -> TRACKING (transactional preempt)
TRACKING / TRACKING_HOLD + cancel -> HOLD
TRACKING + normal completion without hold -> HOLD
TRACKING + hold_last_point -> TRACKING_HOLD
TRACKING_HOLD + lease expiry -> HOLD
healthy model + reference/solver fault -> FAULT_HOLD
invalid model / robot health / control period -> HARD_FAULT
FAULT_HOLD / HARD_FAULT -> only controller restart may clear
```

规则：

- `starting()` 记录本地单调 receipt generation、当前 q 和当前 `tau_J_d`，并使此前收到的 trajectory 全部失效。ROS stamp 只做有界的新旧检查，不能代替本地 generation，也不能因 ROS 时钟回拨重新激活命令。
- trajectory 必须在本次启动后接收，且通过 frame、时间、有限性、四元数、点数、持续时间、twist、acceleration 和 wrench 边界检查。
- 新 trajectory 事务式验证；非法新消息不得清除或替换当前合法命令。
- TRACKING 中的新合法 trajectory 采用 preempt 语义，但首点必须满足当前位置/速度连续性限制；不连续则拒绝且保留当前命令。
- 独立 cancel topic 使下一控制周期捕获当前 q 并进入 HOLD，不通过空 trajectory 暗示取消。
- 进入 TRACKING 前重置选中算法，确保首周期 `Jdot=0`。
- 从无 reference 恢复 TRACKING 时再次 reset，禁止用数秒前的 Jacobian 除以当前 1 ms period。
- reference 非有限、误差越界、算法分解失败或持续 soft saturation 在 model 健康时进入锁存 FAULT_HOLD，不在门限附近自动重入旧命令。FAULT_HOLD 首周期捕获当前 q，并通过同一 SafetyGuard 进入关节保持。
- q/dq/Coriolis/`tau_J_d`/period/robot mode/errors 非法或通信健康度低于门限时进入 HARD_FAULT。HARD_FAULT 禁止基于坏模型计算 hold，只能从最后可信 torque 按受限步长向零退出，同时置位非实时 stop request；独立 watchdog 请求 controller_manager 停止 controller。
- TRACKING_HOLD 中 twist、acceleration 和 feedforward wrench 强制为零。位置保持 lease 固定为 30 s；只有新的显式 hold/trajectory 可续期，过期后捕获当前 q 并进入 HOLD。
- planner trajectory publisher 不再 latched；controller 即使收到旧网络消息也会根据 epoch/stamp 拒绝。

## SafetyGuard

安全配置使用固定长度逐关节数组：

```yaml
safety:
  absolute_torque_limit: [60, 60, 60, 60, 10, 10, 10]
  max_torque_rate: [800, 800, 800, 800, 800, 800, 800]
  max_position_error: 0.05
  max_orientation_error: 0.20
```

这些是仓库的保守软件限制，不替代 Franka Control 的接口限制或 collision reflex。最终数值在真机验证前保持版本化，不通过日常 CLI 临时覆盖。

仓库另有不可被 legacy 或普通 profile 放宽的 approved hard cap：关节 1–4 不超过 87 Nm、关节 5–7 不超过 12 Nm，torque rate 不超过 1000 Nm/s。controller profile 中的 soft limit 必须不大于 hard cap；超限配置拒绝初始化而不是自动裁剪配置值。

每周期顺序：

1. 验证 model、desired state、算法中间结果和 torque 全部 finite。
2. 要求 `0 < dt <= 5 ms`；rate limit 使用 `max_torque_rate * min(dt, 2 ms)`，deadline miss 不能放大允许跳变量。
3. 对每个关节构造绝对区间 `[-L_abs, L_abs]` 与 slew 区间 `[tau_prev-L_rate*dt, tau_prev+L_rate*dt]` 的交集，并把目标 torque 投影到交集。
4. 任一交集为空、previous torque 超批准硬上限或最终值不满足两类边界时进入 HARD_FAULT。
5. 再次执行 final finite gate。
6. 写入 hardware handle，并保存本次实际下发值。

允许短时 soft saturation：任一关节连续 absolute saturation 超过 100 ms，或连续 rate saturation 超过 500 ms，进入 FAULT_HOLD；恢复到未饱和不会自动清除 fault。controller 启动时检查 `tau_J_d` 已在批准范围内，否则在第一次 update 进入 HARD_FAULT。`starting()` 只初始化 handoff 状态；一次性的 `stopping()` 不写新命令，由 `franka_hw` controller switch 接管，不能假装在 stopping callback 内完成多周期斜坡。绝对限幅和 rate 限幅分别发布诊断位。

## 参数校验

初始化时采用 fail-closed 策略：

- 所有 double 和数组元素必须 finite。
- stiffness、damping、apparent inertia 和安全上限满足各自正值或非负约束。
- TCP rotation 满足 `R^T R ~= I` 且 `det(R) ~= 1`。
- payload inertia 必须对称、正半定并满足刚体惯量三角关系。
- frame id、topic、profile name 不允许空字符串。
- 未实现的 controller type、feedback mode 和 profile key 拒绝初始化。
- 启动日志和状态消息发布最终解析出的 controller type、control frame 与 profile 名称。
- robot mode、robot errors 和 `control_command_success_rate` 进入运行时 health gate；通信成功率连续 100 ms 低于 approved advanced profile 中的 0.95 时进入 HARD_FAULT。

限幅函数必须先检查输入 finite；不得让 NaN/Inf 经 `std::min/max` 变成看似合法的极值。

## FT 数据新鲜度

FT 补偿节点保留 source wrench stamp、source sequence、Franka state stamp 和 steady-clock receipt time：

- 每个新 raw sample 只消费一次；匹配时间最近的 Franka state，source stamp skew 必须不超过 20 ms，不满足时不发布。
- steady receipt time 负责 50 ms TTL；source stamp 只负责配对、乱序和 future-time 检查。序号重启或 stale gap 后重置滤波状态。
- raw wrench 或 robot state 没有新样本时，不以 `now()` 重发旧 contact wrench。输出 stamp 使用 raw source stamp。
- 输出前校验原始值、姿态、标定结果和补偿结果 finite。
- `filter_alpha` 迁移为具有物理意义的 `filter_cutoff_hz`，根据实际采样间隔计算系数。
- FT calibration 必须带传感器标识、版本、`approved: true`、valid、RMSE 和条件性门限；未经批准或退化的 calibration 拒绝启动 contact wrench publisher。

## Collision behavior

- 每次 hardware bringup 必须成功应用一个版本化且 `approved: true` 的 collision profile，不能沿用未知的上次设置。
- profile 必须提供 lower/upper、acceleration/nominal 的逐关节与六维数组。首个仓库 profile 明确使用 franka_ros Noetic 基线：四组 torque 数组均为 `[20, 20, 18, 18, 16, 14, 12]` Nm，四组 Cartesian 数组均为 `[20, 20, 20, 25, 25, 25]`，单位依次为 `[N, N, N, Nm, Nm, Nm]`；它比现有全轴 80 保守，后续只有完成真机风险评审才能修改。
- 配置工具验证数组长度、有限性和经过批准的上限；超过仓库批准范围直接拒绝，不仅打印 warning。
- 高接触阈值属于现场风险审批，不属于 controller profile 的日常调参项。
- 若 collision service 失败或无法确认 profile 已成功应用，不启动 torque controller。旧 scalar `torque_threshold/force_threshold` 不参与安全兼容覆盖。

## 配置结构

目标目录：

```text
space_assembly_bringup/config/
  robots/
    panda_attachment_v1.yaml
  controllers/
    classical_default.yaml
    se3_default.yaml
  trajectories/
    default_profiles.yaml
  advanced/
    controller_numerics.yaml
  recording/
    experiment.yaml
```

所有 profile YAML 都是不带顶层 profile 名的 unrooted map。launch 根据名称加载到固定、带版本名的 namespace：

```text
/space_assembly/profiles/robots/<robot_profile>/...
/space_assembly/profiles/controllers/<controller_profile>/...
/space_assembly/profiles/trajectories/<trajectory_profile>/...
/space_assembly/profiles/advanced/<advanced_profile>/...
```

`load_robot_profile.launch` 是 hardware、control、sensor 和 recorder 共同 include 的唯一装载入口；重复 include 同一个 profile namespace 是幂等的。切换 profile 使用新的 namespace，消费者只读取传入的绝对 `robot_config_ns`，不会把新 YAML merge 到旧 profile 上。Controller 另外接收 `controller_config_ns` 和 `advanced_config_ns`；planner 接收 `trajectory_config_ns`。

日常入口：

```bash
tools/start_hardware.sh robot_profile:=panda_attachment_v1
tools/start_control_stack.sh \
  robot_profile:=panda_attachment_v1 \
  controller_profile:=se3_default \
  control_frame:=tool
tools/send_trajectory_command.sh trajectory_profile:=single_test
tools/record_experiment.sh run_id:=trial_001
```

参数归属：

- robot profile：arm id、base frame、joint names 或其派生规则、TCP、home、FT sensor 安装外参和批准的软件安全上限。
- robot profile 中分别保存两类不可混用的负载数据：
  - `franka_load`：Franka 末端总负载，关于 E/load frame，包含 mass、COM 和 inertia；唯一消费者是 set-load 工具。
  - `ft_compensation_calibration`：传感器下游负载与等效 bias，关于 TCP/sensor frame，包含 sensor id、calibration version、mass、COM、force/torque bias、RMSE、condition 和 approved 状态；唯一消费者是 FT 补偿节点。
- controller profile：controller type、K/D、SE(3) apparent inertia、必要的 nullspace 增益。
- trajectory profile：waypoint、时长、半径、频率和 hold 行为。
- advanced profile：伪逆正则、Jdot cutoff、diagnostic rate 等实现细节。
- 代码默认：service timeout、status rate、固定 backend 和未暴露的常量。

TCP、home 和 base frame 不再分别复制到 controller、planner、sensor 和 recorder。所有消费者读取同一 namespaced robot profile；静态 TF 由读取该 profile 的非实时发布器生成，或最终进入 URDF fixed joint。

topic 不属于 robot profile。所有业务节点接收一个部署级 `interface_namespace`，默认 `/space_assembly`；它们使用显式的 public NodeHandle 在该 namespace 下解析固定相对接口名，例如 `control/trajectory`、`control/status`、`planner/command` 和 `ft_sensor/contact_wrench`。Franka state 等外部接口通过一个共享 launch remap include 连接。private NodeHandle 只用于配置，避免 controller private namespace 与普通节点 global namespace 对同一相对 topic 得到不同结果。

## 兼容迁移

1. 旧 `controller_config`、`impedance_config`、`planner_config` 和 `franka_load_config` launch arg 默认改为空；只有调用者显式传入非空路径时才加载 legacy config，参数服务器不再无条件 materialize 旧默认树。
2. 普通配置优先级固定为：显式 launch scalar > 显式 legacy config > canonical profile > code default。安全配置另行执行 immutable approved hard cap；任何来源的请求值超过 hard cap 都拒绝启动，不能被优先级覆盖。
3. legacy `profile_name` 映射为 `trajectory_profile`；`impedance_config` 映射为显式 legacy controller override；`controller_config`、`planner_config`、`franka_load_config` 仅作为完整旧工作流兼容入口。canonical 与 legacy 同时显式设置且值冲突时，按上述优先级解析并发出一次冲突警告。
4. 每个旧 key 最多输出一次弃用警告，并在 resolved config diagnostics 中标记来源。
5. classical 与 SE(3) 的当前增益数值不在结构迁移时自动调整。
6. 旧 `max_delta_torque` 按 1 ms 解释为 `max_torque_rate = max_delta_torque / 0.001`；旧 scalar `absolute_torque_limit` 复制为 7 维请求数组。两者仍必须通过 immutable per-joint hard-cap 校验。
7. 旧 collision scalar 和 `configure:true` 是有意的安全兼容例外：永不覆盖 approved collision profile，也不能恢复现有全轴 80 配置。
8. 旧 measured wrench feedback 配置保持默认关闭；显式开启时 fail closed。
9. 迁移完成并通过 resolved-config 对比后，再删除重复 YAML 和硬编码静态 TF。

## SE(3) 数值稳定性

`dexp`、`dexpInv` 和导数函数对小旋转使用稳定的 sinc/cosc 系列或显式 Taylor 展开，而不是在约 `1e-6` rad 外直接计算高阶相消表达式。

要求：

- 在零附近连续。
- `dexp(xi) * dexpInv(xi)` 在测试范围内接近单位阵。
- `dexpDot` 与中心有限差分一致。
- 测试覆盖 `0`、`1e-9`、`1e-7`、`1e-6`、`1e-5`、`1e-3` rad 和随机平移误差。
- 任一中间矩阵非 finite、LDLT 失败或条件性超过批准阈值时，算法返回 false，由状态机进入 FAULT。

## Diagnostics

状态输出至少包含：

- controller type、controller profile、control frame。
- HOLD/TRACKING/TRACKING_HOLD/FAULT 状态和固定 fault code。
- command age、trajectory id 和 sensor age。
- absolute torque saturation、torque-rate saturation 和连续饱和周期数。
- task torque、nullspace torque、Coriolis torque 分开，两个算法定义一致。
- error/error-dot 的 frame id 或 frame enum。
- period、deadline overrun 计数和 Franka `control_command_success_rate`。

实时消息优先使用固定枚举和定长数组；可变字符串只在非实时路径生成。

## 测试策略

### 纯数学与算法测试

- base/tool 旋转保持 `J^T F` 和瞬时功率。
- 90 度期望 TCP 姿态下，tool-frame 各向异性 stiffness 旋转到预期 base 轴。
- SE(3) base/tool 参数正确旋转到 current body。
- 同一物理状态下，各向同性 K/D 的 base/tool 输出等价。
- trajectory feedforward wrench 在两个算法中具有一致正号和物理方向。
- inactive 到 active reset 后首周期 `Jdot*qdot=0`。
- dexp 小角度性质测试和病态求解失败测试。

### Safety 与状态机测试

- 向 model、reference、wrench 和 torque 每个字段注入 NaN/Inf，最终不得输出饱和值或非有限 torque。
- previous torque、absolute limit、不同 dt 和 rate limit 的边界测试。
- 覆盖 previous torque 越界、绝对区间与 slew 区间空交集、`dt<=0`、`dt>5 ms` 和 deadline miss 的 rate-dt cap。
- controller restart 后旧 latched/hold trajectory 不得激活。
- 非法新 trajectory 不覆盖当前合法 command。
- 误差越界或算法失败锁存 FAULT；误差恢复不能自动重入。
- inactive 到 active、TRACKING 到 HOLD 和 FAULT_HOLD fallback 捕获当前 q。
- model 字段非有限、robot mode/errors 异常或通信健康度下降时进入 HARD_FAULT，且不得基于当前 q 计算 hold。
- 覆盖运动中合法/非法 preempt、显式 cancel、ROS 时钟回拨、终点非零 wrench 清零和 30 s hold lease。
- 覆盖 controller 正常 stopping、连续 start/stop 和从其他 torque controller handoff；一次性 stopping callback 不得写新 torque。

### Sensor 与配置测试

- 单个 FT 样本后断流，超过 freshness limit 不再发布有效 contact wrench。
- raw/state skew、乱序、未来时间和非有限标定输入。
- 每个 raw 只消费一次、序号重启/stale gap 重置滤波，以及未 approved/退化 calibration 拒绝启动。
- canonical profile 解析、旧 key fallback、冲突优先级和弃用警告。
- 非 SO(3) TCP、非法 inertia、负 damping 和超范围 safety 在 init 失败。
- hardware bringup 未成功应用 approved collision profile 时不得启动 torque controller。

### 集成与实时测试

- controller profile 与 control frame 的四种组合完成构建和算法级 smoke test。
- 1 kHz update 在 malloc hook/Eigen no-malloc 模式下运行长周期测试。
- 记录 max、p99.9 和 p99.999 update 时间；任何 deadline overrun 可诊断。
- 完整 catkin build、test、launch dump-params 和配置 lint。

## 真机分级验证

1. 无 torque controller：检查 robot/tool profile、TF、payload 和保守 collision 设置。
2. 低增益 joint HOLD：确认启动、停止和重启均无旧轨迹运动。
3. 关闭 FT torque feedback，执行 10 mm、至少 8 s 的单轴轨迹。
4. 分别测试 classical/base、classical/tool、SE(3)/base、SE(3)/tool；每次只改变一个维度。
5. 使用各向异性低刚度验证 base 轴固定和 tool 轴随期望姿态旋转。
6. 长时 hold 与多次 controller reload，确认无 Jdot 尖峰、旧命令复用或持续饱和。
7. 完成安全验收后才恢复接触探索；FT wrench 仍只用于监测和 contact detection。

## 验收标准

- 日常启动不需要直接传配置文件路径。
- controller type 与 control frame 均能在启动期选择，且状态中可观测。
- canonical TCP/home、Franka load 与 FT compensation calibration 在仓库中各只有一个生效来源，且两个负载模型不会互相复用。
- classical 不再把 TCP-frame wrench 直接当作 base-frame wrench。
- measured FT wrench 不再与 trajectory feedforward wrench 相加。
- controller restart 后没有新命令时始终保持当前状态。
- 任意 NaN/Inf、求解失败或硬限越界不会形成合法的极值命令，并产生锁存 fault。
- 逐关节软件限制不超过 Franka 接口能力，torque rate 与实际 dt 一致。
- FT 断流和 state 断流能在配置时间内被检测。
- 所有新增单元、集成和配置测试通过，且不声称未经真机验证的性能结论。
