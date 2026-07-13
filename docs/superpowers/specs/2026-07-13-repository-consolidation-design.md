# 仓库结构精简设计

## 目标

在保持现有机器人控制、安全门、坐标系语义和 ROS 进程边界不变的前提下，减少配置文件、生产源码文件和开发过程文件数量。最终仓库应便于实验人员直接找到常用参数，也便于后续维护者按功能块阅读实现。

本次重构不增加控制功能，不更改消息类型，不引入运行期控制器切换。控制器类型与力控坐标系仍只在启动时选择。

## 总体原则

1. 目录和物理文件按完整职责合并，不再为短小 helper、parser 或 policy 单独创建一对 `.h/.cpp`。
2. C++ 类可以继续保持独立，文件合并不等于把实时、安全和硬件职责混成一个类。
3. ROS 独立进程继续使用独立入口文件，避免生命周期、FCI 连接和故障域耦合。
4. 机器人物理参数、安全审批参数、实验参数和维护参数继续隔离。
5. 取消 canonical、legacy、override 三套配置来源和旧配置迁移兼容路径。
6. 启动命令只暴露实验人员会主动选择的少量参数。
7. 生产注释以中文为主；必要的 `TCP`、`SE(3)`、`wrench`、ROS 名称、变量名和单位保留英文。
8. 测试仅用于实施期验证。最终删除本轮及此前由 Codex 新增的测试、静态 contract、fixture 和 CMake 注册，不提交临时 stub 或测试二进制。
9. 删除 `docs/superpowers/`、`.superpowers/` 等 Codex 过程文件；本设计文档也在最终清理提交中删除。

## 配置架构

最终只保留五个顶层 YAML：

```text
space_assembly_bringup/config/
├── robot.yaml
├── safety.yaml
├── control.yaml
├── experiment.yaml
└── maintenance.yaml
```

### `robot.yaml`

保存安装后通常不随实验改变的物理事实：

- arm id、关节名称、base/EE/TCP frame；
- TCP 位姿、home 关节位置；
- Franka load 的质量、质心、惯量；
- FT sensor 外参、重力方向和已批准标定结果。

### `safety.yaml`

保存需要审核后才能改变的安全值：

- Franka collision/contact 的完整数组；
- 软件绝对力矩和力矩变化率上限；
- 轨迹平移与转动误差硬上限；
- profile id、版本号和批准状态。

实验命令不得通过 scalar 参数放宽这些值。

### `control.yaml`

保存实验时偶尔会修改的控制参数：

- `classical` 与 `se3` 两组 stiffness、damping；
- SE(3) apparent inertia；
- nullspace stiffness/damping；
- 少量确实需要实验调整的滤波截止频率。

数值正则化、状态发布频率、超时和诊断频率使用代码默认，不再暴露到常用 YAML。

### `experiment.yaml`

保存日常实验内容：

- trajectory profiles 与各段时长；
- contact detector 开关阈值和去抖时间；
- recording output root、采样间隔和记录选项。

### `maintenance.yaml`

保存只在维护操作中使用的参数：

- FT 静态标定采样数量、频率、等待时间和输出路径；
- FT 关节姿态标定目标；
- reset home 的速度和等待参数。

## 启动接口

最终保留六个主要 launch：

```text
space_assembly_bringup/launch/
├── hardware.launch
├── control.launch
├── command.launch
├── sensor.launch
├── experiment.launch
└── maintenance.launch
```

所有 launch 直接把五个 YAML 加载到固定的 `/space_assembly/config/...` 参数树，不再创建 `/profiles`、`/legacy` 和 `/overrides`。

常用启动选择限制为：

```text
controller:=classical|se3
force_frame:=base|tool
trajectory:=<experiment.yaml 中的轨迹名>
run_id:=<本次实验编号>
```

`hardware.launch` 继续负责 Franka load、collision arrays 和 live safety service。`control.launch` 继续在控制器加载前匹配 robot/safety identity。controller 与 frame 在初始化后不可切换。

独立的 `print_resolved_config` 工具删除。hardware、controller、planner 和 sensor 在启动时各输出一条中文摘要，包含实际选择和关键身份，不输出完整高频数据。

## 包结构

### `space_assembly_common`

```text
include/space_assembly_common/
├── geometry.h
├── robot_config.h
├── ros_utils.h
└── trajectory.h
src/
├── geometry.cpp
├── robot_config.cpp
├── ros_utils.cpp
└── trajectory.cpp
```

- `geometry`：李群、数学工具、坐标变换和 TCP 运算；
- `robot_config`：`robot.yaml` 的严格读取与物理数据结构；
- `ros_utils`：公共接口名和通用 ROS 参数辅助；
- `trajectory`：通用 reference trajectory 采样。

删除独立 `config_resolution`。配置只有一个正式来源，不再需要多来源 precedence/provenance resolver。

### `space_assembly_control`

```text
include/space_assembly_control/
├── controller.h
├── controller_runtime.h
├── controller_configuration.h
├── controller_safety.h
├── impedance_controller.h
├── franka_model.h
├── trajectory_command.h
└── hardware_safety.h
src/
├── controller.cpp
├── controller_runtime.cpp
├── controller_configuration.cpp
├── controller_safety.cpp
├── impedance_controller.cpp
├── franka_model.cpp
├── trajectory_command.cpp
└── hardware_safety.cpp
```

合并规则：

- controller profile、runtime configuration、safety configuration 和 startup validation 合入 `controller_configuration`；
- controller core、state machine、robot health gate、torque guard 和 publish gate 合入 `controller_safety`；
- classical/SE(3) 算法、factory、frame adapter 和 input builder 合入 `impedance_controller`；
- trajectory validator 与 mailbox 合入 `trajectory_command`；
- hardware safety matcher 与启动 gate 合入 `hardware_safety`。

`Controller`、`ControllerRuntime`、`TorqueSafetyGuard`、Classical、SE(3) 等类继续保持独立，实时更新路径中仍禁止动态分配、参数读取和日志调用。

### `space_assembly_runtime`

```text
include/space_assembly_runtime/
├── startup_config.h
├── policies.h
├── recording.h
└── trajectory.h
src/
├── startup_config.cpp
├── policies.cpp
├── recording.cpp
├── trajectory.cpp
├── nodes/
│   ├── cartesian_planner.cpp
│   ├── planner_command_sender.cpp
│   ├── contact_detector.cpp
│   ├── controller_watchdog.cpp
│   ├── robot_static_tf_publisher.cpp
│   ├── experiment_recorder.cpp
│   └── trajectory_recorder.cpp
└── tools/
    ├── reset_home.cpp
    ├── set_franka_load.cpp
    └── ft_joint_calibrator.cpp
```

- collision、Franka load 和启动摘要辅助合入 `startup_config`；
- contact、watchdog 和 joint calibration policy 合入 `policies`，类仍保持独立；
- recording profile 身份检查和 recording utils 合入 `recording`；
- trajectory builder、primitive、profile loader 和 decoupled trajectory 合入 `trajectory`。

planner、command sender、watchdog、recorders、静态 TF 和三个硬件工具仍是独立进程。删除 resolved summary 库和 `print_resolved_config` 可执行程序，同时移除 runtime 对 control 仅为诊断工具引入的反向依赖。

### `space_assembly_sensor`

```text
include/space_assembly_sensor/
├── ft_sensor.h
├── ft_calibration.h
└── kwcapture.h
src/
├── ft_sensor.cpp
├── ft_calibration.cpp
├── ft_sensor_raw_publisher.cpp
├── ft_sensor_calibrator.cpp
└── ft_contact_publisher.cpp
```

- `ft_sensor`：sensor profile、raw/state 配对、低通滤波和在线基础数据结构；
- `ft_calibration`：静态标定求解、结果读写和补偿数学；
- 三个 executable 继续隔离厂商 SDK、离线标定和在线 contact wrench 链路。

## 数据流与安全边界

1. `hardware.launch` 加载 `robot.yaml` 和 `safety.yaml`，应用 load 与 collision arrays。
2. 两项硬件调用都成功后，hardware safety service 才返回 ready。
3. `control.launch` 加载 `control.yaml`，根据启动参数选取 controller 和 force frame。
4. Controller 初始化时读取固定 robot/safety/control 子树并验证 identity、类型、数组长度、有限性和硬上限。
5. Controller 通过 live safety service 后才进入 1 kHz torque update。
6. `experiment.yaml` 只影响 planner、contact detector 和 recorder，不可改变 torque/collision hard cap。
7. FT contact wrench 仍只进入监测、接触检测和记录，不进入 torque controller。

## 错误处理

- YAML 缺少必需字段、类型错误、数组长度错误或 profile identity 不匹配时，相关节点启动失败；
- safety 未批准、硬件应用失败或 identity 不匹配时，torque controller 启动失败；
- controller/frame/trajectory 启动值不在允许集合时，launch 或节点立即失败；
- 不保留 legacy fallback，不静默使用旧参数树；
- 不裁剪超过 hard cap 的值，直接拒绝配置。

## 注释规范

- 安全不变量、坐标系定义、单位、线程边界和 fail-closed 条件必须保留中文注释；
- 删除重复描述函数名的注释和机械式 `@param/@return`；
- namespace 收尾不再保留英文说明；
- 标识符、ROS topic、`TCP`、`SE(3)`、`wrench`、`Nm/s` 等技术术语不翻译成含糊中文。

## 验证与最终清理

实施过程中使用现有测试和 `/private/tmp` 下的临时验证程序完成红绿验证。最终清理顺序：

1. 运行合并后的配置解析、controller、trajectory、FT、launch 和静态安全检查；
2. 在 Noetic 环境可用时运行 catkin build/test 与 roslaunch dump-params；当前 macOS 宿主缺少 ROS Noetic 时必须明确记录限制；
3. 删除本轮及此前 Codex 新增的 `test/`、contract、fixture 和对应 CMake 注册；
4. 删除旧 YAML、旧 launch、migration resolver、resolved summary、print tool；
5. 删除 `docs/superpowers/`、`.superpowers/` 和所有临时产物；
6. 重新检查生产目标能够由 CMake 配置，检查 YAML/XML/shell 语法和 `git diff --check`；
7. 最终提交中不得包含新增测试或 Codex 过程文件。

## 验收标准

- 配置目录只剩 5 个顶层 YAML；
- 主要启动入口只剩 6 个 launch；
- common/control/runtime/sensor 生产 `.h/.cpp` 总数从约 110 个降到约 50 个；
- 启动时可以选择 classical/SE(3) 和 base/tool；运行中不可切换；
- hardware safety gate、torque hard cap、FT freshness 和 measured-wrench isolation 保持不变；
- 日常参数集中在 `control.yaml` 与 `experiment.yaml`；
- 生产代码的解释性注释以中文为主；
- 最终提交不包含 Codex 新增测试、静态 contract、fixture、临时 stub 或过程文档。
