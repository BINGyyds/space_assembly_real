# space_assembly_control

本包包含 Space Assembly 真机实验使用的 C++ `ros_control` 控制器插件。

当前注册的控制器：

- `space_assembly_control/Controller`

该控制器基于 `franka_hw`、`hardware_interface` 和 `pluginlib` 实现，在
`franka_ros` 的控制循环中输出关节力矩命令。控制器层负责 ROS/hardware 集成、
reference 选择和限幅；阻抗算法层当前提供 classical 和李群两种实现。

控制器保持一个 plugin，在 `init()` 中根据 canonical controller profile
只构造一个算法和一个柔顺坐标适配器。日常启动接口为：

```bash
tools/start_control_stack.sh \
  controller_profile:=se3_default \
  control_frame:=tool
```

- `controller_profile` 选择 `classical_default` 或 `se3_default`；默认
  `se3_default`。
- `control_frame` 可显式设为 `base` 或 `tool`。空字符串表示使用 profile
  默认值：classical 为 `base`，SE(3) 为 `tool`。
- 两项只在 controller 初始化时解析；没有 service、dynamic reconfigure 或
  运行中切换接口。切换必须重启 controller。
- controller 初始化还会等待 canonical hardware safety service，并核对
  `robot_profile_id`、`collision_profile_id` 和版本；service 缺失、transport
  失败、`ready=false` 或任一身份不一致都会拒绝加载。该检查只发生在
  `init()`，不进入 1 kHz `update()`。
- `control_frame` 只定义 K/D 的柔顺轴。classical 的 error/native frame 始终
  为 base，SE(3) 的 error/native frame 始终为 current TCP；两者不会混为一谈。
- tool 柔顺轴与 trajectory wrench 都跟随期望 TCP 姿态。trajectory wrench
  是 desired-tool 前馈命令；FT measured/contact wrench 只用于监测、接触检测
  和记录，不进入控制 torque。显式启用 legacy
  `external_wrench_feedback/enabled` 会拒绝启动。

普通启动不再加载 `config/controller.yaml` 或旧 impedance YAML。控制器的
K/D/algorithm 来自 canonical controller profile，软件 absolute/rate torque
limit 来自所选 robot profile 的 `software_torque_limits`，通用 timeout/diagnostic
参数使用代码默认。只有显式传入 `controller_config:=...` 或
`impedance_config:=...` 才会读取隔离在 `/space_assembly/legacy/...` 下的旧配置；
它们仍需通过相同 hard cap 和安全例外校验，绝不裁剪超限值。
轨迹误差门也只能收紧：平移和转动上限分别固定为 `0.05 m`、`0.35 rad`，
legacy/override 超出上限会拒绝控制器初始化。

启动时的实际解析结果由 `space_assembly_runtime/print_resolved_config` 输出。
`control_frame` 等 scalar 位于 `/space_assembly/overrides/...`，不会覆盖 canonical
profile 参数树。controller/diagnostics/error-gate 的显式字段使用严格 `XmlRpc`
allowlist 和类型检查；拼写错误或把数字写成字符串都会拒绝启动，不会静默退回默认值。

`ControllerStatus` 与 `ControllerDiagnostics` 固定发布 controller type、
compliance frame、error frame、control-frame 配置来源和 profile name。这些
identity 字段在 realtime publisher 创建后只初始化一次。
