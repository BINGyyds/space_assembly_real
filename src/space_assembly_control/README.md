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

`ControllerStatus` 与 `ControllerDiagnostics` 固定发布 controller type、
compliance frame、error frame、control-frame 配置来源和 profile name。这些
identity 字段在 realtime publisher 创建后只初始化一次。
