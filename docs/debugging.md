# 调试与排障

真机调试按硬件通信、官方控制链、配置、安全握手、自定义控制器、轨迹和传感器的顺序进行。以下命令应在工控机现场终端或工控机容器中执行。

## 1. FCI 与 franka_control

先确认 libfranka 通信：

```bash
echo_robot_state "$ROBOT_IP"
print_joint_poses "$ROBOT_IP"
```

再启动仓库硬件入口：

```bash
tools/start_hardware.sh
```

检查状态和控制器管理服务：

```bash
rostopic echo -n1 /franka_state_controller/franka_states
rosservice call /controller_manager/list_controllers
rosservice call /space_assembly/hardware/safety_status "{}"
```

若 safety service 不存在或 `ready=false`，检查：

- `/space_assembly/config/robot/franka_load` 是否为合法刚体参数。
- `/space_assembly/config/safety` 是否 `approved: true`。
- 八组 collision 数组长度、上下界和 hard cap 是否满足约束。
- Franka load 与 collision service 是否都返回成功。

不要绕过该握手直接加载力矩控制器。

## 2. 固定配置根

确认本次启动实际加载的配置：

```bash
rosparam get /space_assembly/config/robot
rosparam get /space_assembly/config/safety
rosparam get /space_assembly/config/control
rosparam get /space_assembly/config/experiment
rosparam get /space_assembly/config/maintenance
```

仓库没有 profile、legacy 或 override 配置树。配置 owner 为：hardware 负责 robot/safety，control 负责 control/experiment，传感器标定或独占维护流程负责 maintenance。若参数与 YAML 不一致，应停止 owner 及全部下游后重启；不要在会话运行中手工 `rosparam load`。

`robot.yaml` 或 `safety.yaml` 内容变化时必须同时更新相应身份/版本，并重启完整 hardware + control 会话。只修改磁盘文件或只重启 Controller 都不构成一次有效的新硬件安全会话。

## 3. 控制器与力控坐标系

按四种组合分别验证启动：

```bash
tools/start_control_stack.sh controller:=classical force_frame:=base
tools/start_control_stack.sh controller:=classical force_frame:=tool
tools/start_control_stack.sh controller:=se3 force_frame:=base
tools/start_control_stack.sh controller:=se3 force_frame:=tool
```

检查控制器：

```bash
rosservice call /controller_manager/list_controllers
rostopic echo -n1 /space_assembly/control/status
```

`controller` 或 `force_frame` 写错时 launch 会立即拒绝。两者只在启动时解析，切换时必须停止并重新加载 Controller，不存在运行时切换 service。

控制器加载失败时依次检查：

1. 插件是否可见：`rospack plugins --attrib=plugin controller_interface | grep space_assembly_control`。
2. `robot.yaml` 的 joint、TCP 和 robot identity 是否完整。
3. `control.yaml` 的 schema、两个算法分支、filters、增益、阻尼和 SE(3) apparent inertia 是否全部通过严格校验。
4. `safety.yaml` 软件限幅是否等于或严于编译期上限。
5. live safety 返回的机器人身份与安全身份是否与本次配置一致。

## 4. 轨迹链路

先发送保持命令：

```bash
tools/send_hold_command.sh
```

再发送 `experiment.yaml/trajectory/profiles` 中的命名轨迹：

```bash
tools/send_trajectory_command.sh trajectory:=single_test
tools/send_trajectory_command.sh trajectory:=benchmark
```

逐段检查：

```bash
rostopic echo -n1 /space_assembly/planner/command
rostopic echo -n1 /space_assembly/planner/status
rostopic echo -n1 /space_assembly/control/trajectory
rostopic echo -n1 /space_assembly/control/status
```

若 `active_reference=false`，检查命令是否到达、轨迹 stamp 是否过旧、点时间是否严格递增以及轨迹误差是否超过 `safety.yaml/trajectory_error_limits`。

控制器状态中：

- `compliance_frame` 表示本次启动选择的力控坐标系。
- `error_frame` 表示算法内部误差坐标系。
- `feedforward_wrench_compliance_frame` 是按本次 `force_frame` 解释的轨迹前馈，不是 FT 测量值。
- `torque_rate_saturated` 或持续限幅说明期望运动、增益或模型需要重新检查。

## 5. FT 传感器

检查原始数据：

```bash
tools/start_ft_raw_publisher.sh
rostopic echo -n1 /space_assembly/ft_sensor/raw
rostopic hz /space_assembly/ft_sensor/raw
```

检查补偿数据：

```bash
tools/start_ft_contact_publisher.sh
rostopic echo -n1 /space_assembly/ft_sensor/contact_wrench
```

补偿节点拒绝启动时，重点检查 `robot.yaml/ft_compensation_calibration`：必须同时满足 `valid`、`approved`、传感器身份、版本、有限值、RMSE、条件数和样本数约束。不能把历史未验证结果直接改成 `approved: true`；应重新采集并人工审核。

配对或输出频率异常时检查：

- raw 与 Franka state 的源时间戳是否单调。
- 两条 topic 的接收间隔是否小于 50 ms freshness 窗口。
- 传感器进程重启后是否产生重复或回退时间戳。
- `experiment.yaml/ft_contact/filter_cutoff_hz` 是否为有限正数。

## 6. 记录与回位

```bash
tools/record_trajectory_tracking.sh run_id:=tracking_001
tools/record_experiment.sh run_id:=experiment_001
```

输出目录由 `experiment.yaml/recording` 管理。若文件未生成，检查目录权限、`run_id`、输入 topic 和 recorder 状态。

实验结束回位前，必须先停止 Controller 和 `franka_control`：

```bash
tools/reset_home.sh
```

`reset_home` 独占 FCI；若 `franka_control` 仍在运行会连接失败。机器人处于 reflex/error 时先按 Franka 官方流程恢复，回位工具不负责自动清错。
工具会在连接 FCI 前拒绝超出 Panda 固定关节限位或侵入 `1 mrad` 安全余量的
`robot.yaml/home_joint_position`。回位轨迹与自动 FT 标定共用同一套五次平滑规划，
时长已计入 `1.875` 峰值斜率，并逐周期检查控制周期和关节位置命令。

## 7. 构建诊断

```bash
catkin clean -y
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin build
```

构建失败时先处理最早出现的编译错误，再检查对应 package 的 `CMakeLists.txt` 与 `package.xml`。真机前至少确认 YAML、launch、shell 语法和 Release 构建均通过。

修改 `.msg` 或 `.srv` 字段后必须执行一次完整 `catkin clean -y`。例如安全握手服务使用
`safety_profile_id` / `safety_profile_version`，残留的旧消息头会造成 ROS MD5 不一致，
不能通过只重编译单个 package 解决。
