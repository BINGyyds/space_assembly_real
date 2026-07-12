# 调试与排障

真机调试按阶段推进，先确认底层通信，再启动自定义控制器。

本文件中的 Franka 通信、控制器启停和 Foxglove 操作只在工控机现场终端或工控机容器中执行。远程个人电脑工作流只用于代码编辑、镜像构建和容器内编译。

## 1. FCI Baseline

先确认 libfranka 可以和 Franka Control 通信：

```bash
echo_robot_state "$ROBOT_IP"
print_joint_poses "$ROBOT_IP"
```

如果这里失败，优先检查 Franka Desk 中 FCI 是否激活、工控机到 Franka Control 的网段和 IP 配置。

## 2. franka_control Baseline

启动官方 ROS bringup：

```bash
roslaunch franka_control franka_control.launch \
  robot_ip:="$FRANKA_ROBOT_IP" \
  load_gripper:=false \
  robot:=panda
```

另开终端检查：

```bash
rostopic echo -n1 /franka_state_controller/franka_states
rostopic echo -n1 /joint_states
rosservice call /controller_manager/list_controllers
```

如果没有 `/controller_manager` service，说明 `franka_control` 尚未正常初始化。

## 3. 自定义控制器

检查插件是否可见：

```bash
rospack plugins --attrib=plugin controller_interface | grep space_assembly_control
```

在工控机现场容器中按三终端启动当前控制链路：

```bash
tools/start_hardware.sh
tools/start_control_stack.sh controller_profile:=se3_default control_frame:=tool
tools/send_hold_command.sh
```

这条链路会启动 `franka_control`，自动设置 Franka 末端负载模型和碰撞阈值，启动自研 torque controller，启动常驻 planner，并通过 planner command 发布当前 `attachment` 位姿的 hold trajectory。

确认 `space_assembly_controller` 处于 running：

```bash
rosservice call /controller_manager/list_controllers
```

controller profile 与柔顺坐标只在启动时解析。可分别验证：

```bash
tools/start_control_stack.sh controller_profile:=classical_default control_frame:=base
tools/start_control_stack.sh controller_profile:=classical_default control_frame:=tool
tools/start_control_stack.sh controller_profile:=se3_default control_frame:=base
tools/start_control_stack.sh controller_profile:=se3_default control_frame:=tool
```

省略 `control_frame` 时使用 profile 默认值（classical/base、SE(3)/tool）。
切换配置需停止并重新加载 controller；不存在运行时切换 service。

## 4. Trajectory 链路

检查 trajectory 是否已经发布：

```bash
rostopic echo -n1 /space_assembly/control/trajectory
rostopic info /space_assembly/control/trajectory
```

轨迹 tracking 正式链路为：

```text
planner_command_sender -> Cartesian planner -> /space_assembly/control/trajectory -> controller
```

现场正式流程建议三终端启动：

```bash
tools/start_hardware.sh
tools/start_control_stack.sh
tools/send_hold_command.sh
# 或
tools/send_trajectory_command.sh
```

hardware safety 配置不可跳过；可以显式重选已审批 profile，再通过 control launch
参数隔离上层组件：

```bash
roslaunch space_assembly_bringup hardware.launch collision_profile:=panda_conservative_v1
roslaunch space_assembly_bringup control_stack.launch start_controller:=false
roslaunch space_assembly_bringup control_stack.launch start_planner:=false
```

每一步可以分别检查：

```bash
rostopic echo -n1 /franka_state_controller/franka_states
rosservice call /space_assembly/hardware/safety_status "{}"
rosservice call /controller_manager/list_controllers
rostopic echo -n1 /space_assembly/planner/status
rostopic echo -n1 /space_assembly/control/trajectory
rostopic echo -n1 /space_assembly/control/status
```

默认 profile、轨迹离散参数和 command sender 等待参数来自 canonical catalog：

```text
src/space_assembly_bringup/config/trajectories/default_profiles.yaml
```

`config/planner.yaml` 仅在显式传入 `planner_config:=...` 时作为 legacy 迁移输入。
启动时可直接查看 `print_resolved_config` 的一次性摘要，确认实际生效的
controller/frame、trajectory、torque limit、FT calibration 与 collision profile。

检查 planner 状态：

```bash
rostopic echo -n1 /space_assembly/planner/status
rostopic info /space_assembly/planner/command
```

## 5. Controller Status

检查控制器状态：

```bash
rostopic echo -n1 /space_assembly/control/status
rostopic hz /space_assembly/control/status
```

重点看：

```text
active_reference
controller_type
controller_profile_name
compliance_frame
error_frame
control_frame_source
detail
error
error_dot
feedforward_wrench_desired_tool
commanded_torque
measured_external_torque
torque_rate_saturated
```

如果 `active_reference=false`，优先检查 reference 是否超时或未发布。
`compliance_frame` 是 K/D 柔顺轴，`error_frame` 是算法 native error frame；
classical/tool 仍报告 base error，SE(3)/base 仍报告 current-TCP error。
`feedforward_wrench_desired_tool` 是 trajectory 中采样出的期望工具轴前馈命令，不是 FT 传感器测量值。`measured_external_torque` 是 Franka 状态提供的关节外力矩估计，也不会作为本控制器的 wrench 反馈输入。

排查轨迹抖动时，在 `controller.yaml` 中临时设置 `diagnostics/enabled: true`，再观察：

```bash
rostopic echo /space_assembly/control/diagnostics
```

依次比较 `desired_body_twist`、`current_body_twist`、`task_torque`、`nullspace_torque`、`jacobian_dot_q_dot`、`pre_limit_torque` 和 `commanded_torque`。该 topic 不写入默认论文 CSV。

## 6. Reset Home

实验结束后先停止当前控制链路：

```text
reference 发布节点 -> space_assembly_controller -> franka_control
```

然后运行：

```bash
tools/reset_home.sh
```

该脚本直接使用 libfranka 连接 FCI 并回到固定 Home 关节位姿。如果 `franka_control` 仍在运行，FCI 连接会被占用，reset 会失败。

检查回 Home 后的关节角：

```bash
print_joint_poses "$ROBOT_IP"
```

如果机器人已经进入 reflex/error，需要先在 Franka Desk 或官方恢复流程中清错；`reset_home` 不负责错误恢复。

## 7. 末端六维力传感器

先确认传感器驱动已经发布 raw wrench：

```bash
rostopic echo -n1 /space_assembly/ft_sensor/raw
rostopic hz /space_assembly/ft_sensor/raw
```

手动示教摆到一个安全静止姿态后，采集当前姿态的一行均值样本：

```bash
tools/collect_ft_calibration_sample.sh
```

重复 4-6 个不同末端朝向后，求解标定结果：

```bash
tools/solve_ft_calibration.sh
```

求解完成后，启动补偿节点：

```bash
tools/start_ft_contact_publisher.sh
rostopic echo -n1 /space_assembly/ft_sensor/contact_wrench
```

`tools/start_ft_contact_publisher.sh` 默认会同时启动 raw publisher。如果 raw publisher 已经单独运行，使用：

```bash
tools/start_ft_contact_publisher.sh start_raw_publisher:=false
```

补偿节点仍然需要 `/franka_state_controller/franka_states`，但它只订阅状态 topic，不占用 FCI 控制权。补偿后的 contact wrench 默认做一阶低通滤波，raw wrench 不滤波。

如果无接触时补偿 wrench 随末端姿态明显漂移，优先检查传感器坐标系、力方向符号、`rotation_tcp_sensor` 和 `position_tcp_sensor`。

如果要使用关节目标自动标定，先停止 `franka_control` 和 `control_stack`，只保留 raw publisher 或由自动标定 launch 启动 raw publisher：

```bash
tools/calibrate_ft_joint_poses.sh
```

该入口直接使用 libfranka 占用 FCI，不能和 `tools/start_hardware.sh` 同时运行。若 raw publisher 已经单独运行：

```bash
tools/calibrate_ft_joint_poses.sh start_raw_publisher:=false
```

补偿后的 `/space_assembly/ft_sensor/contact_wrench` 只用于 Foxglove 监测、接触检测和实验记录，不订阅进 `ControllerRuntime`，也不进入控制 torque。若旧启动入口显式设置 `external_wrench_feedback:=true`，控制器会 fail closed 并拒绝启动；不要把该参数当作启用力反馈的开关。

控制器状态中的 `feedforward_wrench_desired_tool` 只对应 trajectory/reference 自带的前馈命令。检查 contact wrench 时直接观察传感器 topic 或 contact detector/recorder 输出，不要用控制器 status 判断传感器反馈是否生效。

## 8. Foxglove

在工控机现场启动：

```bash
tools/start_foxglove.sh
```

工控机本机 Foxglove 界面连接：

```text
ws://localhost:8765
```

推荐观察：

```text
/space_assembly/control/trajectory
/space_assembly/control/status
/space_assembly/planner/status
/space_assembly/ft_sensor/raw
/space_assembly/ft_sensor/contact_wrench
/franka_state_controller/franka_states
/joint_states
/tf
/tf_static
```

如果本机连接不上，确认 `FOXGLOVE_ADDRESS=0.0.0.0`、端口为 `8765`，并检查 bridge 是否已经启动。
