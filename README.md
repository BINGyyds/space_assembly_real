# Space Assembly Real

Franka Panda 真机实验仓库，当前用于 ROS1 / Noetic 环境下的 SE(3) 笛卡尔阻抗控制、末端六维力传感器标定和现场可视化。

## 当前能力

- Ubuntu 20.04 / ROS Noetic Docker 开发环境。
- apt 版 `libfranka 0.9.2` 和 `franka_ros 0.10.1`。
- `catkin build` 工作区，宿主机只挂载 `src/` 和 `tools/`。
- `space_assembly_control/Se3ImpedanceController` C++ `ros_control` 控制器插件。
- `se3_cartesian_impedance_control` 示例节点：读取当前 `O_T_EE`，转换到 `attachment` TCP，并发布 hold reference。
- `reset_home`：实验结束后使用 libfranka 低速回到固定 Home 关节位姿。
- `space_assembly_sensor`：末端六维力传感器标定和接触 wrench 补偿。
- Foxglove bridge 可视化入口。

## 目录结构

```text
space_assembly_real/
|-- docker/
|-- docs/
|-- tools/
|-- src/
|   |-- space_assembly_apps/       # 非实时 C++ 示例节点
|   |-- space_assembly_bringup/    # launch 与参数
|   |-- space_assembly_common/     # SE(3)、坐标变换与 TCP frame 工具
|   |-- space_assembly_control/    # 1 kHz ros_control 控制器
|   |-- space_assembly_sensor/     # 传感器标定与补偿
|   `-- space_assembly_msgs/       # 自定义 ROS 消息
`-- docker-compose.yml
```

容器工作区为 `/home/developer/catkin_ws`。`build/`、`devel/`、`logs/` 和 `.catkin_tools/` 留在容器内部，不写回宿主机仓库。

## 环境配置

```bash
cp .env.example .env
```

根据 Franka Control 的 FCI IP 修改：

```env
ROBOT_IP=172.16.1.2
FRANKA_ROBOT_IP=172.16.1.2
LOCAL_UID=1000
LOCAL_GID=1000
```

## Docker

```bash
docker compose build
docker compose up -d
docker exec -it space_assembly_real_dev bash
```

## Dev Container

VS Code 推荐流程：

```text
Ctrl+Shift+P
Dev Containers: Rebuild and Reopen in Container
```

进入容器后：

```bash
cd /home/developer/catkin_ws
catkin build
python3 src/tools/merge_compile_commands.py
source devel/setup.bash
```

远程容器开发见 [Remote SSH 连接工控机进行远程容器开发](docs/remote_ssh_devcontainer.md)。

## 编译与检查

```bash
cd /home/developer/catkin_ws
catkin init
catkin config --extend /opt/ros/noetic
catkin build
source devel/setup.bash
```

```bash
rospack find space_assembly_bringup
rospack find space_assembly_control
rospack find space_assembly_sensor
rosmsg show space_assembly_msgs/Se3Reference
rosmsg show space_assembly_msgs/Se3ControllerStatus
rospack plugins --attrib=plugin controller_interface | grep space_assembly_control
```

## Franka Baseline

先确认 FCI 通信：

```bash
echo_robot_state "$ROBOT_IP"
print_joint_poses "$ROBOT_IP"
```

启动官方 `franka_control`：

```bash
tools/run_hardware.sh
```

另开终端检查：

```bash
rostopic echo -n1 /franka_state_controller/franka_states
rostopic echo -n1 /joint_states
rosservice call /controller_manager/list_controllers
```

## SE(3) Cartesian Impedance Control

逐级验证入口：

```bash
tools/run_hardware.sh
tools/run_joint_space_torque_hold.sh
tools/run_se3_cartesian_impedance_control.sh
```

每次只运行当前阶段需要的入口；`run_se3_cartesian_impedance_control.sh` 会包含 controller 层，不需要同时运行前两个脚本。

常用检查：

```bash
rostopic echo -n1 /space_assembly/se3/reference
rostopic echo -n1 /space_assembly/se3/status
rosservice call /controller_manager/list_controllers
```

参数文件：

```text
src/space_assembly_bringup/config/se3_torque_controller.yaml      # 1 kHz 力矩控制器参数
src/space_assembly_bringup/config/se3_cartesian_reference.yaml    # 非实时 SE(3) hold reference 发布参数
```

## Reset Home

实验结束后先停止 SE(3) 控制器、示例节点和 `franka_control`，再运行：

```bash
tools/run_reset_home.sh
```

该入口直接使用 libfranka 连接 FCI。如果 `franka_control` 或其他 FCI 客户端仍在运行，机器人连接会被占用，reset 会失败。

默认 Home 位姿和速度比例在这里配置：

```text
src/space_assembly_bringup/config/reset_home.yaml
```

`reset_home` 只负责回到固定 Home 关节位姿，不负责 Franka reflex/error recovery。

## 末端六维力传感器

HPS74B 通过 RS422 转串口接入，SDK 原始数据按 `kgf / kgf*m` 处理，读取节点发布为 `N / N*m`：

```text
/space_assembly/ft_sensor/raw
geometry_msgs/WrenchStamped
```

启动读取：

```bash
sudo chmod 666 /dev/ttyUSB0
tools/run_ft_sensor_raw_publisher.sh
```

检查 raw 数据：

```bash
rostopic echo -n1 /space_assembly/ft_sensor/raw
rostopic hz /space_assembly/ft_sensor/raw
```

标定配置：

```text
src/space_assembly_bringup/config/ft_sensor_calibration.yaml
```

先根据 CAD 填写 `rotation_tcp_sensor` 和 `position_tcp_sensor`，再运行：

```bash
tools/run_ft_sensor_collect_sample.sh
tools/run_ft_sensor_solve_calibration.sh
tools/run_ft_sensor_contact_wrench_publisher.sh
```

检查补偿后的接触 wrench：

```bash
rostopic echo -n1 /space_assembly/ft_sensor/contact_wrench
```

详细流程见 [末端六维力传感器标定](docs/ft_sensor_calibration.md)。

## Foxglove

启动 bridge：

```bash
tools/run_foxglove.sh
```

工控机本机 Foxglove 连接：

```text
ws://localhost:8765
```

推荐观察：

```text
/space_assembly/se3/reference
/space_assembly/se3/status
/space_assembly/ft_sensor/raw
/space_assembly/ft_sensor/contact_wrench
/franka_state_controller/franka_states
/joint_states
/tf
/tf_static
```

`se3_torque_controller.launch` 会发布静态 TF：`panda_EE -> attachment`，其中 `attachment` 相对 `O_T_EE` 沿 z 平移 `0.107 m` 并绕 z 旋转约 `135 deg`。

## 文档

- [Pipeline 规划](docs/pipeline.md)
- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [Remote SSH 连接工控机进行远程容器开发](docs/remote_ssh_devcontainer.md)
