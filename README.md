# Space Assembly Real

本仓库用于 Franka Panda 真机实验的 ROS1 开发环境和 SE(3) 阻抗控制验证。当前路线优先实现 1 kHz torque control：先用 `se3_cartesian_impedance_control` 示例 hold 当前末端位姿，再继续扩展 benchmark，最后接入完整 experiment 流程。

当前仓库不再维护两阶段关节位置 benchmark。位置控制和小幅关节运动 baseline 继续使用 `libfranka` / `franka_ros` 官方示例完成。

## 当前能力

- 提供 Ubuntu 20.04 / ROS Noetic Docker 开发环境。
- 使用 ROS apt 包安装 `libfranka 0.9.2` 和 `franka_ros 0.10.1`，不在仓库内源码编译 `libfranka`。
- 容器保留 host network、实时调度权限和锁内存配置，用于 Franka FCI 通信。
- 使用 `catkin build` 编译容器内 ROS 工作区。
- 提供 `space_assembly_control/Se3ImpedanceController` C++ `ros_control` 插件。
- 提供 `se3_cartesian_impedance_control` C++ 示例节点，用当前 `O_T_EE` 发布 SE(3) hold reference。
- 提供 `Se3Reference` 和 `Se3ControllerStatus` 两个 ROS 消息。

当前版本不包含小幅 SE(3) step、力控 benchmark、estimator、Pinocchio、HQP 或完整 experiment 编排。

## 目录结构

```text
space_assembly_real/
|-- docker/
|   `-- ubuntu-focal/
|       `-- Dockerfile
|-- docker-compose.yml
|-- .env.example
|-- docs/
|-- tools/
|-- src/
|   |-- space_assembly_apps/       # 非实时 C++ 测试节点
|   |-- space_assembly_bringup/    # launch 文件和控制器参数
|   |-- space_assembly_control/    # 1 kHz ros_control 力矩控制器插件
|   `-- space_assembly_msgs/       # 自定义 ROS 消息
`-- README.md
```

容器挂载宿主机的 `./src` 到 `/home/developer/catkin_ws/src`，并挂载 `./tools` 到 `/home/developer/catkin_ws/tools`。`build/`、`devel/`、`logs/` 和 `.catkin_tools/` 只存在于容器内部，不会写回宿主机仓库。

更多说明：

- [Pipeline 规划](docs/pipeline.md)
- [调试与排障](docs/debugging.md)
- [Remote SSH 连接工控机进行远程容器开发](docs/remote_ssh_devcontainer.md)

## 环境配置

复制环境变量模板：

```bash
cp .env.example .env
```

根据工控机和 Franka Control 网络配置修改 `.env`：

```env
ROBOT_IP=172.16.1.2
FRANKA_ROBOT_IP=172.16.1.2
LOCAL_UID=1000
LOCAL_GID=1000
```

`ROBOT_IP` 和 `FRANKA_ROBOT_IP` 均指向 Franka Control 的 FCI IP。`LOCAL_UID` 和 `LOCAL_GID` 用于让容器内用户和宿主机用户权限对齐。

## Docker 环境

构建并启动容器：

```bash
docker compose build
docker compose up -d
```

进入容器：

```bash
docker exec -it space_assembly_real_dev bash
```

容器默认工作目录为：

```text
/home/developer/catkin_ws
```

## Dev Container

推荐在 VS Code 中通过 Dev Containers 使用本仓库，而不是手动附加到已经运行的容器。这样 VS Code 会读取 `.devcontainer/devcontainer.json`，自动应用工作目录、扩展和 clangd 设置。

如果需要从个人电脑连接远程工控机，并在工控机容器内开发和编译，参考 [Remote SSH 连接工控机进行远程容器开发](docs/remote_ssh_devcontainer.md)。远程开发工作流只用于代码编辑、镜像构建、容器内编译和查看工作区；Franka 控制脚本、controller 启停和现场可视化不在该工作流中执行。

使用流程：

```text
VS Code 打开宿主机仓库目录 /home/lrb/Workspace/space_assembly_real
Ctrl+Shift+P
Dev Containers: Rebuild and Reopen in Container
```

进入容器后执行：

```bash
cd /home/developer/catkin_ws
catkin build
python3 src/tools/merge_compile_commands.py
source devel/setup.bash
```

`merge_compile_commands.py` 会把 `catkin build` 生成在各 package build 目录下的编译数据库合并到工作区根目录，供 clangd 做跳转、补全和索引。

## 编译 ROS 工作区

在容器内执行：

```bash
cd /home/developer/catkin_ws
catkin init
catkin config --extend /opt/ros/noetic
catkin build
source devel/setup.bash
```

Dev Container 中的 clangd 索引依赖 catkin 生成的编译数据库；首次进入容器后需要至少运行一次 `catkin build`，然后合并编译数据库：

```bash
python3 src/tools/merge_compile_commands.py
```

基础检查：

```bash
rospack find space_assembly_bringup
rospack find space_assembly_apps
rospack find space_assembly_control
rosmsg show space_assembly_msgs/Se3Reference
rosmsg show space_assembly_msgs/Se3ControllerStatus
rospack plugins --attrib=plugin controller_interface | grep space_assembly_control
```

## Franka 基础验证（工控机现场运行）

运行本仓库控制器前，先使用 apt 版 `libfranka` 示例确认底层 FCI 通信正常：

```bash
echo_robot_state "$ROBOT_IP"
print_joint_poses "$ROBOT_IP"
```

随后启动官方 `franka_control`：

```bash
roslaunch franka_control franka_control.launch \
  robot_ip:="$FRANKA_ROBOT_IP" \
  load_gripper:=false \
  robot:=panda
```

另开一个容器终端检查状态：

```bash
rostopic echo -n1 /franka_state_controller/franka_states
rostopic echo -n1 /joint_states
rosservice list | grep '^/franka_control/'
```

这些检查通过后，说明 `franka_control`、`franka_hw`、`controller_manager` 和状态发布链路已经正常。

## SE(3) Cartesian Impedance Control 示例（工控机现场运行）

无真机时可先检查 launch 和参数加载：

```bash
roslaunch space_assembly_bringup se3_cartesian_impedance_control.launch \
  start_franka_control:=false \
  start_controller:=false \
  start_se3_cartesian_impedance_control:=false
```

真机示例入口：

```bash
roslaunch space_assembly_bringup se3_cartesian_impedance_control.launch \
  start_franka_control:=true \
  start_controller:=true \
  start_se3_cartesian_impedance_control:=true
```

该 launch 会：

- 启动官方 `franka_control.launch`。
- 加载 `se3_impedance_controller` 参数。
- 通过 `controller_manager/spawner` 启动 `space_assembly_control/Se3ImpedanceController`。
- 启动 `se3_cartesian_impedance_control` 节点，读取第一帧 `/franka_state_controller/franka_states`，将当前 `O_T_EE` 固定为 hold reference。

验证 topic 和 controller 状态：

```bash
rostopic echo -n1 /space_assembly/se3/reference
rostopic echo -n1 /space_assembly/se3/status
rostopic echo -n1 /franka_state_controller/franka_states
rosservice call /controller_manager/list_controllers
```

控制器参数：

```text
src/space_assembly_bringup/config/se3_impedance_controller.yaml
```

`se3_cartesian_impedance_control` 参数：

```text
src/space_assembly_bringup/config/se3_cartesian_impedance_control.yaml
```

工控机现场容器内也可以使用轻量运行脚本：

```bash
tools/run_hardware.sh
tools/run_controller.sh
tools/run_se3_cartesian_impedance_control.sh
```

## Foxglove（工控机现场运行）

镜像中包含 `foxglove_bridge`，仓库提供了统一的 launch 入口。Foxglove 作为工控机现场调试工具使用；由于容器使用 `network_mode: host`，不需要额外配置端口映射。

```bash
roslaunch space_assembly_bringup foxglove.launch
```

现场 Foxglove 界面连接：

```text
ws://<工控机IP>:8765
```

也可以随 `se3_cartesian_impedance_control` 一起启动：

```bash
roslaunch space_assembly_bringup se3_cartesian_impedance_control.launch \
  start_franka_control:=true \
  start_controller:=true \
  start_se3_cartesian_impedance_control:=true \
  start_foxglove_bridge:=true
```

推荐先观察这些 topic：

```text
/space_assembly/se3/reference
/space_assembly/se3/status
/franka_state_controller/franka_states
/joint_states
/tf
/tf_static
```

默认 Foxglove bridge 绑定参数来自环境变量：

```text
FOXGLOVE_ADDRESS=0.0.0.0
FOXGLOVE_PORT=8765
```

## 注意事项

- Docker 环境只统一依赖和运行配置，不替代宿主机实时内核。
- 真机测试前需要确认 FCI 已在 Franka Desk 中激活。
- 工控机需要能访问 Franka Control 的 FCI IP。
- 不要在同一镜像中额外安装 `/usr/local/lib/libfranka.so`，避免和 apt 版 `ros-noetic-libfranka` 混用。
- 当前 `se3_cartesian_impedance_control` 只做当前末端位姿 hold，不生成轨迹、不做小幅位姿 step。
- `space_assembly_control` 是当前唯一承载 1 kHz 实时控制逻辑的包。
