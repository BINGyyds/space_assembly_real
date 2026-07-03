# Space Assembly Real

Franka Panda 真机实验仓库，当前用于 ROS1 / Noetic 环境下的笛卡尔阻抗控制、末端六维力传感器标定和现场可视化。

## 当前能力

- Ubuntu 20.04 / ROS Noetic Docker 开发环境。
- apt 版 `libfranka 0.9.2` 和 `franka_ros 0.10.1`。
- `catkin build` 工作区，宿主机只挂载 `src/` 和 `tools/`。
- `space_assembly_control/Controller` C++ `ros_control` 控制器插件，默认使用笛卡尔阻抗。
- `cartesian_impedance_control` 示例节点：读取当前 `O_T_EE`，转换到 `attachment` TCP，并发布 hold trajectory。
- `space_assembly_planner`：笛卡尔轨迹生成、planner command 入口和整段 trajectory 发布。
- `space_assembly_model`：基于 `franka_description` URDF 的 Pinocchio 固定基 Panda 模型、FK/IK 和关节映射工具。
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
|   |-- space_assembly_common/     # 李群、坐标变换与 TCP frame 工具
|   |-- space_assembly_control/    # 1 kHz ros_control 控制器
|   |-- space_assembly_model/      # Pinocchio 机器人模型与 IK 工具
|   |-- space_assembly_planner/    # 最小笛卡尔轨迹规划与 reference 发布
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

VS Code 在容器当中查看代码：

```text
Ctrl+Shift+P
Dev Containers: Rebuild and Reopen in Container
```

远程容器开发见 [Remote SSH 连接工控机进行远程容器开发](docs/remote_ssh_devcontainer.md)。

## 编译

第一次配置工作区或从非 Release 编译切换到 Release 时执行：

```bash
cd /home/developer/catkin_ws
catkin config --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin clean -y
catkin build
python3 src/tools/merge_compile_commands.py
source devel/setup.bash
```

之后同一个容器工作区会记住 `catkin config`。日常新开终端后通常只需要：

```bash
cd /home/developer/catkin_ws
catkin build
python3 src/tools/merge_compile_commands.py
source devel/setup.bash
```

Franka 1 kHz torque control 必须使用 Release 编译。`CMAKE_EXPORT_COMPILE_COMMANDS=ON` 用于让 catkin 在各 package build 目录生成 clangd 所需的 `compile_commands.json`。只执行默认 `catkin build` 时，Cartesian impedance 中的 Eigen、LDLT 和 pseudo-inverse 计算可能以未优化方式运行，导致控制周期超时并触发 `communication_constraints_violation`。如需调试可以显式选择 Debug，但不要用于真机 torque control。

## Franka Hardware

启动官方 `franka_control`：

```bash
tools/run_hardware.sh
```

负载参数见 `src/space_assembly_bringup/config/franka_load.yaml`。当前默认值来自法兰、HPS74B 传感器、接口和螺丝的质量与 z 向质心估计。
正式 torque 控制入口会在启动控制器前自动设置 Franka 负载模型。

## Cartesian Impedance Control

启动当前 Cartesian hold 示例。该入口会启动 `franka_control`、设置 Franka 末端负载模型、启动自研 torque controller，并发布 hold 当前 `attachment` 位姿的 trajectory：

```bash
tools/run_cartesian_impedance_control.sh
```

发布笛卡尔五次 trajectory：

```bash
tools/run_trajectory_tracking.sh
```

发布两段式笛卡尔轨迹，流程为先接近 approach pose，再到 final/docking pose：

```bash
tools/run_two_stage_tracking.sh
```

参数文件：

```text
src/space_assembly_bringup/config/controller.yaml                 # 1 kHz 力矩控制器参数
src/space_assembly_bringup/config/cartesian_reference.yaml        # 非实时 Cartesian hold trajectory 发布参数
src/space_assembly_bringup/config/trajectory_reference.yaml       # 非实时轨迹 trajectory 发布参数
src/space_assembly_bringup/config/planner.yaml                        # 两段式笛卡尔 planner 参数
```

## Reset Home

实验结束后先停止当前控制链路，再回到固定 Home 关节位姿：

```bash
tools/run_reset_home.sh
```

该入口直接使用 libfranka 连接 FCI；运行前需要确保 `franka_control` 或其他 FCI 客户端已经停止。Home 位姿和速度比例见 `src/space_assembly_bringup/config/reset_home.yaml`。

## 末端六维力传感器

单独检查 HPS74B raw wrench：

```bash
ls /dev/ttyUSB*
sudo chmod 666 /dev/ttyUSB0
tools/run_ft_sensor_raw_publisher.sh
```

容器启动不要求提前插入 USB-RS422；只有运行 raw publisher 时才需要存在 `/dev/ttyUSB*`。如果设备不是 `/dev/ttyUSB0`，可以覆盖串口：

```bash
tools/run_ft_sensor_raw_publisher.sh serial_port:=/dev/ttyUSB1
```

自动多姿态采样使用官方位置轨迹控制器逐点移动，写出标定 CSV 后自动求解标定结果：

```bash
tools/run_ft_sensor_auto_sampling.sh
```

自动采样目标见 `src/space_assembly_bringup/config/ft_sensor_auto_sampling.yaml`。第一次真机验证时，先把目标列表缩成 1-2 个小位姿。

发布标定补偿后的 contact wrench。该入口默认会同时启动 raw publisher：

```bash
tools/run_ft_sensor_contact_wrench_publisher.sh
```

如果 raw publisher 已经单独运行：

```bash
tools/run_ft_sensor_contact_wrench_publisher.sh start_raw_publisher:=false
```

发布 topic 为 `/space_assembly/ft_sensor/raw` 和 `/space_assembly/ft_sensor/contact_wrench`，消息类型均为 `geometry_msgs/WrenchStamped`。标定参数见 `src/space_assembly_bringup/config/ft_sensor_calibration.yaml`，采样与求解流程见 [末端六维力传感器标定](docs/ft_sensor_calibration.md)。

## Foxglove

启动 bridge 并在工控机本机 Foxglove 连接 `ws://localhost:8765`：

```bash
tools/run_foxglove.sh
```

## 文档

- [Pipeline 规划](docs/pipeline.md)
- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [Remote SSH 连接工控机进行远程容器开发](docs/remote_ssh_devcontainer.md)
