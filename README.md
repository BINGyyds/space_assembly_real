# Space Assembly Real

Franka Panda 真机实验仓库，当前用于 ROS1 / Noetic 环境下的笛卡尔阻抗控制、轨迹跟踪、末端六维力传感器标定和现场可视化。

## Overview and Code Structure

本仓库采用 ROS catkin workspace 组织。实时控制逻辑集中在 `space_assembly_control`，非实时的测试节点、模型工具、轨迹规划和传感器标定分别拆分为独立 package。容器工作区为 `/home/developer/catkin_ws`，宿主机只挂载 `src/` 和 `tools/`，构建产物保留在容器内部。

| Code Directory | Description |
| --- | --- |
| `docker/` | Ubuntu 20.04 / ROS Noetic / Franka 依赖镜像定义。 |
| `tools/` | 工控机现场运行脚本，封装常用 `roslaunch` 入口。 |
| `docs/` | Pipeline、调试、FT sensor 标定和远程开发文档。 |
| `src/space_assembly_apps` | 非实时 C++ 工具节点，例如 Cartesian hold、reset home 和 Franka load 设置。 |
| `src/space_assembly_bringup` | launch 文件和 YAML 参数。 |
| `src/space_assembly_common` | 李群、坐标变换、ROS/Eigen 转换和 TCP frame 工具。 |
| `src/space_assembly_control` | 1 kHz `ros_control` 力矩控制器和阻抗算法。 |
| `src/space_assembly_model` | 基于 `franka_description` URDF / Pinocchio 的 FK、IK 和关节映射工具。 |
| `src/space_assembly_planner` | 笛卡尔五次轨迹、常驻 planner 和轨迹 runtime 编排。 |
| `src/space_assembly_sensor` | HPS74B raw 读取、FT sensor 手动采样、标定求解和 contact wrench 发布。 |
| `src/space_assembly_msgs` | 自定义 ROS 消息。 |

## Dependencies

- Ubuntu 20.04 / ROS Noetic。
- `libfranka 0.9.2`、`franka_ros 0.10.1`、`franka_description`、`franka_control`。
- `controller_manager`、`ros_control`。
- Eigen、Pinocchio、catkin tools、clangd / clang-format。
- Foxglove Bridge。
- HPS74B 六维力传感器厂商 SDK，仓库内置 x86-64 Linux 动态库。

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

真机力矩控制使用 Release 编译：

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

日常重新编译：

```bash
cd /home/developer/catkin_ws
catkin build
python3 src/tools/merge_compile_commands.py
source devel/setup.bash
```

`CMAKE_EXPORT_COMPILE_COMMANDS=ON` 用于生成 clangd 索引所需的 `compile_commands.json`。真机 1 kHz torque control 不建议使用 Debug 编译。

## Franka Hardware

启动官方 `franka_control` baseline：

```bash
tools/run_hardware.sh
```

负载参数见 `src/space_assembly_bringup/config/franka_load.yaml`。

## Cartesian Impedance Control

真机控制统一使用分终端启动，便于排查每一层：

```bash
# Terminal 1: 启动 franka_control，占用唯一 FCI 连接
tools/run_hardware.sh

# Terminal 2: 设置 Franka 末端负载和碰撞阈值
tools/run_set_franka_load.sh

# Terminal 3: 加载并启动自研 torque controller
tools/run_torque_controller.sh

# Terminal 4: 启动常驻 planner
tools/run_planning_stack.sh

# Terminal 5A: hold 当前 attachment 位姿
tools/run_hold_current_pose.sh

# Terminal 5B: 或者发送 planner.yaml 中配置的默认轨迹 command
tools/run_trajectory_runtime.sh
```

参数文件：

```text
src/space_assembly_bringup/config/controller.yaml                 # 1 kHz 力矩控制器参数
src/space_assembly_bringup/config/planner.yaml                    # planner command、两段式轨迹和 runtime 参数
```

## Reset Home

实验结束后先停止当前控制链路，再回到固定 Home：

```bash
tools/run_reset_home.sh
```

该入口直接使用 libfranka 连接 FCI；运行前需要确保 `franka_control` 或其他 FCI 客户端已经停止。

## 末端六维力传感器

读取并发布 HPS74B raw wrench：

```bash
ls /dev/ttyUSB*
sudo chmod 666 /dev/ttyUSB0
tools/run_ft_sensor_raw_publisher.sh
```

如果设备不是 `/dev/ttyUSB0`：

```bash
tools/run_ft_sensor_raw_publisher.sh serial_port:=/dev/ttyUSB1
```

手动示教摆到静止姿态后，采集当前姿态的一行均值样本：

```bash
tools/run_hardware.sh
tools/run_ft_sensor_collect_sample.sh
```

重复 4-6 个不同末端朝向后，求解标定结果：

```bash
tools/run_ft_sensor_solve_calibration.sh
```

发布补偿后的 contact wrench：

```bash
tools/run_ft_sensor_contact_wrench_publisher.sh
```

如果 raw publisher 已经单独运行，可避免重复启动：

```bash
tools/run_ft_sensor_contact_wrench_publisher.sh start_raw_publisher:=false
```

确认坐标系、符号和噪声后，可在阻抗控制入口中显式启用六维力反馈：

```bash
tools/run_torque_controller.sh \
  external_wrench_feedback:=true \
  start_contact_wrench_publisher:=true
```

标定流程、坐标系和参数说明见 [末端六维力传感器标定](docs/ft_sensor_calibration.md)。

## Foxglove

启动 bridge 并在工控机本机 Foxglove 连接 `ws://localhost:8765`：

```bash
tools/run_foxglove.sh
```

## 文档

- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [Remote SSH 连接工控机进行远程容器开发](docs/remote_ssh_devcontainer.md)
