# Space Assembly Real

Franka Panda 真机实验仓库，当前用于 ROS1 / Noetic 环境下的笛卡尔阻抗控制、轨迹跟踪、末端六维力传感器标定和现场可视化。

## Overview and Code Structure

本仓库采用 ROS catkin workspace 组织。实时控制逻辑集中在 `space_assembly_control`，非实时的工具节点、轨迹规划和传感器标定分别拆分为独立 package。容器工作区为 `/home/developer/catkin_ws`，宿主机只挂载 `src/` 和 `tools/`，构建产物保留在容器内部。

| Package | Role | Description |
| --- | --- | --- |
| `space_assembly_msgs` | 接口层 | 控制、planner 和状态消息，供 controller、planner、tools 共用 |
| `space_assembly_control` | 实时控制层 | `ros_control` torque controller、阻抗算法和力矩限幅，消费 `/space_assembly/control/trajectory` |
| `space_assembly_planner` | 规划与运行时层 | 常驻 planner、笛卡尔轨迹生成和 runtime command 编排，发布 trajectory |
| `space_assembly_data` | 数据层 | 接触判定、实验时序记录、轨迹跟踪误差记录 |
| `space_assembly_sensor` | 传感器层 | HPS74B raw 读取、FT sensor 采样、标定和补偿发布 |
| `space_assembly_common` | 公共工具层 | 数学、李群、坐标变换、ROS 参数和 TCP frame 工具 |
| `space_assembly_tools` | 非实时工具层 | Franka load 设置、reset home 等工具节点 |
| `space_assembly_bringup` | 集成层 | launch 入口和 YAML 参数拼装，组合硬件、controller、planner、sensor |

## Dependencies

- docker
- 坤维 HPS74B 六维力传感器

## 环境配置

```bash
cp .env.example .env
```

## Docker

```bash
docker compose build
docker compose up -d
docker exec -it space_assembly_real_dev bash
```

## 编译

真机力矩控制使用 Release 编译：

```bash
cd /home/developer/catkin_ws
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin clean -y
catkin build
```

日常重新编译：

```bash
catkin build
```

`CMAKE_EXPORT_COMPILE_COMMANDS=ON` 用于生成 clangd 索引所需的 `compile_commands.json`。真机 1 kHz torque control 不建议使用 Debug 编译。

## Cartesian Impedance Control

统一使用三终端启动：

```bash
# Terminal 1: 启动 franka_control，占用唯一 FCI 连接，并自动设置 load/collision
tools/run_hardware.sh

# Terminal 2: 启动 torque controller 和常驻 planner
tools/run_control_stack.sh

# Terminal 3: 可选，记录期望轨迹、实际轨迹和跟踪误差 CSV
tools/run_trajectory_tracking_recorder.sh

# Terminal 4A: hold 当前 attachment 位姿
tools/run_hold_current_pose.sh

# Terminal 4B: 或者发送 planner.yaml 中配置的默认轨迹 command
tools/run_trajectory_runtime.sh
```

轨迹记录会写到 `output/trajectory_tracking/<timestamp>_<trajectory_id>/`。分析最新一次记录：

```bash
tools/analyze_trajectory_tracking.py --show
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

发布补偿后的 contact wrench：

```bash
tools/run_ft_sensor_contact_wrench_publisher.sh
```

按 YAML 中的安全关节目标自动运动、采样并求解 FT sensor 标定：

```bash
tools/run_ft_sensor_joint_pose_calibration.sh
```

## Foxglove

启动 bridge 并在工控机本机 Foxglove 连接 `ws://localhost:8765`：

```bash
tools/run_foxglove.sh
```

## 文档

- [架构总览](docs/architecture.md)
- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [Remote SSH 连接工控机进行远程容器开发](docs/remote_ssh_devcontainer.md)
