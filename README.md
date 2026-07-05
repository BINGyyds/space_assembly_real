# Space Assembly Real

Franka Panda 真机实验仓库，当前用于 ROS1 / Noetic 环境下的笛卡尔阻抗控制、轨迹跟踪、末端六维力传感器标定和现场可视化。

## Overview and Code Structure

本仓库采用 ROS catkin workspace 组织。实时控制逻辑集中在 `space_assembly_control`，非实时的测试节点、模型工具、轨迹规划和传感器标定分别拆分为独立 package。容器工作区为 `/home/developer/catkin_ws`，宿主机只挂载 `src/` 和 `tools/`，构建产物保留在容器内部。

| 包 | 语言 | 部署层 | 核心职责 | 关键交互 |
| --- | --- | --- | --- | --- |
| `space_assembly_msgs` | msg | 接口层 | 定义控制、planner 和状态消息 | controller、planner、apps 共用 |
| `space_assembly_control` | C++ | 实时控制层 | `ros_control` torque controller、阻抗算法、力矩限幅 | 消费 `/space_assembly/control/trajectory` |
| `space_assembly_planner` | C++ | 规划与运行时层 | 常驻 planner、笛卡尔轨迹生成、runtime command 编排 | 消费 planner command，发布 trajectory |
| `space_assembly_sensor` | C++ | 传感器层 | HPS74B raw 读取、FT sensor 采样、标定、补偿发布 | 发布 raw/contact wrench |
| `space_assembly_model` | C++ | 模型工具层 | 基于 URDF / Pinocchio 的 FK、IK 和关节映射 | 非实时规划/工具复用 |
| `space_assembly_common` | C++ | 公共工具层 | 数学、李群、坐标变换、ROS 参数和 TCP frame 工具 | 被 control/planner/sensor 复用 |
| `space_assembly_apps` | C++ | 非实时工具层 | Franka load 设置、reset home 等工具节点 | 调 service 或 libfranka |
| `space_assembly_bringup` | launch/yaml | 集成层 | launch 入口与参数拼装 | 组合硬件、controller、planner、sensor |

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
catkin config --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin clean -y
catkin build
```

日常重新编译：

```bash
catkin build
```

`CMAKE_EXPORT_COMPILE_COMMANDS=ON` 用于生成 clangd 索引所需的 `compile_commands.json`。真机 1 kHz torque control 不建议使用 Debug 编译。

## Cartesian Impedance Control

统一使用分终端启动：

```bash
# Terminal 1: 启动 franka_control，占用唯一 FCI 连接
tools/run_hardware.sh

# Terminal 2: 设置 Franka 末端负载和碰撞阈值
tools/run_set_franka_load.sh

# Terminal 3: 加载并启动 torque controller
tools/run_torque_controller.sh

# Terminal 4: 启动常驻 planner
tools/run_planning_stack.sh

# Terminal 5A: hold 当前 attachment 位姿
tools/run_hold_current_pose.sh

# Terminal 5B: 或者发送 planner.yaml 中配置的默认轨迹 command
tools/run_trajectory_runtime.sh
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
