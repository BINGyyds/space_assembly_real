# Space Assembly Real

Franka Panda 真机实验仓库，基于 ROS1 Noetic，提供笛卡尔阻抗控制、轨迹规划与跟踪、HPS74B 六维力传感器接入和实验数据记录。

## Overview and Code Structure

实时控制只位于 `space_assembly_control`；规划、记录和 libfranka 独立工具统一位于非实时 `space_assembly_runtime`。正常控制时只有官方 `franka_control` 占用 FCI。

| Package | 核心职责 |
| --- | --- |
| `space_assembly_msgs` | 控制、轨迹、规划、接触和诊断消息 |
| `space_assembly_common` | 李群、数学、坐标变换、ROS 参数和轨迹采样工具 |
| `space_assembly_control` | 1 kHz `ros_control` torque controller、阻抗算法和力矩安全 |
| `space_assembly_sensor` | HPS74B 驱动、FT 标定和 contact wrench 补偿 |
| `space_assembly_runtime` | 笛卡尔规划、命令编排、实验记录和 libfranka 工具 |
| `space_assembly_bringup` | YAML、launch 和系统组合 |

## Dependencies

- Ubuntu 20.04、ROS Noetic、catkin tools
- `franka_ros` / libfranka
- Eigen3、yaml-cpp
- Docker Engine 与 Docker Compose
- HPS74B 厂商 SDK（已随 `space_assembly_sensor` 集成）

## Development

```bash
cp .env.example .env
docker compose build
docker compose up -d
docker exec -it space_assembly_real_dev bash
```

容器内使用 Release 构建：

```bash
cd /home/developer/catkin_ws
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin build
source devel/setup.bash
```

## Real Robot

正常控制链路分终端启动：

```bash
# Terminal 1: franka_control，唯一正式 FCI 客户端，并设置 load/collision
tools/start_hardware.sh

# Terminal 2: torque controller 与常驻 Cartesian planner
tools/start_control_stack.sh

# Terminal 3: 发送 hold 或 planner profile 命令
tools/send_hold_command.sh
tools/send_trajectory_command.sh trajectory_profile:=single_test
```

日常实验只需要选择少量启动期 profile：

```bash
tools/start_hardware.sh \
  robot_profile:=panda_attachment_v1 \
  collision_profile:=panda_conservative_v1
tools/start_control_stack.sh \
  robot_profile:=panda_attachment_v1 \
  controller_profile:=se3_default \
  control_frame:=tool \
  trajectory_catalog:=default_profiles
```

`controller_config`、`impedance_config`、`planner_config`、
`franka_load_config` 和 FT/recording 的旧 `config` 参数默认都是空字符串。
它们仅用于显式迁移旧实验，不会在普通启动时生成 legacy 参数树。解析优先级为
显式 scalar > 显式 legacy 文件 > canonical profile > 代码默认；任何来源都不能
放宽编译期 hard cap、恢复 scalar collision 阈值或启用 measured-wrench torque
feedback。每个 launch 在写入前会清空自己拥有的 legacy/override/private 参数树，
因此前一次实验的条件参数不会污染下一次启动。

`hardware.launch` 会从 robot profile 应用 Franka load，并从已审批的
`collision_profile` 逐项应用八组碰撞数组；两步都成功后才常驻发布
`/space_assembly/hardware/safety_status`。控制器只在该 live service 的 robot / collision
身份与本次启动选择完全一致时初始化。若显式选择非默认碰撞 profile，hardware 与
control stack 两个启动命令必须传入同一个 `collision_profile:=...`。
`control_stack.launch` 启动时会运行一次 `print_resolved_config`，固定打印所选
profile/namespace、algorithm/frame、TCP checksum、软件力矩限位、FT calibration
状态和 collision identity，不输出完整变换或高频数据。

可选记录：

```bash
tools/record_trajectory_tracking.sh
tools/record_experiment.sh run_id:=benchmark_001
```

实验结束后先停止 `control_stack` 和 `hardware/franka_control`，再运行直连 FCI 的回位工具：

```bash
tools/reset_home.sh
```

## FT Sensor

```bash
sudo chmod 666 /dev/ttyUSB0
tools/start_ft_raw_publisher.sh
tools/start_ft_contact_publisher.sh
```

标定流程和 frame 定义见 [末端六维力传感器标定](docs/ft_sensor_calibration.md)。

## Foxglove

```bash
tools/start_foxglove.sh
```

在工控机本机连接 `ws://localhost:8765`。

## Documentation

- [架构总览](docs/architecture.md)
- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [实验路线与待办](docs/todo.md)
- [Remote SSH 与 Dev Container](docs/remote_ssh_devcontainer.md)
