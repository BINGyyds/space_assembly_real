# Space Assembly Real

Franka Panda 真机实验仓库，基于 ROS1 Noetic，包含关节位置导纳控制、HPS74B 六维力传感器、笛卡尔轨迹和实验数据记录。

## Repository Structure

| Package | 职责 |
| --- | --- |
| `space_assembly_msgs` | 轨迹、接触和硬件就绪接口 |
| `space_assembly_common` | 几何、机器人固定配置、ROS 工具和轨迹采样 |
| `space_assembly_control` | 1 kHz `ros_control` 关节位置导纳控制器 |
| `space_assembly_sensor` | HPS74B 驱动、FT 标定和接触力补偿 |
| `space_assembly_runtime` | 规划、命令、记录和 libfranka 独立工具 |
| `space_assembly_bringup` | 4 个 YAML 和 6 个 launch 入口 |

实时控制只位于 `space_assembly_control`。规划、记录、传感器处理和维护工具均在非实时进程中；正常控制时只有官方 `franka_control` 占用 FCI。

## Configuration

日常实验维护以下 4 个文件：

| 文件 | 需要修改的场景 |
| --- | --- |
| `config/robot.yaml` | 机器人、TCP、负载或传感器安装发生变化 |
| `config/control.yaml` | 调整传统解耦式或 SE(3) 导纳参数 |
| `config/experiment.yaml` | 修改轨迹、接触判定、滤波或记录参数 |
| `config/maintenance.yaml` | 修改回位或 FT 标定流程 |

hardware/control 会话使用 `/space_assembly/config/...`；sensor、command 和 recorder 会从同一 YAML 加载各自的只读快照。

## Build

```bash
cp .env.example .env
docker compose build
docker compose up -d
docker exec -it space_assembly_real_dev bash

cd /home/developer/catkin_ws
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin build
source devel/setup.bash
```

修改 `.msg` 或 `.srv` 后需要执行一次 `catkin clean -y`，避免旧消息 MD5 残留。

## FT Sensor Calibration

先检查补偿后的读数：

```bash
sudo chmod 666 /dev/ttyUSB0
tools/start_hardware.sh
tools/start_ft_contact_publisher.sh
```

偏差较大时，停止其他进程并执行一次性标定：

```bash
tools/calibrate_ft_joint_poses.sh
```

## Startup

* 控制器调试

```bash
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3
```

* 轨迹跟踪测试

```bash
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3

# 终端 4：记录 planner 期望与实际 attachment 轨迹
tools/record_trajectory_tracking.sh

# 终端 5：发布轨迹
tools/send_trajectory_command.sh 
```

`decoupled` 为传统六轴解耦式导纳，`se3` 为 SE(3) 导纳。算法只在启动时读取，切换时停止并重新加载控制器：

```bash
tools/start_control_stack.sh admittance_algorithm:=decoupled
tools/start_control_stack.sh admittance_algorithm:=se3
```

未收到轨迹时，控制器以启动或最近取消时的 TCP 作为静态平衡点；收到轨迹后，planner pose/twist 成为时变平衡点，补偿后的 FT wrench 只生成相对柔顺偏移。

* benchmark

论文 benchmark 记录会额外保存配置中已确认的真实目标和 attachment 坐标系下的接触六维力。实验结束后生成两张论文图：目标系下的末端位姿偏差，以及接触力/接触力矩。

```bash
# 终端 1：先启动记录器，再发送 benchmark 轨迹
tools/record_trajectory_tracking.sh run_id:=benchmark

# 终端 2：从当前 TCP 移动到 panda_link0 下的绝对接近点和真实目标
tools/send_trajectory_command.sh trajectory:=benchmark run_id:=benchmark

# 实验结束后绘图
conda run -n sim_env python tools/plot_benchmark_results.py <run_dir>
```

`benchmark.frame_id: panda_link0` 表示 waypoint 是 Franka base link 下的绝对 TCP 位姿；三维 `orientation` 由 `orientation_type: rotation_vector` 明确解释为绝对旋转向量，不会与启动 attachment 位姿复合。

每张图同时输出矢量 PDF 和 600 DPI PNG；指标摘要与图片位于 `<run_dir>/analysis/`。`tools/analyze_trajectory_tracking.py` 保留为 reference 跟踪与关节量诊断工具，不用于 benchmark 结果图。

其他入口：

```bash
tools/send_hold_command.sh
tools/send_trajectory_command.sh trajectory:=circle_test
tools/send_trajectory_command.sh trajectory:=spiral_collection
tools/record_experiment.sh run_id:=experiment_001
```

contact wrench 超过 `fresh_timeout` 后平滑衰减为零；周期、模型、算法或 IK 单周期失败时保持上一条合法关节位置命令。关节速度、加速度和 jerk 连续性由 Franka `limit_rate` 处理。

## Reset Home

```bash
# 先停止 controller 和 franka_control，再独占 FCI 回位
tools/reset_home.sh
```

## Documentation

- [架构总览](docs/architecture.md)
- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [Remote SSH 与 Dev Container](docs/remote_ssh_devcontainer.md)
