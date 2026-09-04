# Space Assembly Real

Franka Panda 真机实验仓库，基于 ROS1 Noetic，包含关节位置导纳控制、HPS74B 六维力传感器、笛卡尔轨迹和实验数据记录。

[![ROS](https://img.shields.io/badge/ROS-Noetic-22314E?style=flat-square&logo=ros&logoColor=white)](https://wiki.ros.org/noetic)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04-E95420?style=flat-square&logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/20.04/)
[![Robot](https://img.shields.io/badge/Robot-Franka%20Emika%20Panda-007ACC?style=flat-square)](https://franka.de/)
[![libfranka](https://img.shields.io/badge/libfranka-0.9.2-blue?style=flat-square)](https://github.com/frankarobotics/libfranka)
[![franka_ros](https://img.shields.io/badge/franka__ros-0.10.1-blue?style=flat-square)](https://github.com/frankarobotics/franka_ros)

## Repository Structure

| Package | 职责 |
| --- | --- |
| `space_assembly_msgs` | 轨迹、接触和硬件就绪接口 |
| `space_assembly_common` | 几何、机器人固定配置、ROS 工具和轨迹采样 |
| `space_assembly_control` | 1 kHz `ros_control` 关节位置导纳与直接力矩阻抗控制器 |
| `space_assembly_estimation` | C++ 接触流形加载、KDTree 配准和在线任务调度 |
| `space_assembly_sensor` | HPS74B 驱动、FT 标定和接触力补偿 |
| `space_assembly_runtime` | 规划、命令、记录和 libfranka 独立工具 |
| `space_assembly_bringup` | 4 个 YAML 和 7 个 launch 入口 |

实时控制只位于 `space_assembly_control`。规划、记录、传感器处理和维护工具均在非实时进程中；正常控制时只有官方 `franka_control` 占用 FCI。

## Configuration

日常实验维护以下 4 个文件：

| 文件 | 需要修改的场景 |
| --- | --- |
| `config/robot.yaml` | 机器人、TCP、负载或传感器安装发生变化 |
| `config/control.yaml` | 调整导纳或直接力矩阻抗参数 |
| `config/experiment.yaml` | 修改轨迹、接触判定、滤波或记录参数 |
| `config/maintenance.yaml` | 修改回位或 FT 标定流程 |

## Build

构建docker容器

```bash
cp .env.example .env
docker compose build
docker compose up -d
```

进入容器编译

```bash
docker exec -it space_assembly_real_dev bash
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin build
```

修改 `.msg` 或 `.srv` 后需要执行一次 `catkin clean -y`，避免旧消息 MD5 残留。

## FT Sensor Calibration

* 每次实验前进行一次标定：打开串口并执行标定脚本：

```bash
sudo chmod 666 /dev/ttyUSB0
tools/calibrate_ft_joint_poses.sh
```

* 检查补偿后的读数：

```bash
# 终端 1：启动foxglove
tools/start_foxglove.sh

# 终端 2：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 3：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh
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

# 终端 5：发布默认的 circle_test 轨迹
tools/send_trajectory_command.sh
```

`decoupled` 为传统六轴解耦式导纳，`se3` 为 SE(3) 导纳。算法只在启动时读取，切换时停止并重新加载控制器：

```bash
tools/start_control_stack.sh admittance_algorithm:=decoupled
tools/start_control_stack.sh admittance_algorithm:=se3
```

测试结果绘图分析 宿主机执行：
```bash
conda activate sim_env
python tools/analyze_trajectory_tracking.py --show
```

## Offline Contact Manifold Collection

```bash
# 终端 4：记录有效接触样本
tools/record_experiment.sh contact_manifold_collection:=true run_id:=offline_collection_001

# 终端 5：执行确定性分层覆盖的正式采集；发送器按 episode 自动分段
tools/send_trajectory_command.sh trajectory:=spiral_collection_experiment
```

## Experiment

```bash
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3

# 终端4：单次实验；每轮只执行下面一个正式变体

# benchmark （传统柔顺）
tools/start_benchmark.sh bias_set:=camera_conjugated bias_id:=B11
# 单初值Symmetric CMR（论文对比方法）
tools/start_contact_manifold_task.sh experiment_variant:=symmetric_cmr bias_set:=target_matrix bias_id:=B11
# RN-CMR（本文配准方法）
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr bias_set:=target_matrix bias_id:=B11
# WGRA-only：执行相同探测，但只记录RN-CMR候选，不把修正应用到目标
tools/start_contact_manifold_task.sh experiment_variant:=wgra_only bias_set:=target_matrix bias_id:=B11
# RN-CMR + WGRA（本文完整方法；运行时变体名沿用nr_cmr_wgc）
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc bias_set:=target_matrix bias_id:=B11

# 真实相机误差验证：算法与控制参数不变，只切换误差生成模型
tools/start_contact_manifold_task.sh experiment_variant:=symmetric_cmr bias_set:=camera_conjugated bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr bias_set:=camera_conjugated bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=wgra_only bias_set:=camera_conjugated bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc bias_set:=camera_conjugated bias_id:=B11

# 矩阵实验：每条命令对应一个完整 B00--B12 批次
tools/run_target_matrix.sh experiment_variant:=benchmark
tools/run_target_matrix.sh experiment_variant:=nr_cmr
tools/run_target_matrix.sh experiment_variant:=wgra_only
tools/run_target_matrix.sh experiment_variant:=nr_cmr_wgc
# 中断或失败后，从指定工况开始建立一个新的续跑批次
tools/run_target_matrix.sh experiment_variant:=nr_cmr_wgc start_bias:=B07
# 上真机前只检查参数与工况顺序，不启动任何节点
tools/run_target_matrix.sh experiment_variant:=nr_cmr_wgc dry_run:=true
```

实验结果绘图分析 宿主机执行：
```bash
conda activate sim_env
python tools/plot_benchmark_results.py --show
```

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
- [坐标系与符号约定](docs/notation.md)
