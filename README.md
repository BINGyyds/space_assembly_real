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

先检查补偿后的读数：

```bash
# 终端 1：启动foxglove
tools/start_foxglove.sh

# 终端 2：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 3：打开串口并发布标定补偿后的 attachment wrench
sudo chmod 666 /dev/ttyUSB0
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

阻抗 A/B 测试时只替换终端 3 的启动命令，其余采集和 Experiment 流程不变：

```bash
tools/start_control_stack.sh control_mode:=impedance
```

不传 `control_mode` 时仍默认使用导纳；停止控制栈后按原命令重启即可回退。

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

## benchmark

```bash
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3

# 终端 4：记录器与轨迹命令必须使用同一个bias_set/Bxx
tools/record_trajectory_tracking.sh run_id:=benchmark_target_matrix_B11 \
  experiment_variant:=benchmark bias_set:=target_matrix bias_id:=B11

# 终端 5：发布基本轨迹
tools/send_trajectory_command.sh trajectory:=benchmark \
  bias_set:=target_matrix bias_id:=B11
```

实验结果绘图分析 宿主机执行：
```bash
conda activate sim_env
python tools/plot_benchmark_results.py --show
```

## Offline Contact Manifold Collection

```bash
tools/send_trajectory_command.sh trajectory:=spiral_collection_debug
```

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

# 终端4：论文主矩阵；每轮只执行下面一个正式变体
tools/start_contact_manifold_task.sh experiment_variant:=hard_nn_cmr \
  bias_set:=target_matrix bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr \
  bias_set:=target_matrix bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc \
  bias_set:=target_matrix bias_id:=B11

# 真实相机误差验证：算法与控制参数不变，只切换误差生成模型
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc \
  bias_set:=camera_conjugated bias_id:=B11
```

# 终端 4：记录器与轨迹命令必须使用同一个bias_set/Bxx
tools/record_trajectory_tracking.sh run_id:=benchmark_target_matrix_B11 \
  experiment_variant:=benchmark bias_set:=target_matrix bias_id:=B11

# 终端 5：发布基本轨迹
tools/send_trajectory_command.sh trajectory:=benchmark \
  bias_set:=target_matrix bias_id:=B11
```


tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr \
  bias_set:=camera_conjugated bias_id:=B11

`target_matrix`直接在female目标系定义解耦偏差，用于B00--B12主定量比较；
`camera_conjugated`在固定相机系中注入观测偏差，再经相机外参换算到female，允许
平移与旋转耦合。两套结果必须分别统计。输出目录自动包含
`<experiment_variant>_<bias_set>_<Bxx>`，metadata同时保存`bias_set`与`bias_id`。

当前调试阶段每轮只保留可直接用于配准回放、WGC与最终误差分析的数据：

- `actual_trajectory.csv` / `desired_trajectory.csv`：实际与期望位姿，跟踪误差由二者重算；
- `contact_wrench.csv`：接触wrench与捕获时序；
- `task_events.csv`：任务阶段和配准结果的变化事件；
- `online_spiral_contact_data.csv`：在线探索原始有效点；
- `online_spiral_plus_followup_contact_data.csv`：探索与后续捕获的全部有效点；
- `registration_used_observations.csv`：优化器实际使用的点；
- `metadata.yaml`、`online_contact_points_metadata.yaml`、`aligned_attachment_pose.csv`
  和 `trajectory_segments.csv`：实验设置、点数、真值与阶段索引。

不再重复写入可推导的 `tracking_error.csv`、当前问题无关的
`joint_state_torque.csv`，也不再生成重复的raw/processed/selected三份配准点集。

## Reset Home

```bash
# 先停止 controller 和 franka_control，再独占 FCI 回位
tools/reset_home.sh
```

## Documentation

- [论文总计划](docs/paper_plan.md)
- [Residual-wrench SE(3) 参考修正方法](docs/transverse_wrench_guided_se3_reference_method.md)
- [论文图表计划](docs/figure_plan.md)
- [架构总览](docs/architecture.md)
- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [Remote SSH 与 Dev Container](docs/remote_ssh_devcontainer.md)
- [坐标系与符号约定](docs/notation.md)
