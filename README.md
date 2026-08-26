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

# 终端 4：启动记录器；run_id 建议写入本轮 bias，便于结果追溯
tools/record_trajectory_tracking.sh run_id:=benchmark_B11

# 终端 5：发布基本轨迹
tools/send_trajectory_command.sh trajectory:=benchmark bias_id:=B11
```

实验结果绘图分析 宿主机执行：
```bash
conda activate sim_env
python tools/plot_benchmark_results.py --show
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

# 终端4：当前完整方法；local_normal是proposed的默认配准后端
tools/start_contact_manifold_task.sh method:=proposed registration_backend:=local_normal bias_id:=B11

# 只比较配准算法：保持method、bias和轨迹不变，仅切回旧配准后端
tools/start_contact_manifold_task.sh method:=proposed registration_backend:=legacy_hard_1nn bias_id:=B11

# basic任务对照；默认使用旧配准后端，配准后直接柔顺插入
tools/start_contact_manifold_task.sh method:=basic registration_backend:=legacy_hard_1nn bias_id:=B11
```

`method`只决定配准后的任务动作，`registration_backend`只决定数据处理与配准算法：

| 参数 | 取值 | 数据处理/任务动作 |
|---|---|---|
| `registration_backend` | `legacy_hard_1nn` | 原始精确去重；固定60点；单最近邻均值更新 |
| `registration_backend` | `local_normal` | 0.1 mm/0.02°位姿去重；使用全部有效点；局部法向鲁棒LM/SVD |
| `method` | `proposed` | 配准后执行5 s目标轨迹与有界wrench引导 |
| `method` | `basic` | 配准后直接柔顺插入 |

新旧配准的严格消融必须保持`method`、`bias_id`和离线流形不变，只切换
`registration_backend`。输出目录名会包含后端，配准质量点数、法向损失、
Jacobian秩/条件数及计算时间记录在`contact_manifold_reference.csv`中。

在线任务结束或进入`hold/failed`后，同一输出目录还会生成两份与离线
`offline_data.csv`列格式一致的接触点数据：

- `online_spiral_contact_data.csv`：仅包含在线螺旋观测窗口内的有效接触点。
- `online_spiral_plus_followup_contact_data.csv`：包含上述螺旋点以及后续直接插入、
  wrench guide和hold阶段的有效接触点。

两份数据均使用`lambda_fm=Log(^F_M T)`，并按接触源帧和配对机器人位姿去重；
实际点数、1--5 N门控范围及写出阶段记录在
`online_contact_points_metadata.yaml`中。

不启动机器人即可执行一次离线移植检查：

```bash
docker exec -it space_assembly_real_dev bash
source devel/setup.bash
rosrun space_assembly_estimation registration_offline_smoke \
  src/space_assembly_estimation/lib/offline_data.csv
```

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
