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
| `space_assembly_estimation` | PCF/CMR 配准、RAC 参考修正和在线任务调度 |
| `space_assembly_sensor` | HPS74B 驱动、FT 标定和接触力补偿 |
| `space_assembly_runtime` | 规划、命令、记录和 libfranka 独立工具 |
| `space_assembly_bringup` | 4 个 YAML、各接口配置和 7 个 launch 入口 |

实时控制只位于 `space_assembly_control`。规划、记录、传感器处理和维护工具均在非实时进程中；正常控制时只有官方 `franka_control` 占用 FCI。

## Configuration

日常实验维护以下配置：

| 文件 | 需要修改的场景 |
| --- | --- |
| `config/robot.yaml` | 机器人、TCP 或传感器安装发生变化 |
| `config/control.yaml` | 调整导纳或直接力矩阻抗参数 |
| `config/experiment.yaml` | 修改轨迹、接触判定、滤波或记录参数 |
| `config/maintenance.yaml` | 修改回位或 FT 标定流程 |
| `config/interfaces/<接口>/` | 换接口：公件安装外参、末端负载、示教目标、偏差工况和探索形状 |

当前接口由 `.env` 中的 `SPACE_ASSEMBLY_INTERFACE` 选择（默认 `lotus`），各 launch 先加载基础 YAML，再叠加该接口目录下的同名文件。换零件后修改 `.env`，执行 `docker compose up -d --force-recreate`，并重新做 FT 标定。

## Build

首次创建 `.env` 并确认机器人地址；已有文件保持原配置。然后构建镜像、创建容器：

```bash
cp -n .env.example .env
docker compose build
docker compose up -d --force-recreate
```

```bash
docker exec -it space_assembly_real_dev bash
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin build
source devel/setup.bash
```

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
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3

# 终端 4：一条命令完成记录器就绪、分轮采集轨迹和结束收尾
tools/run_offline_collection.sh --run-id offline_collection_001
```

## Experiment

| 变体 | 接触后的探索 | 位姿配准 | 捕获方法与目标 |
| --- | --- | --- | --- |
| `compliance` | 无 | 无 | 公共轴向柔顺捕获，保持视觉先验 |
| `pcf_compliance` | 有 | 六维 PCF，单初值、K60 | 公共轴向柔顺捕获，采用 PCF 修正目标 |
| `rac_only` | 有 | **不调用配准求解器** | 约束阻尼 RAC，从原始视觉先验开始 |
| `pcf_rac` | 有 | 六维 PCF，单初值、K60 | 约束阻尼 RAC，从 PCF 修正目标开始 |
| `cmr_rac` | 有 | 六维 Symmetric CMR，单初值、K60 | 同一 RAC 规则，从 CMR 修正目标开始 |
| `registration` | 有，从示教目标的部分插入深度开始 | 不求解，只记录观测；PCF 与 CMR 在仿真仓库离线回放 | 无捕获，退回预接近点（用于六边形、十字接口） |

```bash
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3

# 终端 4：在控制与传感器终端已启动的条件下，每次执行下面一条命令：
# `test`: matrix/camera/camera_scale;
# `rounds` ：1–5;

# 5轮 × 5方法 × B01–B12，共300次捕获；每轮每bias共享一次探索，共60段
tools/run_test.sh test:=matrix rounds:=5

# 5轮 × 4方法 × 唯一camera bias，共20次
tools/run_test.sh test:=camera rounds:=5

# 5轮 × 2方法 × 0.75/1.25/1.5/1.75/2倍，共50次；不重复1倍
tools/run_test.sh test:=camera_scale rounds:=5

# 实验中断继续跑实验指令
# 矩阵：自动恢复原计划的未完成步骤，复用已采集的同组观测
tools/run_test.sh test:=matrix resume_dir:=/home/developer/catkin_ws/output/test/本次_shared_matrix
# 普通相机：从第 3 轮 PCF+RAC 继续
tools/run_test.sh test:=camera rounds:=5 resume_round:=3 resume_method:=pcf_rac
# 倍率相机：从第 3 轮、1.5 倍的 PCF+RAC 继续
tools/run_test.sh test:=camera_scale rounds:=5 resume_round:=3 resume_scale:=1.5 resume_method:=pcf_rac

# 只预览，不启动ROS实验、不创建数据目录
tools/run_test.sh test:=camera_scale rounds:=5 dry_run:=true
```

### 单次调试与结果绘图

单次实验使用 `run_experiment.sh`，例如：

```bash
tools/run_experiment.sh experiment_variant:=pcf_rac bias_set:=camera_conjugated
```

宿主机绘图：

```bash
conda activate sim_env
python tools/plot_benchmark_results.py --show
```

### 六边形与十字接口

与仿真同流程：离线采集建模，在线从部分插入（六边形 8 mm、十字 18 mm）探索并记录观测，PCF 与 CMR 的配准在仿真仓库按论文 Table II 的协议离线回放。离线的分组、深度轮换和逐段随机量，在线试验的编号、种子和探索参数，都与仿真相同，见 `config/interfaces/{hexagonal,cross}/experiment.yaml` 的 `offline_collection` 和 `registration_trials`。

```bash
# 1. 装件：.env 设 SPACE_ASSEMBLY_INTERFACE 并重建容器；在 interfaces/<接口>/robot.yaml 填实测的
#    position_attachment_male（公件坐标系与仿真 male_frame 一致：插接端面中心，+z 指向退出方向），再做 FT 标定。
# 2. 公母件插合到位后示教目标（硬件层已启动）：
tools/record_aligned_pose.sh --write
# 3. 启动硬件、FT 和控制栈三个终端后先跑 pilot（12/6/6 段），按每段样本数确定正式段数：
tools/run_offline_collection.sh --stage pilot --group train
tools/run_offline_collection.sh --stage pilot --group calibration
tools/run_offline_collection.sh --stage pilot --group validation
python3 tools/summarize_contact_collection.py output/runs/<记录目录>
# 4. 正式离线采集，段数默认取仿真（--episodes 可改）；中断后从 --start 续采（6 的倍数，即深度轮换周期）：
tools/run_offline_collection.sh --group train
tools/run_offline_collection.sh --group calibration
tools/run_offline_collection.sh --group validation
# 5. 在线探索：按仿真清单逐次探索并记录观测，失败即停；续跑用 resume_dir：
tools/run_test.sh test:=registration
tools/run_test.sh test:=registration resume_dir:=/home/developer/catkin_ws/output/test/<批次>
```

离线记录在宿主机 `output/runs/`，在线批次在 `output/test/`。建模与回放见仿真仓库 README 的“真机数据”一节。采集时间较长，组与组之间宜重新做一次 FT 标定。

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
