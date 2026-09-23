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
"$CONTACT_FIELD_PYTHON" tools/check_contact_field_runtime.py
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
| `rac_only` | 有，与完整方法同轨迹 | **不调用配准求解器** | 约束阻尼 RAC，从原始视觉先验开始 |
| `pcf_rac` | 有 | 六维 PCF，单初值、K60 | 约束阻尼 RAC，从 PCF 修正目标开始 |

```bash
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3

# 终端 4：先完成上面的运行环境检查；下面每轮只执行一个变体。

# 单次相机误差验证
tools/run_experiment.sh experiment_variant:=compliance bias_set:=camera_conjugated
tools/run_experiment.sh experiment_variant:=pcf_compliance bias_set:=camera_conjugated
tools/run_experiment.sh experiment_variant:=rac_only bias_set:=camera_conjugated
tools/run_experiment.sh experiment_variant:=pcf_rac bias_set:=camera_conjugated

# 矩阵实验：每条命令对应一个完整 B00--B12 批次。(续跑时在对应矩阵命令后加 start_bias:=B07，会建立新的续跑批次。)
tools/run_target_matrix.sh experiment_variant:=compliance
tools/run_target_matrix.sh experiment_variant:=pcf_compliance
tools/run_target_matrix.sh experiment_variant:=rac_only
tools/run_target_matrix.sh experiment_variant:=pcf_rac

# 只检查参数和工况顺序，不启动节点。
tools/run_target_matrix.sh experiment_variant:=pcf_rac dry_run:=true

```

### 目标来源配对验证（补充实验）

继续使用终端 1–3 的硬件、力传感器和 SE(3) 导纳控制栈。终端 4：

```bash
# 默认 B07、B11、B12；每工况每目标来源 5 次，共 30 次执行。
tools/run_target_pair.sh rounds:=5
# 查看计划和预计时间，不启动 ROS、不创建结果。
tools/run_target_pair.sh rounds:=5 dry_run:=true
# 可选工况和轮数。
tools/run_target_pair.sh rounds:=2 cases:=B07,B11
# 中断后按原目录继续；不覆盖已完成试验。
tools/run_target_pair.sh resume_dir:=/home/developer/catkin_ws/output/test/本次_target_source_pairs
```

此入口比较 **CMR 目标＋同一 RAC** 与 **PCF 目标＋同一 RAC**，不增加第五种正式系统，也不修改现有四系统、增益、偏差、20 秒捕获时序或修正约束。每次都真实执行在线探索，同一组观测和先验同时运行六维 PCF 与审计版 Symmetric CMR（均为单初值、K60）；CMR 使用最近离线位姿及其缓存 PCA 法向、在线 K60 PCA 法向和一致的 SE(3) 群更新，迭代上限 100，PCF 保持 20。CMR 是明确约定的复现，不声称是原作者源码。

每一对的第一条试验从其 PCF 估计构建信息矩阵并冻结；第二条复用同一个数值矩阵及相同增益生成 RAC 阻尼。第一条由 CMR 或 PCF 执行按轮次／工况交替，第二条也保存新观测下的两种估计和 PCF 信息，但不以新信息替换控制阻尼。缓存绑定模型、先验和活动控制／机器人／实验配置，缺失或不匹配即停止。两次真实执行的状态和观测不能完全复制，因此这是按工况、轮次成对的目标来源对照。

输出保留两种原始位姿估计、各自求解时间、实际执行目标、冻结信息来源、阻尼矩阵和全部轨迹。失败、超时或记录不完整会停止后续执行；重试首条保留旧尝试并生成新缓存，续跑第二条必须使用首条已完成的缓存。更新后需要重新编译 catkin 工作空间（本次扩展了 ROS 服务），无需重建 Docker 镜像。


已有 PCF 实验的配准对比可直接回放同一组在线观测（单初值、K60、六自由度、未限幅误差和求解时间）：

```bash
"$CONTACT_FIELD_PYTHON" tools/replay_registration.py --runs output/实际实验目录 --output output/registration_replay.csv
```

`--runs` 可提供多个实验目录；输出不会覆盖已有文件。模型加载和预热不计入求解时间，方法顺序在实验之间交替。批量实验汇总同时记录原始估计和限幅后目标的误差，使用每次记录的 male 接口标定评分。

实验结果绘图分析，宿主机执行：

```bash
conda activate sim_env
python tools/plot_benchmark_results.py --show
```

## 三类重复实验测试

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

# 5轮 × 4方法 × B00–B12，共260次
tools/run_test.sh test:=matrix rounds:=5

# 5轮 × 4方法 × 唯一camera bias，共20次
tools/run_test.sh test:=camera rounds:=5

# 5轮 × 2方法 × 0.75/1.25/1.5/1.75/2倍，共50次；不重复1倍
tools/run_test.sh test:=camera_scale rounds:=5

# 实验中断继续跑实验指令
# 矩阵：从第 3 轮 RAC-only 的 B05 继续
tools/run_test.sh test:=matrix rounds:=5 resume_round:=3 resume_method:=rac_only resume_bias:=B05
# 普通相机：从第 3 轮 PCF+RAC 继续
tools/run_test.sh test:=camera rounds:=5 resume_round:=3 resume_method:=pcf_rac
# 倍率相机：从第 3 轮、1.5 倍的 PCF+RAC 继续
tools/run_test.sh test:=camera_scale rounds:=5 resume_round:=3 resume_scale:=1.5 resume_method:=pcf_rac

# 只预览，不启动ROS实验、不创建数据目录
tools/run_test.sh test:=camera_scale rounds:=5 dry_run:=true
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
