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

后三种方法探索后先回撤，再回到与 Compliance 相同的原始视觉先验预对接位姿（沿先验轴上方 `preapproach_z=0.03 m`）。PCF 只修正后续运动目标，不改变共同出发位姿。四种方法到位并确认卸载后，开始统一 **20 秒**计时：名义轨迹用 **5 秒**运动到各自目标；最终轴向接触达到 0.8 N 并持续 0.05 s 后立即启动柔顺／RAC，提前接触即获得更长调整时间；在统一 **第18秒冻结参考，第18–20秒保持**（第5秒启动调整时，调整阶段为13秒）。到第5秒尚未确认接触也进入调整；晚接触、断触均不延长预算。始终未确认接触仍记录两秒保持，但不得记为完成接触对接。`contact_probe` 事件是绘图零点，RMS 使用实际 hold 后完整两秒（允许调度误差）；`direct_insert`／`wrench_guide` 事件记录调整阶段起点，实际确认接触时刻另记（可能晚于调整启动）。

配准估计完整六维目标并执行含 z 的有界修正；捕获保持独立轴向力环和五维 RAC，真机增益为 `[0.03,0.03,3,3,3]`。B11/B12 的目标系物理平移为 `[6,-6,3]`／`[-6,6,-3] mm`，旋转向量仍为 `[2,-2,2]`／`[-2,2,-2]°`；不增加工况。相机参数保持 0.5 m、`[2,-2,0] mm`、XYZ RPY `[1,-1,1.5]°`。

更新后在容器内执行 `catkin build space_assembly_estimation`、`source devel/setup.bash`，再运行 `"$CONTACT_FIELD_PYTHON" tools/check_contact_field_runtime.py`。服务新增六维求解器版本检查，需重启实验进程及终端 3 控制栈；无需重建 Docker 镜像。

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

# 5轮 × 2方法 × 0.75/1.25/1.5倍，共30次；不重复1倍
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
