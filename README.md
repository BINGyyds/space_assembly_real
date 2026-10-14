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
| `space_assembly_estimation` | PCF/CMR 配准服务、RAC 参考修正和在线任务调度 |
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
(cd build/space_assembly_estimation && ctest --output-on-failure)
```

## PCF/CMR Backend

配准服务 `contact_field_k60` 默认由 C++ 节点 `contact_field_node` 提供：PCF 配准（`register_pose`）、RAC-only 的先验缓存（`cache_prior`）、共享矩阵中的对称 CMR（`register_cmr`）和施加目标处的信息矩阵（`EvaluateCaptureAnchor`）。服务接口、请求校验、共享探测文件和冻结模型（`lib/contact_field_runtime/`，启动时校验 sha256 并与 `lib/offline_data.csv` 逐点比对）与原 Python worker 相同。

原 Python worker 暂时保留作备用：`contact_field_backend:=python`，或在容器中设置 `CONTACT_FIELD_BACKEND=python`；此时还需 `"$CONTACT_FIELD_PYTHON" tools/check_contact_field_runtime.py` 检查其运行环境。

`contact_field_replay` 不依赖 ROS，用 Data 仓库格式的冻结输入回放 PCF、CMR 和 PCF 估计处的信息矩阵：

```bash
devel/lib/space_assembly_estimation/contact_field_replay \
  src/space_assembly_estimation/lib/contact_field_runtime \
  /path/to/PCF-Compliant-Docking-Data/registration/data/hardware/inputs.npz output/replay.json
```

在论文 60 组真机冻结输入上，C++ 与 Python 实现的 PCF、CMR 估计相差不超过 1.5e-11 mm / 1.3e-11°，信息矩阵相对差不超过 1e-11，迭代次数全部相同；单次 PCF 求解约 0.25 s（Python 约 2.4 s）。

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
| `cmr_rac`（共享矩阵） | 复用同组探索 | 六维 Symmetric CMR，单初值、K60 | 同一 RAC 规则，从 CMR 修正目标开始 |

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

## Reset Home

```bash
# 先停止 controller 和 franka_control，再独占 FCI 回位
tools/reset_home.sh
```

## Tools

日常入口是 `tools/` 下的 shell 脚本；Python 脚本由它们调用，或在宿主机上做离线分析。

| 类别 | 文件 | 用途 |
| --- | --- | --- |
| 硬件与控制栈 | `start_hardware.sh`、`start_ft_contact_publisher.sh`、`start_control_stack.sh`、`start_foxglove.sh`、`reset_home.sh`、`calibrate_ft_joint_poses.sh` | 启动 franka_control、FT 补偿、导纳控制器与可视化；回位；FT 标定 |
| 轨迹测试 | `send_trajectory_command.sh`、`record_trajectory_tracking.sh`、`analyze_trajectory_tracking.py`、`plot_benchmark_results.py` | 发布测试轨迹、记录并分析跟踪误差 |
| 离线采集 | `run_offline_collection.sh` → `run_offline_collection.py`；`summarize_contact_collection.py` | 采集离线接触流形并检查采集质量 |
| 论文实验 | `run_test.sh` → `run_target_matrix.py` → `run_shared_matrix.py`；`run_experiment.sh`、`run_target_matrix.sh`、`record_experiment.sh` | 目标矩阵、相机先验与倍率实验的编排、续跑和单次调试 |
| 离线回放与指标 | `replay_registration.py`、`interface_metrics.py` | 用保存的真机观测回放 PCF/CMR 配准；接口原点误差（`interface_metrics.py` 也被实验编排调用） |
| 运行环境检查 | `check_contact_field_runtime.py` | 只读检查 PCF 运行环境与冻结模型 |
| 开发 | `dev/merge_compile_commands.py` | 合并各 package 的 `compile_commands.json` |

## Configuration Names

部分配置键和 frame id 沿用早期命名，与论文术语的对应关系如下：

| 配置 / 代码中的名称 | 论文中的名称 |
| --- | --- |
| `contact_field_k60`（`contact_field_node`；备用 `scripts/contact_field_worker.py`） | PCF 配准与 CMR 基线；求解参数随冻结模型固定 |
| `online_contact_manifold/common` 中 `minimum_registration_observations`、`dedup_*` | 配准观测门控（点数、位姿变化去重） |
| `online_contact_manifold/wrench_guided` | RAC（有界参考修正）参数 |
| `pig` / `hole` | male / female 接口坐标系 |
| `bias_sets/target_matrix`（B01–B12） | Table I 目标偏差；B00 仅用于零偏差调试 |
| `bias_sets/camera_conjugated` | 相机系先验误差（Fig. 7） |
| `test:=camera_scale` | 先验误差倍率实验（Table VI） |

## Tests

不需要 ROS 或机器人的单元测试（ROS 相关用例会自动跳过）：

```bash
python3 -m unittest discover -s tools/tests -t tools/tests
python3 -m unittest src/space_assembly_estimation/tests/contact_field_runtime/test_sixdof.py
```

C++ 测试用 CTest 注册，`catkin build` 后在 `build/space_assembly_estimation` 中运行 `ctest --output-on-failure`（`catkin test` 不统计这些用例）。

## Documentation

- [架构总览](docs/architecture.md)
- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [Remote SSH 与 Dev Container](docs/remote_ssh_devcontainer.md)
- [坐标系与符号约定](docs/notation.md)
- [2026-09 真机问题记录（历史）](docs/archive/2026-09_hardware_issue_log.md)

## Paper Data

论文真机结果采用 19,843 点离线模型（`src/space_assembly_estimation/lib/`）和五个采集轮次：
目标矩阵 B01–B12 × 5 轮 × 5 种方法（300 次）、相机系先验误差 4 种方法 × 5 次，以及先验误差倍率实验。
论文统计、图表与来源统一保存在 Data 仓库（PCF-Compliant-Docking-Data），本仓库 `output/` 下的原始记录不直接进入论文。

目标矩阵默认从 B01 开始；零偏差调试需显式给出 `start_bias:=B00`。已有共享批次按保存的计划续跑，不修改原始工况。
