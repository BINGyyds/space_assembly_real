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
| `pcf_compliance` | 有 | 六维 PCF，K60，8 初值（与 CMR 相同）；保留先验初值的估计，除非另一初值把损失至少减半 | 公共轴向柔顺捕获，采用 PCF 修正目标 |
| `rac_only` | 有 | **不调用配准求解器** | 约束阻尼 RAC，从原始视觉先验开始 |
| `pcf_rac` | 有 | 同 `pcf_compliance` | 约束阻尼 RAC，从 PCF 修正目标开始 |
| `cmr_rac` | 有 | 六维 Symmetric CMR，8 初值（先验 + 7 个固定右乘扰动），SE(3) 均值 | 同一 RAC 规则，从 CMR 修正目标开始；只在共享探索中运行 |
| `registration` | 有，以示教目标为中心 | 同一组观测分别求解 PCF 与 CMR | 无捕获，退回预接近点（用于六边形、十字接口） |

三类测试都按“探索块”共享探索：矩阵每轮每个 bias 一块，相机每轮一块，倍率每轮每个倍率一块。Compliance 不探索；其余方法中第一个只做探索与配准，之后各方法复用同一段观测各自配准并捕获，每次捕获都回到共同预对接位姿。PCF 与 CMR 的 7 个扰动按块名从 `config/interfaces/<接口>/start_perturbations.json` 读取（矩阵块与 Data 中 Fig. 8 的初值一致），记录中保存实际使用的 8 个初值；PCF 还保存 8 个最终损失和采用的初值序号。默认模型为 `lib/contact_field_models/<接口>/`，莲花瓣即论文的 50k 场，不再需要手动指定 `contact_field_model_root`。

```bash
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3

# 终端 4：在控制与传感器终端已启动的条件下，每次执行下面一条命令：
# `test`: matrix/camera/camera_scale；`rounds`：1–5；`methods` 可改方法列表（逗号分隔）

# 矩阵：5轮 × B01–B12，每块一段共享探索（60段）+ 5方法捕获（300次）
tools/run_test.sh test:=matrix rounds:=5 short_preparation:=true inter_trial_delay:=0.5

# 相机：5轮，每轮一段共享探索 + Compliance、PCF+Comp.、RAC only、PCF+RAC 捕获（20次）
tools/run_test.sh test:=camera rounds:=5 short_preparation:=true

# 倍率：5轮 × 0.75/1.25/1.5/1.75/2倍，每块一段共享探索 + RAC only、PCF+RAC（50次）；1倍取自相机测试
tools/run_test.sh test:=camera_scale rounds:=5 short_preparation:=true

# 只补跑某些方法、复用已有探索块（文件名为块名，如 r01_B01.json），例如矩阵的 CMR+RAC：
tools/run_test.sh test:=matrix rounds:=5 methods:=cmr_rac probe_dir:=/path/to/probes short_preparation:=true
# 已有探索块的先验必须与当前示教目标一致；示教目标变化后先用 tools/reexpress_probes.py 变换到新示教目标

# 中断后继续：原计划、顺序和参数从目录恢复
tools/run_test.sh test:=matrix resume_dir:=/home/developer/catkin_ws/output/test/本次_shared_camera

# 只预览，不启动ROS实验、不创建数据目录
tools/run_test.sh test:=camera_scale rounds:=5 dry_run:=true
```

指定单个 `experiment_variant` 时仍按旧方式逐方法独立探索，仅用于调试；PCF、CMR 方法的初值按探索块给定，只在共享探索中运行。

### 单次调试与结果绘图

单次实验使用 `run_experiment.sh`；PCF、CMR 方法需指定初值所用的探索块名，例如：

```bash
tools/run_experiment.sh experiment_variant:=pcf_rac bias_set:=camera_conjugated start_perturbation_key:=camera_r01_x1
```

宿主机绘图：

```bash
conda activate sim_env
python tools/plot_benchmark_results.py --show
```

### 六边形与十字接口的配准对比

两种接口只比较 PCF 与 CMR 配准：从示教目标沿轴退到部分插入深度（六边形 8 mm、十字 18 mm）开始探索，先验偏差只进入求解器，协议与参数继承仿真（`config/interfaces/{hexagonal,cross}/`）。

```bash
# 1. 装上零件：.env 中设置 SPACE_ASSEMBLY_INTERFACE 并重建容器；在 interfaces/<接口>/robot.yaml
#    填入实测安装外参和负载（未填时硬件层拒绝启动），然后重新做 FT 标定。
# 2. 零件对准后示教目标（硬件层已启动）：
tools/record_aligned_pose.sh --write
# 3. 离线采集，按 episode_depths 轮换深度；建模后放入 lib/contact_field_models/<接口>/：
tools/run_offline_collection.sh --run-id hexagonal_offline_001
# 4. 在线纯采集：无需配准模型，每轮探索并回撤，不执行 PCF/CMR 或捕获对接。
#    观测供后续离线配准；点数和质量警告汇总在 registration_summary.csv。
tools/run_test.sh test:=registration rounds:=5
tools/run_test.sh test:=registration resume_dir:=/home/developer/catkin_ws/output/test/本次_registration_hexagonal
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
