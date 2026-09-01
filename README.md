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

# 终端 4：记录器与轨迹命令必须使用同一个Bxx
tools/record_trajectory_tracking.sh run_id:=benchmark_B11 \
  experiment_variant:=benchmark bias_id:=B11

# 终端 5：发布基本轨迹
tools/send_trajectory_command.sh trajectory:=benchmark bias_id:=B11
```

实验结果绘图分析 宿主机执行：
```bash
conda activate sim_env
python tools/plot_benchmark_results.py --show
```

## Offline Contact Manifold Collection

离线正式采集与在线 `online_contact_probe` 共用有界轴向接触支持。它读取25 Hz
检测链发布的 `ContactState`，只在“接触建立+螺旋探索”轨迹点生效：首次可靠接触前
不主动下压，低于弱接触阈值并持续50 ms后以0.10 mm/s补入，恢复到1.2 N并持续
100 ms后保持当前偏移；超过3.5 N并持续30 ms后以0.20 mm/s卸载。补入/卸载累计
分别限制为1.0/0.5 mm，`ContactState`超过100 ms未更新时冻结积分。达到5 N时继续
有界卸载并输出节流警告，但不再由控制器取消当前探索；离线CSV仍拒绝大于5 N的样本。
该策略用于减少断触，不是严格的2 N目标力控制，原有1--5 N样本门控不变。

`control.yaml`同时将共同导纳的z向刚度由100提高到300 N/m、z向wrench死区由
0.5提高到0.8 N，以减小接触时平衡点被动后退。正式重采离线流形前，建议先运行
单轮调试轨迹确认坐标方向和限幅：

```bash
tools/send_trajectory_command.sh trajectory:=spiral_collection_debug
```

验收时重点看断触占比、最长连续断触、5 N超限次数和补偿是否在撤离段关闭；不要以
“是否严格保持2 N”作为验收标准。确认后再执行正式16轮采集。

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

# 终端4：每轮只执行下面一个正式变体
tools/start_contact_manifold_task.sh experiment_variant:=hard_nn_cmr bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc bias_id:=B11
```

论文使用四组递进实验。Benchmark按上一节的独立命令运行；三个CMR变体由
`experiment_variant`唯一确定，正式入口不再允许自由组合配准器和后续策略：

| 实验组 | 配准 | 配准后动作 |
|---|---|---|
| Benchmark | 无 | 直接柔顺对接 |
| `hard_nn_cmr` | 覆盖采样60点；Hard-1NN均值更新 | 10 s接触捕获+轴向力保持 |
| `nr_cmr` | 位姿去重后的全部有效点；NR-CMR | 10 s接触捕获+轴向力保持 |
| `nr_cmr_wgc` | 与`nr_cmr`相同的NR-CMR | 10 s接触捕获+轴向力保持+WGC |

三个CMR变体严格共用离线流形、Bxx偏差、接近轨迹、20 s在线探索、1--5 N
样本门控、覆盖要求、修正限幅和10 s后续动作时长。`hard_nn_cmr`与`nr_cmr`
用于比较完整配准后端；`nr_cmr`与`nr_cmr_wgc`用于比较完整WGC策略的任务增益。
Hard-NN的覆盖采样规则固定在后端内，不会随后续策略改变。

20 s观测窗结束时，三种CMR系统均冻结配准输入，并在统一的7 s回撤、回中与稳定段
内后台求解；该7 s从观测窗结束时绝对计时，恢复段结束且机器人状态足够新后，才启动
10 s后续动作。WGC的名义进度由墙钟时间驱动，wrench只积分有界偏移；配准计算耗时或
短暂wrench丢帧因此不会改变各方法的后续起点和名义动作时长。

三个CMR变体的最终10 s均先按名义轨迹寻找接触；attachment轴向压缩力达到
`0.8 N`并持续50 ms后冻结名义z，再从捕获瞬间的实测力用2 s渐进过渡到
`Fz=-2.0 N`，随后继续闭环保持至少5 s。接触前轴向力积分关闭；接触后的轴向参考速度限制为0.5 mm/s、累计
偏移限制为2 mm，最终阶段总力达到5 N时停止在线参考。`nr_cmr_wgc`只在此共同轴向
基线之上增加XY与姿态wrench引导。

这里的WGC策略包含外层参考修正及与内层导纳的互补通道分配；因此第3--4组是模块级
系统消融，不应表述成“只改变一个增益”。两组使用相同的NR-CMR采样与配准配置。

输出目录分别为`<timestamp>_hard_nn_cmr_B11`、`<timestamp>_nr_cmr_B11`和
`<timestamp>_nr_cmr_wgc_B11`。配准点数、法向损失、Jacobian秩/条件数及计算
时间记录在`contact_manifold_reference.csv`中；其`experiment_variant`列应与目录名一致。

在线任务结束或进入`hold/failed`后，同一输出目录还会生成两份与离线
`offline_data.csv`列格式一致的接触点数据：

- `online_spiral_contact_data.csv`：仅包含在线螺旋观测窗口内的有效接触点。
- `online_spiral_plus_followup_contact_data.csv`：包含上述螺旋点以及统一恢复/配准段、
  本变体实际执行的direct insert或wrench guide与hold阶段有效接触点。

两份数据均使用`lambda_fm=Log(^F_M T)`，并按接触源帧和配对机器人位姿去重；
实际点数、1--5 N门控范围及写出阶段记录在
`online_contact_points_metadata.yaml`中。

为精确复算当次配准，另保存三份同为7列的输入快照：

- `registration_raw_observations.csv`：20 s观测窗冻结时的原始配准输入；
- `registration_processed_observations.csv`：后端预处理后的输入；
- `registration_selected_observations.csv`：实际交给求解器的数据。

配准算法对比应使用这三份快照，不应使用包含后续动作接触的
`online_spiral_plus_followup_contact_data.csv`。新消息字段会改变ROS1消息MD5，因此拉取
本版本后必须完整重编译并重启所有发布/订阅节点，不能与旧二进制混用。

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
