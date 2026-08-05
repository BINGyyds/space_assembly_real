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
| `space_assembly_control` | 1 kHz `ros_control` 关节位置导纳控制器 |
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
| `config/control.yaml` | 调整传统解耦式或 SE(3) 导纳参数 |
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

### 仿真实际接触轨迹验证

将仿真拟合后的 `female_T_male` 轨迹复制到真机 workspace：

```bash
cp /path/to/space_assembly_sim/output/contact_manifold/offline_trajectory_fitted.csv \
  /home/developer/catkin_ws/src/space_assembly_runtime/data/sim_contact_trajectory.csv
```

`sim_contact_replay_experiment` 与真机螺旋采集 profile 一样，会自动执行预接近、到达
接触面、建立浅接触、回放、退出和回中。回放段默认使用 0.35 幅度并额外放慢 1.5 倍，
在 `hole` 坐标系中应用仿真空间增量，再通过 `robot.yaml/docking_interface` 转成
attachment 参考。发布前会检查接口平移、接口转动和 attachment 平移三个硬阈值，任一
超限都会拒绝整条轨迹。

```bash
# 终端 4：记录期望/实际 attachment、wrench 和接口参考
tools/record_trajectory_tracking.sh

# 终端 5：发送低幅、低速验证轨迹
tools/send_trajectory_command.sh \
  trajectory:=sim_contact_replay_experiment \
  run_id:=sim_contact_replay_001
```

该 profile 可从 Home/当前位置自动转移到目标接口上方，不要求提前手动进入接触；首次
运行仍应保持人员可立即触发急停。拟合 CSV 不可作为普通 attachment 相对 waypoint
发送。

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

# 终端 5：执行固定seed随机化的正式采集；发送器按 episode 自动分段
tools/send_trajectory_command.sh trajectory:=spiral_collection_experiment
```

正式 profile 的 16 个 episode 会逐轮发送，每轮仍是一条完整轨迹。发送器等待
当前轮计划结束后才发布下一轮，避免一次把约 24k 个点送入 `franka_control`；达到
样本目标后记录器发布 cancel，发送器不会继续发送剩余轮次。运行期间不要关闭该
命令终端。

正式离线采集的每个episode先用2 s居中进入`z=-3 mm`浅接触，再执行20 s
两阶段探索：前8 s从中心展开至15 mm与3°/3°/3°，后12 s下降至`z=-5 mm`并
收缩至10 mm与1.5°/1.5°/2°。所有阶段量使用五次曲线连续变化；只记录持续接触且
力范数位于1--5 N的唯一源帧。

## Experiment

```bash
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3

# 终端4：新方法；单目录记录完整任务
tools/start_contact_manifold_task.sh method:=proposed bias_id:=B11

# 论文流程对照分别运行6/8/10 s观测组，并增加20 s完整单轮扩展组，例如：
tools/start_contact_manifold_task.sh method:=paper_10s bias_id:=B11
tools/start_contact_manifold_task.sh method:=paper_20s bias_id:=B11
```

输出目录名为 `experiment_<method>_<Bxx>`。所有方法的接近段都直接复用 benchmark
profile，因此接触前的目标轨迹、Bxx 偏差和控制链一致；在线阶段也共用同一个离线
流形、单次配准器、修正限幅和 `applied_delta.z=0` 约束。

| `method` | 在线观测 | 固定60点选择 | 配准后动作 |
|---|---:|---|---|
| `proposed` | 最长10 s | 6维最远点覆盖 | 5 s修正目标轨迹 + 有界wrench偏移 |
| `paper_6s` | 6 s | 时间均匀降采样 | 修正后直接柔顺插入 |
| `paper_8s` | 8 s | 时间均匀降采样 | 修正后直接柔顺插入 |
| `paper_10s` | 10 s | 时间均匀降采样 | 修正后直接柔顺插入 |
| `paper_20s` | 20 s | 时间均匀降采样 | 修正后直接柔顺插入 |

在线probe均从首次接触的当前位姿连续起步，不重复预接近和接近。它们先用2 s建立
`z=-3 mm`浅接触，再按离线相同的“浅层展开、深层收缩”几何路径探索；
`online_contact_probe`把两阶段压缩为4+6 s，论文流程组与20 s扩展组共用
`paper_contact_probe` 的同一20 s轨迹，分别在6/8/10/20 s接管，避免不同观测时长
改变前段运动；它们固定等待相应时长，`proposed`达到60个唯一点和5 mm/2 deg
覆盖后可提前配准。窗口结束时点数或覆盖不足才进入 `failed`，不会延长探索。
Negi等原文只说明降采样到固定
点数，没有公布在线固定点数，因此这里的60点是本平台公平比较预算，不是原文参数。
此外，当前仓库仍使用自己的单初值配准器并禁止z目标修正，也没有复现论文的法向量、
对称点到面、多初值优化和动态阻抗切换；所以这些组应称为“论文流程对照”，不能称为
算法级忠实复现。

`proposed` 单次配准后，外层用参考male系中的
$F_x,F_y,N_x,N_y,N_z$ 生成横向和姿态参考速度，z轴独立执行5 s五次插入；
$F_z$ 不进入外层。控制器在这一阶段只保留内层z轴导纳，避免相同wrench在
x/y/姿态通道被两层重复消费。最后进入 `hold`。`desired_trajectory.csv` 会切换为
实际在线参考，`contact_manifold_reference.csv` 记录原始/唯一/选中点数、单次配准
修正、方法名和残余wrench。论文流程组的 `trajectory_segments.csv` 还会记录配准后的
`paper_direct_insert` 轨迹。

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
