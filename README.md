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

hardware/control 会话使用 `/space_assembly/config/...`；sensor、command 和 recorder 会从同一 YAML 加载各自的只读快照。
robot、control 和 experiment 当前使用 schema v2；坐标系、变换方向、twist/wrench
排列及旧数据兼容边界见 [坐标系与符号约定](docs/notation.md)。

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

## benchmark

```bash
# 终端 1：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：启动导纳控制器和 Cartesian planner
tools/start_control_stack.sh admittance_algorithm:=se3

# 终端 4：启动记录器；run_id 建议写入本轮 bias，便于结果追溯
tools/record_trajectory_tracking.sh run_id:=benchmark_B03

# 终端 5：使用固定的目标上方虚拟相机观测，并在相机 Y 轴加入 +4 mm 偏置
tools/send_trajectory_command.sh trajectory:=benchmark bias_id:=B03
```

实验结果绘图分析 宿主机执行：
```bash
conda activate sim_env
python tools/plot_benchmark_results.py --show
```

## Offline Contact Manifold Collection

真机与仿真统一使用物理接口相对位姿
$^{\mathrm F}_{\mathrm M}T$：真机中 female frame id 为 `hole`，male frame id
为 `pig`，控制器仍只接收 `attachment` 轨迹。规划器会在 female/male frame
中生成螺旋，再用固定的 $^{\mathrm A}_{\mathrm M}T$ 换算成控制目标；记录器用
实际 Franka FK 做相反换算并写出
$\lambda_{\mathrm{FM}}=\operatorname{Log}({}^{\mathrm F}_{\mathrm M}T)^\vee$。

```bash
# 终端 4：记录有效接触样本
tools/record_experiment.sh contact_manifold_collection:=true run_id:=offline_collection_001

# 终端 5：执行固定seed随机化的正式采集
tools/send_trajectory_command.sh trajectory:=spiral_collection_experiment
```


## Experiment

首版在线链路保持为一个 C++ 节点和三个运动阶段：

```text
approach -> first contact -> explore -> registration -> insert
```

节点从 `offline_data.csv` 构建六维 KDTree；探索期间只缓存接触状态下去重后的
$^{\mathrm B}_{\mathrm M}T$。配准输出修正后的 $^{\mathrm B}_{\mathrm F}T$，
再按

```text
B_T_A_goal = B_T_F_corrected * F_T_M_goal * inverse(A_T_M)
```

换算成 attachment 绝对目标，并通过现有
`TrajectoryCommand -> cartesian_planner -> ReferenceTrajectory -> admittance/DLS`
链路执行，不直接连接 1 kHz 控制器。

当前流形路径、初始 female 偏差、探索轨迹和修正参数位于
`experiment.yaml/online_contact_manifold`。默认路径指向 2026-07-27 的最新采集；
更换离线流形时只需修改 `manifold_path`，或在启动时覆盖：

```bash
# 已启动 hardware、contact wrench 和 control stack 后执行；启动即开始运动
tools/start_contact_manifold_task.sh

# 临时覆盖流形文件
tools/start_contact_manifold_task.sh \
  manifold_path:=/home/developer/catkin_ws/output/<run>/offline_data.csv
```

`initial_female_offset` 是右乘在示教 $^{\mathrm B}_{\mathrm F}T$ 上的
`[m, m, m, rad, rad, rad]` 初始估计偏差。当前用它做闭环调试；接入视觉后只替换
这个初始位姿来源，流形配准和下游轨迹接口保持不变。运行阶段可查看：

```bash
rostopic echo /space_assembly/estimation/state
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
