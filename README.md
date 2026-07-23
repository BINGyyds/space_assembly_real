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
| `space_assembly_sensor` | HPS74B 驱动、FT 标定和接触力补偿 |
| `space_assembly_runtime` | 规划、命令、记录和 libfranka 独立工具 |
| `space_assembly_bringup` | 4 个 YAML 和 6 个 launch 入口 |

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
sudo chmod 666 /dev/ttyUSB0
tools/start_hardware.sh
tools/start_ft_contact_publisher.sh
```

偏差较大时，停止其他进程并执行一次性标定：

```bash
tools/calibrate_ft_joint_poses.sh
```

## Startup

* 控制器调试

```bash
# 终端 1：启动foxglove
tools/start_foxglove.sh

# 终端 2：启动 franka_control、设置末端负载并发布硬件 ready
tools/start_hardware.sh

# 终端 3：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 4：启动导纳控制器和 Cartesian planner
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

* benchmark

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

`bias_id` 省略时使用 `experiment.yaml/benchmark/default_bias_id`，当前为零偏置`B00`。
固定虚拟观测位姿与 `B00`～`B12` 偏置组统一配置在`experiment.yaml/benchmark`。
benchmark 不再手写两个 waypoint：planner 从本轮 bias 后的估计目标自动
生成世界 `+z` 上方 0.10 m 的预接近点。当前 TCP 到预接近点用 30 s、
预接近点到估计目标用 10 s，两段均为笛卡尔五次轨迹，并统一经过导纳、
DLS 和关节参考积分后下发。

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

真机不独立测量物理 female 位姿，而把示教对准状态下的 male frame 定义为
`hole`，因此对准状态恒有 $^{\mathrm F}_{\mathrm M}T=I$。仿真原始 site 坐标
先用模型中读出的对准 $^{\mathrm F}_{\mathrm M}T^\star$ 规范化，再生成同一
坐标约定下的离线数据。`H_T_P` 与 `xi_*` 只作为参考仓库和历史 CSV 的兼容名称。

当前 `robot.yaml/docking_interface/position_attachment_male` 有意保留为空。测量并填入
三元素米制平移前，两个 `spiral_collection_*` profile 和正式流形记录都会明确拒绝启动，
普通 benchmark、circle 和实验时序记录不受影响。

外参补齐后的正式采集命令为：

```bash
# 终端 4：0.01 s 周期记录 stage1/stage2 内的有效接触样本
tools/record_experiment.sh \
  contact_manifold_collection:=true run_id:=offline_collection_001

# 终端 5：先执行单episode保守调试
tools/send_trajectory_command.sh trajectory:=spiral_collection_debug

# 调试通过后执行5个确定性相位episode的正式采集
tools/send_trajectory_command.sh trajectory:=spiral_collection_experiment
```

每轮输出只包含 `robot_timeseries.csv`、仿真兼容的 `offline_data.csv` 和
`metadata.yaml`。`offline_data.csv` 只采集两个螺旋profile每个episode的stage1/stage2
内接触力绝对范数处于 `[1.0, 3.0] N` 的有效接触样本，列固定为
`index,xi_x,xi_y,xi_z,xi_rx,xi_ry,xi_rz`，不做位姿去重，也不再把 rising edge
插值点作为流形主数据。

两个profile都先经过H系100 mm预接近点到达10 mm采样锚点。每个episode结束后
先保持末端XY/姿态沿H系+z退出到10 mm，再在该高度回中并稳定1 s；恢复段不写入
`offline_data.csv`。调试版为42 s/8401点/1个episode，正式版为110 s/22001点/5个episode。
命令结束后保持在10 mm采样锚点，不自动返回Home。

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
