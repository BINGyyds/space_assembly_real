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

# 终端 4：记录器与轨迹命令必须使用同一个bias_set/Bxx
tools/record_trajectory_tracking.sh run_id:=benchmark_target_matrix_B11 \
  experiment_variant:=benchmark bias_set:=target_matrix bias_id:=B11

# 终端 5：发布基本轨迹
tools/send_trajectory_command.sh trajectory:=benchmark \
  bias_set:=target_matrix bias_id:=B11
```

实验结果绘图分析 宿主机执行：
```bash
conda activate sim_env
python tools/plot_benchmark_results.py --show
```

## Offline Contact Manifold Collection

单轮轨迹与接触支持验收仍使用：

```bash
tools/send_trajectory_command.sh trajectory:=spiral_collection_debug
```

```bash
# 终端 4：记录有效接触样本；主CSV始终表达在示教female真值坐标系中
tools/record_experiment.sh contact_manifold_collection:=true \
  run_id:=offline_stratified_001

# 终端 5：若需要重新采集论文离线流形，执行16轮确定性分层相位探索。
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

# 终端 4：Symmetric CMR（论文配准基线）
tools/start_contact_manifold_task.sh experiment_variant:=symmetric_cmr \
  bias_set:=target_matrix bias_id:=B11

# 终端 4：NR-CMR（本文配准方法）
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr \
  bias_set:=target_matrix bias_id:=B11

# 终端 4：NR-CMR+WGRA（本文完整方法）
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc \
  bias_set:=target_matrix bias_id:=B11

# 真实相机误差验证：算法与控制参数不变，只切换误差生成模型
tools/start_contact_manifold_task.sh experiment_variant:=symmetric_cmr \
  bias_set:=camera_conjugated bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr \
  bias_set:=camera_conjugated bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc \
  bias_set:=camera_conjugated bias_id:=B11
```

`target_matrix`直接在female目标系定义解耦偏差，用于B00--B12主定量比较；
`camera_conjugated`在固定相机系中注入观测偏差，再经相机外参换算到female，允许平移与旋转耦合。

## 论文真机实验清单

下面是用于最终RA-L论文的冻结方案。正式数据开始采集后，不再修改离线流形、
控制参数、接触门限、探索轨迹、配准参数、WGRA增益或成功判据。调参数据与正式
测试数据必须存入不同目录，不能在看到正式结果后继续选参数。

### 0. 正式实验前检查

- [ ] 确认四个公开入口均可运行：`benchmark`、`symmetric_cmr`、`nr_cmr`、
  `nr_cmr_wgc`。
- [ ] 冻结并记录代码commit、四个YAML、离线流形哈希、female真值标定、工具/TCP、
  FT标定、导纳参数和所有配准/WGRA参数。
- [ ] 独立测量真值重复性：至少重复示教或外部测量female/对齐位姿5次，报告位置和
  姿态标准差。真值只用于评价，不进入配准、控制或参数选择。
- [ ] 用非正式pilot数据检查所有方法均能在35 s内结束、记录文件完整、力矩限幅有效；
  pilot数据不得计入论文统计。

### 1. 配准算法的配对比较（必须）

这部分只比较接触流形配准误差，不执行后续捕获。由于所有算法都在探索结束后运行，
每个`工况-重复`只需采集一次公共在线探索数据，再离线回放全部算法，形成严格配对比较。

| 项目 | 冻结设置 |
| --- | --- |
| 偏差 | `target_matrix`的B00--B12 |
| 重复 | 每个工况5次独立重新接近和探索，共65段真机探索 |
| 方法 | Prior、Symmetric CMR (single-start)、NR-CMR |
| 数据边界 | 只用`online_spiral_contact_data.csv`；严禁使用`online_spiral_plus_followup_contact_data.csv` |
| 指标 | $e_{xy}$、$e_R$、$e_N=\max(e_{xy}/0.5\,\mathrm{mm},e_R/0.5^\circ)$、双阈值达标率、计算时间和失败次数 |

这一组用于回答NR-CMR能否在相同探索数据和相同初值下优于原始Symmetric CMR。
B00必须保留，用于量化正确先验下由探索和配准引入的漂移。multi-start及内部求解器
消融仅在仿真中进行，不扩展真机正式入口。

### 2. 端到端主系统比较（必须）

论文主系统固定为四组：

1. `benchmark`：不配准，直接对有偏目标执行相同名义柔顺捕获；
2. `symmetric_cmr`：采用single-start Symmetric CMR后执行名义柔顺捕获；
3. `nr_cmr`：采用NR-CMR后执行名义柔顺捕获；
4. `nr_cmr_wgc`：采用同一NR-CMR结果，并在捕获阶段启用WGRA。

建议先完成紧凑但有正负方向的主集合：B00、B01/B02、B09/B10和B11/B12，每种系统、
每个工况重复5次，共$7\times4\times5=140$次。该集合分别覆盖无偏、横向平移、yaw
和混合偏差；若时间允许，再补齐B03--B08，形成B00--B12全矩阵
（$13\times4\times5=260$次）。每个重复内随机打乱四种系统的执行顺序，但在线探索
轨迹本身仍使用冻结的固定标准轨迹。

| 类别 | 必须报告的指标 |
| --- | --- |
| 配准 | 配准后的$e_p$与$e_R$；`benchmark`记为不适用 |
| 任务 | 最后1 s的$e_p$与$e_R$、双阈值成功数/总数、达到阈值的时间 |
| 接触安全 | 探索与捕获阶段分别报告力峰值、力$p_{95}$、力冲量、力矩峰值和过载次数 |
| 控制状态 | 接触占空比/最长断触、速度或参考修正饱和比例、保护停机及失败原因 |

成功判据在采集前固定为：最后1 s的三维位置误差$e_p\leq0.5$ mm且SO(3)测地姿态
误差$e_R\leq0.5^\circ$，同时没有保护停机或安全限值违规。论文同时报告逐工况
中位数/IQR、汇总成功率及二项置信区间，不能只保留成功试验。

### 3. 相机偏差验证（必须）

完成并冻结`target_matrix`主实验后，保持所有算法和控制参数不变，只把偏差模型切换为
`camera_conjugated`。至少测试B11/B12，每种主系统各5次，共40次。该结果单独成表，
用于证明方法能够处理经相机外参映射后平移与旋转耦合的真实偏差；不得与
`target_matrix`结果合并计算统计量。

### 4. 未见偏差泛化（强烈建议）

正式离线流形只围绕示教对准中心采集，B00--B12不是离线采集中心，因此不存在
逐工况轨迹模板重放。为了验证对离散测试矩阵之外偏差的泛化，仍建议在正式测试前
额外冻结至少一对不属于B00--B12、且未用于调参的安全混合偏差，正负方向各5次。
四个主系统均应运行，共至少40次；偏差须位于已验证的安全捕获域内，并在测试前写入
配置和protocol文件。

### 5. 每日执行与数据验收

每个实验日按以下顺序执行：

1. FT传感器预热、tare和零载噪声记录；
2. 回零并运行一次非正式B00，检查轨迹跟踪、接触门控与过载保护；
3. 按预先生成的随机顺序执行当天正式试验，中途只允许回零和必要冷却；
4. 每次试验后立即检查metadata、在线探索CSV、目标历史、实际位姿和wrench时序是否完整；
5. 若发生硬件异常，只按预先定义的规则标记失败或整块作废，不能仅删除异常曲线；
6. 当天结束后只做盲汇总，不再根据结果修改参数。

最终结果目录至少应能追溯：方法、`bias_set`、`bias_id`、重复编号、时间戳、代码commit、
配置及流形哈希、真实偏差、配准输出、最终误差、接触载荷、安全状态和失败原因。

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
