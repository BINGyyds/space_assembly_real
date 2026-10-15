# 调试与排障

真机调试按硬件通信、负载就绪、FT contact wrench、导纳控制器、轨迹和记录的顺序进行。以下命令应在工控机现场终端或容器中执行。

## 1. FCI 与硬件就绪

```bash
echo_robot_state "$ROBOT_IP"
print_joint_poses "$ROBOT_IP"
tools/start_hardware.sh
```

检查状态和控制器管理服务：

```bash
rostopic echo -n1 /franka_state_controller/franka_states
rosservice call /controller_manager/list_controllers
rosservice call /space_assembly/hardware/safety_status "{}"
```

hardware-ready service 不存在或 `ready=false` 时，检查当前接口 `interfaces/<接口>/robot.yaml` 的 `franka_load`、Franka load service 日志，以及返回的 `robot_profile_id` 是否与 `robot.yaml/profile_name` 一致。仓库不会覆盖 Franka 当前的原生 collision/reflex 设置。

## 2. 配置快照

```bash
rosparam get /space_assembly/config/robot
rosparam get /space_assembly/config/control
rosparam get /space_assembly/config/experiment
rosparam get /space_assembly/config/maintenance
rosparam get /space_assembly/sensor_config
rosparam get /space_assembly/command_config
rosparam get /space_assembly/recording_config
```

hardware 加载全局 robot，control 加载全局 control/experiment；sensor、command 和 recorder 使用独立只读快照。配置变化后应重启对应进程，不要用运行中的手工 `rosparam load` 掩盖问题。

## 3. 导纳控制器

先启动补偿后的 contact wrench，再选择一种导纳算法：

```bash
tools/start_ft_contact_publisher.sh
tools/start_control_stack.sh admittance_algorithm:=decoupled
tools/start_control_stack.sh admittance_algorithm:=se3
```

两条控制命令不可同时运行。算法参数只在启动时解析，切换时停止并重新加载 controller。

控制器加载失败时依次检查：

1. 插件是否可见：`rospack plugins --attrib=plugin controller_interface | grep space_assembly_control`。
2. `robot.yaml` 的 joint、TCP 和机器人身份是否完整。
3. `control.yaml/admittance` 是否通过严格 schema 校验。
4. hardware-ready 返回的机器人身份是否一致。
5. contact wrench 的 `header.frame_id` 是否等于业务 TCP frame。

仅排查 PositionJointInterface 与 FCI 实时链时：

```bash
roslaunch space_assembly_bringup control.launch \
  admittance_joint_hold_only:=true start_planner:=false
```

此模式只重复下发启动时的 `q_d`，不运行轨迹、导纳或 IK，也不要再发送轨迹命令。若它仍触发 `communication_constraints_violation`，优先检查 Release 编译、PREEMPT_RT、实时线程权限、CPU 调频和 FCI 网卡。

## 4. 轨迹链路

```bash
tools/send_trajectory_command.sh trajectory:=circle_test
```

逐段检查：

```bash
rostopic echo -n1 /space_assembly/planner/command
rostopic echo -n1 /space_assembly/planner/status
rostopic echo -n1 /space_assembly/control/trajectory
```

控制器日志应出现 `received trajectory`。命令未执行时检查 trajectory id、base frame、时间戳、点时间是否严格递增，以及轨迹首点与当前 TCP pose/twist 是否通过连续性检查。

导纳首次轨迹验证使用无接触、小幅慢速 profile：

```bash
tools/record_trajectory_tracking.sh run_id:=circle_test
tools/send_trajectory_command.sh trajectory:=circle_test \
  run_id:=circle_test
```

正式实验使用 [README](../README.md#experiment) 中的 `run_test.sh` 三类入口；单次调试使用 `run_experiment.sh`。这些入口同时启动记录器，不要再单独启动轨迹记录。矩阵采用五方法共享探索；相机和倍率测试分别采用四方法和两方法。

实验中止时先检查本次目录的任务事件、配置快照和 `online_contact_points_metadata.yaml`：

- 探索数据不足或覆盖不足会停止本轮，不提前配准、不延长探索窗口。RAC-only 保留先验，但仍需要同一段有效观测来构建信息矩阵。
- 共享探索以 `prepared` 结束，属于正常准备完成，不是捕获成功或失败。共享观测保存在 `probes/`。
- 矩阵捕获复用已保存的观测，不重复探索。本组共享观测缺失时拒绝继续，不会重新探索替换本组数据。
- 捕获从共同预对接位姿开始下降时计时，18 秒冻结参考，保持 2 秒；提前接触会提前开始调整，不重置总时长。评价使用实际保持窗口。
- `registration_completed` 不能代替任务完成判据。Compliance 和 RAC-only 不执行位姿配准；是否满足对接精度需根据保持阶段误差判断。
- 更新消息定义后出现类型或字段不匹配时，重新 `catkin build`，加载 `devel/setup.bash` 并重启节点；不能混用新源码与旧生成消息。

矩阵中断后使用原目录续跑，已完成捕获不重复：

```bash
tools/run_test.sh test:=matrix resume_dir:=/home/developer/catkin_ws/output/test/本次_shared_matrix
```

## 5. FT 传感器

raw publisher 可独立运行；contact publisher 会同时启动 raw，并需要 hardware 提供 Franka state。

```bash
roslaunch space_assembly_bringup sensor.launch mode:=raw
rostopic echo -n1 /space_assembly/ft_sensor/raw
rostopic hz /space_assembly/ft_sensor/raw

tools/start_ft_contact_publisher.sh
rostopic echo -n1 /space_assembly/ft_sensor/contact_wrench
rostopic echo -n1 /space_assembly/ft_sensor/contact_detection_wrench
```

补偿节点拒绝启动时检查 `robot.yaml/ft_compensation_calibration` 的 `valid`、`approved`、传感器身份、版本、RMSE、条件数和样本数。不要同时运行两个访问同一串口的 FT publisher。

配对或输出频率异常时检查：

- raw 与 Franka state 源时间戳是否单调。
- 两条输入的接收间隔是否小于 freshness 窗口。
- 传感器进程重启后是否出现重复或回退时间戳。
- `experiment.yaml/ft_contact/control_filter_cutoff_hz` 与 `detection_filter_cutoff_hz` 是否为有限正数。

## 6. 记录与回位

```bash
tools/record_trajectory_tracking.sh run_id:=tracking_001
tools/record_experiment.sh run_id:=experiment_001
```

轨迹记录生成 `aligned_attachment_pose.csv`、`contact_wrench.csv`、`actual_trajectory.csv` 和 `desired_trajectory.csv`。可由期望/实际轨迹重算误差，因此不再重复写入 `tracking_error.csv`；当前配准与 RAC 调试也不逐次保存关节力矩。`task_events.csv` 只在任务阶段、配准状态或观测计数改变时记录一行，取代了100 Hz重复写入的 `contact_manifold_reference.csv`。在线流形任务保留仅螺旋观测窗口的 `online_spiral_contact_data.csv`、包含后续插入/引导/保持阶段的 `online_spiral_plus_followup_contact_data.csv`，以及优化器实际使用的 `registration_used_observations.csv`；RAC 分支另存逐步修正量、驱动力、功与耗散的 `rac_steps.csv`。它们与离线 `offline_data.csv` 使用相同的 `index,xi_x,...,xi_rz` 列和 `lambda_fm` 坐标定义，点数与门控信息写在 `online_contact_points_metadata.yaml`。进入wrench引导后，`desired_trajectory.csv` 记录在线参考而不是已被接管的probe轨迹。绘图工具仍可读取旧实验的 `ground_truth_target.csv`。输出目录由 `experiment.yaml/recording` 管理。错坐标系、超时或未收到的 contact wrench 会写成 `valid=0`，绘图时不会沿用旧样本。

离线接触流形采集在测得 `interfaces/<接口>/robot.yaml` 的 `docking_interface/position_attachment_male`
后显式开启：

```bash
tools/record_experiment.sh \
  contact_manifold_collection:=true run_id:=offline_collection_001
tools/send_trajectory_command.sh trajectory:=spiral_collection_debug
```

调试通过后把轨迹改为 `spiral_collection_experiment`。正式profile使用16个
确定性分层episode覆盖螺旋与三个姿态相位，并按episode逐轮发送；分层模式不再
随机改变幅值和XY中心。命令发送器必须保持运行到采集完成或收到cancel。每轮先用
2 s进入`z=-3 mm`浅接触；阶段1用8 s从中心展开至15 mm和3°/3°/3°，阶段2
用12 s下降至`z=-5 mm`并收缩至10 mm和1.5°/1.5°/2°。
`online_contact_probe`仍保留原有随机策略，以8+12 s执行完整几何路径。记录器
按 0.01 s timer采样两个螺旋profile每个episode探索窗口内所有
`contact_state.valid && in_contact && 1.0 N <= force_norm <= 5.0 N` 的实际 FK，
输出 `offline_data.csv` 中连续的
`index + lambda_fm`；完整时序仍保存在 `robot_timeseries.csv`。为兼容
`ref/pose_estimation`，CSV 继续使用 `xi_*` 历史列名，其数值就是
$\lambda_{\mathrm{FM}}=\operatorname{Log}({}^{\mathrm F}_{\mathrm M}T)^\vee$。
这里的 female frame `hole` 由示教对准的 male frame `pig` 定义，所以对准状态为
$^{\mathrm F}_{\mathrm M}T=I$。未填写安装平移时这两个命令会报出明确配置错误，
这是预期行为。

同一个力源帧只写一次。累计达到20,000个唯一
`(source_stamp, source_frame_number)` 后不再写样本，并在当前episode完成轴向退出、
回中和稳定后自动向控制器发cancel；若16轮用尽仍未达到目标，则正常结束并保留不足
20,000个的结果。FT新源帧频率的专项排查见 [2026-09 真机问题记录](archive/2026-09_hardware_issue_log.md)（历史记录）。

```bash
# 论文 benchmark：目标位姿偏差、接触力和接触力矩
conda run -n sim_env python tools/plot_benchmark_results.py <run_dir>

# 控制 reference 跟踪与关节量诊断
conda run -n sim_env python tools/analyze_trajectory_tracking.py <run_dir>
```

实验结束回位前，必须先停止 controller 和 `franka_control`：

```bash
tools/reset_home.sh
```

`reset_home` 独占 FCI；机器人处于 reflex/error 时先按 Franka 官方流程恢复。

## 7. 构建诊断

```bash
catkin clean -y
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin build
```

修改 `.msg` 或 `.srv` 后必须完整 clean build，避免旧生成文件造成 ROS MD5 不一致。
