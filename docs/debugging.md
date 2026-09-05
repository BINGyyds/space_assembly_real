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

hardware-ready service 不存在或 `ready=false` 时，检查 `robot.yaml/franka_load`、Franka load service 日志，以及返回的 `robot_profile_id` 是否与 `robot.yaml/profile_name` 一致。仓库不会覆盖 Franka 当前的原生 collision/reflex 设置。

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

论文 benchmark 使用 `experiment.yaml/trajectory/profiles/benchmark`。该 profile 只配置
预接近距离和两段笛卡尔轨迹时长，不再重复手写绝对 waypoint。`target_matrix`中的
B00--B12直接在示教female目标系定义，并按
`T_base_female_est = T_base_female_taught * T_female_bias`右乘施加；
`camera_conjugated`先在相机系中左乘观测误差，再换算为等价的female局部偏差。
planner再由同一male安装外参反推attachment控制目标，因此benchmark、在线探索和
估计节点严格共用同一个有偏female目标。`command_offset_base`只叠加到下发目标，不修改供记录和绘图使用的
`aligned_attachment_pose`。planner 再生成控制目标世界 +z 上方 0.10 m 的
预接近点。当前 TCP 到预接近点、预接近点到控制目标均使用
笛卡尔五次时间律，并通过导纳+DLS执行：

```bash
tools/record_trajectory_tracking.sh run_id:=benchmark_target_matrix_B03 \
  experiment_variant:=benchmark bias_set:=target_matrix bias_id:=B03
tools/send_trajectory_command.sh trajectory:=benchmark \
  bias_set:=target_matrix bias_id:=B03 run_id:=benchmark_target_matrix_B03
```

命令入口可省略bias配置并使用`target_matrix/B00`，正式CMR入口则要求显式指定
`bias_set`和`bias_id`。未知bias、在非benchmark profile上传入偏差或未批准的
对准位姿时，planner均拒绝生成轨迹。对比不同bias时
应从同一初始 TCP 位姿发送命令。

在线接触流形实验显式选择误差集合：

```bash
tools/start_contact_manifold_task.sh experiment_variant:=symmetric_cmr bias_set:=target_matrix bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr bias_set:=target_matrix bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=wgra_only bias_set:=target_matrix bias_id:=B11
tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc bias_set:=camera_conjugated bias_id:=B11
```

脚本同时启动轨迹记录器，整轮只创建一个
`<experiment_variant>_<bias_set>_<Bxx>`目录；不要再
单独运行 `record_trajectory_tracking.sh`。所有变体的接近段直接复用 benchmark
profile。CMR有效观测只取窗口内唯一源帧和1--5 N接触力范围；位姿去重后
少于100点或覆盖不足时，节点输出`phase=failed`。

CMR在线probe以估计female为原点，先用2 s进入`z=-3 mm`浅接触，再执行
浅层展开、深层收缩的两阶段探索；观察窗口从接触建立段结束时开始，短时断触
只暂停取样。所有CMR变体均使用
`online_contact_probe`完成20 s探索，窗口结束时必须满足最小样本数及5 mm/2 deg
覆盖要求，不会提前配准。WGRA-only则使用`online_contact_capture`只做轴向下降，
收到去抖后的有效接触后立即进入`wrench_guide`，不执行探索或配准。

三个CMR变体在配准后的10 s均激活在线参考。接触前轴向力积分关闭；attachment轴向
压缩力达到`0.8 N`并持续50 ms后冻结名义z，再从捕获瞬间的实测力用2 s渐进建立
`Fz=-2.0 N`，并继续闭环保持至少5 s。轴向速度、偏移和总力均有限幅；10 s内未捕获接触则安全失败。
`symmetric_cmr`与`nr_cmr`只使用这一轴向力保持，`wgra_only`和
`nr_cmr_wgc`再叠加由
`Fx/Fy/Nx/Ny/Nz`生成的有界参考偏移。三者的
配准z修正仍固定为0；在线参考激活后，外层统一消费wrench，内层导纳不再重复注入。
CSV中的
`registration_completed`用于判断配准是否成功，不能用只表示在线参考的`active`替代。
WGRA-only没有配准，因此该字段按设计保持0；其矩阵实验以进入`hold`且建立最终
接触作为完成依据，配准输入CSV也按设计只有表头。

对`target_matrix`，估计节点日志中的`initial_female_error`对应配置的female局部
六维初值误差：B01--B04为纯`+-6 mm`横向平移，B05--B10为纯`+-1.5 deg`
单轴旋转，B11/B12为`[+-3, -+3] mm`与
`[+-0.5, -+0.5, +-1] deg`混合偏差。`camera_conjugated`中的同名Bxx不是这些
解耦误差，必须按日志中的实际female初值误差统计。在线xy修正限幅保持12 mm。
`raw_delta` 保留完整配准结果，`applied_delta` 的 z 分量固定为0。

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

轨迹记录生成 `aligned_attachment_pose.csv`、`contact_wrench.csv`、`actual_trajectory.csv` 和 `desired_trajectory.csv`。可由期望/实际轨迹重算误差，因此不再重复写入 `tracking_error.csv`；当前配准与WGC调试也不逐次保存关节力矩。`task_events.csv` 只在任务阶段、配准状态或观测计数改变时记录一行，取代了100 Hz重复写入的 `contact_manifold_reference.csv`。在线流形任务保留仅螺旋观测窗口的 `online_spiral_contact_data.csv`、包含后续插入/引导/保持阶段的 `online_spiral_plus_followup_contact_data.csv`，以及优化器实际使用的 `registration_used_observations.csv`。它们与离线 `offline_data.csv` 使用相同的 `index,xi_x,...,xi_rz` 列和 `lambda_fm` 坐标定义，点数与门控信息写在 `online_contact_points_metadata.yaml`。进入wrench引导后，`desired_trajectory.csv` 记录在线参考而不是已被接管的probe轨迹。绘图工具仍可读取旧实验的 `ground_truth_target.csv`。输出目录由 `experiment.yaml/recording` 管理。错坐标系、超时或未收到的 contact wrench 会写成 `valid=0`，绘图时不会沿用旧样本。

离线接触流形采集在测得 `robot.yaml/docking_interface/position_attachment_male`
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
20,000个的结果。FT新源帧频率的专项排查见 [problems.md](problems.md)。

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
