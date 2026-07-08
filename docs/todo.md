1. [x] FT sensor 示教采样标定，并确认补偿后的 contact wrench 可以稳定用于后续 benchmark 观测。
2. [x] 扩展笛卡尔轨迹规划流程：新增 planner command 入口和两段式 approach -> final trajectory。
3. [x] 真机验证 runtime/planner trajectory：先零增量，再 5-10 mm 小位移，确认 controller status 和 Foxglove 数据。 轨迹跟踪会有抖动情况
4. [x] 控制器调参：基于 hold、单段 trajectory、两段 trajectory 分别记录误差、力矩和限幅状态。
5. [ ] 完成 benchmark：使用 `planner.yaml/default_command/options_yaml` 中的 `multi_cartesian` 轨迹，评估无法完成对接时的接触力、位姿误差和停止条件。
6. [ ] 进一步开展 experiment：采集离线构性空间接触边界点云数据，构建流形，再做在线实验。


## 真机数据采集与接触边界点云

后续 benchmark / experiment 需要先把真机数据采集链路补齐。第一版目标是稳定记录机器人状态、轨迹状态、力传感器数据、接触判定结果和有效接触点；暂不做在线 estimator 闭环。

规划新增 C++ 包 `space_assembly_data`：

- `contact_detector`：订阅 `/space_assembly/ft_sensor/contact_wrench`，基于补偿后的 force norm 输出接触状态。
- `experiment_recorder`：订阅 Franka state、joint state、controller status、planner status、raw/contact wrench、contact state，按固定频率写 CSV。
- `contact_manifold_builder`：C++ 离线工具，从接触点 CSV 整理接触边界数据。

第一版接触判断策略：

- 使用补偿后的 `contact_wrench.force` 范数作为主判据。
- 使用 `contact_on_threshold` / `contact_off_threshold` 双阈值，避免阈值附近反复跳变。
- 增加持续时间判定，过滤瞬时噪声和轨迹抖动。
- torque 先只记录，不作为主接触判据。

数据输出：

- `robot_data.csv`：完整时序数据，包括 q、dq、O_T_EE、O_T_attachment、controller status、planner status、raw wrench、contact wrench、force norm、contact flag。
- `contact_boundary_points.csv`：只保存接触成立时的 attachment 位姿、contact wrench、force norm、command 信息。
- `metadata.yaml`：保存本次实验时间、配置路径、阈值、planner/controller/FT calibration 参数。

现场流程：

```bash
tools/run_hardware.sh
tools/run_control_stack.sh
tools/run_ft_sensor_contact_wrench_publisher.sh
tools/run_data_collection.sh
tools/run_hold_current_pose.sh
tools/run_trajectory_runtime.sh
```

C++ 优先原则：

- 真机实验主链路的 ROS node、接触判定、数据记录和离线接触点整理都优先使用 C++。
- 暂不新增 Python 作为正式实验入口。
- 后续如果需要绘图、训练 MLP 或复杂统计分析，再作为 `tools/analysis/` 下的离线可选工具处理。

真机多轮采集 reset 约束：

- 真机不采用仿真式自动状态 reset；每轮实验结束后应停止 `control_stack` 和 `hardware/franka_control`。
- `tools/run_reset_home.sh` 是 libfranka 直连工具，必须在 `franka_control` 停止后单独运行，避免抢 FCI。
- recorder / planner / estimator 不自动调用 reset，回位作为人工确认后的独立步骤。
- 多轮数据采集时，每轮新建独立 run 目录，并在 `metadata.yaml` 记录 homepos、配置路径和采集时间。

在线 estimator 边界：

- 在线目标位姿估计只作为非实时 ROS 节点运行，不进入 `ros_control` 的 1 kHz update。
- estimator 不直接连接 libfranka，不直接下发力矩，只订阅数据并低频发布 planner command 或 target correction。
- estimator 第一阶段先只记录状态和估计结果，不触发轨迹修正；确认离线 registration 合理后再打开在线修正。
- 在线修正必须限幅，例如限制单次平移和旋转修正，并通过 planner 生成下一段轨迹，不能直接改 controller 当前 reference。
- 如果 estimator 计算较重，需要控制运行频率，并避免占用 `franka_control` 实时线程所在 CPU 资源。

benchmark 与螺旋探索轨迹：

- benchmark 第一版直接使用 `tools/run_trajectory_runtime.sh` 发送 `planner.yaml` 中的 `multi_cartesian` command。
- 当前默认 benchmark 轨迹为当前 attachment -> approach waypoint -> final waypoint；waypoint 用当前 attachment body-frame 相对位姿表达。
- 离线接触流形采集新增 `spiral_exploration` planner 模式，手动触发，不做接触自动触发状态机。
- `spiral_exploration` 参考仿真 `PegSpiralPoseTrajectory`：stage1/stage2 两段半径和 z 深度变化，并叠加 roll/pitch/yaw 正弦姿态振荡。
- 真机首测螺旋探索时先使用小半径、零姿态振荡，确认接触力和轨迹无异常后再接近仿真默认参数。

验证目标：

- 无接触时 `contact=false`。
- 手动推力超过阈值后 `contact=true`。
- 运行轨迹时 `robot_data.csv` 连续记录。
- 接触时 `contact_boundary_points.csv` 追加有效点。
- 所有数据采集节点不连接 FCI，不影响 `franka_control` 和 torque controller。


## benchmark以及experiment的末端目标位姿

Franka 原始末端 {E}=O_T_EE
position [m]:
[0.399337978, -0.108010295, 0.353618986]

quaternion xyzw:
[-0.859273247, 0.511154039, 0.001900069, 0.019168349]

rpy [rad]:
[-3.110580337, 0.022863307, -1.072920082]

rpy [deg]:
[-178.223125, 1.309971, -61.473792]

我们控制/标定用的 TCP {T}=attachment

position [m]:
[0.401085352, -0.104277690, 0.246698388]

quaternion xyzw:
[0.143415119, 0.989475148, 0.018436370, 0.005579974]

rpy [rad]:
[3.103497644, 0.005754415, 2.853606549]

rpy [deg]:
[177.817317, 0.329704, 163.499612]

q [rad]:
[0.183310672, -0.328655513, -0.455020843, -2.609274874, -0.142138055, 2.314191620, 0.918572005]
