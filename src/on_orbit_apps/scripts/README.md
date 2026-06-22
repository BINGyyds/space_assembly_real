# on_orbit_apps scripts

用户侧建议只直接使用一个脚本：

- `planner_demo.py`：手动向统一 planner 命令入口发送 `absolute / relative_to_current_ee / hold_current_ee` 命令

主要内部脚本：

- `experiment_data_logger.py`：把实验命令、reference、模式事件、控制器调试和机器人状态写入 `/workspace/closed/`

推荐工作流：

- 手动实验：`roslaunch on_orbit_bringup manual_experiment.launch`
- 自动实验：`roslaunch on_orbit_bringup closed_loop_experiment.launch`
  现在这条链路会直接复用 `manual_experiment.launch`，再自动启动一次 `planner_demo.py`
- 单独运行可视化：`roslaunch on_orbit_bringup runtime_visualization.launch`
- 让手动实验一起带上 RViz：`roslaunch on_orbit_bringup manual_experiment.launch launch_visualization:=true`
- 让手动实验一起带上 Foxglove bridge：`roslaunch on_orbit_bringup manual_experiment.launch launch_visualization:=true start_foxglove_bridge:=true`

使用前提：

- `planner_demo.py` 只发布 `PlannerCommand`，不会自己启动 planner 或 `on_orbit_supervisor`。
- 因此要先启动一个带有 planners + supervisor 的入口，例如 `manual_experiment.launch`、`planning_stack.launch` 或 `closed_loop_experiment.launch`。

手动发送绝对目标位姿：

```bash
rosrun on_orbit_apps planner_demo.py \
  _planner_id:=se3 \
  _target_type:=absolute \
  _use_waypoints:=false \
  _target_position:=[0.50,0.20,0.30] \
  _target_orientation:=[0.0,0.0,0.0,1.0]
```

说明：在 `absolute + _use_waypoints:=false` 模式下，如果省略 `_target_position`，脚本会保持当前末端位置；如果省略 `_target_orientation`，脚本会保持当前末端姿态。
`_target_orientation` 的输入格式是四元数 `[x, y, z, w]`（xyzw 顺序），不是欧拉角。例如单位姿态是 `[0.0, 0.0, 0.0, 1.0]`，绕 z 轴旋转 90° 是 `[0.0, 0.0, 0.7071068, 0.7071068]`。
为了避免四元数等价表示 `q` 和 `-q` 在日志里来回跳变，脚本会统一把四元数规范到 `w >= 0` 再继续处理或输出。

手动发送相对位移：

```bash
rosrun on_orbit_apps planner_demo.py \
  _planner_id:=se3 \
  _target_type:=relative_to_current_ee \
  _use_waypoints:=false \
  _target_position:=[0.05,0.0,0.0]
```

说明：当前项目里 `relative_to_current_ee` 的平移分量按世界/基坐标系解释，也就是直接加到 planner 选定的锚点位置上。
相对模式下的 `_target_orientation` 不再是四元数，而是 3 维 so3 旋转向量 `[rx, ry, rz]`（单位 rad）。
`planner_demo.py` 会先对这 3 维 so3 向量做指数映射，再把得到的相对旋转按右乘方式叠加到 planner 锚点姿态上。
如果像上面这样没有显式提供 `_target_orientation`，脚本会使用零 so3 增量 `[0, 0, 0]`，因此 planner 会保持锚点姿态不变，只叠加平移增量。
此外，planner 侧会优先把新的相对命令锚定到“上一条已规划轨迹的末端”；只有在还没有历史轨迹时，才退回使用当前实测末端位姿作为锚点。

手动发送相对位移 + 相对转动：

```bash
rosrun on_orbit_apps planner_demo.py \
  _planner_id:=se3 \
  _target_type:=relative_to_current_ee \
  _use_waypoints:=false \
  _target_position:=[0.00,0.00,0.05] \
  _target_orientation:=[0.0,0.0,0.7853982]
```

保持当前位姿示例：

```bash
rosrun on_orbit_apps planner_demo.py \
  _planner_id:=se3 \
  _target_type:=hold_current_ee
```

说明：新命令被 supervisor 转发后会立即抢占当前轨迹，不需要等待上一条轨迹执行完成。

补充：`manual_experiment.launch` 的默认初始 active planner/controller 来自 `supervisor.yaml`。如果直接发送 `_planner_id:=se3` 的命令，但当前 active planner 还是 `decoupled`，那么该命令会被 `se3` planner 计算，但不会自动转发到当前控制出口。

如果你想直接看当前激活控制器正在追踪的点，而不是整条 reference，优先看统一入口：

```bash
rostopic echo /on_orbit/controller_debug/active_reference_pose
```

兼容调试时仍可分别查看：

```bash
rostopic echo /imp_controller/debug/active_reference_pose
rostopic echo /hqp_controller/debug/active_reference_pose
```

运行时可视化说明：

- `runtime_visualizer.py` 会优先订阅统一的 `/on_orbit/controller_debug/state` 与 `/on_orbit/controller_debug/active_reference_pose`，并保留对 `imp/hqp` 私有 debug topic 的兼容订阅。
- RViz 中会显示当前末端位姿、`O_T_EE` 坐标系三轴（x 红 / y 绿 / z 蓝）、控制器当前 active reference pose、参考路径、当前末端历史路径，以及模式/规划器/控制器文本状态。
- 可通过 `~show_current_ee_frame`、`~current_ee_frame_axis_length` 和 `~current_ee_frame_axis_width` 调整 `O_T_EE` 坐标系显示。

实验数据日志说明：

- `manual_experiment.launch` 与 `closed_loop_experiment.launch` 默认会启动 `experiment_data_logger.py`
- `experiment_data_logger.py` 会优先记录统一的 shared controller debug，同时保留各控制器私有 debug 快照，便于后处理时按需切换视角
- 事件流目前主要来自 supervisor、planner command、reference 与 controller debug；旧的 `experiment_runner` 事件链路已移除
- 每次运行会在 `/workspace/closed/...` 下生成：
  - `metadata.json`：本次日志会话元数据
  - `events.jsonl`：模式切换、planner command、reference、supervisor/runner 事件
  - `samples.jsonl`：按固定频率采样的 ModeState、FrankaState、PlannerStatus、ControllerDebug 摘要
  - `commands/`：收到的每条 `PlannerCommand`
  - `references/`：转发到控制器的每条 `ReferenceTrajectory`

论文图绘制：

- 正式绘图入口：`plot_experiment_publication.py`
- 运行闭环实验后，直接执行：

```bash
python3 /workspace/src/on_orbit_apps/scripts/plot_experiment_publication.py
```

- 这条命令会自动调用 `clean_experiment_series.py` 做时间对齐与清洗
- 默认比较：
  - `/workspace/closed/imp_decoupled/latest`
  - `/workspace/closed/hqp_se3/latest`
- 默认输出目录：`/workspace/closed/publication/`
- 默认输出文件：
  - `fig_force_comparison_motion.png`
  - `fig_force_comparison_motion.pdf`
  - `fig_error_comparison_motion.png`
  - `fig_error_comparison_motion.pdf`

常用参数：

```bash
python3 /workspace/src/on_orbit_apps/scripts/plot_experiment_publication.py --align-to execution
python3 /workspace/src/on_orbit_apps/scripts/plot_experiment_publication.py --skip-clean
python3 /workspace/src/on_orbit_apps/scripts/plot_experiment_publication.py --phase-boundary-s 20 --contact-time-s 27 --time-end-s 40
```
