# on_orbit_bringup launch layout

`on_orbit_bringup` 是当前系统的正式 bringup / 集成入口包。

推荐直接使用的公开入口：

- `manual_experiment.launch`：手动实验主入口，适合在线发 absolute / relative / hold 命令
- `closed_loop_experiment.launch`：自动闭环实验入口（复用 `manual_experiment.launch`，再自动启动一次 `planner_demo.py`）
- `planning_stack.launch`：仅规划层调试入口
- `runtime_visualization.launch`：运行时 RViz 可视化入口，可单独启动，也可由实验入口按需 include

底层 / 调试入口（不作为日常主入口）：

- `hardware_stack.launch`：真机 bringup（franka_control + upper_stack）
- `simulation_gazebo.launch`：Gazebo 仿真 bringup
- `hardware_controller_only.launch`：只启动控制器，不启动 planner/supervisor

内部拼装件（在 `launch/includes/` 中）：

- `includes/upper_stack.launch`：planner + supervisor 组合

说明：

- `manual_experiment.launch` 会自动启动真机或仿真底层栈，并继续 include `includes/upper_stack.launch`，也就是 planners + `on_orbit_supervisor`。
- `planner_demo.py` 只是发命令，不会自己启动 planner 或 supervisor；要先配合上述入口之一使用。
- `manual_experiment.launch launch_visualization:=true` 和 `closed_loop_experiment.launch launch_visualization:=true` 都会自动 include `runtime_visualization.launch`。
- 如果只想单独看运行时状态，可直接 `roslaunch on_orbit_bringup runtime_visualization.launch`。
- 如果想同时启用 Foxglove bridge，可额外传 `start_foxglove_bridge:=true`；在当前 `docker-compose` 的 host 网络模式下，宿主机 Foxglove Desktop 可直接连接 `ws://localhost:8765`。
- 单独启动可视化时，`runtime_visualizer.py` 主要提供 marker/path 叠加，包括当前 `O_T_EE` 坐标系三轴；若没有现成的 `/joint_states` 与 TF，RobotModel 不会自动运动。
- `show_current_ee_frame`、`current_ee_frame_axis_length` 和 `current_ee_frame_axis_width` 这几个 launch 参数可直接控制 `O_T_EE` 坐标系显示，例如：`roslaunch on_orbit_bringup manual_experiment.launch launch_visualization:=true current_ee_frame_axis_length:=0.18`
- `manual_experiment.launch` 现在默认使用极简 RViz 配置，并恢复文字状态信息；默认不再额外显示 base / `O_T_EE` 坐标系。
- 如果想重新打开坐标系显示，可显式传 `show_base_frame:=true` 或 `show_current_ee_frame:=true`，并按需调 `current_ee_frame_axis_length`、`current_ee_frame_axis_width`。
- 如果想回到原来的完整运行时视图，可显式传 `rviz_config:=$(find on_orbit_apps)/rviz/on_orbit_runtime.rviz show_runtime_text:=true show_current_ee_arrow:=true show_current_ee_label:=true show_reference_target:=true show_reference_target_label:=true`。
