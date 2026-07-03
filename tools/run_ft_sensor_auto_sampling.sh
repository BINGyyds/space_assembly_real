#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch、franka_ros 和 controller_manager 可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研 package 和 ft_sensor_auto_sampler 可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 自动执行 FT sensor 多姿态静态采样：
# 1. 启动 franka_control；
# 2. 启动 raw publisher；
# 3. 启动官方 position_joint_trajectory_controller；
# 4. 按 YAML 中的 attachment 目标列表逐点移动、静止、采样并写入 CSV。
roslaunch space_assembly_bringup ft_sensor_auto_sampling.launch "$@"

# 采样 launch 会在 ft_sensor_auto_sampler 正常结束后退出。
# 随后读取同一个 CSV，离线求解零偏、负载质量和质心。
roslaunch space_assembly_bringup ft_sensor_calibration.launch mode:=solve_static_calibration
