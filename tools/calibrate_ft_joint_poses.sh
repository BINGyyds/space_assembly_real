#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch、libfranka 和 franka_ros 相关包可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研 package 可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 使用 libfranka 直连 Franka，按 YAML 中配置的关节目标逐点运动、
# 采集 FT sensor raw wrench 均值，并自动求解标定结果。
# 运行时不要同时启动 tools/start_hardware.sh 或 tools/start_control_stack.sh。
exec roslaunch space_assembly_bringup maintenance.launch \
  action:=ft_joint_calibration \
  "$@"
