#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 controller_manager 和 franka_ros 包可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研 controller 插件可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 最小位置接口诊断：只重复下发启动瞬间 q_d，不运行轨迹、导纳、IK 或状态发布。
# 使用前需要另一个终端已经启动 tools/start_hardware.sh。
exec roslaunch space_assembly_bringup control.launch \
  control_mode:=admittance \
  admittance_algorithm:=decoupled \
  admittance_joint_hold_only:=true \
  start_planner:=false \
  start_watchdog:=false \
  "$@"
