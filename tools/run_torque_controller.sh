#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 controller_manager 和 franka_ros 包可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研 torque controller 插件和 bringup 包可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 只加载并启动自研 ros_control torque controller，不启动 franka_control，也不重复 set_load。
# 推荐顺序：run_hardware.sh -> run_set_franka_load.sh -> run_torque_controller.sh。
exec roslaunch space_assembly_bringup torque_controller.launch \
  start_franka_control:=false \
  set_franka_load:=false \
  start_controller:=true \
  "$@"
