#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch 和 apt 安装的 franka_ros 包可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证 space_assembly_* 自研包可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 启动硬件层 launch，默认会在 franka_control 可用后自动设置 Franka load/collision。
# "$@" 会原样透传 robot_ip、robot、set_franka_load 等 roslaunch 参数。
exec roslaunch space_assembly_bringup hardware.launch "$@"
