#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch 和 apt 安装的 ROS 包可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研 package 可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 启动 raw 与补偿后的 contact wrench 两个独立进程。
# 需先启动 hardware 以提供 Franka state；不依赖 torque controller/planner。
# 本入口已经包含 raw publisher，不要同时运行 start_ft_raw_publisher.sh。
exec roslaunch space_assembly_bringup sensor.launch mode:=contact "$@"
