#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch 和 franka_ros service 类型可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证 set_franka_load 节点和 bringup 包可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 只设置 Franka 末端负载和碰撞阈值，不启动自研 torque controller。
# 使用前需要另一个终端已经启动 tools/run_hardware.sh。
exec roslaunch space_assembly_bringup franka_load.launch start_controller:=false "$@"
