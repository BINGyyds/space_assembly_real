#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 controller_manager service 类型可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证 planner_command_sender 和轨迹消息可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 自行加载 experiment 配置快照，等待 controller/planner ready 后发送一次命令。
# 例如：tools/send_trajectory_command.sh trajectory:=benchmark bias_set:=target_matrix bias_id:=B03
exec roslaunch space_assembly_bringup command.launch "$@"
