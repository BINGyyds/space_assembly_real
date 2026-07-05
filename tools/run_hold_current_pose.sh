#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 controller_manager service 类型可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证 trajectory_runtime 节点和 planner 消息可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 发送 HOLD_CURRENT_TCP planner command。planner 会读取当前 attachment 位姿并发布 hold trajectory。
exec roslaunch space_assembly_bringup trajectory_runtime.launch \
  override_command:=true \
  command_id:=hold_current_pose \
  target_type:=hold_current_tcp \
  detail:=hold_current_pose \
  "$@"
