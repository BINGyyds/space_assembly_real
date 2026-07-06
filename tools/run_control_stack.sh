#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 controller_manager、xacro 和 franka_ros 包可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研 controller、planner 和消息包可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 启动控制栈：加载自研 torque controller，并启动常驻 planner。
# 使用前需要另一个终端已经启动 tools/run_hardware.sh。
# 本脚本不会自动发送 hold 或 trajectory command，避免启动后机械臂立即运动。
exec roslaunch space_assembly_bringup control_stack.launch "$@"
