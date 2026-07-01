#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch、controller_manager 和 franka_ros 可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研控制器插件和 bringup 包可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 启动硬件层和自研力矩控制器；无 SE(3) reference 时保持启动瞬间的 attachment 位姿。
# "$@" 会原样透传 start_franka_control、start_controller 等 launch 参数。
exec roslaunch space_assembly_bringup se3_torque_controller.launch "$@"
