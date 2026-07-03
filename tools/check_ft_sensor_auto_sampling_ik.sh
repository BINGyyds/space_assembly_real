#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch、xacro、franka_description 和 Pinocchio 相关包可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研 RobotModel 和 IK 检查节点可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 离线检查 ft_sensor_auto_sampling.yaml 中的 attachment 相对目标能否通过 IK 求解。
# 该脚本不启动 franka_control、不连接真机、不发布任何控制命令。
exec roslaunch space_assembly_bringup ft_sensor_auto_sampling_ik_check.launch "$@"
