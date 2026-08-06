#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 controller_manager 和 franka_ros 包可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研 controller、planner 和消息包可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 启动控制栈：默认加载关节位置导纳；control_mode:=impedance 切换为
# attachment body frame 下的直接笛卡尔力矩阻抗。
# 使用前需要另一个终端已经启动 tools/start_hardware.sh。
# 导纳 select 至少启用一个轴时，要求补偿后的 contact wrench 已经正常发布。
# 本脚本不会自动发送 trajectory command；导纳在收到轨迹前使用启动 TCP 静态平衡点。
exec roslaunch space_assembly_bringup control.launch "$@"
