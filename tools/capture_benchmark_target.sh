#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch 和 Franka 消息类型可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证 benchmark 目标采集工具可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 读取完全对接状态下稳定的 attachment 位姿并打印 true_target YAML。
# 运行前需启动 hardware；本脚本不连接 FCI，也不会移动机器人。
exec roslaunch space_assembly_bringup benchmark.launch \
  action:=capture_target \
  "$@"
