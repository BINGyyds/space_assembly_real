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

# 采集当前静止姿态的一行 FT sensor 静态样本，并追加到 CSV。
# 运行前需保持 hardware 会话在线并确认末端静止；本脚本会自行启动 raw publisher。
exec roslaunch space_assembly_bringup sensor.launch \
  mode:=calibrate \
  calibration_action:=collect_static_sample \
  "$@"
