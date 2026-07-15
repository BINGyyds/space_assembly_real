#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch 和标准消息类型可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证 benchmark runner 和 recorder 可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 执行一个 benchmark trial 并记录结果。hardware、control 和 FT contact
# publisher 必须在其他终端中已启动，例如 bias_id:=B03 repeat_index:=2。
# 本入口已经包含 contact detector 和 experiment recorder，不要另开 record_experiment.sh。
exec roslaunch space_assembly_bringup benchmark.launch \
  action:=trial \
  "$@"
