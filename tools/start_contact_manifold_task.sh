#!/usr/bin/env bash
set -euo pipefail

if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 需先启动 hardware、contact wrench 和 control stack。该命令同时启动单目录
# 轨迹记录和在线任务，不要再单独运行 record_trajectory_tracking.sh。例如：
# tools/start_contact_manifold_task.sh method:=proposed bias_id:=B11
# tools/start_contact_manifold_task.sh method:=paper_6s bias_id:=B11
# tools/start_contact_manifold_task.sh method:=paper_20s bias_id:=B11
exec roslaunch space_assembly_bringup estimation.launch "$@"
