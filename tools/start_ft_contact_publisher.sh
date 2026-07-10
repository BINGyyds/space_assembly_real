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

# 启动六维力传感器补偿入口，"$@" 会原样透传 launch 参数。
# 默认会同时启动 raw publisher；如果 raw 已单独运行，可传入 start_raw_publisher:=false。
# 输出 /space_assembly/ft_sensor/contact_wrench。
exec roslaunch space_assembly_bringup ft_sensor_contact_wrench_publisher.launch "$@"
