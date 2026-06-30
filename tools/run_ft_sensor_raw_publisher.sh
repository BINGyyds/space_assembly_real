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

# 启动 HPS74B 六维力传感器读取节点，"$@" 会原样透传 launch 参数。
# 默认从 /dev/ttyUSB0 读取，并发布 /space_assembly/ft_sensor/raw。
exec roslaunch space_assembly_bringup ft_sensor_raw_publisher.launch "$@"
