#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch 和标准消息类型可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证 space_assembly_runtime 记录节点可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 启动接触判定和实验数据记录。"$@" 会原样透传 launch 参数，例如 run_id:=admittance_001。
# 正式采集流形时额外传 contact_manifold_collection:=true；attachment_T_P
# 平移尚未填写时记录器会明确拒绝启动，避免输出错误坐标语义的数据。
exec roslaunch space_assembly_bringup experiment.launch recording:=experiment "$@"
