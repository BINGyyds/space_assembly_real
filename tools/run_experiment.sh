#!/usr/bin/env bash
set -euo pipefail
# 单次实验：参数原样交给 estimation.launch，例如
#   tools/run_experiment.sh experiment_variant:=pcf_rac bias_set:=target_matrix bias_id:=B01 start_perturbation_key:=r01_B01
if [[ -f /opt/ros/noetic/setup.bash ]]; then source /opt/ros/noetic/setup.bash; fi
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then source /home/developer/catkin_ws/devel/setup.bash; fi
# roslaunch 会静默忽略未声明的参数，拼错的参数名在这里拦下。
launch="$(dirname "$(readlink -f "$0")")/../src/space_assembly_bringup/launch/estimation.launch"
for arg in "$@"; do
  grep -q "<arg name=\"${arg%%:=*}\"" "$launch" || { echo "estimation.launch 没有参数：${arg%%:=*}" >&2; exit 2; }
done
exec roslaunch space_assembly_bringup estimation.launch "$@"
