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
# 轨迹记录和在线任务，不要再单独运行 record_trajectory_tracking.sh。
# 正式CMR实验只接受下面三个互斥变体，节点会锁定对应的配准与后续策略：
# tools/start_contact_manifold_task.sh experiment_variant:=hard_nn_cmr bias_id:=B11
# tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr bias_id:=B11
# tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc bias_id:=B11

variant_count=0
for argument in "$@"; do
  case "${argument}" in
    experiment_variant:=hard_nn_cmr|experiment_variant:=nr_cmr|experiment_variant:=nr_cmr_wgc)
      variant_count=$((variant_count + 1))
      ;;
    experiment_variant:=*)
      echo "错误：experiment_variant 只允许 hard_nn_cmr、nr_cmr 或 nr_cmr_wgc。" >&2
      exit 2
      ;;
    method:=*|registration_backend:=*)
      echo "错误：正式入口不再接受 method 或 registration_backend，请改用 experiment_variant。" >&2
      exit 2
      ;;
    recording_run_id:=*)
      echo "错误：正式入口会自动生成 <experiment_variant>_<Bxx>，不允许覆盖 recording_run_id。" >&2
      exit 2
      ;;
  esac
done

if [[ ${variant_count} -ne 1 ]]; then
  echo "错误：必须且只能指定一次 experiment_variant。" >&2
  exit 2
fi

exec roslaunch space_assembly_bringup estimation.launch "$@"
