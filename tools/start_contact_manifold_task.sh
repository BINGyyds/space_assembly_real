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
# 正式实验只接受下面四个互斥变体，节点会锁定对应的配准与后续策略：
# tools/start_contact_manifold_task.sh experiment_variant:=symmetric_cmr bias_set:=target_matrix bias_id:=B11
# tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr bias_set:=target_matrix bias_id:=B11
# tools/start_contact_manifold_task.sh experiment_variant:=wgra_only bias_set:=target_matrix bias_id:=B11
# tools/start_contact_manifold_task.sh experiment_variant:=nr_cmr_wgc bias_set:=camera_conjugated bias_id:=B11

variant_count=0
bias_set_count=0
bias_id_count=0
for argument in "$@"; do
  case "${argument}" in
    experiment_variant:=symmetric_cmr|experiment_variant:=nr_cmr|experiment_variant:=wgra_only|experiment_variant:=nr_cmr_wgc)
      variant_count=$((variant_count + 1))
      ;;
    experiment_variant:=*)
      echo "错误：experiment_variant 只允许 symmetric_cmr、nr_cmr、wgra_only 或 nr_cmr_wgc。" >&2
      exit 2
      ;;
    method:=*|registration_backend:=*)
      echo "错误：正式入口不再接受 method 或 registration_backend，请改用 experiment_variant。" >&2
      exit 2
      ;;
    recording_run_id:=*)
      echo "错误：正式入口会自动生成 <experiment_variant>_<bias_set>_<Bxx>，不允许覆盖 recording_run_id。" >&2
      exit 2
      ;;
    bias_set:=target_matrix|bias_set:=camera_conjugated)
      bias_set_count=$((bias_set_count + 1))
      ;;
    bias_set:=*)
      echo "错误：bias_set只允许target_matrix或camera_conjugated。" >&2
      exit 2
      ;;
    bias_id:=B0[0-9]|bias_id:=B1[0-2])
      bias_id_count=$((bias_id_count + 1))
      ;;
    bias_id:=*)
      echo "错误：bias_id只允许B00--B12。" >&2
      exit 2
      ;;
  esac
done

if [[ ${variant_count} -ne 1 ]]; then
  echo "错误：必须且只能指定一次 experiment_variant。" >&2
  exit 2
fi
if [[ ${bias_set_count} -ne 1 || ${bias_id_count} -ne 1 ]]; then
  echo "错误：正式实验必须且只能指定一次bias_set和bias_id。" >&2
  exit 2
fi

exec roslaunch space_assembly_bringup estimation.launch "$@"
