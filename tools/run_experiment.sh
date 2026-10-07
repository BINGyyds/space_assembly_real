#!/usr/bin/env bash
set -euo pipefail
# Experiment roles own algorithm selection. This command starts the experiment.
variant="";bias_set="";nv=0;ns=0;ni=0;declare -A seen=()
for arg in "$@"; do
  [[ "$arg" == *:=* ]] || { echo "参数必须为 key:=value" >&2; exit 2; }
  key="${arg%%:=*}";value="${arg#*:=}"
  [[ -z "${seen[$key]:-}" ]] || { echo "参数重复：$key" >&2; exit 2; };seen[$key]=1
  case "$key" in
    experiment_variant)
      case "$value" in compliance|pcf_compliance|rac_only|cmr_rac|pcf_rac) variant="$value";nv=1;;
      *) echo "仅支持 compliance / pcf_compliance / rac_only / cmr_rac / pcf_rac" >&2;exit 2;;esac;;
    bias_set) case "$value" in target_matrix|camera_conjugated) bias_set="$value";ns=1;;*) exit 2;;esac;;
    bias_id) case "$value" in B0[0-9]|B1[0-2]) ni=1;;*) exit 2;;esac;;
    shared_probe_mode) case "$value" in collect|reuse|direct) ;; *) echo "共享探索阶段无效" >&2;exit 2;;esac;shared_mode="$value";;
    shared_probe_path|shared_block_id|camera_bias_scale|precomputed_capture_path|precomputed_capture_block) ;;
    contact_field_python|contact_field_backend_root|contact_field_timeout_s|manifold_path|recording_output_root|franka_state_topic|start_contact_detector) ;;
    *) echo "不支持或由正式变体自动确定的参数：$key" >&2;exit 2;;
  esac
done
[[ $nv == 1 && $ns == 1 ]] || { echo "必须指定 experiment_variant、bias_set" >&2;exit 2; }
if [[ "$bias_set" == target_matrix ]]; then
  [[ $ni == 1 ]] || { echo "target_matrix 必须指定 bias_id (B00--B12)" >&2;exit 2; }
else
  [[ $ni == 0 ]] || { echo "camera_conjugated 只有一个固定 bias，请删除 bias_id" >&2;exit 2; }
fi
if [[ -n "${seen[precomputed_capture_path]:-}" || -n "${seen[precomputed_capture_block]:-}" ]]; then
  [[ -n "${seen[precomputed_capture_path]:-}" && -n "${seen[precomputed_capture_block]:-}" &&
     -z "${seen[shared_probe_mode]:-}${seen[shared_probe_path]:-}${seen[shared_block_id]:-}" &&
     "$bias_set" == target_matrix && ( "$variant" == pcf_rac || "$variant" == cmr_rac ) ]] || exit 2
elif [[ -n "${seen[shared_probe_mode]:-}" ]]; then
  [[ "$bias_set" == target_matrix ]] || { echo "共享探索仅用于独立的 target_matrix 协议" >&2;exit 2; }
  for required in shared_probe_path shared_block_id; do
    [[ -n "${seen[$required]:-}" ]] || { echo "共享探索缺少 $required" >&2;exit 2; }
  done
  if [[ "$shared_mode" == collect ]]; then
    [[ "$variant" == pcf_compliance ]] || exit 2
  elif [[ "$shared_mode" == direct ]]; then
    [[ "$variant" == compliance ]] || exit 2
  else
    [[ "$variant" != compliance ]] || exit 2
  fi
else
  [[ "$variant" != cmr_rac && -z "${seen[shared_probe_path]:-}" && -z "${seen[shared_block_id]:-}" ]] || { echo "CMR+RAC/共享数据须通过矩阵计划运行" >&2;exit 2; }
fi
# Explicit command arguments override the one-time container configuration.
if [[ "$variant" != compliance && -z "${seen[precomputed_capture_path]:-}" ]]; then
  if [[ -z "${seen[contact_field_python]:-}" ]]; then
    set -- "$@" "contact_field_python:=${CONTACT_FIELD_PYTHON:-/opt/contact_field_env/bin/python}"
  fi
fi
if [[ -f /opt/ros/noetic/setup.bash ]]; then source /opt/ros/noetic/setup.bash;fi
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then source /home/developer/catkin_ws/devel/setup.bash;fi
exec roslaunch space_assembly_bringup estimation.launch "$@"
