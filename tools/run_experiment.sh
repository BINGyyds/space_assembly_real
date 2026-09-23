#!/usr/bin/env bash
set -euo pipefail
# Four formal systems own algorithm selection. This command starts the experiment.
variant="";bias_set="";nv=0;ns=0;ni=0;declare -A seen=()
for arg in "$@"; do
  [[ "$arg" == *:=* ]] || { echo "参数必须为 key:=value" >&2; exit 2; }
  key="${arg%%:=*}";value="${arg#*:=}"
  [[ -z "${seen[$key]:-}" ]] || { echo "参数重复：$key" >&2; exit 2; };seen[$key]=1
  case "$key" in
    experiment_variant)
      case "$value" in compliance|pcf_compliance|rac_only|pcf_rac) variant="$value";nv=1;;
      *) echo "仅支持 compliance / pcf_compliance / rac_only / pcf_rac" >&2;exit 2;;esac;;
    bias_set) case "$value" in target_matrix|camera_conjugated) bias_set="$value";ns=1;;*) exit 2;;esac;;
    bias_id) case "$value" in B0[0-9]|B1[0-2]) ni=1;;*) exit 2;;esac;;
    paired_target_source) case "$value" in cmr|pcf) ;; *) echo "paired_target_source 必须为 cmr 或 pcf" >&2;exit 2;;esac;;
    pair_cache_mode) case "$value" in create|reuse) ;; *) echo "pair_cache_mode 必须为 create 或 reuse" >&2;exit 2;;esac;;
    camera_bias_scale|pair_cache|pair_id) ;;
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
if [[ -n "${seen[paired_target_source]:-}" ]]; then
  [[ "$variant" == pcf_rac && "$bias_set" == target_matrix ]] || { echo "目标来源验证仅使用 pcf_rac 的 target_matrix 流程" >&2;exit 2; }
  for required in pair_cache pair_cache_mode pair_id; do
    [[ -n "${seen[$required]:-}" ]] || { echo "目标来源验证缺少 $required" >&2;exit 2; }
  done
else
  for forbidden in pair_cache pair_cache_mode pair_id; do
    [[ -z "${seen[$forbidden]:-}" ]] || { echo "普通实验不接受 pair 参数" >&2;exit 2; }
  done
fi
# Explicit command arguments override the one-time container configuration.
if [[ "$variant" != compliance ]]; then
  if [[ -z "${seen[contact_field_python]:-}" ]]; then
    set -- "$@" "contact_field_python:=${CONTACT_FIELD_PYTHON:-/opt/contact_field_env/bin/python}"
  fi
fi
if [[ -f /opt/ros/noetic/setup.bash ]]; then source /opt/ros/noetic/setup.bash;fi
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then source /home/developer/catkin_ws/devel/setup.bash;fi
exec roslaunch space_assembly_bringup estimation.launch "$@"
