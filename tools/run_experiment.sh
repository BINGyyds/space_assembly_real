#!/usr/bin/env bash
set -euo pipefail
# Four formal systems own algorithm selection. This command starts the experiment.
variant="";installation="${CONTACT_FIELD_INSTALLATION_ID:-}";nv=0;ns=0;ni=0;declare -A seen=()
for arg in "$@"; do
  [[ "$arg" == *:=* ]] || { echo "参数必须为 key:=value" >&2; exit 2; }
  key="${arg%%:=*}";value="${arg#*:=}"
  [[ -z "${seen[$key]:-}" ]] || { echo "参数重复：$key" >&2; exit 2; };seen[$key]=1
  case "$key" in
    experiment_variant)
      case "$value" in compliance|pcf_compliance|rac_only|pcf_rac) variant="$value";nv=1;;
      *) echo "仅支持 compliance / pcf_compliance / rac_only / pcf_rac" >&2;exit 2;;esac;;
    bias_set) case "$value" in target_matrix|camera_conjugated) ns=1;;*) exit 2;;esac;;
    bias_id) case "$value" in B0[0-9]|B1[0-2]) ni=1;;*) exit 2;;esac;;
    contact_field_installation_id) installation="$value";;
    contact_field_python|contact_field_backend_root|contact_field_timeout_s|manifold_path|recording_output_root|franka_state_topic|start_contact_detector) ;;
    *) echo "不支持或由正式变体自动确定的参数：$key" >&2;exit 2;;
  esac
done
[[ $nv == 1 && $ns == 1 && $ni == 1 ]] || { echo "必须指定 experiment_variant、bias_set、bias_id" >&2;exit 2; }
if [[ "$variant" != compliance && "$installation" != hardware_20260909 ]]; then
  echo "当前模型需要 contact_field_installation_id:=hardware_20260909；安装变化须更新模型" >&2;exit 2
fi
# Explicit command arguments override the one-time container configuration.
if [[ "$variant" != compliance ]]; then
  if [[ -z "${seen[contact_field_installation_id]:-}" ]]; then
    set -- "$@" "contact_field_installation_id:=$installation"
  fi
  if [[ -z "${seen[contact_field_python]:-}" ]]; then
    set -- "$@" "contact_field_python:=${CONTACT_FIELD_PYTHON:-/opt/contact_field_env/bin/python}"
  fi
fi
if [[ -f /opt/ros/noetic/setup.bash ]]; then source /opt/ros/noetic/setup.bash;fi
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then source /home/developer/catkin_ws/devel/setup.bash;fi
exec roslaunch space_assembly_bringup estimation.launch "$@"
