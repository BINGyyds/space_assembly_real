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

# Benchmark 的记录器和轨迹发送器由本脚本统一管理，避免两处 bias 参数不一致。
bias_set=""
bias_id=""
recording_output_root="/home/developer/catkin_ws/output/trajectory_tracking"
timeout_seconds=120
script_directory="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

for argument in "$@"; do
  case "${argument}" in
    bias_set:=target_matrix|bias_set:=camera_conjugated)
      [[ -z "${bias_set}" ]] || {
        echo "错误：bias_set 只能指定一次。" >&2
        exit 2
      }
      bias_set="${argument#*:=}"
      ;;
    bias_set:=*)
      echo "错误：bias_set 只允许 target_matrix 或 camera_conjugated。" >&2
      exit 2
      ;;
    bias_id:=B0[0-9]|bias_id:=B1[0-2])
      [[ -z "${bias_id}" ]] || {
        echo "错误：bias_id 只能指定一次。" >&2
        exit 2
      }
      bias_id="${argument#*:=}"
      ;;
    bias_id:=*)
      echo "错误：bias_id 只允许 B00--B12。" >&2
      exit 2
      ;;
    recording_output_root:=*)
      recording_output_root="${argument#*:=}"
      [[ -n "${recording_output_root}" ]] || {
        echo "错误：recording_output_root 不能为空。" >&2
        exit 2
      }
      ;;
    timeout:=*)
      timeout_seconds="${argument#*:=}"
      [[ "${timeout_seconds}" =~ ^[0-9]+$ ]] &&
        ((timeout_seconds >= 30 && timeout_seconds <= 600)) || {
        echo "错误：timeout 必须是 30--600 s 的整数。" >&2
        exit 2
      }
      ;;
    *)
      echo "错误：未知参数 ${argument}" >&2
      exit 2
      ;;
  esac
done

if [[ -z "${bias_set}" || -z "${bias_id}" ]]; then
  echo "用法：tools/start_benchmark.sh bias_set:=target_matrix bias_id:=B11" >&2
  exit 2
fi

if ! rosnode list >/dev/null 2>&1; then
  echo "错误：ROS master 不可用，请先启动硬件、力传感和控制栈。" >&2
  exit 3
fi
active_nodes="$(rosnode list)"
for node in /trajectory_tracking_recorder /contact_manifold_task \
  /contact_detector /planner_command_sender; do
  if grep -Fxq "${node}" <<<"${active_nodes}"; then
    echo "错误：${node} 已在运行，请先结束旧的单次实验。" >&2
    exit 3
  fi
done
for topic in /franka_state_controller/franka_states \
  /space_assembly/ft_sensor/contact_wrench \
  /space_assembly/planner/status; do
  if ! timeout 5s rostopic echo -n 1 "${topic}" >/dev/null 2>&1; then
    echo "错误：未收到 ${topic}，请检查终端1--3。" >&2
    exit 3
  fi
done
hardware_status="$(timeout 5s rosservice call \
  /space_assembly/hardware/safety_status 2>/dev/null || true)"
if ! grep -Eiq 'ready:[[:space:]]*(true|1)' <<<"${hardware_status}"; then
  echo "错误：硬件未处于ready状态，请检查终端1。" >&2
  exit 3
fi
controller_status="$(timeout 5s rosservice call \
  /controller_manager/list_controllers 2>/dev/null || true)"
controller_block="$(grep -EA 8 \
  'name:[[:space:]]*"?space_assembly_controller"?' \
  <<<"${controller_status}" || true)"
if ! grep -Eq 'state:[[:space:]]*"?running"?' <<<"${controller_block}"; then
  echo "错误：space_assembly_controller未处于running状态，请检查终端3。" >&2
  exit 3
fi

mkdir -p "${recording_output_root}"
run_id="benchmark_${bias_set}_${bias_id}"
recorder_pid=""
start_sentinel="$(mktemp "${recording_output_root}/.benchmark_start.XXXXXX")"

cleanup_sentinel() {
  rm -f -- "${start_sentinel}"
}
trap cleanup_sentinel EXIT

cancel_motion() {
  timeout 2s rostopic pub -1 /space_assembly/control/cancel std_msgs/Empty "{}" \
    >/dev/null 2>&1 || true
}

stop_recorder() {
  if [[ -n "${recorder_pid}" ]] && kill -0 "${recorder_pid}" 2>/dev/null; then
    kill -s INT -- "-${recorder_pid}" 2>/dev/null || true
    for _ in $(seq 1 150); do
      kill -0 "${recorder_pid}" 2>/dev/null || break
      sleep 0.1
    done
    if kill -0 "${recorder_pid}" 2>/dev/null; then
      kill -s TERM -- "-${recorder_pid}" 2>/dev/null || true
      for _ in $(seq 1 50); do
        kill -0 "${recorder_pid}" 2>/dev/null || break
        sleep 0.1
      done
    fi
    if kill -0 "${recorder_pid}" 2>/dev/null; then
      cancel_motion
      kill -s KILL -- "-${recorder_pid}" 2>/dev/null || true
    fi
    wait "${recorder_pid}" 2>/dev/null || true
  fi
}

on_interrupt() {
  echo
  echo "收到中断：正在取消轨迹并关闭记录器。" >&2
  cancel_motion
  stop_recorder
  exit 130
}
trap on_interrupt INT TERM

echo "启动 Benchmark：${bias_set}/${bias_id}"
setsid roslaunch space_assembly_bringup experiment.launch \
  recording:=trajectory \
  run_id:="${run_id}" \
  experiment_variant:=benchmark \
  bias_set:="${bias_set}" \
  bias_id:="${bias_id}" \
  group_trajectories:=false \
  recording_output_root:="${recording_output_root}" \
  shutdown_on_completion:=true &
recorder_pid=$!

# 必须先确认记录器已经订阅，随后才允许 planner 发布一次性轨迹。
ready=false
for _ in $(seq 1 100); do
  if ! kill -0 "${recorder_pid}" 2>/dev/null; then
    echo "错误：轨迹记录器在就绪前退出。" >&2
    cancel_motion
    wait "${recorder_pid}" || true
    exit 4
  fi
  trajectory_info="$(rostopic info /space_assembly/control/trajectory 2>/dev/null || true)"
  if grep -Fq "/trajectory_tracking_recorder" <<<"${trajectory_info}"; then
    ready=true
    break
  fi
  sleep 0.1
done
if [[ "${ready}" != true ]]; then
  echo "错误：10 s 内未确认记录器订阅轨迹。" >&2
  stop_recorder
  exit 4
fi

if ! "${script_directory}/send_trajectory_command.sh" trajectory:=benchmark \
  bias_set:="${bias_set}" bias_id:="${bias_id}"; then
  echo "错误：Benchmark 轨迹发送失败。" >&2
  cancel_motion
  stop_recorder
  exit 5
fi

deadline=$((SECONDS + timeout_seconds))
while kill -0 "${recorder_pid}" 2>/dev/null; do
  if ((SECONDS >= deadline)); then
    echo "错误：Benchmark 记录超过 ${timeout_seconds} s，已安全取消。" >&2
    cancel_motion
    stop_recorder
    exit 6
  fi
  sleep 1
done

set +e
wait "${recorder_pid}"
recorder_status=$?
set -e
recorder_pid=""
if [[ ${recorder_status} -ne 0 ]]; then
  echo "错误：轨迹记录器异常退出（${recorder_status}）。" >&2
  cancel_motion
  exit 7
fi

latest_directory="$(find "${recording_output_root}" -mindepth 1 -maxdepth 1 \
  -type d -name "*_${run_id}" -newer "${start_sentinel}" \
  -printf '%T@ %p\n' 2>/dev/null |
  sort -nr | head -n 1 | cut -d' ' -f2-)"
if [[ -z "${latest_directory}" ]]; then
  echo "错误：记录完成，但没有找到本轮输出目录。" >&2
  exit 8
fi
metadata_path="${latest_directory}/metadata.yaml"
completion_path="${latest_directory}/recording_complete.yaml"
if ! grep -Fxq "experiment_variant: benchmark" "${metadata_path}" 2>/dev/null ||
  ! grep -Fxq "bias_set: ${bias_set}" "${metadata_path}" 2>/dev/null ||
  ! grep -Fxq "bias_id: ${bias_id}" "${metadata_path}" 2>/dev/null ||
  ! grep -Fxq "status: complete" "${completion_path}" 2>/dev/null ||
  [[ ! "${completion_path}" -nt "${start_sentinel}" ]]; then
  echo "错误：本轮目录缺少一致的metadata或正常完成标志。" >&2
  cancel_motion
  exit 8
fi
for file in desired_trajectory.csv actual_trajectory.csv contact_wrench.csv \
  aligned_attachment_pose.csv; do
  if [[ ! -s "${latest_directory}/${file}" ]] ||
    [[ "$(wc -l <"${latest_directory}/${file}")" -lt 2 ]]; then
    echo "错误：本轮 ${file} 缺少有效数据行。" >&2
    cancel_motion
    exit 8
  fi
done

echo "Benchmark 已完成：${latest_directory}"
