#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

if [[ -f "${REPO_ROOT}/devel/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${REPO_ROOT}/devel/setup.bash"
elif [[ -f /workspace/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /workspace/devel/setup.bash
fi

if ! command -v roslaunch >/dev/null 2>&1; then
  echo "[run_full_experiment] roslaunch not found. Please run inside ROS1 container or source ROS env."
  exit 1
fi

exec roslaunch on_orbit_bringup closed_loop_experiment.launch "$@"
