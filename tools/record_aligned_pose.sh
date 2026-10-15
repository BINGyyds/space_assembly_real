#!/usr/bin/env bash
set -euo pipefail
if [[ -f /opt/ros/noetic/setup.bash ]]; then source /opt/ros/noetic/setup.bash; fi
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then source /home/developer/catkin_ws/devel/setup.bash; fi
exec python3 "$(dirname "$(readlink -f "$0")")/record_aligned_pose.py" "$@"
