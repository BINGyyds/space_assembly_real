#!/usr/bin/env bash
set -euo pipefail
if [[ $# != 0 ]]; then echo '本脚本无需参数：tools/run_capture_replay.sh' >&2; exit 2; fi
if [[ -f /opt/ros/noetic/setup.bash ]]; then source /opt/ros/noetic/setup.bash; fi
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then source /home/developer/catkin_ws/devel/setup.bash; fi
exec python3 "$(cd "$(dirname "$0")" && pwd)/run_capture_replay.py"
