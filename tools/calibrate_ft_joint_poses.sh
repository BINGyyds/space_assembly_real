#!/usr/bin/env bash
# 遇到错误立即退出，禁止使用未定义变量，并保留管道中的失败状态。
set -euo pipefail

# 加载系统 ROS 环境，保证 roslaunch、libfranka 和 franka_ros 相关包可见。
if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi

# 加载当前 catkin 工作区，保证自研 package 可见。
if [[ -f /home/developer/catkin_ws/devel/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /home/developer/catkin_ws/devel/setup.bash
fi

# 使用 libfranka 直连 Franka，按 YAML 中配置的关节目标逐点运动、
# 采集 FT sensor raw wrench 均值，并自动求解标定结果。
# 运行时不要同时启动 tools/start_hardware.sh 或 tools/start_control_stack.sh。
roslaunch space_assembly_bringup maintenance.launch \
  action:=ft_joint_calibration \
  "$@"

python3 - <<'PY'
from pathlib import Path
from datetime import date
import re
import shutil
import sys

try:
    import yaml
except ImportError:
    print("calibrate_ft_joint_poses: python3-yaml is unavailable; calibration result was left in /tmp", file=sys.stderr)
    raise SystemExit(1)

workspace = Path("/home/developer/catkin_ws")
calibration_path = Path("/tmp/space_assembly_ft_sensor_calibration.yaml")
robot_yaml_path = workspace / "src/space_assembly_bringup/config/robot.yaml"

if not calibration_path.exists():
    print(f"calibrate_ft_joint_poses: calibration result not found: {calibration_path}", file=sys.stderr)
    raise SystemExit(1)
if not robot_yaml_path.exists():
    print(f"calibrate_ft_joint_poses: robot.yaml not found: {robot_yaml_path}", file=sys.stderr)
    raise SystemExit(1)

calibration = yaml.safe_load(calibration_path.read_text()) or {}
if not calibration.get("valid", False):
    print("calibrate_ft_joint_poses: calibration result is not valid; robot.yaml was not updated", file=sys.stderr)
    raise SystemExit(1)

required = [
    "sensor_id",
    "calibration_version",
    "valid",
    "source",
    "mass",
    "center_of_mass_tcp",
    "force_bias_tcp",
    "torque_bias_tcp",
    "force_rmse",
    "torque_rmse",
    "condition_number",
    "sample_count",
]
missing = [key for key in required if key not in calibration]
if missing:
    print(f"calibrate_ft_joint_poses: calibration result is missing keys: {missing}", file=sys.stderr)
    raise SystemExit(1)

robot_yaml_text = robot_yaml_path.read_text()
robot_config = yaml.safe_load(robot_yaml_text) or {}
sensor_id = robot_config.get("sensor_extrinsics", {}).get("sensor_id")
if sensor_id and calibration["sensor_id"] != sensor_id:
    print(
        "calibrate_ft_joint_poses: calibration sensor_id does not match robot.yaml "
        f"({calibration['sensor_id']} != {sensor_id}); robot.yaml was not updated",
        file=sys.stderr,
    )
    raise SystemExit(1)

calibration["approved"] = True

def flow(value):
    if not isinstance(value, list):
        return str(value)
    return "[" + ", ".join(f"{float(item):.17g}" for item in value) + "]"

replacement = "\n".join(
    [
        f"# {date.today().isoformat()} 使用关节姿态自动采样得到的 FT 补偿标定。",
        "ft_compensation_calibration:",
        "  approved: true",
        f"  valid: {'true' if calibration['valid'] else 'false'}",
        f"  source: {calibration['source']}",
        f"  sensor_id: {calibration['sensor_id']}",
        f"  calibration_version: {calibration['calibration_version']}",
        f"  mass: {float(calibration['mass']):.17g}",
        f"  center_of_mass_tcp: {flow(calibration['center_of_mass_tcp'])}",
        f"  force_bias_tcp: {flow(calibration['force_bias_tcp'])}",
        f"  torque_bias_tcp: {flow(calibration['torque_bias_tcp'])}",
        f"  force_rmse: {float(calibration['force_rmse']):.17g}",
        f"  torque_rmse: {float(calibration['torque_rmse']):.17g}",
        f"  condition_number: {float(calibration['condition_number']):.17g}",
        f"  sample_count: {int(calibration['sample_count'])}",
        "",
    ]
)

backup_path = robot_yaml_path.with_suffix(robot_yaml_path.suffix + ".bak")
shutil.copy2(robot_yaml_path, backup_path)
pattern = re.compile(
    r"(?:^#.*\n)*^ft_compensation_calibration:\n(?:^[ \t].*\n?)*",
    re.MULTILINE,
)
if pattern.search(robot_yaml_text):
    updated_text = pattern.sub(replacement, robot_yaml_text, count=1)
else:
    updated_text = robot_yaml_text.rstrip() + "\n\n" + replacement
robot_yaml_path.write_text(updated_text)
print(f"calibrate_ft_joint_poses: updated {robot_yaml_path}")
print(f"calibrate_ft_joint_poses: backup saved to {backup_path}")
PY
