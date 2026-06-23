#!/usr/bin/env bash
set -euo pipefail

ROBOT_ADDRESS="${ROBOT_IP:-${FRANKA_ROBOT_IP:-172.16.0.2}}"

if ! command -v echo_robot_state >/dev/null 2>&1; then
  echo "[check_franka_readonly] echo_robot_state not found. Run this inside the dev container after building the image."
  exit 1
fi

if ! command -v print_joint_poses >/dev/null 2>&1; then
  echo "[check_franka_readonly] print_joint_poses not found. libfranka examples were not installed correctly."
  exit 1
fi

echo "[check_franka_readonly] Running read-only checks against ${ROBOT_ADDRESS}"
echo "[check_franka_readonly] This script should not command robot motion."

echo "[check_franka_readonly] echo_robot_state"
echo_robot_state "${ROBOT_ADDRESS}"

echo "[check_franka_readonly] print_joint_poses"
print_joint_poses "${ROBOT_ADDRESS}"
