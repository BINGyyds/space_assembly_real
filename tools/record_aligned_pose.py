#!/usr/bin/env python3
"""Record the current attachment pose as the taught aligned target of an interface.

Run with the hardware stack up (tools/start_hardware.sh) and the parts mated in
the aligned state. Prints the aligned_attachment_pose block averaged over one
second; --write puts it into config/interfaces/<interface>/experiment.yaml with
approved: true (the file is tracked by git, so a replaced pose stays recoverable).
"""
import argparse
import math
import os
from pathlib import Path
import re
import threading

import numpy as np

CONFIG = Path(__file__).resolve().parent.parent / "src/space_assembly_bringup/config"


def rotation_vector(rotation):
    """SO(3) logarithm through the quaternion, accurate near pi as well."""
    r = rotation
    trace = np.trace(r)
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = np.array([0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s])
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        q = np.array([(r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s])
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        q = np.array([(r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s])
    else:
        s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        q = np.array([(r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s])
    if q[0] < 0.0:
        q = -q
    norm = np.linalg.norm(q[1:])
    return np.zeros(3) if norm < 1e-15 else 2.0 * math.atan2(norm, q[0]) * q[1:] / norm


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--interface", default=os.environ.get("SPACE_ASSEMBLY_INTERFACE", "lotus"))
    parser.add_argument("--write", action="store_true", help="write the pose into the interface configuration")
    args = parser.parse_args()

    import rospy
    from franka_msgs.msg import FrankaState
    rospy.init_node("record_aligned_pose", anonymous=True)
    robot = rospy.get_param("/space_assembly/config/robot")
    tcp = robot["tcp"]
    transform_ee_tcp = np.eye(4)
    transform_ee_tcp[:3, :3] = np.array(tcp["rotation_ee_tcp"], float).reshape(3, 3)
    transform_ee_tcp[:3, 3] = tcp["position_ee_tcp"]

    poses, done = [], threading.Event()

    def callback(message):
        if len(poses) < 100:
            poses.append(np.array(message.O_T_EE, float).reshape(4, 4, order="F") @ transform_ee_tcp)
        if len(poses) >= 100:
            done.set()

    rospy.Subscriber("/franka_state_controller/franka_states", FrankaState, callback, queue_size=10)
    if not done.wait(timeout=5.0):
        raise SystemExit("5 s 内未收到足够的 Franka 状态；请先启动 tools/start_hardware.sh")
    positions = np.array([pose[:3, 3] for pose in poses])
    u, _, vt = np.linalg.svd(sum(pose[:3, :3] for pose in poses))
    rotation = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    spread = 1000.0 * np.max(np.linalg.norm(positions - positions.mean(axis=0), axis=1))
    position = positions.mean(axis=0)

    block = (
        "  aligned_attachment_pose:\n"
        "    approved: true\n"
        f"    frame_id: {robot['base_frame_id']}\n"
        f"    tcp_frame_id: {tcp['tcp_frame_id']}\n"
        f"    position: [{', '.join(f'{v:.9f}' for v in position)}]\n"
        f"    orientation_rotation_vector: [{', '.join(f'{v:.9f}' for v in rotation_vector(rotation))}]\n"
    )
    print(f"# {args.interface}：1 s 内 {len(poses)} 个状态，位置最大偏离 {spread:.3f} mm")
    print(block, end="")
    if not args.write:
        return
    path = CONFIG / "interfaces" / args.interface / "experiment.yaml"
    text = path.read_text(encoding="utf-8")
    pattern = re.compile(r"^  aligned_attachment_pose:\n(?:^    .*\n)+", re.MULTILINE)
    previous = pattern.search(text)
    if previous is None:
        raise SystemExit(f"{path} 中没有 aligned_attachment_pose 段")
    print("# 原值：\n" + previous.group(0), end="")
    path.write_text(text[:previous.start()] + block + text[previous.end():], encoding="utf-8")
    print(f"# 已写入 {path}；重启控制栈后生效")


if __name__ == "__main__":
    main()
