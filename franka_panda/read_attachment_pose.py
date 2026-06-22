#!/usr/bin/env python3
"""Load a MuJoCo XML and print a body's pose in local and world frames.

Example:
  python3 read_attachment_pose.py
  # Or edit FILE_BODY / FILE_QPOS below and run without arguments.
  python3 read_attachment_pose.py --xml panda_nohand.xml --body attachment
  python3 read_attachment_pose.py --qpos 0 0 0 -1.57 0 1.57 0.785
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np


SCRIPT_DIR = Path(__file__).resolve().parent

# File-local defaults. Edit these directly if you prefer not to pass CLI args.
DEFAULT_XML = "panda_nohand.xml"
FILE_BODY = "O_T_EE"
FILE_QPOS = np.array([1.57, 0, 0, -1.57079, 0, 1.57079, -0.7853], dtype=float)
# Example:
# FILE_QPOS = np.array([0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.785], dtype=float)

FILE_QPOS = np.array([0.07, 0.58, -0.95, -1.56, 0.00, 2.19, -0.60], dtype=float)


def quat_wxyz_to_xyzw(quat_wxyz: Sequence[float]) -> np.ndarray:
    quat = np.asarray(quat_wxyz, dtype=float)
    return quat[[1, 2, 3, 0]]


def quat_wxyz_to_rotmat(quat_wxyz: Sequence[float]) -> np.ndarray:
    w, x, y, z = np.asarray(quat_wxyz, dtype=float)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def flat_rotmat_to_rows(rotmat_flat: Sequence[float]) -> np.ndarray:
    return np.asarray(rotmat_flat, dtype=float).reshape(3, 3)


def format_vector(values: Iterable[float]) -> str:
    array = np.asarray(list(values), dtype=float).reshape(-1)
    return "[" + ", ".join(f"{value:.8f}" for value in array) + "]"


def resolve_xml_path(xml: str) -> Path:
    xml_path = Path(xml).expanduser()
    if xml_path.is_absolute():
        if xml_path.exists():
            return xml_path.resolve()
        raise FileNotFoundError(f"XML not found: {xml_path}")

    for base_dir in (Path.cwd(), SCRIPT_DIR):
        candidate = (base_dir / xml_path).resolve()
        if candidate.exists():
            return candidate

    raise FileNotFoundError(
        f"XML not found: {xml_path} (searched in {Path.cwd()} and {SCRIPT_DIR})"
    )


def normalize_qpos(qpos: Sequence[float] | np.ndarray | None, nq: int) -> np.ndarray | None:
    if qpos is None:
        return None

    qpos_array = np.asarray(qpos, dtype=float).reshape(-1)
    if qpos_array.size != nq:
        raise ValueError(f"qpos needs {nq} values, got {qpos_array.size}")
    return qpos_array


def print_pose(label: str, position: Sequence[float], quat_wxyz: Sequence[float], rotmat: np.ndarray) -> None:
    quat_xyzw = quat_wxyz_to_xyzw(quat_wxyz)

    print(f"{label}:")
    print(f"  position xyz       = {format_vector(position)}")
    print(f"  quaternion xyzw    = {format_vector(quat_xyzw)}")
    print("  rotation matrix R  =")
    for row in rotmat:
        print(f"    {format_vector(row)}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Read a MuJoCo body pose.")
    parser.add_argument(
        "--xml",
        default=None,
        help=f"MuJoCo XML path. Defaults to the file setting ({DEFAULT_XML}).",
    )
    parser.add_argument(
        "--body",
        default=None,
        help=f"Body name to query. Defaults to the file setting ({FILE_BODY}).",
    )
    parser.add_argument(
        "--qpos",
        type=float,
        nargs="*",
        default=None,
        help="Optional joint configuration. Overrides FILE_QPOS and must match model.nq exactly.",
    )
    args = parser.parse_args()

    import mujoco

    xml_path = resolve_xml_path(args.xml or DEFAULT_XML)
    body_name = args.body or FILE_BODY

    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)

    qpos = normalize_qpos(args.qpos if args.qpos is not None else FILE_QPOS, model.nq)
    if qpos is not None:
        data.qpos[:] = qpos

    mujoco.mj_forward(model, data)

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    if body_id < 0:
        raise ValueError(f"Body '{body_name}' not found in {xml_path}")

    local_pos = model.body_pos[body_id]
    local_quat_wxyz = model.body_quat[body_id]
    local_rotmat = quat_wxyz_to_rotmat(local_quat_wxyz)

    world_pos = data.xpos[body_id]
    world_quat_wxyz = data.xquat[body_id]
    world_rotmat = flat_rotmat_to_rows(data.xmat[body_id])

    print(f"model = {xml_path}")
    print(f"body  = {body_name}")
    print()
    print_pose("Local pose (relative to parent body)", local_pos, local_quat_wxyz, local_rotmat)
    print()
    print_pose("World pose (after mj_forward)", world_pos, world_quat_wxyz, world_rotmat)


if __name__ == "__main__":
    main()
