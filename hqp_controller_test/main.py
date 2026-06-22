from __future__ import annotations

import argparse
import faulthandler
import time
from pathlib import Path

import numpy as np

from robot_controller import RobotController


REPO_ROOT = Path(__file__).resolve().parent
DEFAULT_SCENE_XML = REPO_ROOT / "franka_panda" / "scene.xml"
DEFAULT_HOME_QPOS = np.array([1.57, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853], dtype=float)
CONTROL_DT = 0.001


def resolve_path(path_str: str | None, default_path: Path) -> Path:
    path = default_path if path_str is None else Path(path_str).expanduser()
    if not path.is_absolute():
        path = (REPO_ROOT / path).resolve()
    if not path.exists():
        raise FileNotFoundError(f"Path not found: {path}")
    return path


def make_pose_matrix(data, body_id: int) -> np.ndarray:
    pose = np.eye(4, dtype=float)
    pose[:3, :3] = np.asarray(data.xmat[body_id], dtype=float).reshape(3, 3)
    pose[:3, 3] = np.asarray(data.xpos[body_id], dtype=float)
    return pose


def torque_to_ctrl(model, data, tau: np.ndarray) -> np.ndarray:
    tau = np.asarray(tau, dtype=float).reshape(model.nu)

    gain = np.asarray(model.actuator_gainprm[: model.nu, 0], dtype=float)
    bias = np.asarray(model.actuator_biasprm[: model.nu, :3], dtype=float)
    gear = np.asarray(model.actuator_gear[: model.nu, 0], dtype=float)
    actuator_length = np.asarray(data.actuator_length[: model.nu], dtype=float)
    actuator_velocity = np.asarray(data.actuator_velocity[: model.nu], dtype=float)

    if np.any(np.isclose(gain, 0.0)):
        raise ValueError("Actuator gain contains zero, cannot map desired torque to ctrl.")
    if np.any(np.isclose(gear, 0.0)):
        raise ValueError("Actuator gear contains zero, cannot map desired torque to ctrl.")

    desired_force = tau / gear
    affine_bias = bias[:, 0] + bias[:, 1] * actuator_length + bias[:, 2] * actuator_velocity
    ctrl = (desired_force - affine_bias) / gain

    ctrl_range = np.asarray(model.actuator_ctrlrange[: model.nu], dtype=float)
    if ctrl_range.shape == (model.nu, 2):
        ctrl = np.clip(ctrl, ctrl_range[:, 0], ctrl_range[:, 1])

    return ctrl


def reset_to_home(mujoco, model, data) -> None:
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
    else:
        data.qpos[: DEFAULT_HOME_QPOS.size] = DEFAULT_HOME_QPOS
        data.qvel[:] = 0.0
        if model.nu >= DEFAULT_HOME_QPOS.size:
            data.ctrl[: DEFAULT_HOME_QPOS.size] = DEFAULT_HOME_QPOS

    mujoco.mj_forward(model, data)


def format_hqp_status(step_idx: int, status: dict | None) -> str:
    if status is None:
        return f"[step {step_idx:06d}] HQP done status=missing"

    return (
        f"[step {step_idx:06d}] HQP done "
        f"flag={status['overall_flag']} overall={status['overall_status']} "
        f"l0q={status['level0_status']}({status['level0_qp_status_flag']}) "
        f"l0a={status['level0_action_status']}({status['level0_action_flag']}) "
        f"t0={status['level0_solve_time_us']:.1f}us "
        f"l1q={status['level1_status']}({status['level1_qp_status_flag']}) "
        f"l1a={status['level1_action_status']}({status['level1_action_flag']}) "
        f"t1={status['level1_solve_time_us']:.1f}us "
        f"to1={status['level1_timeout_limit_us']:.1f}us "
        f"total={status['total_qp_solve_time_us']:.1f}us"
    )


def run_step(
    mujoco,
    model,
    data,
    controller: RobotController,
    pose_des: np.ndarray,
    control_frame: str,
    step_idx: int,
    log_hqp: bool,
    dump_timeout_s: float,
) -> None:
    q = np.asarray(data.qpos[: controller.nq], dtype=float).copy()
    v = np.asarray(data.qvel[: controller.nv], dtype=float).copy()
    zero_twist = np.zeros(6, dtype=float)

    if dump_timeout_s > 0.0:
        faulthandler.dump_traceback_later(dump_timeout_s, repeat=False)

    try:
        if control_frame == "body":
            tau = controller.impedance_control_optimization_cxx_body(
                q=q,
                v=v,
                pose_des=pose_des,
                body_twist_des=zero_twist,
                body_acc_twist_des=zero_twist,
                external_force=None,
            )
        else:
            tau = controller.impedance_control_optimization_cxx_world(
                q=q,
                v=v,
                pose_des=pose_des,
                world_twist_des=zero_twist,
                world_acc_twist_des=zero_twist,
                external_force=None,
            )
    except Exception as exc:
        if dump_timeout_s > 0.0:
            faulthandler.cancel_dump_traceback_later()
        print(f"[step {step_idx:06d}] HQP exception: {type(exc).__name__}: {exc}", flush=True)
        raise

    if dump_timeout_s > 0.0:
        faulthandler.cancel_dump_traceback_later()

    if log_hqp:
        print(format_hqp_status(step_idx, controller.last_hqp_status), flush=True)

    data.ctrl[:] = torque_to_ctrl(model, data, tau)
    mujoco.mj_step(model, data)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run HQP impedance control in MuJoCo.")
    parser.add_argument("--scene-xml", default=None, help="MuJoCo scene XML. Defaults to franka_panda/scene.xml.")
    parser.add_argument(
        "--robot-xml",
        default=None,
        help="Robot-only MJCF for Pinocchio. Defaults to panda_nohand.xml next to the scene file.",
    )
    parser.add_argument("--eef-frame", default="attachment", help="End-effector body/frame name.")
    parser.add_argument(
        "--control-frame",
        choices=("body", "world"),
        default="world",
        help="Select whether the impedance task Jacobian is evaluated in the body or world frame.",
    )
    parser.add_argument("--headless", action="store_true", help="Run without launching the MuJoCo viewer.")
    parser.add_argument("--steps", type=int, default=2000, help="Number of simulation steps in headless mode.")
    parser.add_argument("--quiet-hqp", action="store_true", help="Disable per-step HQP status logging.")
    parser.add_argument(
        "--hqp-timeout-dump-s",
        type=float,
        default=5.0,
        help="If one control step blocks longer than this, dump the Python stack. Set 0 to disable.",
    )
    return parser.parse_args()


def main() -> None:
    try:
        import mujoco
    except ModuleNotFoundError as exc:
        raise ModuleNotFoundError(
            "The 'mujoco' Python package is required to run main.py."
        ) from exc

    args = parse_args()

    scene_xml = resolve_path(args.scene_xml, DEFAULT_SCENE_XML)
    default_robot_xml = scene_xml.with_name("panda_nohand.xml")
    robot_xml = resolve_path(args.robot_xml, default_robot_xml)

    model = mujoco.MjModel.from_xml_path(str(scene_xml))
    model.opt.timestep = CONTROL_DT
    data = mujoco.MjData(model)
    reset_to_home(mujoco, model, data)

    controller = RobotController(
        robot_path=str(robot_xml),
        eef_name=args.eef_frame,
        dt=CONTROL_DT,
    )
    if controller.hqp_solver_cpp is None:
        raise RuntimeError(
            "hqp_fast_solver is not available. Build the C++ extension in hqp_build before running main.py."
        )

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, args.eef_frame)
    if body_id < 0:
        raise ValueError(f"Body '{args.eef_frame}' was not found in {scene_xml}.")

    pose_des = make_pose_matrix(data, body_id)
    log_hqp = not args.quiet_hqp
    dump_timeout_s = max(0.0, float(args.hqp_timeout_dump_s))

    if args.headless:
        for step_idx in range(args.steps):
            run_step(
                mujoco,
                model,
                data,
                controller,
                pose_des,
                control_frame=args.control_frame,
                step_idx=step_idx,
                log_hqp=log_hqp,
                dump_timeout_s=dump_timeout_s,
            )
    else:
        import mujoco.viewer

        timestep = CONTROL_DT
        with mujoco.viewer.launch_passive(model, data) as viewer:
            step_idx = 0
            while viewer.is_running():
                loop_start = time.perf_counter()
                run_step(
                    mujoco,
                    model,
                    data,
                    controller,
                    pose_des,
                    control_frame=args.control_frame,
                    step_idx=step_idx,
                    log_hqp=log_hqp,
                    dump_timeout_s=dump_timeout_s,
                )
                viewer.sync()
                step_idx += 1
                remaining = timestep - (time.perf_counter() - loop_start)
                if remaining > 0.0:
                    time.sleep(remaining)

    stats = controller.get_hqp_timing_statistics()
    print(
        "HQP solve stats:",
        f"calls={stats['call_count']}",
        f"avg={stats['average_ms']:.3f} ms",
        f"min={stats['min_ms']:.3f} ms",
        f"max={stats['max_ms']:.3f} ms",
    )


if __name__ == "__main__":
    main()
