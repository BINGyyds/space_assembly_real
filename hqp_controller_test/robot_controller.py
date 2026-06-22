from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np
import pinocchio as pin


def _load_hqp_solver():
    try:
        from hqp_fast_solver import HQPSolver  # type: ignore

        return HQPSolver, True, None
    except ImportError as exc:
        errors = [str(exc)]

    repo_root = Path(__file__).resolve().parent
    candidate_dirs = [
        repo_root,
        repo_root / "hqp_build",
        repo_root / "hqp_build" / "build",
    ]
    candidate_dirs.extend(
        path for path in (repo_root / "hqp_build").glob("build*") if path.is_dir()
    )

    seen = set()
    for candidate_dir in candidate_dirs:
        if not candidate_dir.exists():
            continue

        candidate_dir_str = str(candidate_dir)
        if candidate_dir_str in seen:
            continue
        seen.add(candidate_dir_str)

        if candidate_dir_str not in sys.path:
            sys.path.insert(0, candidate_dir_str)

        try:
            from hqp_fast_solver import HQPSolver  # type: ignore

            return HQPSolver, True, None
        except ImportError as exc:
            errors.append(f"{candidate_dir_str}: {exc}")

    return None, False, "; ".join(errors)


HQPSolver, HQP_SOLVER_AVAILABLE, HQP_SOLVER_IMPORT_ERROR = _load_hqp_solver()


class RobotController:
    def __init__(self, robot_path: str, eef_name: str, dt: float = 0.001):
        self.robot_path = Path(robot_path).resolve()
        self.pin_model, self.pin_data = self.upload_robot_model(str(self.robot_path))
        self.dt = float(dt)
        self.nq = self.pin_model.nq
        self.nv = self.pin_model.nv

        self.end_effector_id = self.pin_model.getFrameId(eef_name)
        if self.end_effector_id >= len(self.pin_model.frames):
            raise ValueError(f"Frame '{eef_name}' was not found in {self.robot_path}.")

        self.external_force_filter_alpha = 0.6
        self.filtered_external_force_prev = np.zeros(6)

        self.init_joint_limits()

        self.hqp_solver_cpp = HQPSolver(n_joints=self.nv, dt=self.dt) if HQP_SOLVER_AVAILABLE else None

        self.hqp_total_time = 0.0
        self.hqp_call_count = 0
        self.hqp_min_time = float("inf")
        self.hqp_max_time = 0.0
        self.last_hqp_status = None

    def init_joint_limits(self) -> None:
        self.q_min = np.asarray(self.pin_model.lowerPositionLimit[: self.nv], dtype=float).copy()
        self.q_max = np.asarray(self.pin_model.upperPositionLimit[: self.nv], dtype=float).copy()

        velocity_limit = np.full(self.nv, 0.3, dtype=float)
        self.v_max = velocity_limit
        self.v_min = -velocity_limit

        panda_tau_limit = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0], dtype=float)
        if panda_tau_limit.size != self.nv:
            panda_tau_limit = np.full(self.nv, 87.0, dtype=float)
        self.tau_max = panda_tau_limit
        self.tau_min = -panda_tau_limit

    def upload_robot_model(self, robot_path: str):
        model_path = Path(robot_path).resolve()
        suffix = model_path.suffix.lower()

        if suffix == ".urdf":
            pin_model = pin.buildModelFromUrdf(str(model_path))
        elif suffix == ".xml":
            try:
                pin_model = pin.buildModelFromMJCF(str(model_path))
            except RuntimeError as exc:
                raise RuntimeError(
                    f"Pinocchio failed to load '{model_path}'. "
                    "For the controller, use a robot-only MJCF such as 'panda_nohand.xml' instead of the scene wrapper."
                ) from exc
        else:
            raise ValueError(f"Unsupported robot model format: {model_path.suffix}")

        return pin_model, pin_model.createData()

    def get_jacobian(self, q: np.ndarray) -> np.ndarray:
        pin.forwardKinematics(self.pin_model, self.pin_data, q)
        pin.updateFramePlacements(self.pin_model, self.pin_data)
        return pin.computeFrameJacobian(
            self.pin_model,
            self.pin_data,
            q,
            self.end_effector_id,
            pin.ReferenceFrame.WORLD,
        ).copy()

    def get_jacobian_body(self, q: np.ndarray) -> np.ndarray:
        pin.forwardKinematics(self.pin_model, self.pin_data, q)
        pin.updateFramePlacements(self.pin_model, self.pin_data)
        return pin.computeFrameJacobian(
            self.pin_model,
            self.pin_data,
            q,
            self.end_effector_id,
            pin.ReferenceFrame.LOCAL,
        ).copy()

    def get_jacobian_dot(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        pin.computeAllTerms(self.pin_model, self.pin_data, q, v)
        pin.updateFramePlacements(self.pin_model, self.pin_data)
        return pin.getFrameJacobianTimeVariation(
            self.pin_model,
            self.pin_data,
            self.end_effector_id,
            pin.ReferenceFrame.WORLD,
        ).copy()

    def get_jacobian_dot_body(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        pin.computeAllTerms(self.pin_model, self.pin_data, q, v)
        pin.updateFramePlacements(self.pin_model, self.pin_data)
        return pin.getFrameJacobianTimeVariation(
            self.pin_model,
            self.pin_data,
            self.end_effector_id,
            pin.ReferenceFrame.LOCAL,
        ).copy()

    def get_eef_state(self, q: np.ndarray, v: np.ndarray):
        pin.forwardKinematics(self.pin_model, self.pin_data, q, v)
        pin.updateFramePlacements(self.pin_model, self.pin_data)
        transform = self.pin_data.oMf[self.end_effector_id]
        jacobian = pin.computeFrameJacobian(
            self.pin_model,
            self.pin_data,
            q,
            self.end_effector_id,
            pin.ReferenceFrame.WORLD,
        )
        return transform.translation.copy(), transform.rotation.copy(), (jacobian @ v).copy()

    def getM(self, q: np.ndarray) -> np.ndarray:
        pin.crba(self.pin_model, self.pin_data, q)
        return self.pin_data.M.copy()

    def getC(self, q: np.ndarray, v: np.ndarray) -> np.ndarray:
        pin.computeCoriolisMatrix(self.pin_model, self.pin_data, q, v)
        return self.pin_data.C.copy()

    def getG(self, q: np.ndarray) -> np.ndarray:
        return pin.computeGeneralizedGravity(self.pin_model, self.pin_data, q)

    def joint_space_inverse_dynamics(
        self,
        q: np.ndarray,
        v: np.ndarray,
        desired_joint_acc: np.ndarray,
    ) -> np.ndarray:
        pin.computeAllTerms(self.pin_model, self.pin_data, q, v)
        pin.updateFramePlacements(self.pin_model, self.pin_data)
        M = self.getM(q)
        C = self.getC(q, v)
        G = self.getG(q)
        return M @ desired_joint_acc + C @ v + G

    def _normalize_jacobian_frame(self, frame: str) -> str:
        normalized = (frame or "world").lower()
        if normalized not in {"world", "body"}:
            raise ValueError(f"Unsupported frame '{frame}'. Expected 'world' or 'body'.")
        return normalized

    def _get_jacobian_by_frame(self, q: np.ndarray, frame: str = "world") -> np.ndarray:
        if self._normalize_jacobian_frame(frame) == "body":
            return self.get_jacobian_body(q)
        return self.get_jacobian(q)

    def _get_jacobian_dot_by_frame(self, q: np.ndarray, v: np.ndarray, frame: str = "world") -> np.ndarray:
        if self._normalize_jacobian_frame(frame) == "body":
            return self.get_jacobian_dot_body(q, v)
        return self.get_jacobian_dot(q, v)

    def compute_manipulability(self, q: np.ndarray, frame: str = "world") -> float:
        J = self._get_jacobian_by_frame(q, frame=frame)
        det_jjt = np.linalg.det(J @ J.T)
        return float(np.sqrt(max(det_jjt, 1e-12)))

    def compute_sigma_min(self, q: np.ndarray, frame: str = "world") -> float:
        J = self._get_jacobian_by_frame(q, frame=frame)
        singular_values = np.linalg.svd(J, compute_uv=False)
        return float(singular_values[-1])

    def _compute_sigma_min_gradient(
        self,
        q_current: np.ndarray,
        frame: str = "world",
        delta_q: float = 1e-5,
    ):
        frame = self._normalize_jacobian_frame(frame)
        q_current = np.asarray(q_current, dtype=float).reshape(self.nv)
        grad_sigma_min = np.zeros(self.nv, dtype=float)
        sigma_min = self.compute_sigma_min(q_current, frame=frame)

        for index in range(self.nv):
            q_plus = q_current.copy()
            q_minus = q_current.copy()
            q_plus[index] += delta_q
            q_minus[index] -= delta_q
            sigma_plus = self.compute_sigma_min(q_plus, frame=frame)
            sigma_minus = self.compute_sigma_min(q_minus, frame=frame)
            grad_sigma_min[index] = (sigma_plus - sigma_minus) / (2.0 * delta_q)

        return sigma_min, grad_sigma_min

    def _impedance_control_optimization_cxx(
        self,
        q: np.ndarray,
        v: np.ndarray,
        pose_des: np.ndarray,
        twist_des: np.ndarray,
        acc_twist_des: np.ndarray,
        external_force: Optional[np.ndarray] = None,
        frame: str = "body",
    ) -> np.ndarray:
        if self.hqp_solver_cpp is None:
            raise RuntimeError(
                "C++ HQP solver is not available. "
                f"Import error: {HQP_SOLVER_IMPORT_ERROR or 'unknown error'}"
            )

        frame = self._normalize_jacobian_frame(frame)
        self.last_hqp_status = {}

        q = np.asarray(q, dtype=float).reshape(self.nv)
        v = np.asarray(v, dtype=float).reshape(self.nv)

        pose_des = np.asarray(pose_des, dtype=float)
        if pose_des.shape != (4, 4):
            raise ValueError(f"pose_des must be a 4x4 homogeneous matrix, got {pose_des.shape}.")

        twist_des = np.zeros(6) if twist_des is None else np.asarray(twist_des, dtype=float)
        acc_twist_des = (
            np.zeros(6) if acc_twist_des is None else np.asarray(acc_twist_des, dtype=float)
        )
        twist_des = twist_des.reshape(6, 1)
        acc_des_task = acc_twist_des.reshape(6, 1)

        if external_force is not None:
            current_raw_force = np.asarray(external_force, dtype=float).reshape(-1)
            if current_raw_force.size == 3:
                current_raw_force = np.concatenate([current_raw_force, np.zeros(3, dtype=float)])
            elif current_raw_force.size != 6:
                raise ValueError(
                    f"external_force must have 3 or 6 elements, got {current_raw_force.size}."
                )
            filtered_force = (
                self.external_force_filter_alpha * current_raw_force
                + (1.0 - self.external_force_filter_alpha) * self.filtered_external_force_prev
            )
            self.filtered_external_force_prev = filtered_force.copy()
            external_force_to_use = filtered_force
        else:
            external_force_to_use = np.zeros(6, dtype=float)
            self.filtered_external_force_prev = np.zeros(6, dtype=float)

        current_pos, current_rot, _ = self.get_eef_state(q, v)
        pose_cur = np.eye(4, dtype=float)
        pose_cur[:3, :3] = current_rot
        pose_cur[:3, 3] = current_pos

        J = self._get_jacobian_by_frame(q, frame=frame)
        J_dot = self._get_jacobian_dot_by_frame(q, v, frame=frame)
        current_vel = (J @ v).reshape(6, 1)

        M = self.getM(q)

        M_inv = np.linalg.inv(M)
        lambda_inv = J @ M_inv @ J.T
        lambda_matrix = np.linalg.pinv(lambda_inv, rcond=1e-8)

        h_transpose_h = 0.003 * float(np.dot(external_force_to_use, external_force_to_use))
        alpha = float(np.clip(np.tanh(h_transpose_h), 0.0, 0.4))

        K_r = np.diag(np.array([300.0, 300.0, 300.0, 50.0, 50.0, 50.0], dtype=float))
        K_r[:3, :3] = (1.0 - alpha) * K_r[:3, :3]
        D_r = np.diag(np.array([50.0, 50.0, 50.0, 10.0, 10.0, 10.0], dtype=float))

        desired_pose_se3 = pin.SE3(pose_des[:3, :3], pose_des[:3, 3])
        current_pose_se3 = pin.SE3(pose_cur[:3, :3], pose_cur[:3, 3])
        pose_error_twist = pin.log6(desired_pose_se3.inverse() * current_pose_se3).vector.reshape(6, 1)
        f_r = D_r @ (twist_des - current_vel) - K_r @ pose_error_twist

        J_inertia_inv = M_inv @ J.T @ lambda_matrix
        N = np.eye(self.nv, dtype=float) - J_inertia_inv @ J

        manipulability = self.compute_manipulability(q, frame=frame)
        if manipulability > 0.1:
            q_ddot_null_desired = -10.0 * v.reshape(self.nv, 1)
        else:
            sigma_min, grad_sigma_min = self._compute_sigma_min_gradient(q, frame=frame, delta_q=1e-5)
            sigma_threshold = 0.10
            eta = float(np.clip((sigma_threshold - sigma_min) / max(sigma_threshold, 1e-9), 0.0, 1.0))

            damping_gain = 2.0 + 18.0 * eta
            singularity_gain = 2000.0 * eta

            damping_term = -damping_gain * v.reshape(self.nv, 1)
            singularity_dir = grad_sigma_min.reshape(self.nv, 1)
            singularity_dir_norm = np.linalg.norm(singularity_dir)
            if singularity_dir_norm > 1e-10:
                singularity_dir = singularity_dir / singularity_dir_norm
            else:
                singularity_dir = np.zeros((self.nv, 1), dtype=float)

            q_ddot_null_desired = damping_term + singularity_gain * singularity_dir
            q_ddot_null_desired = damping_term 

        start_time = time.perf_counter()
        hqp_result = self.hqp_solver_cpp.solve(
            q_current=q,
            v_current=v,
            J=J,
            J_dot=J_dot,
            M=M,
            N =N,
            Lambda_inv=lambda_inv,
            f_r=f_r.flatten(),
            acc_des_task=acc_des_task.flatten(),
            q_ddot_null_desired=q_ddot_null_desired.flatten(),
            q_min=self.q_min,
            q_max=self.q_max,
            v_min=self.v_min,
            v_max=self.v_max,
            tau_min=self.tau_min,
            tau_max=self.tau_max,
        )
        solve_time = time.perf_counter() - start_time

        self.hqp_total_time += solve_time
        self.hqp_call_count += 1
        self.hqp_min_time = min(self.hqp_min_time, solve_time)
        self.hqp_max_time = max(self.hqp_max_time, solve_time)

        q_ddot_task_optimal = np.asarray(hqp_result.q_ddot_task_optimal, dtype=float).reshape(self.nv)
        q_ddot_null_optimal = np.asarray(hqp_result.q_ddot_null_optimal, dtype=float).reshape(self.nv)

        tau_null_final = M @ N @ q_ddot_null_optimal
        tau_task_part = self.joint_space_inverse_dynamics(q, v, q_ddot_task_optimal)
        tau_final = (tau_task_part + tau_null_final).reshape(self.nv)

        self.last_hqp_status = {
            "overall_flag": int(hqp_result.overall_flag),
            "overall_status": hqp_result.overall_status,
            "level0_qp_status_flag": int(hqp_result.level0_qp_status_flag),
            "level1_qp_status_flag": int(hqp_result.level1_qp_status_flag),
            "level0_status": hqp_result.level0_status,
            "level1_status": hqp_result.level1_status,
            "level0_action_flag": int(hqp_result.level0_action_flag),
            "level1_action_flag": int(hqp_result.level1_action_flag),
            "level0_action_status": hqp_result.level0_action_status,
            "level1_action_status": hqp_result.level1_action_status,
            "level0_iter": int(hqp_result.level0_iter),
            "level1_iter": int(hqp_result.level1_iter),
            "level0_solve_time_us": float(hqp_result.level0_solve_time_us),
            "level1_solve_time_us": float(hqp_result.level1_solve_time_us),
            "total_qp_solve_time_us": float(hqp_result.total_qp_solve_time_us),
            "level1_timeout_limit_us": float(hqp_result.level1_timeout_limit_us),
            "level0_solution_finite": bool(hqp_result.level0_solution_finite),
            "level1_solution_finite": bool(hqp_result.level1_solution_finite),
            "level0_bound_violation": float(hqp_result.level0_bound_violation),
            "level1_zero_feasibility_violation": float(hqp_result.level1_zero_feasibility_violation),
            "tau_solution_finite": bool(np.isfinite(tau_final).all()),
            "solve_wall_time_ms": solve_time * 1000.0,
        }

        return tau_final

    def impedance_control_optimization_cxx_body(
        self,
        q: np.ndarray,
        v: np.ndarray,
        pose_des: np.ndarray,
        body_twist_des: np.ndarray,
        body_acc_twist_des: np.ndarray,
        external_force: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        return self._impedance_control_optimization_cxx(
            q=q,
            v=v,
            pose_des=pose_des,
            twist_des=body_twist_des,
            acc_twist_des=body_acc_twist_des,
            external_force=external_force,
            frame="body",
        )

    def impedance_control_optimization_cxx_world(
        self,
        q: np.ndarray,
        v: np.ndarray,
        pose_des: np.ndarray,
        world_twist_des: np.ndarray,
        world_acc_twist_des: np.ndarray,
        external_force: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        return self._impedance_control_optimization_cxx(
            q=q,
            v=v,
            pose_des=pose_des,
            twist_des=world_twist_des,
            acc_twist_des=world_acc_twist_des,
            external_force=external_force,
            frame="world",
        )

    def get_hqp_timing_statistics(self) -> dict:
        average_ms = 0.0
        if self.hqp_call_count > 0:
            average_ms = (self.hqp_total_time / self.hqp_call_count) * 1000.0

        min_ms = 0.0 if self.hqp_min_time == float("inf") else self.hqp_min_time * 1000.0
        max_ms = self.hqp_max_time * 1000.0

        return {
            "call_count": self.hqp_call_count,
            "average_ms": average_ms,
            "min_ms": min_ms,
            "max_ms": max_ms,
            "total_s": self.hqp_total_time,
        }

    def reset_hqp_timing_statistics(self) -> None:
        self.hqp_total_time = 0.0
        self.hqp_call_count = 0
        self.hqp_min_time = float("inf")
        self.hqp_max_time = 0.0
        self.last_hqp_status = None
