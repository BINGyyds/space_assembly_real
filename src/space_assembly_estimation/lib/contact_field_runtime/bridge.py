"""Read-only, pose-only boundary for the frozen hardware K60 single estimator.

This module imports the verified research API. It never imports ROS, receives
wrenches or controller outputs, loads evaluation files, or commands motion.
Matrices use metres; rotations are matrices, not Euler angles or twist vectors.
"""
from __future__ import annotations

import argparse
import contextlib
import csv
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import time

# Must precede NumPy/SciPy import, including when launched by a C++ process.
for _key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[_key] = "1"
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.dont_write_bytecode = True
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
API_PATH = HERE / "api.py"
MODEL_ID = "hardware_20260909_wrench_single60_frozen"
SOLVER_VERSION = "pcf_se3_single60_v1"
REGISTRATION_DOF = 6
INITIAL_GUESSES = 1
CONTRACT = {
    "model_id": MODEL_ID,
    "coordinate_convention": "base_T_male__base_T_target",
    "target_definition": "taught_female_with_aligned_male_identity",
    "units": "m_rad",
}
REQUIRED = set(CONTRACT) | {"request_id", "observations_base_male", "prior_base_target"}
MIN_SAMPLES, MAX_SAMPLES = 100, 10000
MAX_REQUEST_BYTES = 12_000_000
SE3_TOLERANCE = 1e-8


class RejectedRequest(ValueError):
    pass


def check_se3(value, label: str, batch: bool = False):
    """Reject malformed matrices; do not repair or orthogonalize observations."""
    raw = np.asarray(value)
    if raw.dtype.kind not in "fi":
        raise RejectedRequest(f"{label}: numeric arrays required")
    a = np.asarray(raw, dtype=np.float64)
    expected = (4, 4)
    if (batch and (a.ndim != 3 or a.shape[1:] != expected)) or (not batch and a.shape != expected):
        raise RejectedRequest(f"{label}: expected {'N x ' if batch else ''}4 x 4")
    if not np.isfinite(a).all():
        raise RejectedRequest(f"{label}: nonfinite entries")
    matrices = a if batch else a[None]
    if len(matrices) == 0:
        raise RejectedRequest(f"{label}: empty array")
    if np.max(np.abs(matrices[:, 3, :] - [0, 0, 0, 1])) > SE3_TOLERANCE:
        raise RejectedRequest(f"{label}: invalid homogeneous row")
    rotation = matrices[:, :3, :3]
    if (np.max(np.abs(rotation.swapaxes(1, 2) @ rotation - np.eye(3))) > SE3_TOLERANCE
            or np.max(np.abs(np.linalg.det(rotation) - 1.0)) > SE3_TOLERANCE):
        raise RejectedRequest(f"{label}: rotation is not SO(3)")
    return a.copy()


def validate_request(request):
    if not isinstance(request, dict) or set(request) != REQUIRED:
        raise RejectedRequest("Request must contain exactly the documented pose and contract fields")
    for key, expected in CONTRACT.items():
        if request[key] != expected:
            raise RejectedRequest(f"{key}: expected {expected!r}; no implicit frame/model conversion")
    rid = request["request_id"]
    if not isinstance(rid, str) or not rid or len(rid) > 128 or not rid.isprintable():
        raise RejectedRequest("request_id: require 1--128 printable characters")
    obs = check_se3(request["observations_base_male"], "observations_base_male", batch=True)
    prior = check_se3(request["prior_base_target"], "prior_base_target")
    if not MIN_SAMPLES <= len(obs) <= MAX_SAMPLES:
        raise RejectedRequest(f"Need {MIN_SAMPLES}--{MAX_SAMPLES} selected observations")
    # This gate does not thin or reweight the frozen observation sequence.
    unique_count = len(np.unique(obs.reshape(len(obs), 16), axis=0))
    if unique_count < MIN_SAMPLES:
        raise RejectedRequest("Fewer than 100 distinct observation matrices")
    return rid, obs, prior, unique_count


def json_safe(value):
    """JSON has no infinity; retain explicit flags for unbounded diagnostics."""
    if isinstance(value, dict):
        return {str(k): json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [json_safe(v) for v in value]
    if isinstance(value, (bool, np.bool_)):
        return bool(value)
    if isinstance(value, (int, np.integer)):
        return int(value)
    if isinstance(value, (float, np.floating)):
        return float(value) if math.isfinite(float(value)) else None
    return value


class FrozenHardwareRegistration:
    def __init__(self):
        started = time.perf_counter()
        # Loading by absolute module location avoids an unrelated module 'api'.
        spec = importlib.util.spec_from_file_location("frozen_hardware_k60_api", API_PATH)
        self.api = importlib.util.module_from_spec(spec)
        with contextlib.redirect_stdout(sys.stderr):
            spec.loader.exec_module(self.api)
            self.manifold, self.fields, metadata = self.api.resources("hardware")
        field = self.fields["single60"]
        if (self.api.REGISTRATION_DOF != REGISTRATION_DOF
                or self.api.SOLVER_VERSION != SOLVER_VERSION
                or self.api.INITIAL_GUESSES != INITIAL_GUESSES
                or self.api.K != 60 or field.local.knn_neighbors != 60
                or len(self.manifold.transforms) != 19843
                or int(np.count_nonzero(field.local.usable)) != 10577
                or not np.array_equal(self.manifold.reference_pose, np.zeros(6))
                or field.local.source != "20260909 exact source-paired offline; wrench"
                or not math.isclose(field.weight, 0.2379657218707821, abs_tol=0, rel_tol=0)):
            raise RuntimeError("Frozen hardware model identity or parameters do not match")
        if (not np.array_equal(field.reference_pose, self.manifold.reference_pose)
                or not np.array_equal(field.feature_scale, self.manifold.feature_scale)
                or not np.isfinite(field.feature_scale).all()
                or np.any(field.feature_scale <= 0)):
            raise RuntimeError("Manifold/model coordinate chart mismatch")
        # Do not rely only on API assertions: these explicit checks also run if
        # the caller accidentally uses Python's optimization (-O) flag.
        check_se3(self.manifold.transforms, "offline_manifold_transforms", batch=True)
        q = self.manifold.normalized_features_from_transforms(self.manifold.transforms)
        if (not np.isfinite(q).all()
                or not np.allclose(q[:, [0, 1, 3, 4, 5]], field.local.x, atol=1e-12, rtol=0)
                or not np.allclose(q[:, 2], field.local.y, atol=1e-12, rtol=0)
                or not np.isfinite(field.local.gradient[field.local.usable]).all()):
            raise RuntimeError("Full offline model coordinates/derivatives do not match")
        self.SE3 = __import__("space_assembly.common.se3_lie", fromlist=["SE3LieGroup"]).SE3LieGroup()
        self.metadata = {
            **CONTRACT, **metadata,
            "method": "single60", "iteration_budget": 20,
            "solver_version": SOLVER_VERSION, "registration_dof": REGISTRATION_DOF,
            "initial_guesses": INITIAL_GUESSES,
            "valid_offline_derivatives": int(np.count_nonzero(field.local.usable)),
            "feature_scale": field.feature_scale.tolist(),
            "reference_pose": field.reference_pose.tolist(),
            "lambda_value": field.weight,
            "api_path": str(API_PATH),
            "bridge_initialization_seconds": time.perf_counter() - started,
            "correction_limits_applied": False,
        }

    def validate_observations(self, request):
        rid, obs, prior, unique_count = validate_request(request)
        # Match existing C++ coverage definition, without changing the samples:
        # max norm of translation/rotation parts of Log(T_first^-1 T_i).
        first_inv = np.linalg.inv(obs[0])
        delta = np.array([self.SE3.log_se3(first_inv @ t) for t in obs])
        if not np.isfinite(delta).all():
            raise RejectedRequest("Nonfinite observation coverage in SE(3)")
        translation_coverage = float(np.linalg.norm(delta[:, :3], axis=1).max())
        rotation_coverage = float(np.linalg.norm(delta[:, 3:], axis=1).max())
        if translation_coverage < .005 or rotation_coverage < np.deg2rad(2):
            raise RejectedRequest("Input coverage below the current hardware 5 mm / 2 degree gate")
        return rid, obs, prior, unique_count, translation_coverage, rotation_coverage

    def process(self, request):
        started = time.perf_counter()
        rid, obs, prior, unique_count, translation_coverage, rotation_coverage = self.validate_observations(request)
        validation_seconds = time.perf_counter() - started
        solver_started = time.perf_counter()
        with contextlib.redirect_stdout(sys.stderr):
            estimate, history = self.api.solve("single60", obs, prior, self.manifold, self.fields)
        solver_seconds = time.perf_counter() - solver_started
        estimate = check_se3(estimate, "estimate_base_target")
        if not history or len(history) > 20:
            raise RuntimeError("Invalid solver history length")
        losses = np.array([h["loss"] for h in history], dtype=float)
        if not np.isfinite(losses).all() or np.any(losses < 0) or np.any(np.diff(losses) > 1e-12):
            raise RuntimeError("Invalid or nonmonotonic accepted solver losses")
        if any(int(h["used"]) != len(obs) for h in history):
            raise RuntimeError("Frozen all-observation solver changed its sample set")
        final = history[-1]
        diagnostics = {
            "observations": len(obs), "distinct_exact_matrices": unique_count,
            "translation_coverage_m": translation_coverage,
            "rotation_coverage_rad": rotation_coverage,
            "iterations": len(history), "reached_iteration_budget": len(history) == 20,
            "accepted_iterations": sum(bool(h["accepted"]) for h in history),
            "final_loss": float(final["loss"]), "final_rank": int(final["rank"]),
            "final_condition": final["condition"],
            "condition_is_finite": bool(np.isfinite(final["condition"])),
            "rank_deficient": int(final["rank"]) < REGISTRATION_DOF,
            "solver_version": SOLVER_VERSION, "registration_dof": REGISTRATION_DOF,
            "initial_guesses": INITIAL_GUESSES,
            "final_mean_neighborhood_radius": final["mean_neighborhood_radius"],
            "input_gate_passed": True,
            "numeric_result_valid": True,
            "pose_accuracy_certified": False,
            "correction_limits_applied": False,
            "history": history,
        }
        return json_safe({
            "type": "result", "request_id": rid, "status": "ok",
            "model_id": MODEL_ID, "method": "single60",
            "estimate_base_target": estimate.tolist(),
            "solver_seconds": solver_seconds,
            "validation_seconds": validation_seconds,
            "request_processing_seconds": time.perf_counter() - started,
            "diagnostics": diagnostics,
        })


def request_from_frozen_npz(path: Path, request_id: str):
    """Only the existing two-array pose-input schema is accepted."""
    if path.stat().st_size > MAX_REQUEST_BYTES:
        raise RejectedRequest("Pose input file too large")
    with np.load(path, allow_pickle=False) as data:
        if set(data.files) != {"observations", "prior"}:
            raise RejectedRequest("NPZ must contain exactly observations and prior")
        return {**CONTRACT, "request_id": request_id,
                "observations_base_male": data["observations"].copy(),
                "prior_base_target": data["prior"].copy()}


def verify_runtime_manifold_csv(path: Path, manifold):
    """Check the actual C++ reference CSV against every frozen model pose.

    This is a model-input preflight, not an observation/evaluation input path.
    Matching a row count alone is insufficient to establish a paired baseline.
    """
    axes = ["xi_x", "xi_y", "xi_z", "xi_rx", "xi_ry", "xi_rz"]
    with Path(path).open() as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames not in (axes, ["index"] + axes):
            raise RejectedRequest("Runtime manifold CSV must use the audited six xi/lambda columns")
        rows = []
        for row in reader:
            rows.append([float(row[key]) for key in axes])
            if len(rows) > 19843:
                raise RejectedRequest("Runtime manifold has more than 19843 positions")
    xi = np.asarray(rows, dtype=float)
    if xi.shape != (19843, 6) or not np.isfinite(xi).all():
        raise RejectedRequest("Runtime manifold shape or finite values differ from frozen model")
    from space_assembly.common.transformations import transforms_from_local_se3_features
    transforms = transforms_from_local_se3_features(xi, np.eye(4))
    check_se3(transforms, "runtime_manifold_csv", batch=True)
    if not np.allclose(transforms, manifold.transforms, atol=1e-12, rtol=0):
        raise RejectedRequest("Runtime C++ manifold coordinates differ from the frozen Python model")
    return {"source": str(Path(path).resolve()), "points": len(xi),
            "maximum_matrix_difference": float(np.max(np.abs(transforms - manifold.transforms))),
            "position_order_verified": True}


def strict_json_loads(line):
    def no_constants(token):
        raise RejectedRequest(f"Nonfinite JSON constant: {token}")
    def no_duplicate_keys(items):
        result = {}
        for key, value in items:
            if key in result:
                raise RejectedRequest(f"Duplicate JSON key: {key}")
            result[key] = value
        return result
    return json.loads(line, parse_constant=no_constants, object_pairs_hook=no_duplicate_keys)


def emit(record):
    sys.stdout.write(json.dumps(json_safe(record), allow_nan=False, separators=(",", ":")) + "\n")
    sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--stdio", action="store_true", help="persistent newline-delimited JSON requests")
    mode.add_argument("--input", type=Path, help="frozen pose-only observations/prior NPZ")
    parser.add_argument("--input-contract", choices=["hardware0909_taught_female"],
                        help="required explicit assertion for the historical NPZ schema")
    parser.add_argument("--request-id", default="offline_request")
    args = parser.parse_args()
    if args.input and args.input_contract != "hardware0909_taught_female":
        parser.error("--input requires --input-contract hardware0909_taught_female")
    if args.stdio and args.input_contract is not None:
        parser.error("JSON requests declare their own fixed contract")
    try:
        solver = FrozenHardwareRegistration()
    except Exception as exc:
        emit({"type": "startup_error", "status": "error", "error": str(exc)})
        return 2
    if args.input:
        try:
            result = solver.process(request_from_frozen_npz(args.input, args.request_id))
            result["initialization"] = solver.metadata
            emit(result)
            return 0
        except Exception as exc:
            emit({"type": "error", "request_id": args.request_id, "status": "error",
                  "error_class": type(exc).__name__, "error": str(exc)})
            return 2
    emit({"type": "ready", "status": "ready", "model": solver.metadata})
    while True:
        line = sys.stdin.buffer.readline(MAX_REQUEST_BYTES + 1)
        if not line:
            return 0
        if len(line) > MAX_REQUEST_BYTES:
            emit({"type": "error", "status": "error", "error": "Oversize request; service stopping"})
            return 2
        request = None
        try:
            request = strict_json_loads(line)
            emit(solver.process(request))
        except Exception as exc:
            rid = request.get("request_id") if isinstance(request, dict) else None
            emit({"type": "error", "request_id": rid, "status": "error",
                  "error_class": type(exc).__name__, "error": str(exc)})


if __name__ == "__main__":
    raise SystemExit(main())
