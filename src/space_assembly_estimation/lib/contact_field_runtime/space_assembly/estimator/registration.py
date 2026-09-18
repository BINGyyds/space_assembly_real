from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .manifold import ContactManifold
from space_assembly.common.se3_lie import SE3LieGroup
from space_assembly.common.transformations import inverse_transform, inverse_transforms, mean_transform


_SE3 = SE3LieGroup()


class PoseProjector(Protocol):
    """接触流形投影器接口。"""

    def project_transforms(self, query_transforms: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        ...


@dataclass(frozen=True)
class RegistrationResult:
    """一次 contact manifold registration 的结果。"""

    base_t_socket: np.ndarray
    iterations: int
    mean_projection_distance: float
    history: list[dict[str, float]]


@dataclass(frozen=True)
class LocalNormalRegistrationConfig:
    """局部流形法向配准的冻结参数。"""

    knn_neighbors: int = 20
    enable_quality_gate: bool = True
    enable_robustification: bool = True
    trim_fraction: float = 0.10
    huber_delta: float = 0.10
    damping: float = 0.005
    iterations: int = 20
    translation_fd_step_m: float = 1e-5
    rotation_fd_step_rad: float = 1e-4
    max_translation_step_m: float = 0.003
    max_rotation_step_rad: float = np.deg2rad(1.0)
    translation_parameter_scale_m: float = 0.002
    rotation_parameter_scale_rad: float = np.deg2rad(1.0)
    max_eigenvalue_ratio: float = 0.50
    max_knn_distance: float = 1.50
    min_quality_observations: int = 20
    max_lm_trials: int = 6
    damping_increase_factor: float = 10.0
    damping_decrease_factor: float = 0.3
    svd_relative_cutoff: float = 1e-6
    relative_loss_tolerance: float = 1e-5
    translation_tolerance_m: float = 1e-6
    rotation_tolerance_rad: float = np.deg2rad(0.01)

    def validate(self, manifold_size: int) -> None:
        if not isinstance(self.enable_quality_gate, bool):
            raise ValueError("enable_quality_gate必须为布尔值。")
        if not isinstance(self.enable_robustification, bool):
            raise ValueError("enable_robustification必须为布尔值。")
        if not 3 <= self.knn_neighbors <= manifold_size:
            raise ValueError(
                "knn_neighbors 必须位于 [3, 离线流形点数]，"
                f"实际为 {self.knn_neighbors}/{manifold_size}。"
            )
        if not 0.0 <= self.trim_fraction < 1.0:
            raise ValueError("trim_fraction 必须位于 [0, 1)。")
        positive = {
            "huber_delta": self.huber_delta,
            "damping": self.damping,
            "iterations": float(self.iterations),
            "translation_fd_step_m": self.translation_fd_step_m,
            "rotation_fd_step_rad": self.rotation_fd_step_rad,
            "max_translation_step_m": self.max_translation_step_m,
            "max_rotation_step_rad": self.max_rotation_step_rad,
            "translation_parameter_scale_m": self.translation_parameter_scale_m,
            "rotation_parameter_scale_rad": self.rotation_parameter_scale_rad,
            "max_eigenvalue_ratio": self.max_eigenvalue_ratio,
            "max_knn_distance": self.max_knn_distance,
            "max_lm_trials": float(self.max_lm_trials),
            "damping_increase_factor": self.damping_increase_factor,
            "damping_decrease_factor": self.damping_decrease_factor,
            "svd_relative_cutoff": self.svd_relative_cutoff,
            "relative_loss_tolerance": self.relative_loss_tolerance,
            "translation_tolerance_m": self.translation_tolerance_m,
            "rotation_tolerance_rad": self.rotation_tolerance_rad,
        }
        invalid = [name for name, value in positive.items() if not np.isfinite(value) or value <= 0.0]
        if invalid:
            raise ValueError(f"局部法向配准参数必须为有限正数: {invalid}。")
        if self.min_quality_observations < 5:
            raise ValueError("min_quality_observations 不能小于五维待估参数数目。")
        if self.damping_increase_factor <= 1.0:
            raise ValueError("damping_increase_factor 必须大于 1。")
        if not 0.0 < self.damping_decrease_factor < 1.0:
            raise ValueError("damping_decrease_factor 必须位于 (0, 1)。")
        if not 0.0 < self.max_eigenvalue_ratio < 1.0:
            raise ValueError("max_eigenvalue_ratio 必须位于 (0, 1)。")
        if not 0.0 < self.svd_relative_cutoff < 1.0:
            raise ValueError("svd_relative_cutoff 必须位于 (0, 1)。")


@dataclass(frozen=True)
class NormalResidualDiagnostics:
    """一组观测相对于离线流形的法向残差统计。"""

    count: int
    quality_count: int
    inlier_count: int
    robust_loss: float
    rmse: float
    mean_absolute_residual: float
    median_eigenvalue_ratio: float
    median_knn_distance: float


@dataclass(frozen=True)
class LocalNormalRegistrationResult:
    """局部流形法向鲁棒 LM/SVD 配准结果。"""

    base_t_socket: np.ndarray
    iterations: int
    training_initial: NormalResidualDiagnostics
    training_final: NormalResidualDiagnostics
    validation_initial: NormalResidualDiagnostics | None
    validation_final: NormalResidualDiagnostics | None
    history: list[dict[str, float]]


@dataclass(frozen=True)
class _NormalResidualState:
    """一次单尺度局部法向建模及鲁棒权重状态。"""

    features: np.ndarray
    centers: np.ndarray
    normals: np.ndarray
    residuals: np.ndarray
    eigenvalue_ratios: np.ndarray
    knn_distances: np.ndarray
    quality_mask: np.ndarray
    inlier_mask: np.ndarray
    weights: np.ndarray
    robust_loss: float


def estimate_socket_pose(
    observation_base_t_tool: np.ndarray,
    initial_base_t_socket: np.ndarray,
    manifold: ContactManifold,
    projector: PoseProjector | None = None,
    observation_weights: np.ndarray | None = None,
    iterations: int = 50,
    tolerance_translation: float = 1e-7,
    tolerance_rotation: float = np.deg2rad(1e-3),
) -> RegistrationResult:
    """由在线 B_T_p 接触观测估计 B_T_h。"""
    observations = np.asarray(observation_base_t_tool, dtype=np.float64)
    if observations.ndim != 3 or observations.shape[1:] != (4, 4):
        raise ValueError(f"observation_base_t_tool 必须是形状 (N, 4, 4)，实际为 {observations.shape}。")
    if observations.shape[0] == 0:
        raise ValueError("至少需要一个在线接触观测。")
    if observation_weights is None:
        weights = np.full(observations.shape[0], 1.0 / observations.shape[0])
    else:
        weights = np.asarray(observation_weights, dtype=np.float64).reshape((-1,))
        if weights.shape[0] != observations.shape[0]:
            raise ValueError("observation_weights 数量必须与观测数量一致。")
        if np.any(weights < 0.0) or not np.any(weights > 0.0):
            raise ValueError("observation_weights 必须非负且至少包含一个正值。")
        weights = weights / weights.sum()

    base_t_socket = np.asarray(initial_base_t_socket, dtype=np.float64).reshape((4, 4)).copy()
    socket_t_tool_observed = np.einsum("ij,njk->nik", inverse_transform(base_t_socket), observations)
    pose_projector = manifold if projector is None else projector

    history: list[dict[str, float]] = []
    mean_distance = float("nan")
    for iteration in range(iterations):
        reference_mats, distances, _ = pose_projector.project_transforms(socket_t_tool_observed)
        update_candidates = np.einsum(
            "nij,njk->nik",
            socket_t_tool_observed,
            inverse_transforms(reference_mats),
        )
        socket_update = mean_transform(update_candidates, weights=weights)
        mean_distance = float(np.average(distances, weights=weights))
        update_translation = float(np.linalg.norm(socket_update[:3, 3]))
        update_rotation = float(Rotation.from_matrix(socket_update[:3, :3]).magnitude())

        base_t_socket = base_t_socket @ socket_update
        socket_t_tool_observed = np.einsum("ij,njk->nik", inverse_transform(socket_update), socket_t_tool_observed)
        history.append(
            {
                "iteration": float(iteration),
                "mean_projection_distance": mean_distance,
                "update_translation_m": update_translation,
                "update_rotation_rad": update_rotation,
            }
        )
        if update_translation < tolerance_translation and update_rotation < tolerance_rotation:
            break

    return RegistrationResult(
        base_t_socket=base_t_socket,
        iterations=len(history),
        mean_projection_distance=mean_distance,
        history=history,
    )


def estimate_socket_pose_symmetric_cmr(
    observation_base_t_tool: np.ndarray,
    initial_base_t_socket: np.ndarray,
    manifold: ContactManifold,
    *,
    config: LocalNormalRegistrationConfig | None = None,
    optimize_axial: bool = True,
) -> RegistrationResult:
    """用双侧对称法向投影估计 ``B_T_h``。

    默认使用六自由度右乘更新；False 仅用于复现历史五维记录。

    这是Negi等接触流形配准在本文任务中的单初值对照：在线侧和离线侧
    分别由局部PCA估计法向，两侧点到面投影取平均后直接聚合更新。为公平
    比较，特征标准化、六自由度任务空间和单步限幅与PCF一致；本函数
    不使用质量门控、trim、Huber、LM接受规则或SVD方向截断。
    """
    observations = _validate_transform_batch(
        observation_base_t_tool,
        name="observation_base_t_tool",
        require_nonempty=True,
    )
    params = LocalNormalRegistrationConfig() if config is None else config
    manifold_features = manifold.normalized_features_from_transforms(
        manifold.transforms
    )
    params.validate(manifold_features.shape[0])
    base_t_socket = _validate_transform(
        initial_base_t_socket,
        "initial_base_t_socket",
    ).copy()
    neighbors = min(
        int(params.knn_neighbors),
        int(observations.shape[0]),
        int(manifold_features.shape[0]),
    )
    if neighbors < 3:
        raise ValueError("Symmetric CMR至少需要3个在线接触观测。")

    history: list[dict[str, float]] = []
    objective = float("inf")
    for iteration in range(params.iterations):
        features = _normalized_observation_features(
            base_t_socket,
            observations,
            manifold,
        )
        reference_centers, reference_normals, _, _ = _local_normal_models(
            features,
            manifold,
            manifold_features,
            neighbors,
        )

        # 在线法向随当前目标估计重新计算；这正是与RN-CMR不同的核心。
        online_tree = cKDTree(features)
        _, online_indices = online_tree.query(features, k=neighbors)
        online_neighborhoods = features[
            np.asarray(online_indices, dtype=np.int64)
        ]
        online_centered = online_neighborhoods - np.mean(
            online_neighborhoods,
            axis=1,
        )[:, None, :]
        online_covariance = np.einsum(
            "nki,nkj->nij",
            online_centered,
            online_centered,
        ) / float(neighbors - 1)
        _, online_eigenvectors = np.linalg.eigh(online_covariance)
        online_normals = online_eigenvectors[:, :, 0]

        displacement = features - reference_centers
        reference_projection = (
            np.einsum("ni,ni->n", displacement, reference_normals)[:, None]
            * reference_normals
        )
        online_projection = (
            np.einsum("ni,ni->n", displacement, online_normals)[:, None]
            * online_normals
        )
        symmetric_projection = 0.5 * (
            reference_projection + online_projection
        )
        objective = float(
            0.5 * np.mean(np.sum(symmetric_projection**2, axis=1))
        )

        # 把平均投影恢复为物理量；默认保留完整六维。
        update_six = (
            np.mean(symmetric_projection, axis=0) * manifold.feature_scale
        )
        update = np.array(
            [
                update_six[0],
                update_six[1],
                update_six[3],
                update_six[4],
                update_six[5],
            ],
            dtype=np.float64,
        )
        ntrans = 3 if optimize_axial else 2
        if optimize_axial:
            update = update_six.copy()
        _limit_vector_norm(update[:ntrans], params.max_translation_step_m)
        _limit_vector_norm(update[ntrans:], params.max_rotation_step_rad)
        base_t_socket = (base_t_socket @ _SE3.exp_se3(update) if optimize_axial
                         else _right_update_five_dof(base_t_socket, update))
        history.append(
            {
                "iteration": float(iteration),
                "symmetric_projection_loss": objective,
                "update_translation_m": float(np.linalg.norm(update[:ntrans])),
                "update_rotation_rad": float(np.linalg.norm(update[ntrans:])),
            }
        )
        if (
            np.linalg.norm(update[:ntrans]) <= params.translation_tolerance_m
            and np.linalg.norm(update[ntrans:]) <= params.rotation_tolerance_rad
        ):
            break

    return RegistrationResult(
        base_t_socket=base_t_socket,
        iterations=len(history),
        mean_projection_distance=objective,
        history=history,
    )


def estimate_socket_pose_local_normal(
    observation_base_t_tool: np.ndarray,
    initial_base_t_socket: np.ndarray,
    manifold: ContactManifold,
    *,
    validation_observations: np.ndarray | None = None,
    config: LocalNormalRegistrationConfig | None = None,
) -> LocalNormalRegistrationResult:
    """用局部流形法向残差估计 ``B_T_h``。

    在线接触只需落在离线接触流形上，因此本方法不惩罚局部流形切向的
    采样错位。每轮先冻结 KNN 邻域、局部中心和 PCA 法向，再对目标坐标系
    右乘的五维增量 ``[x, y, rx, ry, rz]`` 做尺度归一化的鲁棒 LM/SVD 更新。
    轴向 ``z`` 不进入优化，后续仍由独立插入规划负责。
    """
    observations = _validate_transform_batch(
        observation_base_t_tool,
        name="observation_base_t_tool",
        require_nonempty=True,
    )
    validation = None
    if validation_observations is not None:
        validation = _validate_transform_batch(
            validation_observations,
            name="validation_observations",
            require_nonempty=False,
        )
        if validation.shape[0] == 0:
            validation = None

    params = LocalNormalRegistrationConfig() if config is None else config
    manifold_features = manifold.normalized_features_from_transforms(manifold.transforms)
    params.validate(manifold_features.shape[0])
    base_t_socket = _validate_transform(initial_base_t_socket, "initial_base_t_socket").copy()

    training_initial = normal_residual_diagnostics(
        observations,
        base_t_socket,
        manifold,
        config=params,
        manifold_features=manifold_features,
    )
    validation_initial = (
        normal_residual_diagnostics(
            validation,
            base_t_socket,
            manifold,
            config=params,
            manifold_features=manifold_features,
        )
        if validation is not None
        else None
    )

    finite_difference_steps = np.array(
        [
            params.translation_fd_step_m,
            params.translation_fd_step_m,
            params.rotation_fd_step_rad,
            params.rotation_fd_step_rad,
            params.rotation_fd_step_rad,
        ],
        dtype=np.float64,
    )
    parameter_scales = np.array(
        [
            params.translation_parameter_scale_m,
            params.translation_parameter_scale_m,
            params.rotation_parameter_scale_rad,
            params.rotation_parameter_scale_rad,
            params.rotation_parameter_scale_rad,
        ],
        dtype=np.float64,
    )
    damping = float(params.damping)
    history: list[dict[str, float]] = []
    state = _normal_residual_state(
        base_t_socket,
        observations,
        manifold,
        manifold_features,
        params,
    )
    best_target = base_t_socket.copy()
    best_loss = float(state.robust_loss)
    for iteration in range(params.iterations):
        if np.count_nonzero(state.inlier_mask) < params.min_quality_observations:
            history.append(
                _registration_history_row(
                    iteration=iteration,
                    state=state,
                    rank=0,
                    condition=float("inf"),
                    damping=damping,
                    lm_trials=0,
                    accepted=False,
                    update=np.zeros(5, dtype=np.float64),
                    loss_after=state.robust_loss,
                )
            )
            break

        jacobian = np.empty((observations.shape[0], 5), dtype=np.float64)
        for component, epsilon in enumerate(finite_difference_steps):
            delta = np.zeros(5, dtype=np.float64)
            delta[component] = epsilon
            features_plus = _normalized_observation_features(
                _right_update_five_dof(base_t_socket, delta),
                observations,
                manifold,
            )
            features_minus = _normalized_observation_features(
                _right_update_five_dof(base_t_socket, -delta),
                observations,
                manifold,
            )
            # 邻域、中心与法向在同一外层迭代内必须保持冻结，否则最近邻跳变
            # 会污染数值 Jacobian。
            jacobian[:, component] = np.einsum(
                "ni,ni->n",
                state.normals,
                features_plus - features_minus,
            ) / (2.0 * epsilon)

        accepted = False
        accepted_update = np.zeros(5, dtype=np.float64)
        accepted_state = state
        rank = 0
        condition = float("inf")
        used_damping = damping
        lm_trials = 0
        for trial in range(params.max_lm_trials):
            lm_trials = trial + 1
            update, rank, condition = _solve_scaled_damped_least_squares(
                jacobian=jacobian,
                residuals=state.residuals,
                weights=state.weights,
                parameter_scales=parameter_scales,
                damping=used_damping,
                relative_cutoff=params.svd_relative_cutoff,
            )
            _limit_vector_norm(update[:2], params.max_translation_step_m)
            _limit_vector_norm(update[2:], params.max_rotation_step_rad)
            candidate_target = _right_update_five_dof(base_t_socket, update)
            candidate_state = _normal_residual_state(
                candidate_target,
                observations,
                manifold,
                manifold_features,
                params,
            )
            candidate_inliers = int(np.count_nonzero(candidate_state.inlier_mask))
            if (
                candidate_inliers >= params.min_quality_observations
                and np.isfinite(candidate_state.robust_loss)
                and candidate_state.robust_loss < state.robust_loss
            ):
                accepted = True
                accepted_update = update
                accepted_state = candidate_state
                base_t_socket = candidate_target
                damping = max(
                    used_damping * params.damping_decrease_factor,
                    np.finfo(np.float64).eps,
                )
                break
            used_damping *= params.damping_increase_factor

        history.append(
            _registration_history_row(
                iteration=iteration,
                state=state,
                rank=rank,
                condition=condition,
                damping=used_damping,
                lm_trials=lm_trials,
                accepted=accepted,
                update=accepted_update,
                loss_after=accepted_state.robust_loss,
            )
        )
        if not accepted:
            break

        relative_improvement = (state.robust_loss - accepted_state.robust_loss) / max(
            abs(state.robust_loss),
            1e-12,
        )
        state = accepted_state
        if state.robust_loss < best_loss:
            best_loss = float(state.robust_loss)
            best_target = base_t_socket.copy()
        if (
            np.linalg.norm(accepted_update[:2]) <= params.translation_tolerance_m
            and np.linalg.norm(accepted_update[2:]) <= params.rotation_tolerance_rad
        ) or relative_improvement <= params.relative_loss_tolerance:
            break

    base_t_socket = best_target

    training_final = normal_residual_diagnostics(
        observations,
        base_t_socket,
        manifold,
        config=params,
        manifold_features=manifold_features,
    )
    validation_final = (
        normal_residual_diagnostics(
            validation,
            base_t_socket,
            manifold,
            config=params,
            manifold_features=manifold_features,
        )
        if validation is not None
        else None
    )
    return LocalNormalRegistrationResult(
        base_t_socket=base_t_socket,
        iterations=len(history),
        training_initial=training_initial,
        training_final=training_final,
        validation_initial=validation_initial,
        validation_final=validation_final,
        history=history,
    )


def normal_residual_diagnostics(
    observation_base_t_tool: np.ndarray,
    base_t_socket: np.ndarray,
    manifold: ContactManifold,
    *,
    config: LocalNormalRegistrationConfig | None = None,
    manifold_features: np.ndarray | None = None,
) -> NormalResidualDiagnostics:
    """计算固定目标假设在局部流形法向上的非真值诊断量。"""
    observations = _validate_transform_batch(
        observation_base_t_tool,
        name="observation_base_t_tool",
        require_nonempty=True,
    )
    target = _validate_transform(base_t_socket, "base_t_socket")
    params = LocalNormalRegistrationConfig() if config is None else config
    features_offline = (
        manifold.normalized_features_from_transforms(manifold.transforms)
        if manifold_features is None
        else np.asarray(manifold_features, dtype=np.float64)
    )
    params.validate(features_offline.shape[0])
    state = _normal_residual_state(
        target,
        observations,
        manifold,
        features_offline,
        params,
    )
    inlier_residuals = state.residuals[state.inlier_mask]
    if inlier_residuals.size == 0:
        return NormalResidualDiagnostics(
            count=int(observations.shape[0]),
            quality_count=int(np.count_nonzero(state.quality_mask)),
            inlier_count=0,
            robust_loss=float("inf"),
            rmse=float("inf"),
            mean_absolute_residual=float("inf"),
            median_eigenvalue_ratio=float(np.median(state.eigenvalue_ratios)),
            median_knn_distance=float(np.median(state.knn_distances)),
        )
    return NormalResidualDiagnostics(
        count=int(state.residuals.size),
        quality_count=int(np.count_nonzero(state.quality_mask)),
        inlier_count=int(inlier_residuals.size),
        robust_loss=float(state.robust_loss),
        rmse=float(np.sqrt(np.mean(inlier_residuals**2))),
        mean_absolute_residual=float(np.mean(np.abs(inlier_residuals))),
        median_eigenvalue_ratio=float(np.median(state.eigenvalue_ratios)),
        median_knn_distance=float(np.median(state.knn_distances)),
    )


def _validate_transform(transform: np.ndarray, name: str) -> np.ndarray:
    value = np.asarray(transform, dtype=np.float64)
    if value.shape != (4, 4) or not np.all(np.isfinite(value)):
        raise ValueError(f"{name} 必须是有限的 4x4 齐次变换。")
    return value


def _validate_transform_batch(
    transforms: np.ndarray,
    *,
    name: str,
    require_nonempty: bool,
) -> np.ndarray:
    value = np.asarray(transforms, dtype=np.float64)
    if value.ndim != 3 or value.shape[1:] != (4, 4) or not np.all(np.isfinite(value)):
        raise ValueError(f"{name} 必须是形状 (N, 4, 4) 的有限齐次变换。")
    if require_nonempty and value.shape[0] == 0:
        raise ValueError(f"{name} 至少需要一个观测。")
    return value


def _normalized_observation_features(
    base_t_socket: np.ndarray,
    observations: np.ndarray,
    manifold: ContactManifold,
) -> np.ndarray:
    socket_t_tool = np.einsum(
        "ij,njk->nik",
        inverse_transform(base_t_socket),
        observations,
    )
    return manifold.normalized_features_from_transforms(socket_t_tool)


def _local_normal_models(
    query_features: np.ndarray,
    manifold: ContactManifold,
    manifold_features: np.ndarray,
    neighbors: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    distances, indices = manifold.tree.query(query_features, k=neighbors)
    neighborhoods = manifold_features[np.asarray(indices, dtype=np.int64)]
    centers = np.mean(neighborhoods, axis=1)
    centered = neighborhoods - centers[:, None, :]
    covariance = np.einsum("nki,nkj->nij", centered, centered) / float(neighbors - 1)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    normals = eigenvectors[:, :, 0]
    eigenvalue_ratios = eigenvalues[:, 0] / np.maximum(eigenvalues[:, 1], 1e-12)
    return (
        centers,
        normals,
        eigenvalue_ratios,
        np.asarray(distances[:, -1], dtype=np.float64),
    )


def _normal_residual_state(
    target: np.ndarray,
    observations: np.ndarray,
    manifold: ContactManifold,
    manifold_features: np.ndarray,
    params: LocalNormalRegistrationConfig,
) -> _NormalResidualState:
    """构造单尺度局部法向、质量门控和归一化鲁棒权重。"""
    features = _normalized_observation_features(target, observations, manifold)
    centers, normals, eigenvalue_ratios, knn_distances = _local_normal_models(
        features,
        manifold,
        manifold_features,
        params.knn_neighbors,
    )
    residuals = np.einsum("ni,ni->n", normals, features - centers)
    finite_mask = (
        np.isfinite(residuals)
        & np.isfinite(eigenvalue_ratios)
        & np.isfinite(knn_distances)
    )
    if params.enable_quality_gate:
        quality_mask = (
            finite_mask
            & (eigenvalue_ratios <= params.max_eigenvalue_ratio)
            & (knn_distances <= params.max_knn_distance)
        )
    else:
        quality_mask = finite_mask

    inlier_mask = quality_mask.copy()
    if params.enable_robustification and np.any(quality_mask):
        inlier_mask[:] = False
        quality_indices = np.flatnonzero(quality_mask)
        local_trim = _trim_mask(residuals[quality_indices], params.trim_fraction)
        inlier_mask[quality_indices[local_trim]] = True

    weights = (
        _huber_irls_weights(residuals, params.huber_delta)
        if params.enable_robustification
        else np.ones(residuals.shape, dtype=np.float64)
    )
    weights *= inlier_mask.astype(np.float64)
    weight_sum = float(np.sum(weights))
    if weight_sum > 0.0:
        weights /= weight_sum
    losses = (
        _huber_losses(residuals[inlier_mask], params.huber_delta)
        if params.enable_robustification
        else 0.5 * residuals[inlier_mask] ** 2
    )
    robust_loss = float(np.mean(losses)) if losses.size else float("inf")
    return _NormalResidualState(
        features=features,
        centers=centers,
        normals=normals,
        residuals=residuals,
        eigenvalue_ratios=eigenvalue_ratios,
        knn_distances=knn_distances,
        quality_mask=quality_mask,
        inlier_mask=inlier_mask,
        weights=weights,
        robust_loss=robust_loss,
    )


def _solve_scaled_damped_least_squares(
    *,
    jacobian: np.ndarray,
    residuals: np.ndarray,
    weights: np.ndarray,
    parameter_scales: np.ndarray,
    damping: float,
    relative_cutoff: float,
) -> tuple[np.ndarray, int, float]:
    """在无量纲参数中用阻尼SVD求解一次局部最小二乘更新。"""
    sqrt_weights = np.sqrt(np.asarray(weights, dtype=np.float64).reshape((-1,)))
    scaled_jacobian = np.asarray(jacobian, dtype=np.float64) * np.asarray(
        parameter_scales,
        dtype=np.float64,
    ).reshape((1, -1))
    weighted_jacobian = sqrt_weights[:, None] * scaled_jacobian
    weighted_residual = sqrt_weights * np.asarray(residuals, dtype=np.float64)
    if not np.all(np.isfinite(weighted_jacobian)) or not np.all(
        np.isfinite(weighted_residual)
    ):
        raise FloatingPointError("局部法向配准的加权最小二乘包含非有限数值。")
    u, singular_values, vt = np.linalg.svd(weighted_jacobian, full_matrices=False)
    if singular_values.size == 0 or singular_values[0] <= 0.0:
        return np.zeros(5, dtype=np.float64), 0, float("inf")
    threshold = float(relative_cutoff * singular_values[0])
    observable = singular_values > threshold
    rank = int(np.count_nonzero(observable))
    factors = np.zeros_like(singular_values)
    factors[observable] = singular_values[observable] / (
        singular_values[observable] ** 2 + float(damping)
    )
    dimensionless_update = -vt.T @ (factors * (u.T @ weighted_residual))
    update = np.asarray(parameter_scales, dtype=np.float64) * dimensionless_update
    condition = (
        float(singular_values[0] / singular_values[observable][-1])
        if rank >= 2
        else float("inf")
    )
    return update, rank, condition


def _registration_history_row(
    *,
    iteration: int,
    state: _NormalResidualState,
    rank: int,
    condition: float,
    damping: float,
    lm_trials: int,
    accepted: bool,
    update: np.ndarray,
    loss_after: float,
) -> dict[str, float]:
    """形成可直接写入CSV的一轮优化诊断。"""
    return {
        "iteration": float(iteration),
        "quality_count": float(np.count_nonzero(state.quality_mask)),
        "inlier_count": float(np.count_nonzero(state.inlier_mask)),
        "robust_loss_before": float(state.robust_loss),
        "robust_loss_after": float(loss_after),
        "mean_absolute_normal_residual": float(np.mean(np.abs(state.residuals))),
        "median_eigenvalue_ratio": float(np.median(state.eigenvalue_ratios)),
        "median_knn_distance": float(np.median(state.knn_distances)),
        "scaled_jacobian_rank": float(rank),
        "scaled_jacobian_condition": float(condition),
        "normal_matrix_rank": float(rank),
        "normal_matrix_condition": (
            float(condition**2) if np.isfinite(condition) else float("inf")
        ),
        "damping": float(damping),
        "lm_trials": float(lm_trials),
        "accepted": float(accepted),
        "update_translation_m": float(np.linalg.norm(update[:2])),
        "update_rotation_rad": float(np.linalg.norm(update[2:])),
    }


def _trim_mask(residuals: np.ndarray, trim_fraction: float) -> np.ndarray:
    if trim_fraction <= 0.0:
        return np.ones(residuals.shape, dtype=bool)
    threshold = float(np.quantile(np.abs(residuals), 1.0 - trim_fraction))
    return np.abs(residuals) <= threshold


def _huber_irls_weights(residuals: np.ndarray, delta: float) -> np.ndarray:
    magnitude = np.abs(residuals)
    return np.minimum(1.0, delta / np.maximum(magnitude, 1e-12))


def _huber_losses(residuals: np.ndarray, delta: float) -> np.ndarray:
    magnitude = np.abs(residuals)
    quadratic = magnitude <= delta
    return np.where(
        quadratic,
        0.5 * magnitude**2,
        delta * (magnitude - 0.5 * delta),
    )


def _right_update_five_dof(base_t_socket: np.ndarray, update: np.ndarray) -> np.ndarray:
    update = np.asarray(update, dtype=np.float64).reshape((5,))
    tangent = np.array(
        [update[0], update[1], 0.0, update[2], update[3], update[4]],
        dtype=np.float64,
    )
    return np.asarray(base_t_socket, dtype=np.float64).reshape((4, 4)) @ _SE3.exp_se3(tangent)


def _limit_vector_norm(vector: np.ndarray, max_norm: float) -> None:
    norm = float(np.linalg.norm(vector))
    if norm > max_norm:
        vector *= max_norm / norm
