from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from space_assembly.common.se3_lie import SE3LieGroup

_SE3 = SE3LieGroup()


def normalize_quaternion(quaternion: np.ndarray) -> np.ndarray:
    """归一化四元数，四元数顺序为 (w, x, y, z)。"""
    quat = np.asarray(quaternion, dtype=np.float64).reshape((4,))
    norm = np.linalg.norm(quat)
    if norm == 0.0:
        raise ValueError("四元数范数不能为 0。")
    return quat / norm


def rotation_matrix_to_quaternion(rotation: np.ndarray) -> np.ndarray:
    """将旋转矩阵转换为四元数，四元数顺序为 (w, x, y, z)。"""
    r = np.asarray(rotation, dtype=np.float64).reshape((3, 3))
    trace = float(np.trace(r))
    if trace > 0.0:
        scale = 2.0 * np.sqrt(trace + 1.0)
        w = 0.25 * scale
        x = (r[2, 1] - r[1, 2]) / scale
        y = (r[0, 2] - r[2, 0]) / scale
        z = (r[1, 0] - r[0, 1]) / scale
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        scale = 2.0 * np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        w = (r[2, 1] - r[1, 2]) / scale
        x = 0.25 * scale
        y = (r[0, 1] + r[1, 0]) / scale
        z = (r[0, 2] + r[2, 0]) / scale
    elif r[1, 1] > r[2, 2]:
        scale = 2.0 * np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        w = (r[0, 2] - r[2, 0]) / scale
        x = (r[0, 1] + r[1, 0]) / scale
        y = 0.25 * scale
        z = (r[1, 2] + r[2, 1]) / scale
    else:
        scale = 2.0 * np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        w = (r[1, 0] - r[0, 1]) / scale
        x = (r[0, 2] + r[2, 0]) / scale
        y = (r[1, 2] + r[2, 1]) / scale
        z = 0.25 * scale
    return normalize_quaternion(np.array([w, x, y, z], dtype=np.float64))


def quaternion_to_rotation_matrix(quaternion: np.ndarray) -> np.ndarray:
    """将四元数转换为旋转矩阵，四元数顺序为 (w, x, y, z)。"""
    w, x, y, z = normalize_quaternion(quaternion)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def quaternion_to_euler_xyz(quaternion: np.ndarray) -> np.ndarray:
    """将四元数转换为 XYZ 欧拉角，四元数顺序为 (w, x, y, z)。"""
    return Rotation.from_matrix(quaternion_to_rotation_matrix(quaternion)).as_euler("xyz")


def slerp_quaternion(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    """对两个四元数做球面线性插值，四元数顺序为 (w, x, y, z)。"""
    q0_norm = normalize_quaternion(q0)
    q1_norm = normalize_quaternion(q1)
    dot = float(np.dot(q0_norm, q1_norm))
    if dot < 0.0:
        q1_norm = -q1_norm
        dot = -dot
    if dot > 0.9995:
        result = q0_norm + float(alpha) * (q1_norm - q0_norm)
        return normalize_quaternion(result)
    theta_0 = np.arccos(np.clip(dot, -1.0, 1.0))
    theta = float(alpha) * theta_0
    s0 = np.sin(theta_0 - theta) / np.sin(theta_0)
    s1 = np.sin(theta) / np.sin(theta_0)
    return normalize_quaternion(s0 * q0_norm + s1 * q1_norm)


def make_transform(position: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    """由位置和旋转矩阵构造 4x4 齐次变换矩阵。"""
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = np.asarray(rotation, dtype=np.float64).reshape((3, 3))
    transform[:3, 3] = np.asarray(position, dtype=np.float64).reshape((3,))
    return transform


def apply_camera_pose_bias(
    transform: np.ndarray,
    camera_reference_transform: np.ndarray,
    camera_observation_height: float,
    camera_orientation_rpy_rad: np.ndarray,
    translation_camera: np.ndarray,
    rpy_camera_rad: np.ndarray,
) -> np.ndarray:
    """按真机虚拟相机观测模型给目标位姿施加初始估计偏差。

    相机原点位于无偏差 attachment 目标的 world/A +z 上方，姿态固定表达在
    world/A 中。偏差变换表达在相机系，并通过 ``A_T_C C_T_bias C_T_A``
    转换成作用于真实目标的左乘变换。
    """
    source = np.asarray(transform, dtype=np.float64).reshape((4, 4))
    camera_reference = np.asarray(camera_reference_transform, dtype=np.float64).reshape((4, 4))
    camera_position = camera_reference[:3, 3].copy()
    camera_position[2] += float(camera_observation_height)
    camera_rotation = Rotation.from_euler(
        "xyz",
        np.asarray(camera_orientation_rpy_rad, dtype=np.float64).reshape((3,)),
    ).as_matrix()
    transform_world_camera = make_transform(camera_position, camera_rotation)

    bias_rotation = Rotation.from_euler(
        "xyz",
        np.asarray(rpy_camera_rad, dtype=np.float64).reshape((3,)),
    ).as_matrix()
    transform_camera_bias = make_transform(translation_camera, bias_rotation)
    transform_world_bias = (
        transform_world_camera
        @ transform_camera_bias
        @ inverse_transform(transform_world_camera)
    )
    return transform_world_bias @ source


def apply_local_pose_bias(
    transform: np.ndarray,
    position_bias: np.ndarray,
    rotation_bias_rad: np.ndarray,
) -> np.ndarray:
    """按目标本体坐标系语义给位姿右乘一个局部偏差。"""
    rotation_bias = np.asarray(rotation_bias_rad, dtype=np.float64).reshape((3,))
    bias_rotation = Rotation.from_euler("xyz", rotation_bias).as_matrix()
    bias_transform = make_transform(position_bias, bias_rotation)
    return np.asarray(transform, dtype=np.float64).reshape((4, 4)) @ bias_transform


def inverse_transform(transform: np.ndarray) -> np.ndarray:
    """返回齐次变换矩阵的逆。"""
    transform = np.asarray(transform, dtype=np.float64).reshape((4, 4))
    rotation = transform[:3, :3]
    inverse = np.eye(4, dtype=np.float64)
    inverse[:3, :3] = rotation.T
    inverse[:3, 3] = -rotation.T @ transform[:3, 3]
    return inverse


def as_transform_batch(transforms: np.ndarray) -> np.ndarray:
    """把单个或一组齐次变换规范化为形状 (N, 4, 4)。"""
    batch = np.asarray(transforms, dtype=np.float64)
    if batch.ndim == 2:
        batch = batch[None, :, :]
    if batch.ndim != 3 or batch.shape[1:] != (4, 4):
        raise ValueError(f"transforms 必须是形状 (N, 4, 4)，实际为 {batch.shape}。")
    return batch


def inverse_transforms(transforms: np.ndarray) -> np.ndarray:
    """批量返回齐次变换矩阵的逆。"""
    return np.asarray([inverse_transform(transform) for transform in as_transform_batch(transforms)], dtype=np.float64)


def relative_transform(reference_tf: np.ndarray, target_tf: np.ndarray) -> np.ndarray:
    """计算 target_tf 相对于 reference_tf 的齐次变换矩阵。"""
    reference = np.asarray(reference_tf, dtype=np.float64).reshape((4, 4))
    target = np.asarray(target_tf, dtype=np.float64).reshape((4, 4))
    return inverse_transform(reference) @ target


def interpolate_transform(start_tf: np.ndarray, target_tf: np.ndarray, alpha: float) -> np.ndarray:
    """在两个齐次变换之间插值得到指定比例的末端位姿。"""
    start = np.asarray(start_tf, dtype=np.float64).reshape((4, 4))
    target = np.asarray(target_tf, dtype=np.float64).reshape((4, 4))
    alpha = float(np.clip(alpha, 0.0, 1.0))

    transform = np.eye(4, dtype=np.float64)
    transform[:3, 3] = start[:3, 3] + alpha * (target[:3, 3] - start[:3, 3])
    q0 = rotation_matrix_to_quaternion(start[:3, :3])
    qf = rotation_matrix_to_quaternion(target[:3, :3])
    transform[:3, :3] = quaternion_to_rotation_matrix(slerp_quaternion(q0, qf, alpha))
    return transform


def matrix_from_pose6(pose: np.ndarray) -> np.ndarray:
    """由 [x, y, z, roll, pitch, yaw] 构造齐次变换矩阵。"""
    pose = np.asarray(pose, dtype=np.float64).reshape((6,))
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = Rotation.from_euler("xyz", pose[3:6]).as_matrix()
    transform[:3, 3] = pose[:3]
    return transform


def pose6_from_matrix(transform: np.ndarray) -> np.ndarray:
    """由齐次变换矩阵返回 [x, y, z, roll, pitch, yaw]。"""
    transform = np.asarray(transform, dtype=np.float64).reshape((4, 4))
    pose = np.empty(6, dtype=np.float64)
    pose[:3] = transform[:3, 3]
    pose[3:6] = Rotation.from_matrix(transform[:3, :3]).as_euler("xyz")
    return pose


def matrices_from_pose6(poses: np.ndarray) -> np.ndarray:
    """批量把 pose6 转为齐次变换矩阵。"""
    poses = np.asarray(poses, dtype=np.float64)
    if poses.ndim == 1:
        poses = poses[None, :]
    if poses.ndim != 2 or poses.shape[1] != 6:
        raise ValueError(f"poses 必须是形状 (N, 6)，实际为 {poses.shape}。")
    return np.asarray([matrix_from_pose6(pose) for pose in poses], dtype=np.float64)


def mean_transform(
    transforms: np.ndarray,
    weights: np.ndarray | None = None,
) -> np.ndarray:
    """对一组齐次变换做平移均值和旋转向量均值。"""
    transforms = np.asarray(transforms, dtype=np.float64)
    if transforms.ndim != 3 or transforms.shape[1:] != (4, 4):
        raise ValueError(f"transforms 必须是形状 (N, 4, 4)，实际为 {transforms.shape}。")
    if transforms.shape[0] == 0:
        raise ValueError("不能对空变换集合求均值。")
    if weights is None:
        normalized_weights = np.full(transforms.shape[0], 1.0 / transforms.shape[0])
    else:
        normalized_weights = np.asarray(weights, dtype=np.float64).reshape((-1,))
        if normalized_weights.shape[0] != transforms.shape[0]:
            raise ValueError("weights 数量必须与 transforms 数量一致。")
        if np.any(normalized_weights < 0.0) or not np.any(normalized_weights > 0.0):
            raise ValueError("weights 必须非负且至少包含一个正值。")
        normalized_weights = normalized_weights / normalized_weights.sum()
    mean = np.eye(4, dtype=np.float64)
    mean[:3, 3] = np.average(transforms[:, :3, 3], axis=0, weights=normalized_weights)
    mean_rotation_vector = np.average(
        Rotation.from_matrix(transforms[:, :3, :3]).as_rotvec(),
        axis=0,
        weights=normalized_weights,
    )
    mean[:3, :3] = Rotation.from_rotvec(mean_rotation_vector).as_matrix()
    return mean


def transform_error(estimated: np.ndarray, target: np.ndarray) -> tuple[float, float]:
    """返回 estimated 相对 target 的平移误差和旋转误差。"""
    delta = inverse_transform(target) @ np.asarray(estimated, dtype=np.float64).reshape((4, 4))
    return float(np.linalg.norm(delta[:3, 3])), float(Rotation.from_matrix(delta[:3, :3]).magnitude())


def local_se3_features_from_transforms(
    transforms: np.ndarray,
    reference_transform: np.ndarray,
) -> np.ndarray:
    """把一组齐次变换转换为 reference 附近的局部 se(3) 特征。

    Args:
        transforms: 单个或一组齐次变换，形状为 ``(4, 4)`` 或 ``(N, 4, 4)``。
        reference_transform: 局部坐标参考齐次变换。

    Returns:
        形状为 ``(N, 6)`` 的局部 SE(3) 特征，顺序为 ``[平移, 旋转]``。
    """
    transforms = as_transform_batch(transforms)
    reference_transform = np.asarray(reference_transform, dtype=np.float64).reshape((4, 4))
    inv_reference = inverse_transform(reference_transform)
    return np.asarray([_SE3.log_se3(inv_reference @ transform) for transform in transforms], dtype=np.float64)


def transforms_from_local_se3_features(
    features: np.ndarray,
    reference_transform: np.ndarray,
) -> np.ndarray:
    """把局部 se(3) 特征转换回齐次变换。

    Args:
        features: 单个或一组局部 SE(3) 特征，形状为 ``(6,)`` 或 ``(N, 6)``。
        reference_transform: 局部坐标参考齐次变换。

    Returns:
        形状为 ``(N, 4, 4)`` 的齐次变换。
    """
    features = np.asarray(features, dtype=np.float64)
    if features.ndim == 1:
        features = features[None, :]
    if features.ndim != 2 or features.shape[1] != 6:
        raise ValueError(f"features 必须是形状 (N, 6)，实际为 {features.shape}。")
    reference_transform = np.asarray(reference_transform, dtype=np.float64).reshape((4, 4))
    return np.asarray([reference_transform @ _SE3.exp_se3(feature) for feature in features], dtype=np.float64)


def mj2pin_quat(base_qpos: np.ndarray, expected_size: int) -> np.ndarray:
    """将 MuJoCo free joint qpos 转为 Pinocchio free-flyer 配置顺序。"""
    qpos = np.asarray(base_qpos, dtype=np.float64).reshape((expected_size,))
    if expected_size != 7:
        return qpos
    return np.asarray(
        [
            qpos[0],
            qpos[1],
            qpos[2],
            qpos[4],
            qpos[5],
            qpos[6],
            qpos[3],
        ],
        dtype=np.float64,
    )
