from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from space_assembly.common.transformations import (
    as_transform_batch,
    local_se3_features_from_transforms,
    matrices_from_pose6,
    matrix_from_pose6,
    pose6_from_matrix,
)

MIN_FEATURE_SCALE = np.array(
    [1e-4, 1e-4, 1e-4, np.deg2rad(0.1), np.deg2rad(0.1), np.deg2rad(0.1)],
    dtype=np.float64,
)


@dataclass
class ContactManifold:
    """离线接触流形及其 KDTree 投影器。"""

    poses: np.ndarray
    reference_pose: np.ndarray
    feature_scale: np.ndarray
    feature_space: str = "local_se3"
    contact_transforms: np.ndarray | None = None
    source_xml: str = ""
    seed: int | None = None
    metadata: dict[str, object] = field(default_factory=dict)
    _tree: cKDTree | None = field(default=None, init=False, repr=False)

    @classmethod
    def from_contact_transforms(
        cls,
        transforms: np.ndarray,
        reference_pose: np.ndarray,
        source_xml: str = "",
        seed: int | None = None,
        metadata: dict[str, object] | None = None,
    ) -> "ContactManifold":
        transforms = as_transform_batch(transforms)
        if transforms.shape[0] == 0:
            raise ValueError("不能用空接触数据构建流形。")
        reference_pose = np.asarray(reference_pose, dtype=np.float64).reshape((6,))
        reference_transform = matrix_from_pose6(reference_pose)
        features = local_se3_features_from_transforms(transforms, reference_transform)
        feature_scale = np.maximum(features.std(axis=0), MIN_FEATURE_SCALE)
        return cls(
            poses=np.asarray([pose6_from_matrix(transform) for transform in transforms], dtype=np.float64),
            reference_pose=reference_pose,
            feature_scale=feature_scale,
            feature_space="local_se3",
            contact_transforms=transforms,
            source_xml=str(source_xml),
            seed=seed,
            metadata={} if metadata is None else dict(metadata),
        )

    @property
    def transforms(self) -> np.ndarray:
        if self.contact_transforms is not None:
            return np.asarray(self.contact_transforms, dtype=np.float64)
        return matrices_from_pose6(self.poses)

    @property
    def tree(self) -> cKDTree:
        if self._tree is None:
            self._tree = cKDTree(self.normalized_features_from_transforms(self.transforms))
        return self._tree

    def normalized_features_from_transforms(self, transforms: np.ndarray) -> np.ndarray:
        return (
            local_se3_features_from_transforms(
                transforms,
                matrix_from_pose6(self.reference_pose),
            )
            / self.feature_scale
        )

    def project_transforms(self, query_transforms: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        query_transforms = as_transform_batch(query_transforms)
        distances, indices = self.tree.query(self.normalized_features_from_transforms(query_transforms))
        return self.transforms[indices], np.asarray(distances), np.asarray(indices)

    def save(self, path: str | Path) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            path,
            poses=self.poses,
            transforms=self.transforms,
            reference_pose=self.reference_pose,
            feature_scale=self.feature_scale,
            feature_space=np.array(self.feature_space),
            source_xml=np.array(self.source_xml),
            seed=np.array(-1 if self.seed is None else self.seed, dtype=int),
            metadata=np.array(json.dumps(self.metadata, ensure_ascii=False)),
        )

    @classmethod
    def load(cls, path: str | Path) -> "ContactManifold":
        path = Path(path)
        with np.load(path) as data:
            feature_space = str(data["feature_space"]) if "feature_space" in data else "pose6"
            if feature_space != "local_se3":
                raise ValueError(f"不支持的 contact manifold feature_space={feature_space!r}。")
            seed_value = int(data["seed"]) if "seed" in data else -1
            metadata: dict[str, object] = {}
            if "metadata" in data:
                metadata = json.loads(str(data["metadata"]))
            poses = np.asarray(data["poses"], dtype=np.float64)
            transforms = (
                np.asarray(data["transforms"], dtype=np.float64)
                if "transforms" in data
                else matrices_from_pose6(poses)
            )
            return cls(
                poses=poses,
                reference_pose=np.asarray(data["reference_pose"], dtype=np.float64),
                feature_scale=np.asarray(data["feature_scale"], dtype=np.float64),
                feature_space=feature_space,
                contact_transforms=transforms,
                source_xml=str(data["source_xml"]) if "source_xml" in data else "",
                seed=None if seed_value < 0 else seed_value,
                metadata=metadata,
            )
