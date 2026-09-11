from __future__ import annotations

import numpy as np


class SE3LieGroup:
    """SE(3) 阻抗控制所需的李群和李代数运算。"""

    def __init__(self, near_zero: float = 1e-6) -> None:
        """初始化数值零阈值。

        Args:
            near_zero: 判断标量接近零时使用的阈值。
        """
        self.near_zero = float(near_zero)

    def skew(self, vector: np.ndarray) -> np.ndarray:
        """返回三维向量对应的反对称矩阵。

        Args:
            vector: 三维向量。

        Returns:
            形状为 ``(3, 3)`` 的反对称矩阵。
        """
        x, y, z = np.asarray(vector, dtype=np.float64).reshape((3,))
        return np.array(
            [
                [0.0, -z, y],
                [z, 0.0, -x],
                [-y, x, 0.0],
            ],
            dtype=np.float64,
        )

    def near_zero_norm(self, value: float) -> bool:
        """判断标量是否足够接近零。

        Args:
            value: 待判断标量。

        Returns:
            若 ``abs(value)`` 小于初始化阈值则返回 True。
        """
        return abs(float(value)) < self.near_zero

    def exp_so3(self, xi: np.ndarray) -> np.ndarray:
        """计算 SO(3) 指数映射。

        Args:
            xi: 旋转向量。

        Returns:
            形状为 ``(3, 3)`` 的旋转矩阵。
        """
        xi = np.asarray(xi, dtype=np.float64).reshape((3,))
        theta = np.linalg.norm(xi)
        if theta < 1e-7:
            return np.eye(3, dtype=np.float64)

        s = 2.0 * np.sin(0.5 * theta) / theta
        c = np.cos(0.5 * theta)
        alpha = s * c
        beta = s * s
        xi_hat = self.skew(xi)
        return np.eye(3, dtype=np.float64) + alpha * xi_hat + 0.5 * beta * (xi_hat @ xi_hat)

    def log_so3(self, rotation: np.ndarray) -> np.ndarray:
        """计算 SO(3) 对数映射。

        Args:
            rotation: 旋转矩阵。

        Returns:
            三维旋转向量。
        """
        r = np.asarray(rotation, dtype=np.float64).reshape((3, 3))
        acos_input = np.clip((np.trace(r) - 1.0) / 2.0, -1.0, 1.0)
        if acos_input >= 1.0:
            return np.zeros(3, dtype=np.float64)
        if acos_input <= -1.0:
            if not self.near_zero_norm(1.0 + r[2, 2]):
                axis = (1.0 / np.sqrt(2.0 * (1.0 + r[2, 2]))) * np.array([r[0, 2], r[1, 2], 1.0 + r[2, 2]])
            elif not self.near_zero_norm(1.0 + r[1, 1]):
                axis = (1.0 / np.sqrt(2.0 * (1.0 + r[1, 1]))) * np.array([r[0, 1], 1.0 + r[1, 1], r[2, 1]])
            else:
                axis = (1.0 / np.sqrt(2.0 * (1.0 + r[0, 0]))) * np.array([1.0 + r[0, 0], r[1, 0], r[2, 0]])
            return np.pi * axis

        theta = np.arccos(acos_input)
        xi_hat = (theta / (2.0 * np.sin(theta))) * (r - r.T)
        return np.array([xi_hat[2, 1], xi_hat[0, 2], xi_hat[1, 0]], dtype=np.float64)

    def dexp_so3(self, xi: np.ndarray) -> np.ndarray:
        """SO(3) 指数映射左微分。"""
        xi = np.asarray(xi, dtype=np.float64).reshape((3,))
        theta = np.linalg.norm(xi)
        if theta < 1e-7:
            return np.eye(3, dtype=np.float64)

        s = 2.0 * np.sin(0.5 * theta) / theta
        c = np.cos(0.5 * theta)
        alpha = s * c
        beta = s * s
        xi_hat = self.skew(xi)
        xi_hat_sq = xi_hat @ xi_hat
        return np.eye(3, dtype=np.float64) + 0.5 * beta * xi_hat + ((1.0 - alpha) / (theta**2)) * xi_hat_sq

    def dexp_inv_so3(self, xi: np.ndarray) -> np.ndarray:
        """SO(3) 指数映射左微分的逆。"""
        xi = np.asarray(xi, dtype=np.float64).reshape((3,))
        theta = np.linalg.norm(xi)
        if self.near_zero_norm(theta):
            return np.eye(3, dtype=np.float64)

        xi_hat = self.skew(xi)
        xi_hat_sq = xi_hat @ xi_hat
        factor = (1.0 / theta - 0.5 / np.tan(theta / 2.0)) / theta
        return np.eye(3, dtype=np.float64) - 0.5 * xi_hat + factor * xi_hat_sq

    def exp_se3(self, tangent: np.ndarray) -> np.ndarray:
        """计算 SE(3) 指数映射。

        Args:
            tangent: 六维李代数向量，顺序为 ``[平移, 旋转]``。

        Returns:
            形状为 ``(4, 4)`` 的齐次变换矩阵。
        """
        tangent = np.asarray(tangent, dtype=np.float64).reshape((6,))
        eta = tangent[:3]
        xi = tangent[3:]
        transform = np.eye(4, dtype=np.float64)
        transform[:3, :3] = self.exp_so3(xi)
        transform[:3, 3] = self.dexp_so3(xi) @ eta
        return transform

    def log_se3(self, transform: np.ndarray) -> np.ndarray:
        """计算 SE(3) 对数映射。

        Args:
            transform: 齐次变换矩阵。

        Returns:
            六维李代数向量，顺序为 ``[平移, 旋转]``。
        """
        transform = np.asarray(transform, dtype=np.float64).reshape((4, 4))
        rotation = transform[:3, :3]
        translation = transform[:3, 3]
        xi = self.log_so3(rotation)
        if self.near_zero_norm(np.linalg.norm(xi)):
            eta = translation
        else:
            eta = self.dexp_inv_so3(xi) @ translation
        return np.concatenate((eta, xi))

    def wedge(self, vector: np.ndarray) -> np.ndarray:
        """将三维或六维向量转换为反对称矩阵形式。"""
        vector = np.asarray(vector, dtype=np.float64).reshape((-1,))
        if vector.size == 3:
            return self.skew(vector)
        if vector.size == 6:
            matrix = np.zeros((4, 4), dtype=np.float64)
            matrix[:3, :3] = self.skew(vector[3:])
            matrix[:3, 3] = vector[:3]
            return matrix
        raise ValueError("输入向量维度必须为 3 或 6。")

    def adjoint(self, transform: np.ndarray) -> np.ndarray:
        """返回 SE(3) 伴随矩阵，六维向量顺序为 [线速度, 角速度]。"""
        transform = np.asarray(transform, dtype=np.float64).reshape((4, 4))
        rotation = transform[:3, :3]
        translation = transform[:3, 3]
        zeros = np.zeros((3, 3), dtype=np.float64)
        return np.block(
            [
                [rotation, self.skew(translation) @ rotation],
                [zeros, rotation],
            ]
        )

    def little_adjoint(self, twist: np.ndarray) -> np.ndarray:
        """返回 se(3) ad 矩阵，六维向量顺序为 [线速度, 角速度]。"""
        twist = np.asarray(twist, dtype=np.float64).reshape((6,))
        v = twist[:3]
        omega = twist[3:]
        zeros = np.zeros((3, 3), dtype=np.float64)
        return np.block(
            [
                [self.skew(omega), self.skew(v)],
                [zeros, self.skew(omega)],
            ]
        )

    def _bracket(self, a: np.ndarray, b: np.ndarray) -> np.ndarray:
        return self.skew(a) @ self.skew(b) + self.skew(b) @ self.skew(a)

    def _c_xi(self, xi: np.ndarray, eta: np.ndarray) -> np.ndarray:
        xi = np.asarray(xi, dtype=np.float64).reshape((3,))
        eta = np.asarray(eta, dtype=np.float64).reshape((3,))
        theta = np.linalg.norm(xi)
        eta_hat = self.skew(eta)
        if self.near_zero_norm(theta):
            return 0.5 * eta_hat

        xi_hat = self.skew(xi)
        xi_hat_sq = xi_hat @ xi_hat
        eta_xi = self._bracket(eta, xi)
        s = 2.0 * np.sin(0.5 * theta) / theta
        c = np.cos(0.5 * theta)
        alpha = s * c
        beta = s * s
        xi_dot_eta = np.dot(xi, eta)
        term1 = 0.5 * beta * eta_hat
        term2 = ((1.0 - alpha) / (theta**2)) * eta_xi
        term3 = ((alpha - beta) / (theta**2)) * xi_dot_eta * xi_hat
        term4 = -(1.0 / (theta**2)) * (3.0 * (1.0 - alpha) / (theta**2) - 0.5 * beta) * xi_dot_eta * xi_hat_sq
        return term1 + term2 + term3 + term4

    def _d_xi(self, xi: np.ndarray, eta: np.ndarray) -> np.ndarray:
        xi = np.asarray(xi, dtype=np.float64).reshape((3,))
        eta = np.asarray(eta, dtype=np.float64).reshape((3,))
        theta = np.linalg.norm(xi)
        eta_hat = self.skew(eta)
        if self.near_zero_norm(theta):
            return -0.5 * eta_hat

        xi_hat = self.skew(xi)
        xi_hat_sq = xi_hat @ xi_hat
        eta_xi = self._bracket(eta, xi)
        beta = 2.0 * (1.0 - np.cos(theta)) / (theta**2)
        gamma = (theta / 2.0) / np.tan(theta / 2.0)
        factor_gamma = (1.0 / theta - 0.5 / np.tan(theta / 2.0)) / theta
        xi_dot_eta = np.dot(xi, eta)
        term1 = -0.5 * eta_hat
        term2 = factor_gamma * eta_xi
        term3 = (1.0 / (theta**2)) * ((1.0 / beta + gamma - 2.0) / (theta**2)) * xi_dot_eta * xi_hat_sq
        return term1 + term2 + term3

    def dexp_se3(self, tangent: np.ndarray) -> np.ndarray:
        """计算 SE(3) 指数映射左微分。

        Args:
            tangent: 六维李代数向量，顺序为 ``[平移, 旋转]``。

        Returns:
            形状为 ``(6, 6)`` 的左微分矩阵。
        """
        tangent = np.asarray(tangent, dtype=np.float64).reshape((6,))
        eta = tangent[:3]
        xi = tangent[3:]
        zeros = np.zeros((3, 3), dtype=np.float64)
        return np.block(
            [
                [self.dexp_so3(xi), self._c_xi(xi, eta)],
                [zeros, self.dexp_so3(xi)],
            ]
        )

    def dexp_inv_se3(self, tangent: np.ndarray) -> np.ndarray:
        """计算 SE(3) 指数映射左微分的逆。

        Args:
            tangent: 六维李代数向量，顺序为 ``[平移, 旋转]``。

        Returns:
            形状为 ``(6, 6)`` 的左微分逆矩阵。
        """
        tangent = np.asarray(tangent, dtype=np.float64).reshape((6,))
        eta = tangent[:3]
        xi = tangent[3:]
        zeros = np.zeros((3, 3), dtype=np.float64)
        return np.block(
            [
                [self.dexp_inv_so3(xi), self._d_xi(xi, eta)],
                [zeros, self.dexp_inv_so3(xi)],
            ]
        )

    def _c_dot_xi(self, xi: np.ndarray, xi_dot: np.ndarray, eta: np.ndarray, eta_dot: np.ndarray) -> np.ndarray:
        theta = np.linalg.norm(xi)
        if self.near_zero_norm(theta):
            return 0.5 * self.skew(eta_dot) + (1.0 / 6.0) * self._bracket(xi_dot, eta)

        xi_hat = self.skew(xi)
        xi_hat_sq = xi_hat @ xi_hat
        xi_dot_xi = np.dot(xi, xi_dot)
        s = 2.0 * np.sin(0.5 * theta) / theta
        c = np.cos(0.5 * theta)
        alpha = s * c
        beta = s * s
        gamma_1 = (1.0 - alpha) / (theta**2)
        gamma_2 = (alpha - beta) / (theta**2)
        gamma_3 = (0.5 * beta - 3.0 * gamma_1) / (theta**2)
        zeta_eta = np.dot(xi, eta) * xi_dot_xi / (theta**2)
        delta_0 = np.dot(xi_dot, eta) + np.dot(xi, eta_dot)
        delta_1 = (
            np.dot(xi, eta) * self.skew(xi_dot)
            + np.dot(xi, xi_dot) * self.skew(eta)
            + (delta_0 - 4.0 * zeta_eta) * xi_hat
        )
        delta_2 = (
            np.dot(xi, eta) * self._bracket(xi, xi_dot)
            + np.dot(xi, xi_dot) * self._bracket(xi, eta)
            + (delta_0 - 5.0 * zeta_eta) * xi_hat_sq
        )
        term1 = 0.5 * beta * (self.skew(eta_dot) - zeta_eta * xi_hat)
        term2 = gamma_1 * (self._bracket(eta_dot, xi) + self._bracket(eta, xi_dot) + zeta_eta * xi_hat)
        term3 = gamma_2 * (delta_1 + zeta_eta * xi_hat_sq)
        term4 = gamma_3 * delta_2
        return term1 + term2 + term3 + term4

    def _d_dot_xi(self, xi: np.ndarray, xi_dot: np.ndarray, eta: np.ndarray, eta_dot: np.ndarray) -> np.ndarray:
        theta = np.linalg.norm(xi)
        if self.near_zero_norm(theta):
            return -0.5 * self.skew(eta_dot) + (1.0 / 12.0) * self._bracket(xi_dot, eta)

        xi_hat = self.skew(xi)
        xi_hat_sq = xi_hat @ xi_hat
        xi_dot_xi = np.dot(xi, xi_dot)
        beta = 2.0 * (1.0 - np.cos(theta)) / (theta**2)
        gamma = (theta / 2.0) / np.tan(theta / 2.0)
        gamma_4 = (1.0 - gamma) / (theta**2)
        gamma_5 = ((1.0 / beta) + gamma - 2.0) / (theta**4)
        zeta_eta = np.dot(xi, eta) * xi_dot_xi / (theta**2)
        delta_0 = np.dot(xi_dot, eta) + np.dot(xi, eta_dot)
        delta_3 = (
            np.dot(xi, eta) * self._bracket(xi, xi_dot)
            + np.dot(xi, xi_dot) * self._bracket(xi, eta)
            + (delta_0 - 3.0 * zeta_eta) * xi_hat_sq
        )
        term1 = -0.5 * self.skew(eta_dot)
        term2 = (2.0 / (theta**2)) * ((1.0 - gamma / beta) / (theta**2)) * zeta_eta * xi_hat_sq
        term3 = gamma_4 * (self._bracket(eta_dot, xi) + self._bracket(eta, xi_dot))
        term4 = gamma_5 * delta_3
        return term1 + term2 + term3 + term4

    def dexp_dot_se3(self, tangent: np.ndarray, tangent_dot: np.ndarray) -> np.ndarray:
        """计算 SE(3) 指数映射左微分的时间导数。

        Args:
            tangent: 六维李代数向量。
            tangent_dot: ``tangent`` 的时间导数。

        Returns:
            形状为 ``(6, 6)`` 的左微分时间导数。
        """
        tangent = np.asarray(tangent, dtype=np.float64).reshape((6,))
        tangent_dot = np.asarray(tangent_dot, dtype=np.float64).reshape((6,))
        eta, xi = tangent[:3], tangent[3:]
        eta_dot, xi_dot = tangent_dot[:3], tangent_dot[3:]
        zeros = np.zeros((3, 3), dtype=np.float64)
        return np.block(
            [
                [self._c_xi(xi, xi_dot), self._c_dot_xi(xi, xi_dot, eta, eta_dot)],
                [zeros, self._c_xi(xi, xi_dot)],
            ]
        )

    def dexp_inv_dot_se3(self, tangent: np.ndarray, tangent_dot: np.ndarray) -> np.ndarray:
        """计算 SE(3) 指数映射左微分逆矩阵的时间导数。

        Args:
            tangent: 六维李代数向量。
            tangent_dot: ``tangent`` 的时间导数。

        Returns:
            形状为 ``(6, 6)`` 的左微分逆矩阵时间导数。
        """
        tangent = np.asarray(tangent, dtype=np.float64).reshape((6,))
        tangent_dot = np.asarray(tangent_dot, dtype=np.float64).reshape((6,))
        eta, xi = tangent[:3], tangent[3:]
        eta_dot, xi_dot = tangent_dot[:3], tangent_dot[3:]
        zeros = np.zeros((3, 3), dtype=np.float64)
        return np.block(
            [
                [self._d_xi(xi, xi_dot), self._d_dot_xi(xi, xi_dot, eta, eta_dot)],
                [zeros, self._d_xi(xi, xi_dot)],
            ]
        )

    def body_twist_acceleration(
        self,
        tangent: np.ndarray,
        tangent_dot: np.ndarray,
        tangent_ddot: np.ndarray,
    ) -> np.ndarray:
        """由李代数二阶导计算 body twist 加速度。

        Args:
            tangent: 六维李代数向量。
            tangent_dot: ``tangent`` 的一阶导数。
            tangent_ddot: ``tangent`` 的二阶导数。

        Returns:
            六维 body twist 加速度。
        """
        minus_tangent = -np.asarray(tangent, dtype=np.float64).reshape((6,))
        minus_tangent_dot = -np.asarray(tangent_dot, dtype=np.float64).reshape((6,))
        tangent_ddot = np.asarray(tangent_ddot, dtype=np.float64).reshape((6,))
        return (
            self.dexp_se3(minus_tangent) @ tangent_ddot
            + self.dexp_dot_se3(minus_tangent, minus_tangent_dot) @ tangent_dot
        )
