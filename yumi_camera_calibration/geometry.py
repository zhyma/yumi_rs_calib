"""无 ROS 的变换运算，T_A_B 将 B 坐标转换到 A，距离为米。

ROS-free transforms: T_A_B maps B coordinates into A; distances are meters.

公开函数 / Public functions:
- transform: 从旋转向量与平移构造变换。 / Build a transform from rotvec and translation.
- inverse: 求刚体变换的逆。 / Invert a rigid transform.
- parameters: 提取旋转向量和平移。 / Extract rotvec and translation.
- mean_transform: 平均旋转与平移。 / Average rotations and translations.
"""

import numpy as np
from scipy.spatial.transform import Rotation


def transform(rotvec, translation):
    """以弧度和米构造 T。 / Build T using radians and meters."""
    result = np.eye(4)
    result[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    result[:3, 3] = translation
    return result


def inverse(matrix):
    """反转坐标映射方向。 / Reverse the coordinate mapping direction."""
    result = np.eye(4)
    result[:3, :3] = matrix[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ matrix[:3, 3]
    return result


def parameters(matrix):
    """返回 rotvec(rad)、translation(m)。 / Return rotvec(rad), translation(m)."""
    return np.r_[Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]]


def mean_transform(matrices):
    """对固定安装变换取旋转均值和平移均值。 / Average fixed-mount rotations and translations."""
    result = np.eye(4)
    result[:3, :3] = Rotation.from_matrix(
        np.array([item[:3, :3] for item in matrices])).mean().as_matrix()
    result[:3, 3] = np.mean([item[:3, 3] for item in matrices], axis=0)
    return result
