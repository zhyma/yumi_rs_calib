"""用 YuMi URDF 与初始观测筛选左臂姿态，替换指定的外参采样点。旧外参只用于规划。
Plan left-arm views and replace a configured extrinsic pose. Prior extrinsics guide planning only.
"""


import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import inverse


class ViewPlanner:
    """在初始姿态附近选取多轴旋转并限制板的扫掠范围。
    Select multi-axis rotations near startup and bound the board sweep.
    """

    def __init__(self, urdf, config, first, world_base, prior):
        """从初始 PnP 和旧外参粗估安装偏移，核对本地 FK 与实测 TF。
        Estimate the mount for planning and cross-check local FK against live TF.
        """
        robot = ET.parse(urdf)
        self.start = np.array(first["joint_positions_rad"][:7])
        self.chain = []
        for name in config["robot"]["joint_names"][:7]:
            joint = robot.find(f"joint[@name='{name}']")
            origin = joint.find("origin")
            fixed = np.eye(4)
            fixed[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
            fixed[:3, :3] = Rotation.from_euler("xyz", np.fromstring(
                origin.get("rpy"), sep=" ")).as_matrix()
            limits = joint.find("limit")
            self.chain.append((fixed, np.fromstring(joint.find("axis").get("xyz"), sep=" "),
                               float(limits.get("lower")), float(limits.get("upper"))))
        self.world_base = world_base
        self.home = world_base @ first["T_base_ee"]
        if not np.allclose(self.fk(self.start[None])[0], self.home, atol=0.001):
            raise ValueError("YuMi URDF and initial TF disagree")
        self.camera_world = inverse(prior)
        self.mount = inverse(self.home) @ prior @ first["T_camera_board"]
        self.k = np.array(first["camera_matrix"])
        self.distortion = np.array(first["distortion"])
        self.tilt = config["collection"].get("extrinsic_tilt_deg", [15, 45])
        self.avoid = config["collection"].get("extrinsic_avoid_left_rad")
        self.size = np.array(first["image_size_wh"])
        board = config["board"]
        self.width = board["squares_x"] * board["square_length_m"]
        self.height = board["squares_y"] * board["square_length_m"]
        self.center = self.mount @ [self.width/2, self.height/2, 0, 1]
        if not 0.13 < self.center[2] < 0.27 or np.linalg.norm(self.center[:2]) > 0.06:
            raise ValueError("Planning prior inconsistent with wrist-mounted board")

    def fk(self, angles):
        """对多组左臂角度计算 world 下的 link 7 位姿。
        Compute world poses of link 7 for batches of left-arm joint angles.
        """
        poses = self.world_base
        for q, (fixed, axis, low, high) in zip(angles.T, self.chain):
            if np.any((q < low + .03) | (q > high - .03)):
                raise ValueError("Left-arm joint near limit")
            poses = poses @ fixed
            rotations = Rotation.from_rotvec(q[:, None] * axis).as_matrix()
            poses = np.broadcast_to(poses, (len(q), 4, 4)).copy()
            poses[:, :3, :3] = poses[:, :3, :3] @ rotations
        return poses

    def _pixels(self, xyz):
        """用采集时的原始图像模型投影相机系三维点。
        Project camera points with the raw image model used for acquisition.
        """
        return cv2.projectPoints(np.ascontiguousarray(xyz), np.zeros(3), np.zeros(3),
                                 self.k, self.distortion)[0].reshape(-1, 2)

    def visible(self, poses, margin=38):
        """限制手腕位移、板高度、朝向及四角的图像裕量。
        Bound wrist travel, board height, orientation and image margins.
        """
        pad = .015 if margin > 38 else 0.
        board = poses @ self.mount
        camera = self.camera_world @ board
        keep = np.linalg.norm(poses[:, :3, 3] - self.home[:3, 3], axis=1) < .085 - pad
        keep &= (poses[:, 2, 3] > .155 + pad) & (camera[:, 2, 2] > .70)
        for x in (0, self.width):
            for y in (0, self.height):
                corner = [x, y, 0, 1]
                xyz = (board @ corner)[:, :3]
                camera_xyz = (camera @ corner)[:, :3]
                uv = self._pixels(camera_xyz)
                keep &= (xyz[:, 2] > .115 + pad) & (xyz[:, 0] > .285 + pad) & (xyz[:, 0] < .52 - pad)
                keep &= (xyz[:, 1] > -.17 + pad) & (camera_xyz[:, 2] > .31)
                keep &= ((uv > margin) & (uv < self.size - margin)).all(axis=1)
        return keep

    def _replace_view(self, path, candidates):
        """按关节位置匹配原问题姿态，只从已通过视野与倾角筛选的候选中替换。
        Match by joint position and replace from candidates already screened for visibility and tilt.
        """
        avoid = np.asarray(self.avoid, dtype=float)
        if avoid.shape != (7,) or not np.isfinite(avoid).all():
            raise ValueError("Expected seven finite extrinsic_avoid_left_rad angles")
        ## 允许首帧和排序变化。轴 4 在左臂数组中索引为 4，替代点该轴至少偏离 0.10 rad。
        ## Allow start and ordering variations. Keep axis 4 (index 4) at least 0.10 rad away.
        for i in range(1, len(path) - 1):
            if np.max(abs(path[i] - avoid)) > .04:
                continue
            options = candidates[abs(candidates[:, 4] - avoid[4]) >= .10]
            for other in path:
                options = options[np.max(abs(options - other), axis=1) > .04]
            for index in np.argsort(np.linalg.norm(options - path[i], axis=1)):
                q = options[index]
                segments = np.vstack([np.linspace(path[i-1], q, 31), np.linspace(q, path[i+1], 31)])
                if self.visible(self.fk(segments)).all():
                    path[i] = q
                    print(f"已替换外参采样姿态 {i+1}，左臂轴 4 目标 {q[4]:.6f} rad", flush=True)
                    break
            else:
                raise ValueError("No distinct visible replacement for excluded extrinsic view")

    def plan(self, count, kind="extrinsics"):
        """内参优先画面覆盖，外参筛选板倾角，按关节距离排序后回到起点。
        Favor image coverage for intrinsics and oblique views for extrinsics, then route home.
        """
        rng = np.random.default_rng(23)
        candidates = self.start + np.deg2rad(rng.uniform(-1, 1, (30000, 7)) *
                                             [7, 7, 6, 8, 17, 15, 22])
        poses = self.fk(candidates)
        valid = self.visible(poses, margin=65)
        ## 用相机到板中心的实际射线计算倾角，考虑板偏离画面中心的情况。
        ## Measure tilt relative to the actual center ray, including off-axis boards.
        camera = self.camera_world @ poses
        rays = (camera @ self.center)[:, :3]
        normals = (camera @ self.mount)[:, :3, 2]
        cosine = np.abs((rays * normals).sum(axis=1)) / np.linalg.norm(rays, axis=1)
        tilt = np.rad2deg(np.arccos(np.clip(cosine, 0, 1)))
        if kind == "extrinsics":
            valid &= (tilt >= self.tilt[0]) & (tilt <= self.tilt[1])
        poses, candidates = poses[valid], candidates[valid]
        if len(poses) < count:
            raise ValueError("Not enough visible views")
        rotation = Rotation.from_matrix(poses[:, :3, :3] @ self.home[:3, :3].T).as_rotvec()
        translation = (poses @ self.center - self.home @ self.center)[:, :3]
        features = np.column_stack((rotation, translation * 3))
        if kind == "intrinsics":
            ## 在既有活动范围内扩大像面覆盖，并保持距离与视角多样性。
            ## Spread views over the reachable image area while varying depth and angle.
            pixels = self._pixels(rays[valid])
            origin = self._pixels((self.camera_world @ self.home @ self.center)[None, :3])
            features = np.column_stack((features, 4 * (pixels - origin) / self.size))
        distance = np.linalg.norm(features, axis=1)
        selected = []
        for _ in range(count - 1):
            index = distance.argmax()
            selected.append(candidates[index])
            distance = np.minimum(distance, np.linalg.norm(features - features[index], axis=1))
        path = [self.start]
        while selected:
            index = np.linalg.norm(np.array(selected) - path[-1], axis=1).argmin()
            path.append(selected.pop(index))
        path.append(self.start)
        if kind == "extrinsics" and self.avoid is not None:
            self._replace_view(path, candidates)
        for a, b in zip(path, path[1:]):
            if not self.visible(self.fk(np.linspace(a, b, 31))).all():
                raise ValueError("Interpolated path leaves the allowed field")
        return np.array(path)
