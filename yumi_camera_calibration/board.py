"""ChArUco 检测与 PnP，仅处理传入图像，不打开相机。

ChArUco detection and PnP on supplied images; never opens a camera.
从配置读取几何、字典及起始 marker ID。 / Read geometry, dictionary, and first marker ID from config.
Supports OpenCV 4.6 and the newer ArucoDetector/CharucoBoard APIs.

公开函数 / Public functions:
- average_view: 按 ID 汇总同一姿态的稳定角点并重算 PnP。 / Average stable corners by ID and refit PnP.
"""

import cv2
import numpy as np

from .geometry import transform


class BoardDetector:
    """保持整次采集的板几何和字典一致。 / Keep board geometry and dictionary fixed per session."""

    def __init__(self, config):
        """按实物尺寸、字典与起始 ID 建板；旧配置缺省从 ID 0 开始。

        Build the board from physical sizes, dictionary, and first ID; older configs default to ID 0.
        """
        square = config["square_length_m"]
        marker = config["marker_length_m"]
        if square is None or marker is None:
            raise ValueError("Set board.square_length_m and board.marker_length_m first")
        if not 0 < marker < square:
            raise ValueError("Board lengths must satisfy 0 < marker_length_m < square_length_m")
        self.dictionary = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, config["dictionary"]))
        size = (config["squares_x"], config["squares_y"])
        start_id = config.get("start_id", 0)
        marker_count = size[0] * size[1] // 2
        if start_id < 0 or start_id + marker_count > len(self.dictionary.bytesList):
            raise ValueError("Board marker ID range exceeds the selected dictionary")
        self.marker_ids = np.arange(start_id, start_id + marker_count, dtype=np.int32).reshape(-1, 1)

        ## 使用连续 marker ID 匹配生成器；ChArUco 角点编号仍由 OpenCV 定义。
        ## Match the generator's consecutive marker IDs; ChArUco corner IDs remain OpenCV-defined.
        if hasattr(cv2.aruco, "CharucoBoard_create"):
            self.board = cv2.aruco.CharucoBoard_create(*size, square, marker, self.dictionary)
            self.board.setIds(self.marker_ids)
        else:
            self.board = cv2.aruco.CharucoBoard(size, square, marker, self.dictionary, self.marker_ids)
        if hasattr(self.board, "setLegacyPattern"):
            self.board.setLegacyPattern(config["legacy_pattern"])
        elif config["legacy_pattern"] and size[1] % 2 == 0:
            raise ValueError("This OpenCV cannot select legacy_pattern; use a newer version")
        self.corners = np.array(
            self.board.getChessboardCorners() if hasattr(self.board, "getChessboardCorners")
            else self.board.chessboardCorners, dtype=np.float64)

    def detect(self, image, camera_matrix, distortion, quality):
        """检测非共线棋盘角点并返回 T_camera_board 和重投影误差。

        Detect non-collinear chessboard corners and return T_camera_board and RMS.
        """
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if hasattr(cv2.aruco, "ArucoDetector"):
            markers, marker_ids, _ = cv2.aruco.ArucoDetector(self.dictionary).detectMarkers(gray)
        else:
            markers, marker_ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary)
        if marker_ids is None:
            raise ValueError("No matching ArUco markers detected")
        count, corners, ids = cv2.aruco.interpolateCornersCharuco(
            markers, marker_ids, gray, self.board,
            cameraMatrix=camera_matrix, distCoeffs=distortion)
        if count < quality["min_charuco_corners"]:
            raise ValueError("Too few ChArUco corners: {}".format(count))
        object_points = self.corners[ids.ravel()]
        if np.linalg.matrix_rank(object_points - object_points.mean(axis=0)) < 2:
            raise ValueError("ChArUco corners are collinear")
        pixels = corners.reshape(-1, 2).astype(np.float64)
        observation = _pose(object_points, pixels, ids, camera_matrix, distortion, quality)
        pose = np.array(observation["T_camera_board"])
        rvec = cv2.Rodrigues(pose[:3, :3])[0]
        tvec = pose[:3, 3].copy()
        overlay = image.copy()
        cv2.aruco.drawDetectedCornersCharuco(overlay, corners, ids)
        cv2.drawFrameAxes(overlay, camera_matrix, distortion, rvec, tvec, 0.05)
        return observation, overlay


def _pose(object_points, pixels, ids, camera_matrix, distortion, quality):
    """用单帧或多帧均值重算板姿态及像素误差。
    Estimate board pose and pixel error for a single view or averaged observations.
    """
    success, rvec, tvec = cv2.solvePnP(
        object_points, pixels, camera_matrix, distortion, flags=cv2.SOLVEPNP_ITERATIVE)
    if not success:
        raise ValueError("Board PnP failed")
    pose = transform(rvec.ravel(), tvec.ravel())
    depths = (pose[:3, :3] @ object_points.T + pose[:3, 3:4])[2]
    if np.any(depths <= 0):
        raise ValueError("PnP placed board points behind the camera")
    projected = cv2.projectPoints(
        object_points, rvec, tvec, camera_matrix, distortion)[0].reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=1))))
    if not np.isfinite(rms) or rms > quality["max_pnp_rms_px"]:
        raise ValueError("Board PnP RMS rejected: {:.3f} px".format(rms))
    return {
        "T_camera_board": pose.tolist(),
        "charuco_ids": ids.ravel().tolist(),
        "object_points_m": object_points.tolist(),
        "image_points_px": pixels.tolist(),
        "pnp_rms_px": rms,
    }


def average_view(frames, quality):
    """取共同 ID，逐角点去除异常观测，拒绝持续振动的整组图像。
    Intersect IDs, reject individual outliers and discard bursts with persistent jitter.
    """
    if len(frames) < 2:
        raise ValueError("At least two frames required for averaging")
    reference = frames[-1]
    if len({s["image_stamp_ns"] for s in frames}) != len(frames):
        raise ValueError("Duplicate burst frame")
    for frame in frames:
        if any(frame[key] != reference[key] for key in (
                "camera_matrix", "distortion", "image_size_wh", "camera_frame")):
            raise ValueError("Camera model changed during burst")
    indices = [{key: i for i, key in enumerate(s["charuco_ids"])} for s in frames]
    ids = sorted(set.intersection(*(set(index) for index in indices)))
    if len(ids) < quality["min_charuco_corners"]:
        raise ValueError("Insufficient common corners")
    xyz = np.array([reference["object_points_m"][indices[-1][i]] for i in ids])
    uv = np.array([[s["image_points_px"][index[i]] for i in ids]
                   for s, index in zip(frames, indices)], dtype=float)
    ## 限制单角点离群比例，并检查整组的残余抖动和前后漂移。
    ## Bound per-corner outliers, residual jitter and drift between burst halves.
    limit = quality["max_corner_jitter_px"]
    delta = np.linalg.norm(uv - np.median(uv, axis=0), axis=2)
    keep = delta <= 2 * limit
    if np.any(keep.mean(axis=0) < .8):
        raise ValueError("Unstable corner tracks")
    mean = (uv * keep[..., None]).sum(axis=0) / keep.sum(axis=0)[:, None]
    jitter = float(np.sqrt(np.mean(np.sum((uv - mean)**2, axis=2)[keep])))
    mid = len(frames) // 2
    drift = float(np.linalg.norm(np.median(uv[:mid], axis=0) - np.median(uv[mid:], axis=0), axis=1).mean())
    if max(jitter, drift) > limit or np.linalg.matrix_rank(xyz - xyz.mean(axis=0)) < 2:
        raise ValueError("Board drift, jitter or degenerate corners")
    pose = _pose(xyz, mean, np.asarray(ids), np.array(reference["camera_matrix"]),
                 np.array(reference["distortion"]), quality)
    return dict(reference, **pose, burst={
        "image_stamps_ns": [s["image_stamp_ns"] for s in frames],
        "common_pixels_px": uv.tolist(), "jitter_px": jitter, "drift_px": drift,
        "rejected_observations": int((~keep).sum())})
