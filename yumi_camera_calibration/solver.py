"""离线联合求解 X=T_base_camera 和 Z=T_ee_board：G_i Z = X C_i。

Joint offline solution of X=T_base_camera and Z=T_ee_board: G_i Z = X C_i.
G_i comes from timestamped TF; C_i comes from image PnP. No hardware access.

公开函数 / Public functions:
- solve: 手眼初始化后联合优化两个固定变换并报告质量。 / Initialize with hand-eye, refine both transforms, and report quality.
"""

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .geometry import inverse, mean_transform, parameters, transform


def _pose_spread(samples, config):
    """拒绝纯平移和单轴旋转，避免不可观测安装变换。 / Reject translation-only and single-axis motion."""
    reference = np.array(samples[0]["T_base_ee"])
    vectors = [Rotation.from_matrix(
        reference[:3, :3].T @ np.array(item["T_base_ee"])[:3, :3]).as_rotvec()
        for item in samples[1:]]
    singular = np.linalg.svd(vectors, compute_uv=False)
    maximum = float(np.rad2deg(np.max(np.linalg.norm(vectors, axis=1))))
    ratio = float(singular[1] / singular[0]) if singular[0] > 1e-12 else 0.0
    if maximum < config["min_rotation_span_deg"] or ratio < config["min_axis_ratio"]:
        raise ValueError("Insufficient rotation diversity; collect rotations about multiple axes")
    return {"max_rotation_from_first_deg": maximum, "rotation_axis_ratio": ratio}


def _initialize(samples):
    """将 G 取逆以把固定相机问题映射到 OpenCV 手眼接口。

    Invert G to map stationary-camera calibration onto OpenCV hand-eye inputs.
    With H=inv(G), H X C=Z; OpenCV's camera-to-gripper output is therefore X.
    """
    inverted = [inverse(np.array(item["T_base_ee"])) for item in samples]
    camera_board = [np.array(item["T_camera_board"]) for item in samples]
    rotation, translation = cv2.calibrateHandEye(
        [item[:3, :3] for item in inverted], [item[:3, 3] for item in inverted],
        [item[:3, :3] for item in camera_board], [item[:3, 3] for item in camera_board],
        method=cv2.CALIB_HAND_EYE_PARK)
    base_camera = np.eye(4)
    base_camera[:3, :3] = rotation
    base_camera[:3, 3] = translation.ravel()
    if not np.all(np.isfinite(base_camera)):
        raise ValueError("Hand-eye initialization is non-finite; inspect pose diversity and PnP")
    ee_board = mean_transform([
        g_inv @ base_camera @ c for g_inv, c in zip(inverted, camera_board)])
    return np.r_[parameters(base_camera), parameters(ee_board)]


def _residuals(values, samples):
    """在原始像素域联合优化相机和安装变换。 / Refine camera and mount transforms in original pixel space."""
    camera_base = inverse(transform(values[:3], values[3:6]))
    ee_board = transform(values[6:9], values[9:12])
    residuals = []
    for sample in samples:
        camera_board = camera_base @ np.array(sample["T_base_ee"]) @ ee_board
        pose = parameters(camera_board)
        projected = cv2.projectPoints(
            np.array(sample["object_points_m"]), pose[:3], pose[3:],
            np.array(sample["camera_matrix"]), np.array(sample["distortion"]))[0]
        residuals.extend((projected.reshape(-1, 2) - sample["image_points_px"]).ravel())
    return np.array(residuals)


def _sample_report(base_camera, ee_board, samples, held_out_ids):
    """计算逐姿态像素误差和刚体闭环误差。 / Compute per-pose pixel and rigid-chain closure errors."""
    values = np.r_[parameters(base_camera), parameters(ee_board)]
    report = []
    for sample in samples:
        expected = np.array(sample["T_base_ee"]) @ ee_board
        observed = base_camera @ np.array(sample["T_camera_board"])
        closure = inverse(expected) @ observed
        camera_board = inverse(base_camera) @ expected
        depths = (camera_board[:3, :3] @ np.array(sample["object_points_m"]).T
                  + camera_board[:3, 3:4])[2]
        errors = _residuals(values, [sample]).reshape(-1, 2)
        report.append({
            "sample_id": sample["sample_id"],
            "held_out": sample["sample_id"] in held_out_ids,
            "reprojection_rms_px": float(np.sqrt(np.mean(np.sum(errors ** 2, axis=1)))),
            "closure_translation_m": float(np.linalg.norm(closure[:3, 3])),
            "closure_rotation_deg": float(np.rad2deg(np.linalg.norm(parameters(closure)[:3]))),
            "all_points_in_front": bool(np.all(depths > 0)),
        })
    return report


def solve(samples, config, holdout_every=0):
    """求解两个未知固定变换；留出姿态只评估、不参与拟合。

    Solve both fixed transforms; optional held-out poses are evaluated without fitting.
    Returns matrices and quality diagnostics, never publishes TF or installs calibration.
    """
    if holdout_every < 0 or holdout_every == 1:
        raise ValueError("holdout_every must be 0 (disabled) or at least 2")
    held_out = {item["sample_id"] for index, item in enumerate(samples)
                if holdout_every and (index + 1) % holdout_every == 0}
    training = [item for item in samples if item["sample_id"] not in held_out]
    if len(training) < config["min_samples"]:
        raise ValueError("Need at least {} training samples; have {}".format(
            config["min_samples"], len(training)))

    ## 1. 检查姿态分布，再用相对运动消去未知安装偏移以初始化 X。
    ## 1. Check pose diversity, then eliminate the mount offset via relative motion to initialize X.
    spread = _pose_spread(training, config)
    initial = _initialize(training)

    ## 2. 使用每帧内参与畸变，联合细化 X 和 Z；soft_l1 降低异常角点的影响。
    ## 2. Refine X and Z using per-frame intrinsics/distortion and soft_l1 for outlier resistance.
    fit = least_squares(
        _residuals, initial, args=(training,), loss="soft_l1",
        f_scale=config["robust_loss_scale_px"], x_scale="jac", max_nfev=1000,
        ftol=1e-10, xtol=1e-10, gtol=1e-10)
    base_camera = transform(fit.x[:3], fit.x[3:6])
    ee_board = transform(fit.x[6:9], fit.x[9:12])
    columns = np.linalg.norm(fit.jac, axis=0)
    singular = np.linalg.svd(fit.jac / np.maximum(columns, 1e-12), compute_uv=False)
    observable = bool(singular[-1] > singular[0] * 1e-6)

    ## 3. 同时评估拟合样本和留出样本，记录未通过的阈值。
    ## 3. Evaluate training and held-out samples and record failed thresholds.
    reports = _sample_report(base_camera, ee_board, samples, held_out)
    reasons = []
    if not fit.success:
        reasons.append("Optimizer did not converge")
    if not observable:
        reasons.append("Joint camera/mount Jacobian is rank deficient or poorly conditioned")
    for item in reports:
        if (item["reprojection_rms_px"] > config["max_result_rms_px"]
                or item["closure_translation_m"] > config["max_closure_translation_m"]
                or item["closure_rotation_deg"] > config["max_closure_rotation_deg"]
                or not item["all_points_in_front"]):
            reasons.append("Quality threshold failed: " + item["sample_id"])
    residual = _residuals(fit.x, training).reshape(-1, 2)
    return {
        "T_base_camera": base_camera.tolist(),
        "T_ee_board": ee_board.tolist(),
        "quality_passed": not reasons,
        "rejection_reasons": reasons,
        "training_samples": len(training),
        "held_out_samples": len(held_out),
        "training_rms_px": float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1)))),
        "pose_diversity": spread,
        "normalized_jacobian_singular_values": singular.tolist(),
        "optimizer_message": fit.message,
        "per_sample": reports,
    }
