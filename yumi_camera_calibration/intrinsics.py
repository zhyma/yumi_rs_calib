"""仅用 ChArUco 角点拟合 RGB 内参，独立留出姿态评估并归档。
Fit RGB intrinsics from ChArUco corners alone, evaluate held-out views and archive.

公开函数 / Public functions:
- solve_intrinsics: 比较畸变模型并评估未参与拟合的图像。 / Compare distortion models and score unseen images.
- save_intrinsics: 保存会话结果和带时间戳的内参。 / Save session results and timestamped intrinsics.
"""

from pathlib import Path

import cv2
import numpy as np
import yaml

from .dataset import load_session
from .results import archive


def _fit(views, size, initial, flags):
    """用 CameraInfo 初值优化焦距、主点和所选畸变项。
    Optimize focal lengths, principal point and selected distortion terms starting from CameraInfo.
    """
    rms, k, d, _, _ = cv2.calibrateCamera(
        [np.float32(v["object_points_m"]) for v in views],
        [np.float32(v["image_points_px"]) for v in views], size, initial.copy(), np.zeros(5),
        flags=cv2.CALIB_USE_INTRINSIC_GUESS | flags)
    return float(rms), k, d.ravel()


def _errors(views, k, d):
    """对新图像只估计各自板姿态，冻结内参与畸变。
    Fit only per-image board poses on unseen views with fixed intrinsics and distortion.
    """
    errors = []
    for view in views:
        xyz, uv = np.float64(view["object_points_m"]), np.float64(view["image_points_px"])
        ok, rv, tv = cv2.solvePnP(xyz, uv, k, d)
        if not ok or tv[2, 0] <= 0:
            raise ValueError("Invalid validation pose")
        predicted = cv2.projectPoints(xyz, rv, tv, k, d)[0].reshape(-1, 2)
        errors.append(float(np.sqrt(np.mean(np.sum((uv - predicted)**2, axis=1)))))
    return errors


def _plausible(k, d, initial, size):
    """拒绝明显异常的内参和画面内径向映射折返。
    Reject implausible intrinsics and radial foldover within the image.
    """
    if not np.isfinite(k).all() or not np.isfinite(d).all():
        return False
    ratio = k.diagonal()[:2] / initial.diagonal()[:2]
    principal = k[:2, 2] / size
    if np.any(abs(ratio - 1) > .25) or np.any(abs(principal - .5) > .2):
        return False
    far = np.maximum(k[:2, 2], size - k[:2, 2]) / k.diagonal()[:2]
    r2 = np.linspace(0., far @ far, 100)
    return bool(np.all(1 + 3*d[0]*r2 + 5*d[1]*r2**2 + 7*d[4]*r2**3 > 0))


def solve_intrinsics(config, samples):
    """在训练集内选模型，每第五张图只参与最终验证，记录覆盖范围。
    Select a model within training data and reserve every fifth view for final validation.
    """
    settings = config["intrinsic_solver"]
    if len(samples) < max(15, settings["min_views"]):
        raise ValueError("Insufficient intrinsic views")
    size = tuple(samples[0]["image_size_wh"])
    initial = np.float64(samples[0]["camera_matrix"])
    camera = config["camera"]
    if any(tuple(s["image_size_wh"]) != size or s["camera_frame"] != camera["optical_frame"]
           or not np.allclose(s["camera_matrix"], initial) for s in samples):
        raise ValueError("Mixed camera models or image resolutions")
    train = [s for i, s in enumerate(samples, 1) if i % 5]
    held = samples[4::5]
    inner = [s for i, s in enumerate(train, 1) if i % 4]
    validation = train[3::4]

    ## 在相近误差下优先较少参数，避免小区域观测导致高阶项过拟合。
    ## Prefer a simpler model for similar scores to limit overfitting on narrow coverage.
    models = {"k1_k2": cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3,
              "k1_k2_p1_p2_k3": 0}
    scores = {}
    fits = {}
    for name, flags in models.items():
        try:
            _, k, d = _fit(inner, size, initial, flags)
            score = float(np.sqrt(np.mean(np.square(_errors(validation, k, d)))))
            fit = _fit(train, size, initial, flags)
            if np.isfinite(score) and _plausible(k, d, initial, size) and _plausible(*fit[1:], initial, size):
                scores[name] = score
                fits[name] = fit
        except (cv2.error, ValueError):
            continue
    if not scores:
        raise ValueError("No plausible intrinsic model. Increase coverage and vary tilt.")
    name = next(n for n in scores if scores[n] <= min(scores.values()) + .02)
    rms, k, d = fits[name]
    errors = _errors(held, k, d)
    pixels = np.vstack([s["image_points_px"] for s in train])
    span = np.ptp(pixels, axis=0) / size
    reasons = []
    if np.any(span < settings["min_coverage_xy"]):
        reasons.append("Insufficient image coverage")
    if not np.isfinite([rms, *errors]).all() or max(rms, *errors) > settings["max_holdout_rms_px"]:
        reasons.append("Excessive reprojection error")
    return dict(schema_version=1, parameter_type="intrinsics", camera_name=camera["name"],
                camera_frame=camera["optical_frame"], image_topic=camera["image_topic"],
                image_size_wh=list(size), camera_matrix=k.tolist(), distortion=d.tolist(),
                distortion_model="plumb_bob", selected_model=name, validation_rms_px=scores,
                training_samples=len(train), training_rms_px=rms, held_out_samples=len(held),
                holdout_max_rms_px=max(errors), holdout_rms_px=errors,
                holdout_ids=[s["sample_id"] for s in held], coverage_xy=span.tolist(),
                bounds_px=[pixels.min(axis=0).tolist(), pixels.max(axis=0).tolist()],
                quality_passed=not reasons, rejection_reasons=reasons)


def save_intrinsics(session, directory=None):
    """保留质量失败的模型供检查，不覆盖已保存内参。
    Retain failed models for inspection without overwriting prior intrinsics.
    """
    session = Path(session).resolve()
    config, samples = load_session(session)
    result = solve_intrinsics(config, samples)
    result["session"] = str(session)
    output = session / "result" / "intrinsics.yaml"
    output.parent.mkdir(exist_ok=False)
    output.write_text(yaml.safe_dump(result, sort_keys=False))
    archive(output, config["camera"], "intrinsics", session, directory)
    print(f"内参 {result['selected_model']}，训练 RMS {result['training_rms_px']:.3f} px，"
          f"留出最大 RMS {result['holdout_max_rms_px']:.3f} px，覆盖 {result['coverage_xy']}")
    if result["rejection_reasons"]:
        print(result["rejection_reasons"])
    return 0 if result["quality_passed"] else 2
