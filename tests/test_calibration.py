"""用合成图像和已知变换验证标定方向、可观测性与样本保护。

Use synthetic images and known transforms to verify directions, observability,
and sample preservation. These tests do not import ROS or connect to hardware.

公开函数 / Public functions:
- test_joint_solution_recovers_both_unknown_transforms: 验证双变换恢复。 / Verify recovery of both transforms.
- test_noisy_solution_and_holdout: 验证带噪声与留出误差。 / Verify noisy recovery and holdout errors.
- test_degenerate_motion_is_rejected: 验证退化运动拒绝。 / Verify rejection of degenerate motion.
- test_minimum_training_sample_count: 验证样本数量下限。 / Verify the training sample minimum.
- test_outlier_is_reported_as_quality_failure: 验证异常数据报告。 / Verify outlier quality reporting.
- test_detect_rendered_charuco_board: 验证渲染板检测。 / Verify rendered-board detection.
- test_calibio_start_id_matches_independent_render: 验证起始 ID 23 的板检测。 / Verify detection of a board starting at ID 23.
- test_old_config_defaults_to_zero_start_id: 验证旧配置仍从 ID 0 开始。 / Verify old configs still start at ID 0.
- test_marker_ids_must_fit_dictionary: 验证板的 ID 不越出字典。 / Verify board IDs fit the dictionary.
- test_missing_board_size_blocks_pnp: 验证尺寸缺失时拒绝 PnP。 / Verify missing sizes block PnP.
- test_stationary_window_and_motion_rejection: 验证静止、运动和丢帧检查。 / Verify stationarity, motion, and gap checks.
- test_dataset_and_offline_result_do_not_overwrite: 验证 world 外参和覆盖保护。 / Verify world extrinsics and overwrite protection.
- test_return_quality_gate: 验证回位帧的角点匹配与导出保护。 / Check corner matching and deployment gating on return.
"""

from copy import deepcopy
import json
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from yumi_camera_calibration.board import BoardDetector
from yumi_camera_calibration.dataset import SessionWriter, load_session
from yumi_camera_calibration.geometry import inverse, parameters, transform
from yumi_camera_calibration.offline import main as solve_cli
from yumi_camera_calibration.quality import check_stationary
from yumi_camera_calibration.solver import solve


def _config():
    """读取模板并仅为合成测试填写尺寸和手臂。 / Fill board sizes and arm only for synthetic tests."""
    config = yaml.safe_load((Path(__file__).parents[1] / "config/calibration.yaml").read_text())
    config["board"].update(square_length_m=0.03, marker_length_m=0.022)
    config["robot"]["arm"] = "left"
    return config


def _synthetic(noise=0.0):
    """先生成可见的板位姿，再由已知 X、Z 反推 G。 / Generate visible board poses and derive G from known X and Z."""
    rng = np.random.default_rng(37)
    config = _config()
    base_camera = transform([0.4, -0.2, 1.1], [0.3, -0.4, 0.2])
    ee_board = transform([-0.2, 0.3, 0.1], [0.04, -0.015, 0.08])
    matrix = np.array([[850.0, 0, 640], [0, 850, 360], [0, 0, 1]])
    distortion = np.array([0.02, -0.01, 0.001, -0.001, 0.0])
    points = BoardDetector(config["board"]).corners
    samples = []
    for index in range(24):
        camera_board = transform(rng.uniform(-0.6, 0.6, 3),
                                 [*rng.uniform(-0.1, 0.1, 2), rng.uniform(0.7, 1.1)])
        base_ee = base_camera @ camera_board @ inverse(ee_board)
        pose = parameters(camera_board)
        pixels = cv2.projectPoints(points, pose[:3], pose[3:], matrix, distortion)[0].reshape(-1, 2)
        pixels += rng.normal(0, noise, pixels.shape)
        _, rvec, tvec = cv2.solvePnP(points, pixels, matrix, distortion)
        samples.append({
            "sample_id": "{:03d}".format(index),
            "image_stamp_ns": (index + 1) * 1_000_000_000,
            "T_base_ee": base_ee.tolist(),
            "T_camera_board": transform(rvec.ravel(), tvec.ravel()).tolist(),
            "object_points_m": points.tolist(),
            "image_points_px": pixels.tolist(),
            "image_size_wh": [1280, 720],
            "charuco_ids": list(range(len(points))),
            "camera_matrix": matrix.tolist(),
            "distortion": distortion.tolist(),
            "opencv_version": cv2.__version__,
        })
    return config, samples, base_camera, ee_board


def test_joint_solution_recovers_both_unknown_transforms():
    """同时恢复两个未知变换，防止相机方向取反。 / Recover both unknown transforms and catch camera inversion errors."""
    config, samples, expected_camera, expected_mount = _synthetic()
    result = solve(samples, config["solver"], holdout_every=5)
    np.testing.assert_allclose(result["T_base_camera"], expected_camera, atol=2e-6)
    np.testing.assert_allclose(result["T_ee_board"], expected_mount, atol=2e-6)
    assert result["quality_passed"]
    assert result["held_out_samples"] == 4


def test_noisy_solution_and_holdout():
    """验证含亚像素噪声的恢复精度和留出误差。 / Verify recovery and holdout errors under subpixel noise."""
    config, samples, expected_camera, expected_mount = _synthetic(noise=0.15)
    result = solve(samples, config["solver"], holdout_every=5)
    for key, expected in (("T_base_camera", expected_camera), ("T_ee_board", expected_mount)):
        error = inverse(expected) @ np.array(result[key])
        assert np.linalg.norm(error[:3, 3]) < 0.002
        assert np.linalg.norm(parameters(error)[:3]) < np.deg2rad(0.2)
    assert result["quality_passed"]
    assert max(item["reprojection_rms_px"] for item in result["per_sample"]) < 0.5


@pytest.mark.parametrize("single_axis", [False, True])
def test_degenerate_motion_is_rejected(single_axis):
    """拒绝纯平移与单轴转动数据。 / Reject translation-only and single-axis rotation datasets."""
    config, samples, _, _ = _synthetic()
    for index, sample in enumerate(samples):
        sample["T_base_ee"] = transform(
            [0, 0, index * 0.03 if single_axis else 0], [0.3 + index * 0.01, 0, 0.5]).tolist()
    with pytest.raises(ValueError, match="rotation diversity"):
        solve(samples, config["solver"])


def test_minimum_training_sample_count():
    """留出后仍须满足最少拟合姿态数量。 / Require enough fitting poses after holdout selection."""
    config, samples, _, _ = _synthetic()
    with pytest.raises(ValueError, match="training samples"):
        solve(samples[:10], config["solver"], holdout_every=5)


def test_outlier_is_reported_as_quality_failure():
    """错误的图像对应关系必须反映在质量报告中。 / Report incorrect image correspondences as quality failure."""
    config, samples, _, _ = _synthetic()
    samples[-1]["image_points_px"] = (np.array(samples[-1]["image_points_px"]) + 20).tolist()
    result = solve(samples, config["solver"], holdout_every=3)
    assert not result["quality_passed"]
    assert any("023" in reason for reason in result["rejection_reasons"])


def test_detect_rendered_charuco_board():
    """从渲染的 7×5 方格板完成 marker、角点和 PnP 检测。 / Detect markers/corners and solve PnP on a rendered 7x5 board."""
    config = _config()
    detector = BoardDetector(config["board"])
    if hasattr(detector.board, "generateImage"):
        gray = detector.board.generateImage((840, 600), marginSize=20)
    else:
        gray = detector.board.draw((840, 600), marginSize=20)
    image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    matrix = np.array([[900.0, 0, 420], [0, 900, 300], [0, 0, 1]])
    observed, overlay = detector.detect(image, matrix, np.zeros(5), config["collection"])
    assert len(observed["charuco_ids"]) == 24
    assert observed["pnp_rms_px"] < 1.5
    assert np.array(observed["T_camera_board"])[2, 3] > 0
    assert np.any(overlay != image)


def test_calibio_start_id_matches_independent_render():
    """独立渲染 ID 23–39 的板，验证配置检测及错误起始 ID 的拒绝。

    Independently render IDs 23–39; verify configured detection and rejection with the wrong start ID.
    """
    config = yaml.safe_load((Path(__file__).parents[1] / "config/calibration.yaml").read_text())
    board_config = config["board"]
    assert board_config["dictionary"] == "DICT_5X5_1000"
    assert board_config["start_id"] == 23
    assert board_config["square_length_m"] == 0.022
    assert board_config["marker_length_m"] == 0.016
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
    expected_ids = np.arange(23, 40, dtype=np.int32).reshape(-1, 1)
    if hasattr(cv2.aruco, "CharucoBoard_create"):
        printed = cv2.aruco.CharucoBoard_create(7, 5, 0.022, 0.016, dictionary)
        printed.setIds(expected_ids)
        gray = printed.draw((840, 600), marginSize=20)
    else:
        printed = cv2.aruco.CharucoBoard((7, 5), 0.022, 0.016, dictionary, expected_ids)
        gray = printed.generateImage((840, 600), marginSize=20)
    image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if hasattr(cv2.aruco, "ArucoDetector"):
        _, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(image)
    else:
        _, ids, _ = cv2.aruco.detectMarkers(image, dictionary)
    assert sorted(ids.ravel()) == list(range(23, 40))
    matrix = np.array([[900., 0, 420], [0, 900., 300], [0, 0, 1.]])
    detector = BoardDetector(board_config)
    observed, _ = detector.detect(image, matrix, np.zeros(5), config["collection"])
    assert sorted(observed["charuco_ids"]) == list(range(24))
    np.testing.assert_allclose(observed["object_points_m"], detector.corners[observed["charuco_ids"]])
    np.testing.assert_allclose(detector.corners[0], [0.022, 0.022, 0], atol=1e-8)
    assert observed["pnp_rms_px"] < 0.1
    wrong_detector = BoardDetector(dict(board_config, start_id=0))
    with pytest.raises(ValueError, match="Too few ChArUco corners"):
        wrong_detector.detect(image, matrix, np.zeros(5), config["collection"])


def test_old_config_defaults_to_zero_start_id():
    """缺少 start_id 的会话保持原始 ID 0–16。 / Sessions without start_id retain original IDs 0–16."""
    config = _config()["board"]
    config.pop("start_id", None)
    detector = BoardDetector(config)
    np.testing.assert_array_equal(detector.marker_ids.ravel(), np.arange(17))


@pytest.mark.parametrize("start_id", [-1, 990])
def test_marker_ids_must_fit_dictionary(start_id):
    """拒绝负 ID 和超出字典容量的 marker 序列。 / Reject negative IDs and sequences exceeding dictionary capacity."""
    config = _config()["board"]
    config["start_id"] = start_id
    with pytest.raises(ValueError, match="ID range exceeds"):
        BoardDetector(config)


def test_missing_board_size_blocks_pnp():
    """未给实物尺寸时不得生成带错误尺度的外参。 / Block metric calibration until physical sizes are supplied."""
    config = _config()
    config["board"]["square_length_m"] = None
    with pytest.raises(ValueError, match="square_length_m"):
        BoardDetector(config["board"])


def test_stationary_window_and_motion_rejection():
    """检查静止窗口完整性，并拒绝窗口中的运动与丢帧。 / Check full-window stationarity and reject motion or gaps."""
    quality = _config()["collection"]
    ## 半秒的静止记录不足以覆盖配置中的额外两秒。
    ## Half a second of stationary history cannot cover the extra two seconds.
    history = [(float(stamp), np.zeros(14)) for stamp in np.linspace(0, 0.6, 61)]
    with pytest.raises(ValueError, match="complete stationary"):
        check_stationary(history, 0.6, quality)
    extended = [(float(stamp), np.zeros(14)) for stamp in np.linspace(0, 2.6, 261)]
    assert check_stationary(extended, 2.6, quality)["max_joint_speed_rad_s"] == 0
    extended[50][1][0] = 0.1
    with pytest.raises(ValueError, match="not stationary"):
        check_stationary(extended, 2.6, quality)
    quality.pop("post_stop_delay_s")
    assert check_stationary(history, 0.6, quality)["max_joint_speed_rad_s"] == 0
    with pytest.raises(ValueError, match="complete stationary"):
        check_stationary(history[-3:], 0.6, quality)
    moving = deepcopy(history)
    moving[40][1][2] = 0.1
    with pytest.raises(ValueError, match="not stationary"):
        check_stationary(moving, 0.6, quality)
    with pytest.raises(ValueError, match="gaps"):
        check_stationary(history[:20] + history[40:], 0.6, quality)


def test_dataset_and_offline_result_do_not_overwrite(tmp_path):
    """验证会话、样本和离线结果闭环及不可覆盖行为。 / Verify dataset/solver round trip and overwrite protection."""
    config, samples, base_camera, _ = _synthetic()
    session = tmp_path / "session"
    writer = SessionWriter(session, config)
    world_base = transform([0.01, 0.02, -0.2], [0.01, 0.02, 0.1])
    (session / "world_base.json").write_text(json.dumps({
        "base_frame": config["robot"]["base_frame"], "T_world_base": world_base.tolist()}))
    image = np.zeros((32, 32, 3), dtype=np.uint8)
    for sample in samples:
        writer.save(sample, image, image)
    (session / ".pending_interrupted").mkdir()
    loaded_config, loaded_samples = load_session(session)
    assert loaded_config == config
    assert len(loaded_samples) == 24
    assert [item["image_stamp_ns"] for item in loaded_samples] == [
        item["image_stamp_ns"] for item in samples]
    with pytest.raises(FileExistsError):
        SessionWriter(session, config)
    output = tmp_path / "result"
    assert solve_cli([str(session), "--output", str(output), "--holdout-every", "5"]) == 0
    saved = yaml.safe_load((output / "calibration.yaml").read_text())
    assert saved["quality_passed"]
    np.testing.assert_allclose(saved["T_world_camera"], world_base @ base_camera, atol=2e-6)
    camera = yaml.safe_load((output / "chest_camera.yaml").read_text())["camera"]
    np.testing.assert_allclose(camera["camera_to_world_matrix"], (world_base @ base_camera).ravel(), atol=2e-6)
    assert (output / "report.md").exists()
    with pytest.raises(FileExistsError):
        solve_cli([str(session), "--output", str(output)])


@pytest.mark.parametrize("shift,passed", [(None, False), (0.1, True), (6.4, False)])
def test_return_quality_gate(tmp_path, shift, passed):
    """改变角点顺序，验证正常、缺失与偏移的复查帧。
    Reorder corner IDs and verify stable, missing and shifted return observations.
    """
    config, samples, _, _ = _synthetic()
    session = tmp_path / "session"
    writer = SessionWriter(session, config)
    image = np.zeros((32, 32, 3), dtype=np.uint8)
    for sample in samples:
        writer.save(sample, image, image)
    (session / "world_base.json").write_text(json.dumps({
        "base_frame": config["robot"]["base_frame"], "T_world_base": np.eye(4).tolist(),
        "required_return_frames": 1}))
    if shift is not None:
        check = deepcopy(samples[0])
        check["charuco_ids"].reverse()
        check["image_points_px"] = (np.array(check["image_points_px"])[::-1] + [0, shift]).tolist()
        SessionWriter(session / "return_check", config).save(check, image, image)
    output = tmp_path / "result"
    assert solve_cli([str(session), "--output", str(output)]) == (0 if passed else 2)
    assert (output / "chest_camera.yaml").exists() == passed
    ## 质量不通过也要保存原始计算结果并保留失败标记。
    ## Archive failed solves as well, preserving their quality status.
    archive, = session.glob("chest_cam_extrinsics_*.yaml")
    assert archive.read_bytes() == (output / "calibration.yaml").read_bytes()
    saved = yaml.safe_load((output / "calibration.yaml").read_text())
    assert saved["quality_passed"] == passed
    if shift is not None:
        assert saved["return_checks"][0]["rms_px"] == pytest.approx(shift)
