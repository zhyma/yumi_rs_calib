"""离线求解外参、检查回位重复性并按相机、外参类型和时间归档，不接入 ROS 或硬件。

Solve offline, check repeatability and archive by camera, type and time without ROS or hardware.

公开函数 / Public functions:
- main: 运行离线外参求解命令。 / Run the offline extrinsic solver CLI.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from .dataset import load_session
from .results import archive
from .solver import solve


def _check_return(session, first, required, config, result):
    """按角点 ID 比较首帧与回位帧，缺帧或偏移过大时禁止导出部署配置。
    Match corners by ID and block deployment on missing or displaced return observations.
    """
    directory = session / "return_check"
    frames = load_session(directory)[1] if directory.exists() else []
    reference = dict(zip(first["charuco_ids"], first["image_points_px"]))
    reasons = result["rejection_reasons"]
    result["return_checks"] = []
    if len(frames) < required:
        reasons.append("Incomplete return check")
    for item in frames:
        observed = dict(zip(item["charuco_ids"], item["image_points_px"]))
        ids = sorted(reference.keys() & observed.keys())
        if len(ids) < config["collection"]["min_charuco_corners"]:
            reasons.append("Too few common return corners in " + item["sample_id"])
            continue
        delta = np.array([np.subtract(observed[i], reference[i]) for i in ids])
        rms = float(np.sqrt(np.mean(np.sum(delta ** 2, axis=1))))
        result["return_checks"].append(dict(sample_id=item["sample_id"], common_corners=len(ids),
                                            mean_shift_px=delta.mean(axis=0).tolist(), rms_px=rms))
        if not np.isfinite(rms) or rms > config["solver"]["max_result_rms_px"]:
            reasons.append("Return corner displacement exceeded tolerance in " + item["sample_id"])
    result["quality_passed"] = not reasons


def main(argv=None):
    """输出矩阵和质量报告，拒绝覆盖；质量失败返回 2。

    Write matrices and quality reports without overwriting; failed quality returns 2.
    """
    parser = argparse.ArgumentParser(description="Joint eye-to-hand and unknown board-mount calibration")
    parser.add_argument("session", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--archive-dir", type=Path)
    parser.add_argument("--holdout-every", type=int, default=0)
    args = parser.parse_args(argv)
    config, samples = load_session(args.session)
    result = solve(samples, config["solver"], args.holdout_every)
    result.update({
        "schema_version": 1,
        "parameter_type": "extrinsics",
        "camera_name": config["camera"].get("name"),
        "intrinsics_source": config.get("active_intrinsics", {}).get("source", "CameraInfo"),
        "camera_matrix": samples[0]["camera_matrix"],
        "distortion": samples[0]["distortion"],
        "image_size_wh": samples[0].get("image_size_wh"),
        "session": str(args.session.expanduser().resolve()),
        "base_frame": config["robot"]["base_frame"],
        "camera_frame": config["camera"]["optical_frame"],
        "end_effector_frame": config["robot"]["end_effector_frames"][config["robot"]["arm"]],
        "convention": "T_A_B maps B into A; meters; rotation matrices",
        "opencv_version": samples[0]["opencv_version"],
    })
    output = args.output.expanduser().resolve()
    ## 使用采集时记录的 TF 将 RGB 外参从基座变换到 world。
    ## Compose the RGB extrinsic with the recorded base-to-world TF.
    source = args.session.expanduser() / "world_base.json"
    if source.exists():
        frame = json.loads(source.read_text())
        if frame["base_frame"] != result["base_frame"]:
            raise ValueError("Base frame mismatch")
        if frame.get("required_return_frames"):
            _check_return(source.parent, samples[0], frame["required_return_frames"], config, result)
        result["T_world_base"] = frame["T_world_base"]
        world_camera = np.array(frame["T_world_base"]) @ result["T_base_camera"]
        result["T_world_camera"] = world_camera.tolist()
        held = [row["reprojection_rms_px"] for row in result["per_sample"] if row["held_out"]]
        if held:
            result["holdout_max_rms_px"] = max(held)
    output.mkdir(parents=True, exist_ok=False)
    if "T_world_camera" in result and result["quality_passed"]:
        width, height = samples[0]["image_size_wh"]
        camera = dict(parent_frame="world", calibration_frame=result["camera_frame"],
                      camera_to_world_matrix=world_camera.ravel().tolist(),
                      workspace_pixels=[0, 0, width-1, height-1])
        (output / "chest_camera.yaml").write_text(yaml.safe_dump({"camera": camera}, sort_keys=False))
    (output / "calibration.yaml").write_text(
        yaml.safe_dump(result, sort_keys=False), encoding="utf-8")
    lines = [
        "# YuMi camera calibration report", "",
        "Quality passed: {}".format(result["quality_passed"]),
        "Training RMS: {:.4f} px".format(result["training_rms_px"]),
        "Training / held-out samples: {} / {}".format(
            result["training_samples"], result["held_out_samples"]), "",
        "T_base_camera maps camera optical coordinates into robot base.",
        "T_ee_board maps board coordinates into the selected end effector.", "",
        "| Sample | Held out | RMS px | Closure m | Closure deg |",
        "| --- | --- | --- | --- | --- |",
    ]
    for item in result["per_sample"]:
        lines.append("| {} | {} | {:.4f} | {:.6f} | {:.4f} |".format(
            item["sample_id"], item["held_out"], item["reprojection_rms_px"],
            item["closure_translation_m"], item["closure_rotation_deg"]))
    for check in result.get("return_checks", []):
        lines.append("\nReturn {} displacement RMS {:.4f} px over {} common corners.".format(
            check["sample_id"], check["rms_px"], check["common_corners"]))
    lines.extend(["", *result["rejection_reasons"]])
    (output / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    ## 包括未通过检查的外参，保留所用内参来源。
    ## Archive failed estimates too, with the intrinsics source.
    archive(output / "calibration.yaml", config["camera"], "extrinsics", args.session, args.archive_dir)
    print("{}; quality_passed={}; training_rms_px={:.4f}".format(
        output, result["quality_passed"], result["training_rms_px"]))
    return 0 if result["quality_passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
