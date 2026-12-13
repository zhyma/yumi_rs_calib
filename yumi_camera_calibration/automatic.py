"""左夹爪闭合保持，按内外参任务规划，多帧采样并回位。预览模式不发运动命令。
Keep the left gripper closed, plan by task, collect stable bursts and return.
Preview mode sends no motion commands.

公开函数 / Public functions:
- run_session: 从相机起点执行当前任务。 / Run a session from the camera start pose.
- main: 规划或执行一轮采样并求解。 / Plan or execute a calibration run and solve it.
"""

import argparse
import json
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridgeError
import numpy as np
import rclpy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import TransformException
import yaml

from .board import average_view
from .collector import CalibrationCollector
from .dataset import SessionWriter
from .gripper import prepare_left
from .intrinsics import save_intrinsics
from .results import select_intrinsics
from .initialization import controller, send_segment
from .path_checks import check_path
from .offline import main as solve_cli
from .planning import ViewPlanner
from .quality import check_stationary


def _check_start(node):
    """独立执行时先核实相机起点，避免在其他姿态闭合夹爪。
    Verify camera start before commanding the gripper in standalone execution.
    """
    deadline = time.monotonic() + 8
    robot = node.config["robot"]
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        now = node.get_clock().now().nanoseconds
        if node.latest is None or abs(now - Time.from_msg(node.latest[0].header.stamp).nanoseconds) > 5e8:
            continue
        joints = node.latest[2]
        positions = dict(zip(joints.name, joints.position))
        if not np.allclose([positions[n] for n in robot["joint_names"]],
                           robot["initial_positions_rad"], atol=.003, rtol=0):
            raise RuntimeError("Start at the saved calibration pose before closing the gripper")
        try:
            check_stationary(node.history, now / 1e9, node.config["collection"])
        except ValueError:
            continue
        return
    raise TimeoutError("Missing stationary arm or camera feedback")


def _capture(node, expected, count=1):
    """延长动作完成后的静止窗口，按图像时间排除振动期间的缓存帧。
    Extend the stationary window and reject buffered images from the vibration interval.
    """
    delay = float(node.config["collection"].get("post_stop_delay_s", 0.0))
    earliest = node.get_clock().now().nanoseconds + int((.8 + delay) * 1e9)
    deadline = time.monotonic() + 10 + delay + count * .5
    frames = []
    last = "No synchronized image"
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        if node.latest is None:
            continue
        image, _, joints, _ = node.latest
        stamp = Time.from_msg(image.header.stamp).nanoseconds
        if stamp < earliest:
            continue
        earliest = stamp + int(1e8)
        values = dict(zip(joints.name, joints.position))
        left = np.array([values[name] for name in node.marker_joint_names])
        if not np.allclose(left, expected, atol=.003, rtol=0):
            last = "Left arm not at expected pose"
            frames.clear()
            continue
        ## 每个姿态只提交一个样本，保留末帧 TF、原图和整组共同角点。
        ## Commit one sample per pose with the final TF, image and shared corner tracks.
        try:
            sample, pixels, overlay = node.observe()
            if frames and stamp - frames[-1]["image_stamp_ns"] > 500_000_000:
                frames.clear()
            frames.append(sample)
            if len(frames) < count:
                continue
            sample = average_view(frames, node.config["collection"]) if count > 1 else sample
        except (ValueError, KeyError, cv2.error, CvBridgeError, TransformException) as error:
            last = str(error)
            if len(frames) >= count:
                frames.clear()
            continue
        path = node.writer.save(sample, pixels, overlay)
        node.saved_stamps.update(f["image_stamp_ns"] for f in frames)
        print(f"Saved {path.name}, {count} frames, PnP RMS {sample['pnp_rms_px']:.3f} px", flush=True)
        return sample
    raise RuntimeError("Capture failed: " + last)


def _move(node, action, start, end, right):
    """仅改变左臂目标，右臂七轴沿用同一组常量。异常时请求取消。
    Change only the left target, repeating the same seven right targets. Request cancellation on interruption.
    """
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        if node.history and abs(node.history[-1][0] - node.get_clock().now().nanoseconds / 1e9) < .15:
            break
    else:
        raise RuntimeError("No fresh left-arm state")
    if not np.allclose(node.history[-1][1], start, atol=.003, rtol=0):
        raise RuntimeError("Left arm changed since planning")
    send_segment(node, action, node.config["robot"], [*start, *right], [*end, *right], 2.5)


def _run(node, args, *, gripper_ready=False):
    """记录初始观测与 world TF，整条路径通过检查后才允许执行。
    Record the initial observation and world TF, requiring path checks before execution.
    """
    node.destroy_service(node.capture_service)
    node.initialization_complete = True
    robot = node.config["robot"]
    if robot["arm"] != "left" or robot["joint_names"] != [
            f"yumi_joint_{i}_{side}" for side in "lr" for i in (1, 2, 7, 3, 4, 5, 6)]:
        raise ValueError("Expected YuMi left board and left-first chain order")
    if robot.get("board_mounted", True) is not True:
        raise ValueError("采集需要在左手安装标定板")
    quality = node.config["collection"]
    count = quality.get("frames_per_pose", 1)
    views = quality.get("intrinsic_views", 40) if args.kind == "intrinsics" else quality.get("extrinsic_views", 35)
    if not isinstance(count, int) or count < 1 or not isinstance(views, int) or views < 15:
        raise ValueError("Insufficient frames or views")
    if count > 1 and not 0 < quality["max_corner_jitter_px"] < float("inf"):
        raise ValueError("Invalid burst jitter threshold")
    if args.kind == "intrinsics" and views < node.config["intrinsic_solver"]["min_views"]:
        raise ValueError("Not enough views for the configured intrinsic solver")
    ## 菜单在双臂过渡前已闭合左夹爪，独立执行在相机起点闭合一次。
    ## The menu closes before the transition. Standalone execution closes once at camera start.
    if args.execute and not gripper_ready:
        _check_start(node)
        prepare_left(node, robot, calibrating=True)
    first = _capture(node, robot["initial_positions_rad"][:7], count)
    if not np.allclose(first["joint_positions_rad"], robot["initial_positions_rad"], atol=.003, rtol=0):
        raise RuntimeError("Start at the saved dual-arm calibration pose")
    right = first["joint_positions_rad"][7:]
    tf = node.tf_buffer.lookup_transform("world", robot["base_frame"],
                                         Time(nanoseconds=first["image_stamp_ns"])).transform
    q, t = tf.rotation, tf.translation
    world_base = np.eye(4)
    world_base[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    world_base[:3, 3] = [t.x, t.y, t.z]
    directory = node.writer.directory
    return_frames = 3 if args.kind == "extrinsics" else 0
    (directory / "world_base.json").write_text(json.dumps({
        "base_frame": robot["base_frame"], "T_world_base": world_base.tolist(),
        "required_return_frames": return_frames,
        "image_stamp_ns": first["image_stamp_ns"]}, indent=2))

    ## 旧外参仅用于预测视野和碰撞盒，不传给求解器。
    ## Use the prior for view and box prediction only, never as solver input.
    prior = yaml.safe_load(args.prior.read_text())["camera"]
    if prior["parent_frame"] != "world" or prior["calibration_frame"] != first["camera_frame"]:
        raise ValueError("Wrong planning prior frames")
    planner = ViewPlanner(args.urdf, node.config, first, world_base,
                          np.array(prior["camera_to_world_matrix"]).reshape(4, 4))
    path = planner.plan(views, args.kind)
    (directory / "plan.json").write_text(json.dumps({
        "kind": args.kind, "left_rad": path.tolist(), "constant_right_rad": right,
        "planning_mount": planner.mount.tolist()}, indent=2))
    full_path = np.column_stack((path, np.tile(right, (len(path), 1))))
    checked = check_path(args.urdf, robot, full_path, planner)
    print(f"Local YuMi path checks passed: {checked} states", flush=True)
    if not args.execute:
        return 0

    ## 每个姿态仅保存一次，最后返回起点，不重复计入拟合。
    ## Save each view once and exclude the final return home from fitting.
    with controller(node, robot) as action:
        for i, (start, end) in enumerate(zip(path, path[1:]), 1):
            print(f"Segment {i}/{len(path)-1}", flush=True)
            _move(node, action, start, end, right)
            if i < len(path)-1:
                _capture(node, end, count)
        print("Controller completed return to start", flush=True)
    ## 内参求解不引用手眼变换。外参另存三张回位帧。
    ## Intrinsics need no hand-eye transform. Extrinsics use three extra return images.
    if args.kind == "intrinsics":
        return save_intrinsics(directory, args.archive_dir)
    ## 复查帧单独保存，只用于验证标定板是否回到首帧位置。
    ## Keep return frames separate to check board repeatability without fitting them.
    node.writer = SessionWriter(directory / "return_check", node.config)
    for _ in range(return_frames):
        _capture(node, path[0])
    return solve_cli([str(directory), "--output", str(directory / "result"), "--holdout-every", "5",
                      "--archive-dir", str(args.archive_dir)])


def run_session(config, args, *, gripper_ready=False):
    """建立采集节点，菜单已准备好夹爪时跳过重复指令。
    Create the collector and skip duplicate gripper commands when prepared by the menu.
    """
    node = CalibrationCollector(config, args.session)
    try:
        return _run(node, args, gripper_ready=gripper_ready)
    finally:
        node.destroy_node()


def main():
    """默认只拍首帧和检查路径，--execute 启用夹爪与左臂动作。
    Capture one view and check the plan by default. --execute enables gripper and arm commands.
    """
    parser = argparse.ArgumentParser()
    for key in ("config", "session", "urdf", "prior"):
        parser.add_argument("--" + key, type=Path, required=True)
    parser.add_argument("--kind", choices=("intrinsics", "extrinsics"), default="extrinsics")
    parser.add_argument("--archive-dir", type=Path)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    args.archive_dir = (args.archive_dir or args.config.resolve().parent.parent).expanduser()
    config.pop("active_intrinsics", None)
    if args.kind == "extrinsics":
        model = select_intrinsics(config["camera"], args.archive_dir)
        if model:
            config["active_intrinsics"] = model
        print("RGB 内参来源", model["source"] if model else "CameraInfo")
    rclpy.init(args=[])
    try:
        return run_session(config, args)
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
