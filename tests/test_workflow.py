"""验证菜单关节目标、左夹爪指令、连续帧与内参选取。
Check menu targets, left gripper commands, bursts and intrinsic selection offline.

公开函数 / Public functions:
- test_targets: 对照原项目预设并检查起始门限。 / Compare original presets and verify start checks.
- test_menu: 验证四个分支、无效输入与退出。 / Check dispatch, invalid input and exit.
- test_average: 验证角点匹配、离群值处理与振动拒绝。 / Check ID matching, outliers and jitter rejection.
- test_intrinsics: 验证独立留出、恢复内参与归档选择。 / Check holdout, camera recovery and archive selection.
- test_transitions: 用替身检查执行顺序。 / Verify execution order using test doubles.
- test_left_effort: 验证闭合、卸力和超时分支。 / Verify left closure, zero effort and timeouts.
"""

import ast
from contextlib import nullcontext
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from yumi_camera_calibration import console
from yumi_camera_calibration.board import BoardDetector, average_view
from yumi_camera_calibration.dataset import SessionWriter
from yumi_camera_calibration.intrinsics import save_intrinsics, solve_intrinsics
from yumi_camera_calibration.results import select_intrinsics


ROOT = Path(__file__).resolve().parents[1]


def _config():
    """读取项目配置的独立副本。 / Read an independent copy of the config."""
    return yaml.safe_load((ROOT / "config/calibration.yaml").read_text())


def _views(config):
    """使用已知相机和不同板姿态生成无噪声视图，无机械臂数据。
    Generate noiseless views from a known camera without robot transforms.
    """
    xyz = BoardDetector(config["board"]).corners
    k = np.array([[905., 0, 641.], [0, 910., 356.], [0, 0, 1.]])
    d = np.array([.09, -.05, 0., 0., 0.])
    rng = np.random.default_rng(23)
    frames = []
    for index in range(40):
        uv = cv2.projectPoints(xyz, rng.uniform(-.5, .5, 3),
                               rng.uniform([-.28, -.15, .55], [.12, .07, .75]), k, d)[0]
        frames.append(dict(image_stamp_ns=index, sample_id=str(index), image_size_wh=[1280, 720],
                           camera_matrix=k.tolist(), distortion=d.tolist(), object_points_m=xyz.tolist(),
                           camera_frame=config["camera"]["optical_frame"],
                           charuco_ids=list(range(len(xyz))), image_points_px=uv.reshape(-1, 2).tolist()))
    return frames


def test_targets():
    """只读解析原项目字面量，不导入机器人程序。 / Parse the original constants without robot imports."""
    robot = _config()["robot"]
    work, joint, start = [robot[key] for key in ("work_init_rad", "joint_calib_rad", "initial_positions_rad")]
    np.testing.assert_array_equal(console.target_for("1", robot, joint), work)
    np.testing.assert_array_equal(console.target_for("2", robot, start), joint)
    shifted = work.copy()
    shifted[-1] += .004
    for cmd in ("3", "4"):
        np.testing.assert_array_equal(console.target_for(cmd, robot, work), start)
        for current in (start, joint, shifted):
            with pytest.raises(ValueError, match="work init"):
                console.target_for(cmd, robot, current)
    src = ROOT.parent / "wrap_the_bear/src"
    if src.exists():
        preset = ast.parse((src / "utils/preset_poses.py").read_text())
        path = next(ast.literal_eval(n.value) for n in preset.body if isinstance(n, ast.Assign)
                    and n.targets[0].id == "walk_out_j")
        ctrl = ast.parse((src / "func/motion/jointspace_ctrl.py").read_text())
        methods = {n.name: n for n in ast.walk(ctrl) if isinstance(n, ast.FunctionDef)}
        calibrated = []
        for name in ("robot_default_l_low", "robot_default_r_low"):
            calibrated.extend(ast.literal_eval(methods[name].body[-1].value.args[0]))
        assert work == path[-1]
        assert joint == calibrated


def test_menu(monkeypatch):
    """记录命令，禁止测试触发 ROS。 / Record commands without invoking ROS."""
    commands = iter(["bad", "1", "2", "3", "4", "0"])
    calls = []
    monkeypatch.setattr("builtins.input", lambda prompt: next(commands))
    monkeypatch.setattr(console, "_execute", lambda choice, *_: calls.append(choice))
    assert console.main(["--root", str(ROOT)]) == 0
    assert calls == list("1234")


def test_average():
    """对同一姿态重复观测，打乱 ID，注入单点离群和持续漂移。
    Shuffle IDs and inject one outlier and sustained drift into a repeated pose.
    """
    config = _config()
    original = _views(config)[0]
    frames = [deepcopy(dict(original, image_stamp_ns=i)) for i in range(10)]
    for key in ("charuco_ids", "image_points_px", "object_points_m"):
        frames[0][key].reverse()
    frames[1]["image_points_px"][0][0] += 5
    mean = average_view(frames, config["collection"])
    assert mean["burst"]["rejected_observations"] == 1
    np.testing.assert_allclose(mean["image_points_px"], original["image_points_px"])
    for frame in frames[5:]:
        frame["image_points_px"] = (np.array(frame["image_points_px"]) + [0., .8]).tolist()
    with pytest.raises(ValueError, match="drift"):
        average_view(frames, config["collection"])


def test_intrinsics(tmp_path):
    """验证独立验证帧不影响拟合，失败归档不能取代通过的模型。
    Check holdout independence and prevent failed archives from replacing a passing model.
    """
    config = _config()
    frames = _views(config)
    session = tmp_path / "data" / "run"
    writer = SessionWriter(session, config)
    pixels = np.zeros((8, 8), np.uint8)
    for item in frames:
        writer.save(item, pixels, pixels)
    assert save_intrinsics(session) == 0
    path, = tmp_path.glob("chest_cam_intrinsics_*.yaml")
    data = yaml.safe_load(path.read_text())
    assert data["held_out_samples"] == 8
    np.testing.assert_allclose(data["camera_matrix"], frames[0]["camera_matrix"], atol=.002)
    np.testing.assert_allclose(data["distortion"], frames[0]["distortion"], atol=.001)
    frames[4]["image_points_px"][0][0] += 25
    bad = solve_intrinsics(config, frames)
    assert not bad["quality_passed"]
    assert bad["camera_matrix"] == data["camera_matrix"]
    (tmp_path / "chest_cam_intrinsics_9999.yaml").write_text(yaml.safe_dump(bad))
    assert select_intrinsics(config["camera"], tmp_path)["source"] == str(path)
    with pytest.raises(ValueError):
        select_intrinsics(dict(config["camera"], optical_frame="other"), tmp_path)


@pytest.mark.parametrize("choice", ["1", "2", "3", "4"])
def test_transitions(monkeypatch, choice):
    """核对起点检查、左夹爪动作、关节过渡和标定的执行顺序。
    Check ordering of start checks, left gripper preparation, transition and calibration.
    """
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from yumi_camera_calibration import transitions, automatic

    config = _config()
    robot = config["robot"]
    calls = []
    monkeypatch.setattr(transitions, "rclpy", SimpleNamespace(init=lambda **kw: None, try_shutdown=lambda: None))
    monkeypatch.setattr(transitions, "Node", lambda _: SimpleNamespace(destroy_node=lambda: None))
    monkeypatch.setattr(transitions, "controller", lambda *_: nullcontext(object()))
    monkeypatch.setattr(transitions, "check_path", lambda *args: calls.append("check"))
    monkeypatch.setattr(transitions, "send_segment", lambda *args: calls.append("move"))
    monkeypatch.setattr(transitions, "prepare_left",
                        lambda *args, calibrating: calls.append(("close", calibrating)))
    monkeypatch.setattr(automatic, "run_session",
                        lambda *args, gripper_ready: calls.append(("capture", gripper_ready)))
    calibrating = choice in ("3", "4")
    args = object() if calibrating else None
    if calibrating:
        monkeypatch.setattr(transitions, "_read", lambda *_: robot["initial_positions_rad"])
        with pytest.raises(ValueError, match="请先选 1"):
            transitions.execute(choice, config, args, "test.urdf")
        assert not calls

    def read(node, settings, expected=None):
        """模拟到位确认。 / Simulate a measured transition."""
        calls.append("read")
        current = settings["work_init_rad"] if calibrating else settings["initial_positions_rad"]
        return current if expected is None else expected

    monkeypatch.setattr(transitions, "_read", read)
    transitions.execute(choice, config, args, "test.urdf")
    assert calls == ["read", "check", ("close", calibrating), "read", "check", "read", "move", "read"] + (
        [("capture", True)] if calibrating else [])


@pytest.mark.parametrize("calibrating", [False, True])
@pytest.mark.parametrize("blocked", [False, True])
def test_left_effort(monkeypatch, calibrating, blocked):
    """模拟闭合与卡住的反馈，检查左侧抓取和卸力。
    Simulate closure and obstruction and check left grasp and effort reset.
    """
    pytest.importorskip("rclpy")
    from types import SimpleNamespace
    from unittest.mock import Mock
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from yumi_camera_calibration import gripper

    node = Mock()
    publisher = node.create_publisher.return_value
    publisher.get_subscription_count.return_value = 1
    ticks = 0

    def spin(node, timeout_sec):
        """用模拟时钟驱动新鲜的关节反馈。 / Advance mock time and deliver fresh joint readings."""
        nonlocal ticks
        ticks += 1
        now = Time(nanoseconds=ticks * 100_000_000)
        node.get_clock.return_value.now.return_value = now
        jaw = .025 if blocked or ticks < 3 else .0001
        msg = JointState(name=["gripper_r_joint", "gripper_l_joint"], position=[.025, jaw])
        msg.header.stamp = now.to_msg()
        node.create_subscription.call_args.args[2](msg)

    monkeypatch.setattr(gripper, "rclpy", SimpleNamespace(spin_once=spin))
    monkeypatch.setattr(gripper, "time", SimpleNamespace(monotonic=lambda: ticks * .1))
    grasp = Mock()
    monkeypatch.setattr(gripper, "_grasp_left", grasp)
    robot = _config()["robot"]
    if blocked:
        with pytest.raises(TimeoutError):
            gripper.prepare_left(node, robot, calibrating=calibrating)
    else:
        gripper.prepare_left(node, robot, calibrating=calibrating)
        assert ticks >= (5 if calibrating else 8)
    assert node.create_publisher.call_count == 1
    assert node.create_publisher.call_args.args[1] == "/yumi/gripper_l_effort_cmd"
    sent = [call.args[0].data for call in publisher.publish.call_args_list]
    grasp.assert_called_once_with(node, 5.)
    assert sent == ([] if calibrating else [0.])
