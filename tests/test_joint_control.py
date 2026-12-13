"""离线核对 YuMi 关节接口、局部碰撞检查与取消行为。
Check the YuMi joint interface, local collision checks and cancellation offline.

公开函数 / Public functions:
- test_project_interface: 对照原项目接口常量。 / Compare with project interface constants.
- test_path_checks: 核对带板和拆板路径。 / Check paths with and without a board.
- test_limits: 验证双臂限位。 / Verify limits for both arms.
- test_sample_targets: 核对采样和回位的右臂常量。 / Check right-arm targets through sampling and return.
- test_cancel: 超时后取消且不重发。 / Cancel on timeout without resending.
"""

import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from yumi_camera_calibration import initialization
from yumi_camera_calibration.console import target_for
from yumi_camera_calibration.path_checks import check_path


ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT.parent / "yumi/yumi_description/urdf/yumi.urdf"


def _robot():
    """为每次测试单独加载配置。 / Load fresh settings for each test."""
    return yaml.safe_load((ROOT / "config/calibration.yaml").read_text())["robot"]


def test_project_interface():
    """只解析接口常量，不导入原项目。 / Parse interface literals without importing the project."""
    src = ROOT.parent / "wrap_the_bear/src/func/motion/jointspace_ctrl.py"
    if not src.exists():
        pytest.skip("Sibling project unavailable")
    values = {n.targets[0].id: ast.literal_eval(n.value) for n in ast.parse(src.read_text()).body
              if isinstance(n, ast.Assign) and n.targets[0].id in ("JOINT_NAMES", "TRAJECTORY_ACTION")}
    robot = _robot()
    assert robot["joint_names"] == values["JOINT_NAMES"]
    assert robot["initialization"]["trajectory_action"] == values["TRAJECTORY_ACTION"]


def test_path_checks():
    """原工作初值可用，带板回机械标定点时必须拦截机身干涉。
    Accept the original work pose and reject a board-body overlap at mechanical calibration.
    """
    r = _robot()
    work, joint, camera = r["work_init_rad"], r["joint_calib_rad"], r["initial_positions_rad"]
    assert check_path(URDF, r, [work, camera, work]) >= 62
    with pytest.raises(ValueError, match="yumi_body"):
        check_path(URDF, r, [work, joint])
    r["board_mounted"] = False
    assert check_path(URDF, r, [work, joint]) >= 31
    for choice in ("3", "4"):
        with pytest.raises(ValueError, match="board_mounted"):
            target_for(choice, r, work)


@pytest.mark.parametrize("index", [1, 8])
def test_limits(index):
    """拒绝越过 URDF 下限的第二轴。 / Reject axis 2 below the URDF limit."""
    robot = _robot()
    work = robot["work_init_rad"]
    bad = work.copy()
    bad[index] = -2.51
    with pytest.raises(ValueError, match=robot["joint_names"][index]):
        check_path(URDF, robot, [work, bad])


def test_sample_targets(monkeypatch):
    """用只含左臂历史的节点替身验证采样与回位。
    Verify sampling and return with a node double carrying only left-arm history.
    """
    pytest.importorskip("rclpy")
    from yumi_camera_calibration import automatic

    robot = _robot()
    left = np.array(robot["initial_positions_rad"][:7])
    right = robot["initial_positions_rad"][7:]
    node = Mock(config={"robot": robot})
    node.get_clock().now().nanoseconds = 1_000_000_000
    monkeypatch.setattr(automatic, "rclpy", SimpleNamespace(spin_once=Mock()))
    send = Mock()
    monkeypatch.setattr(automatic, "send_segment", send)
    for a, b in [(left, left + .01), (left + .01, left)]:
        node.history = [(1., a)]
        automatic._move(node, object(), a, b, right)
        assert send.call_args.args[3] == [*a, *right]
        assert send.call_args.args[4] == [*b, *right]


def test_cancel(monkeypatch):
    """控制器接收后等待超时，记录唯一目标和取消请求。
    Record the single goal and cancellation when the accepted motion times out.
    """
    pytest.importorskip("rclpy")
    client, handle = Mock(), Mock(accepted=True)
    wait = Mock(side_effect=[handle, TimeoutError("timeout"), None])
    monkeypatch.setattr(initialization, "_wait_future", wait)
    robot = _robot()
    start, target = robot["work_init_rad"], robot["initial_positions_rad"]
    with pytest.raises(TimeoutError):
        initialization.send_segment(None, client, robot, start, target, 8.)
    client.send_goal_async.assert_called_once()
    handle.cancel_goal_async.assert_called_once()
    trajectory = client.send_goal_async.call_args.args[0].trajectory
    assert trajectory.joint_names == robot["joint_names"]
    point, = trajectory.points
    assert list(point.positions) == target
    assert list(point.velocities) == [0.] * 14
    assert point.time_from_start.sec >= 16
