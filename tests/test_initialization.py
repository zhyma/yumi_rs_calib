"""用内存 action 替身验证初始化只发送一次，不启动 ROS 或硬件。

Verify one-time initialization with in-memory action doubles, without ROS or hardware.

公开函数 / Public functions:
- test_initialization_sends_saved_targets_once: 验证双臂初值与旧配置兼容性。 / Verify saved targets and legacy behavior.
- test_failed_initialization_blocks_capture_and_retry: 验证失败不开放采集且不重试。 / Verify failed initialization blocks capture and retries.
"""

from collections import deque
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import pytest
import yaml

from yumi_camera_calibration.initialization import initialize_calibration_arms


def _node():
    """构造包含命名关节反馈的无 ROS 节点替身。 / Build a ROS-free node double with named joint feedback."""
    config = yaml.safe_load((Path(__file__).parents[1] / "config/calibration.yaml").read_text())
    positions = dict(zip(config["robot"]["joint_names"], config["robot"]["initial_positions_rad"]))
    positions["yumi_joint_1_l"] += .01
    return SimpleNamespace(
        config=config, initialization_complete=False, initialization_started=False,
        latest_joint_feedback=(positions, time.monotonic()), history=deque(["during-motion"]),
        latest="during-motion", get_logger=lambda: SimpleNamespace(info=lambda message: None,
                                                                   error=lambda message: None))


def _fake_ros(monkeypatch, accepted=True, succeeded=True):
    """用立即返回的 action 替身记录目标，避免创建 DDS 或真实控制客户端。

    Record goals with immediate action doubles, avoiding DDS and real control clients.
    """
    monkeypatch.setattr("yumi_camera_calibration.initialization.check_path", lambda *args: None)
    goals = []
    future = lambda value: SimpleNamespace(done=lambda: True, result=lambda: value)
    handle = SimpleNamespace(
        accepted=accepted,
        get_result_async=lambda: future(SimpleNamespace(
            status=4 if succeeded else 6,
            result=SimpleNamespace(error_code=0 if succeeded else -1, error_string="test failure"))),
        cancel_goal_async=lambda: future(SimpleNamespace(goals_canceling=["goal"])))

    def send(goal):
        """记录唯一初始化轨迹。 / Record the initialization trajectory."""
        goals.append(goal)
        return future(handle)

    client = SimpleNamespace(wait_for_server=lambda **kwargs: True, send_goal_async=send,
                             destroy=lambda: None)
    modules = {
        "ament_index_python.packages": SimpleNamespace(get_package_share_directory=lambda name: "."),
        "rclpy": SimpleNamespace(spin_once=lambda node, **kwargs: setattr(
            node, "latest_joint_feedback", (node.latest_joint_feedback[0], time.monotonic())),
            spin_until_future_complete=lambda *args, **kwargs: None),
        "rclpy.action": SimpleNamespace(ActionClient=lambda *args: client),
        "rclpy.duration": SimpleNamespace(Duration=lambda seconds: SimpleNamespace(to_msg=lambda: seconds)),
        "action_msgs.msg": SimpleNamespace(GoalStatus=SimpleNamespace(STATUS_SUCCEEDED=4)),
        "control_msgs.action": SimpleNamespace(FollowJointTrajectory=SimpleNamespace(
            Goal=lambda: SimpleNamespace(trajectory=SimpleNamespace()), Result=SimpleNamespace(SUCCESSFUL=0))),
        "trajectory_msgs.msg": SimpleNamespace(JointTrajectoryPoint=lambda **kwargs: SimpleNamespace(**kwargs)),
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    return goals


@pytest.mark.parametrize("legacy", [False, True])
def test_initialization_sends_saved_targets_once(monkeypatch, legacy):
    """双臂只初始化一次，仅旧配置沿用左臂反馈。

    Initialize once and retain live left-arm positions only for legacy configs.
    """
    node = _node()
    current = dict(node.latest_joint_feedback[0])
    robot = node.config["robot"]
    if legacy:
        robot["initial_positions_rad"] = None
    expected = current if legacy else dict(zip(robot["joint_names"], robot["initial_positions_rad"]))
    goals = _fake_ros(monkeypatch)
    initialize_calibration_arms(node)
    initialize_calibration_arms(node)
    assert len(goals) == 1
    trajectory = goals[0].trajectory
    target = dict(zip(trajectory.joint_names, trajectory.points[0].positions))
    for name in node.config["robot"]["joint_names"][:7]:
        assert target[name] == expected[name]
    reference = node.config["robot"]["fixed_arm"]
    assert [target[name] for name in reference["joint_names"]] == reference["positions_rad"]
    assert trajectory.points[0].time_from_start == node.config["robot"]["initialization"]["move_duration_s"]
    assert node.initialization_complete
    assert not node.history
    assert node.latest is None
    assert node.latest_joint_feedback is None


@pytest.mark.parametrize("accepted", [True, False])
def test_failed_initialization_blocks_capture_and_retry(monkeypatch, accepted):
    """拒绝或执行失败均不标记完成，也不二次提交运动。 / Rejection or failure neither enables capture nor resubmits motion."""
    node = _node()
    goals = _fake_ros(monkeypatch, accepted=accepted, succeeded=False)
    with pytest.raises(RuntimeError, match="rejected|failed"):
        initialize_calibration_arms(node)
    assert not node.initialization_complete
    with pytest.raises(RuntimeError, match="already attempted"):
        initialize_calibration_arms(node)
    assert len(goals) == 1
