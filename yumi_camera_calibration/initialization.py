"""共用 YuMi 双臂轨迹接口与手动采集的一次性初始化。

Share the YuMi trajectory interface and initialize both arms once for manual collection.

公开函数 / Public functions:
- controller: 连接项目的双臂轨迹控制器。 / Connect to the project dual-arm controller.
- send_segment: 提交一段轨迹并核对结果。 / Submit one segment and check the result.
- build_initial_positions: 读取双臂目标并兼容旧配置。 / Load both targets with legacy config support.
- initialize_calibration_arms: 等待反馈并执行一次初始化轨迹。 / Wait for feedback and execute one initialization trajectory.
"""

from contextlib import contextmanager
from pathlib import Path
import time

import numpy as np

from .path_checks import check_path


def _wait_future(node, future, timeout_s, description):
    """等待 action 响应；超时失败，不重复提交轨迹。 / Wait for an action response; fail on timeout without resubmission."""
    import rclpy

    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
    if not future.done():
        raise TimeoutError(description + " timed out")
    return future.result()


def _read_positions(node, robot, after=0.):
    """等待指定时刻之后的完整关节反馈。 / Wait for a complete joint sample after a given time."""
    import rclpy

    deadline = time.monotonic() + robot["initialization"]["feedback_timeout_s"]
    while time.monotonic() < deadline:
        if node.latest_joint_feedback is not None:
            positions, received = node.latest_joint_feedback
            if (received > after and time.monotonic() - received <= node.config["collection"]["max_age_s"]
                    and all(name in positions for name in robot["joint_names"])):
                return positions
        rclpy.spin_once(node, timeout_sec=.1)
    raise TimeoutError("No fresh complete joint feedback for calibration initialization")


@contextmanager
def controller(node, robot):
    """连接 j_ctrl.exec 使用的双臂轨迹 action，离开时释放客户端。
    Connect to the same dual-arm action as j_ctrl.exec and release it on exit.
    """
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient

    settings = robot["initialization"]
    client = ActionClient(node, FollowJointTrajectory, settings["trajectory_action"])
    try:
        if not client.wait_for_server(timeout_sec=settings["server_timeout_s"]):
            raise TimeoutError("YuMi trajectory action unavailable")
        yield client
    finally:
        client.destroy()


def send_segment(node, client, robot, start, target, minimum_s):
    """按原项目双臂顺序发送静止终点，等待失败时尝试取消，绝不重发。
    Send a rest endpoint in project joint order and request cancellation on interruption without retry.
    """
    from action_msgs.msg import GoalStatus
    from control_msgs.action import FollowJointTrajectory
    from rclpy.duration import Duration
    from trajectory_msgs.msg import JointTrajectoryPoint

    poses = np.array([start, target], dtype=float)
    names = robot["joint_names"]
    if names != [f"yumi_joint_{i}_{s}" for s in "lr" for i in (1, 2, 7, 3, 4, 5, 6)]:
        raise ValueError("Unexpected YuMi joint order")
    if poses.shape != (2, 14) or not np.isfinite(poses).all() or not 0 < minimum_s < float("inf"):
        raise ValueError("Invalid YuMi trajectory")
    ## 零速起止的三次插值峰值为平均速度的 1.5 倍，按 0.15 rad/s 估算时长。
    ## Budget 0.15 rad/s for the peak of a rest-to-rest cubic, 1.5 times its mean speed.
    seconds = max(minimum_s, 1.5 * float(np.max(abs(poses[1] - poses[0]))) / .15)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(names)
    goal.trajectory.points = [JointTrajectoryPoint(
        positions=poses[1].tolist(), velocities=[0.] * 14,
        time_from_start=Duration(seconds=seconds).to_msg())]
    timeout = robot["initialization"]["server_timeout_s"]
    handle = _wait_future(node, client.send_goal_async(goal), timeout, "Trajectory acceptance")
    if not handle.accepted:
        raise RuntimeError("YuMi controller rejected trajectory")
    try:
        wrapped = _wait_future(node, handle.get_result_async(), seconds + 6., "Trajectory result")
    except BaseException:
        _wait_future(node, handle.cancel_goal_async(), 3., "Trajectory cancellation")
        raise
    if (wrapped.status != GoalStatus.STATUS_SUCCEEDED
            or wrapped.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
        raise RuntimeError(f"Trajectory failed {wrapped.status}: {wrapped.result.error_string}")


def build_initial_positions(robot_config, current_by_name):
    """按关节顺序返回双臂目标，旧配置缺少初值时左臂沿用当前反馈。

    Use the saved dual-arm target or retain live left-arm positions for legacy configs.
    """
    reference = robot_config["fixed_arm"]
    if reference["side"] != "right" or robot_config["arm"] != "left":
        raise ValueError("One-time calibration initialization requires the marker on the left arm")
    saved = dict(zip(reference["joint_names"], reference["positions_rad"]))
    ## 防止双臂初值与右臂固定目标不一致。
    ## Reject conflicting right-arm targets before submitting the dual-arm goal.
    initial = robot_config.get("initial_positions_rad")
    if initial is not None:
        targets = dict(zip(robot_config["joint_names"], initial, strict=True))
        if any(targets[name] != value for name, value in saved.items()):
            raise ValueError("Right-arm initial positions differ from fixed_arm")
        return list(initial)
    return [float(saved[name] if name in saved else current_by_name[name])
            for name in robot_config["joint_names"]]


def initialize_calibration_arms(node):
    """每个节点生命周期只提交一次初始化，成功后允许采集；失败不重试。

    Submit initialization once per node lifetime and enable capture after success; never retry failure.
    本地检查通过后直接使用双臂控制器。 / Use the dual-arm controller after local path checks.
    """
    if node.initialization_complete:
        return
    if node.initialization_started:
        raise RuntimeError("Calibration initialization was already attempted; no automatic retry")
    node.initialization_started = True

    from ament_index_python.packages import get_package_share_directory

    robot = node.config["robot"]
    if robot.get("board_mounted", True) is not True:
        raise ValueError("采集需要在左手安装标定板")
    urdf = Path(get_package_share_directory("yumi_description")) / "urdf/yumi.urdf"
    settings = robot["initialization"]
    with controller(node, robot) as client:
        ## 1. 等待新鲜的双臂反馈。
        ## 1. Wait for fresh feedback from both arms.
        positions = _read_positions(node, robot)
        target = build_initial_positions(robot, positions)

        ## 2. 仅发送一个 14 轴终点，两臂同时初始化。
        ## 2. Send a single 14-joint endpoint for both arms.
        start = [positions[name] for name in robot["joint_names"]]
        check_path(urdf, robot, [start, target])
        feedback = _read_positions(node, robot, after=time.monotonic())
        actual = np.array([feedback[name] for name in robot["joint_names"]])
        if not np.allclose(actual, start, atol=robot.get("pose_tolerance_rad", .003), rtol=0):
            raise RuntimeError("Arm pose changed during initialization checks")
        node.get_logger().info("Initializing calibration arms once")
        send_segment(node, client, robot, actual, target, settings["move_duration_s"])

        ## 3. 清空运动期间的采样缓存；之后不再发送或检测右臂姿态。
        ## 3. Clear capture buffers collected during motion; no later right-arm commands or pose checks.
        node.history.clear()
        node.latest = None
        node.latest_joint_feedback = None
        node.initialization_complete = True
        node.get_logger().info("Calibration initialization complete; ready to collect left-arm poses")
