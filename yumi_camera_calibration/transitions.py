"""菜单先核对起点及路径，再闭合左夹爪，直接控制双臂并确认到位。
Check the start and path, close the left gripper, command the controller and verify arrival.

公开函数 / Public functions:
- execute: 执行一次菜单动作并清理 ROS 资源。 / Execute one menu action and clean up ROS resources.
"""

from collections import deque
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState

from .console import target_for
from .gripper import prepare_left
from .initialization import controller, send_segment
from .path_checks import check_path


def _read(node, robot, expected=None):
    """按名读取新的双臂反馈，等待连续静止且到位。
    Read fresh dual-arm feedback by name and wait for stable target positions.
    """
    samples = deque(maxlen=10)
    started = node.get_clock().now().nanoseconds

    def receive(msg):
        """丢弃过期、重复和缺关节的消息。 / Drop stale, repeated and incomplete messages."""
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        values = dict(zip(msg.name, msg.position))
        if stamp <= started or (samples and stamp <= samples[-1][0]):
            return
        if abs(node.get_clock().now().nanoseconds - stamp) > 150_000_000:
            return
        if all(n in values for n in robot["joint_names"]):
            samples.append((stamp, np.array([values[n] for n in robot["joint_names"]])))

    sub = node.create_subscription(JointState, robot["joint_states_topic"], receive, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if len(samples) < 10:
                continue
            positions = np.array([q for _, q in samples])
            if not np.isfinite(positions).all() or np.max(np.ptp(positions, axis=0)) > .0005:
                continue
            if expected is None or np.max(abs(positions - expected)) <= robot["pose_tolerance_rad"]:
                return positions[-1]
        raise TimeoutError("未取得稳定、完整且符合目标的双臂反馈")
    finally:
        node.destroy_subscription(sub)


def execute(choice, config, args, urdf):
    """核对起点后先闭合左夹爪，选项 1、2 卸力，3、4 保持闭合力进入标定。
    Check the start and close the left gripper. Release effort for presets and hold for calibration.
    """
    robot = config["robot"]
    if args is not None:
        from .automatic import run_session

    rclpy.init(args=[])
    try:
        node = Node("yumi_calibration_transition")
        try:
            start = _read(node, robot)
            target = target_for(choice, robot, start)
            check_path(urdf, robot, [start, target])
            calibrating = choice in ("3", "4")
            ## 即使双臂已在目标处，也执行当前选项的左夹爪动作。
            ## Apply the selected left gripper action even when the arms are already at target.
            tolerance = robot["pose_tolerance_rad"]
            with controller(node, robot) as client:
                prepare_left(node, robot, calibrating=calibrating)
                actual = _read(node, robot, robot["work_init_rad"] if calibrating else start)
                if np.max(abs(actual - target)) > tolerance:
                    check_path(urdf, robot, [actual, target])
                    fresh = _read(node, robot, actual)
                    target_for(choice, robot, fresh)
                    print("正在通过 YuMi 双臂轨迹控制器过渡。")
                    send_segment(node, client, robot, fresh, target, robot["initialization"]["move_duration_s"])
                    _read(node, robot, target)
            print("已确认双臂到位。")
        finally:
            node.destroy_node()
        if args is not None:
            return run_session(config, args, gripper_ready=True)
        return 0
    finally:
        rclpy.try_shutdown()
