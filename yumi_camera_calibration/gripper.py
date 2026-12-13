"""通过左侧抓取服务闭合，预设动作再通过左侧话题卸力，反馈仅验证开度。
Close via the left grasp service and zero preset effort via the left topic. Feedback verifies position only.

公开函数 / Public functions:
- prepare_left: 确认左夹爪闭合，预设姿态卸力，标定保持向内用力。 / Verify closure, release effort for presets and hold for calibration.
"""

from collections import deque
import time

import numpy as np
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from .initialization import _wait_future


def _grasp_left(node, force):
    """校验驱动力参数，指定左侧抓取，避免话题初次发送时附带右侧默认闭合力。
    Verify driver force and request left grasp to avoid sending the right default closing effort.
    """
    from rcl_interfaces.srv import GetParameters
    from yumi_hw.srv import YumiGrasp

    params = node.create_client(GetParameters, "/yumi/yumi_gripper/get_parameters")
    grasp = node.create_client(YumiGrasp, "/yumi/yumi_gripper/do_grasp")
    try:
        if not params.wait_for_service(timeout_sec=4.) or not grasp.wait_for_service(timeout_sec=4.):
            raise TimeoutError("YuMi gripper services unavailable")
        query = GetParameters.Request(names=["grasp_force"])
        result = _wait_future(node, params.call_async(query), 3., "grasp_force")
        if len(result.values) != 1 or result.values[0].double_value != force:
            raise ValueError(f"YuMi grasp_force must match {force} N")
        request = YumiGrasp.Request(gripper_id=YumiGrasp.Request.LEFT_GRIPPER)
        _wait_future(node, grasp.call_async(request), 4., "Left grasp")
    finally:
        node.destroy_client(grasp)
        node.destroy_client(params)


def prepare_left(node, robot, *, calibrating):
    """先验证反馈与订阅者，闭合后按任务保留或清零指令。失败时阻止后续运动。
    Check feedback and subscriber, close, then hold or zero effort. Failures block arm motion.
    """
    settings = robot["left_gripper"]
    force = float(settings["force_n"])
    if settings["state"] != "close" or not 0 < force <= 20:
        raise ValueError("Expected left gripper close with inward effort in (0, 20] N")
    readings = deque(maxlen=3)

    def receive(message):
        """只接受新的左夹爪开度，单位为米。 / Accept only fresh left jaw positions in meters."""
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if readings and stamp <= readings[-1][0]:
            return
        if abs(node.get_clock().now().nanoseconds - stamp) > 400_000_000:
            return
        positions = dict(zip(message.name, message.position))
        jaw = positions.get("gripper_l_joint")
        if jaw is not None and np.isfinite(jaw):
            readings.append((stamp, jaw))

    def wait_closed(after):
        """等待指令后三次稳定闭合反馈，沿用原项目 10 mm 闭合阈值。
        Require three stable post-command readings below the project's 10 mm closed threshold.
        """
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if len(readings) == 3 and readings[0][0] > after:
                jaw = [p for _, p in readings]
                if -.0003 <= min(jaw) and max(jaw) < .010 and np.ptp(jaw) < .0003:
                    return jaw[-1]
        raise TimeoutError("未确认左夹爪稳定闭合，已中止后续动作")

    sub = node.create_subscription(JointState, "/yumi/gripper_states", receive, 10)
    pub = node.create_publisher(Float64, "/yumi/gripper_l_effort_cmd", 10)
    try:
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            now = node.get_clock().now().nanoseconds
            if readings and abs(now - readings[-1][0]) <= 400_000_000 and pub.get_subscription_count() == 1:
                break
        else:
            raise TimeoutError("未取得左夹爪反馈或未连接到唯一的指令订阅者")

        ## 服务将另一侧的缓存力置零，后续左侧卸力不会带出右侧默认值。
        ## The service zeros the other cached effort before the left reset can reuse it.
        _grasp_left(node, force)
        try:
            opening = wait_closed(node.get_clock().now().nanoseconds)
        finally:
            ## 预设动作在闭合后卸力，等待闭合被中断时也请求卸力。
            ## For presets request zero effort after closure or interrupted closure.
            if not calibrating:
                pub.publish(Float64(data=0.0))
        if not calibrating:
            opening = wait_closed(node.get_clock().now().nanoseconds)
        print(f"左夹爪已闭合，开度 {opening*1000:.2f} mm，保持力指令 {force if calibrating else 0:g} N")
    finally:
        node.destroy_publisher(pub)
        node.destroy_subscription(sub)
