"""对传入的标定臂历史检查静止，无 ROS 或运动接口。

Check stationarity of the supplied marker-arm history without ROS or motion interfaces.

公开函数 / Public functions:
- stationary_window: 合并静止窗口与额外的减振延迟。 / Combine the stationary window and extra settling delay.
- check_stationary: 检查图像时刻前的关节历史。 / Check joint history preceding the image timestamp.
"""

import numpy as np


def stationary_window(config):
    """延迟期间仍需左臂静止，扰动后重新累计完整窗口。
    Require continuous stationarity throughout the delay, restarting after disturbances.
    """
    delay = float(config.get("post_stop_delay_s", 0.0))
    if not np.isfinite(delay) or delay < 0:
        raise ValueError("Invalid post_stop_delay_s")
    return config["settle_window_s"] + delay


def check_stationary(history, image_time, config):
    """要求完整静止窗口，并用位置差分检查速度。 / Require a full window and check finite-difference speed."""
    start = image_time - stationary_window(config)
    entries = [(stamp, positions) for stamp, positions in history
               if start - config["sync_slop_s"] <= stamp <= image_time]
    if len(entries) < 3 or entries[0][0] > start:
        raise ValueError("Waiting for a complete stationary joint-state window")
    times = np.array([item[0] for item in entries])
    positions = np.array([item[1] for item in entries])
    dt = np.diff(times)
    if (np.any(dt <= 0) or np.any(dt > config["max_joint_gap_s"])
            or image_time - times[-1] > config["sync_slop_s"]):
        raise ValueError("Joint-state history has timestamp gaps or non-increasing time")
    span = float(np.max(np.ptp(positions, axis=0)))
    speed = float(np.max(np.abs(np.diff(positions, axis=0) / dt[:, None])))
    if not np.all(np.isfinite(positions)):
        raise ValueError("Non-finite joint feedback")
    if span > config["max_joint_span_rad"] or speed > config["max_joint_speed_rad_s"]:
        raise ValueError("Robot is not stationary; sample rejected")
    return {"max_joint_span_rad": span, "max_joint_speed_rad_s": speed}
