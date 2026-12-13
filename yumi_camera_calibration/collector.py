"""同步采集标定数据，手动入口初始化双臂，自动入口复用单帧观测。

Acquire synchronized observations for automatic bursts or manual Trigger requests.
Only the manual entry point initializes both arms.

公开函数 / Public functions:
- main: 初始化双臂后启动采集服务。 / Initialize both arms, then enable collection.
"""

import argparse
from collections import deque
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import message_filters
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from .board import BoardDetector
from .dataset import SessionWriter
from .initialization import initialize_calibration_arms
from .quality import check_stationary, stationary_window


def _stamp_ns(header):
    """保持源时间戳的纳秒精度以标识帧。 / Preserve nanosecond source timestamps for frame identity."""
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class CalibrationCollector(Node):
    """保存带时间和命名关节反馈的校准观测。 / Save calibration observations with timestamps and named joints."""

    def __init__(self, config, directory):
        """建立采集接口；轨迹由 main 中的一次初始化执行。 / Create collection interfaces; main performs one-time initialization."""
        self.detector = BoardDetector(config["board"])
        arm = config["robot"]["arm"]
        if arm not in ("left", "right"):
            raise ValueError("Set robot.arm to left or right")
        super().__init__("yumi_calibration_collector")
        self.config = config
        self.window_s = stationary_window(config["collection"])
        self.initialization_started = False
        self.initialization_complete = config["robot"].get("fixed_arm") is None
        self.latest_joint_feedback = None
        suffix = "_l" if arm == "left" else "_r"
        self.marker_joint_names = [name for name in config["robot"]["joint_names"] if name.endswith(suffix)]
        self.ee_frame = config["robot"]["end_effector_frames"][arm]
        self.writer = SessionWriter(directory, config)
        self.bridge = CvBridge()
        self.history = deque(maxlen=2000)
        self.latest = None
        self.saved_stamps = set()
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        topics = [
            (Image, config["camera"]["image_topic"]),
            (CameraInfo, config["camera"]["camera_info_topic"]),
            (JointState, config["robot"]["joint_states_topic"]),
        ]
        self.subscribers = [message_filters.Subscriber(
            self, kind, topic, qos_profile=qos_profile_sensor_data) for kind, topic in topics]
        self.subscribers[2].registerCallback(self._remember_joints)
        self.synchronizer = message_filters.ApproximateTimeSynchronizer(
            self.subscribers, queue_size=60, slop=config["collection"]["sync_slop_s"])
        self.synchronizer.registerCallback(self._synchronized)
        self.capture_service = self.create_service(Trigger, "~/capture", self._capture)
        self.get_logger().info("Capture service: ~/capture; session: {}".format(self.writer.directory))

    def _remember_joints(self, message):
        """初始化前缓存完整反馈，静止历史只保留标定臂；时间回退时清空。

        Cache full feedback before initialization; retain only marker-arm history and reset on time rollback.
        """
        positions = dict(zip(message.name, message.position))
        if not self.initialization_complete:
            self.latest_joint_feedback = (positions, time.monotonic())
        try:
            ordered = [positions[name] for name in self.marker_joint_names]
        except KeyError:
            return
        stamp = _stamp_ns(message.header) / 1e9
        if self.history and stamp <= self.history[-1][0]:
            self.history.clear()
        self.history.append((stamp, ordered))
        ## 保留覆盖减振延迟和同步余量的左臂历史。
        ## Keep left-arm feedback through the settling delay and synchronization margin.
        cutoff = stamp - max(2.0, self.window_s * 3)
        while self.history and self.history[0][0] < cutoff:
            self.history.popleft()

    def _synchronized(self, image, info, joints):
        """缓存同步三元组及本机接收时刻，等待操作员采样。

        Cache a synchronized triplet and local receipt time until operator capture.
        """
        self.latest = (image, info, joints, time.monotonic())

    def observe(self):
        """检查同步、静止和 PnP，返回未写盘的单帧供手动或批量采集。
        Validate sync, stability and PnP and return an unsaved frame for single or burst capture.
        """
        if not self.initialization_complete:
            raise ValueError("Waiting for one-time dual-arm initialization")
        if self.latest is None:
            raise ValueError("Waiting for synchronized image, camera_info, and all joints")
        image, info, joints, received = self.latest
        quality = self.config["collection"]
        stamp_ns = _stamp_ns(image.header)
        age = abs(self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if (stamp_ns == 0 or age > quality["max_age_s"]
                or time.monotonic() - received > quality["max_age_s"]):
            raise ValueError("Image is stale or has an unset timestamp")
        if stamp_ns in self.saved_stamps:
            raise ValueError("This image was already captured; wait for a new frame")
        frame = self.config["camera"]["optical_frame"]
        if image.header.frame_id != frame or info.header.frame_id != frame:
            raise ValueError("Image and CameraInfo must use the configured color optical frame")
        if info.distortion_model not in ("plumb_bob", "rational_polynomial"):
            raise ValueError("Only raw pinhole images with plumb_bob/rational_polynomial are supported")
        if (image.width != info.width or image.height != info.height
                or info.binning_x > 1 or info.binning_y > 1
                or info.roi.x_offset or info.roi.y_offset
                or info.roi.width not in (0, image.width)
                or info.roi.height not in (0, image.height)):
            raise ValueError("Use matching full-resolution raw image and CameraInfo without ROI/binning")
        matrix = np.array(info.k).reshape(3, 3)
        distortion = np.array(info.d, dtype=np.float64)
        ## 使用匹配的原始图像模型，确保检测、PnP 和优化使用同一个 K、D。
        ## Use the same raw-image K and D for detection, PnP and optimization.
        model = self.config.get("active_intrinsics")
        if model:
            if model["image_size_wh"] != [image.width, image.height]:
                raise ValueError("Intrinsic resolution differs from the current stream")
            matrix = np.array(model["camera_matrix"], dtype=float)
            distortion = np.array(model["distortion"], dtype=float)
        if matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
            raise ValueError("CameraInfo intrinsics are uncalibrated")
        joints_by_name = dict(zip(joints.name, joints.position))
        ordered = [joints_by_name[name] for name in self.config["robot"]["joint_names"]]
        stability = check_stationary(self.history, stamp_ns / 1e9, quality)

        ## 使用图像时刻的末端 TF；不以最新 TF 替代缺失的历史变换。
        ## Use end-effector TF at image time; never substitute latest TF for missing history.
        stamped_tf = self.tf_buffer.lookup_transform(
            self.config["robot"]["base_frame"], self.ee_frame,
            Time.from_msg(image.header.stamp), timeout=Duration(seconds=0))
        pose = stamped_tf.transform
        base_ee = np.eye(4)
        base_ee[:3, :3] = Rotation.from_quat([
            pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w]).as_matrix()
        base_ee[:3, 3] = [pose.translation.x, pose.translation.y, pose.translation.z]
        pixels = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
        observation, overlay = self.detector.detect(pixels, matrix, distortion, quality)
        sample = {
            "schema_version": 1,
            "image_stamp_ns": stamp_ns,
            "camera_info_stamp_ns": _stamp_ns(info.header),
            "joint_state_stamp_ns": _stamp_ns(joints.header),
            "tf_stamp_ns": _stamp_ns(stamped_tf.header),
            "base_frame": self.config["robot"]["base_frame"],
            "end_effector_frame": self.ee_frame,
            "camera_frame": frame,
            "image_size_wh": [image.width, image.height],
            "camera_matrix": matrix.tolist(),
            "distortion": distortion.tolist(),
            "distortion_model": "plumb_bob" if model else info.distortion_model,
            "joint_names": self.config["robot"]["joint_names"],
            "joint_positions_rad": ordered,
            "T_base_ee": base_ee.tolist(),
            "stability": stability,
            "opencv_version": cv2.__version__,
            **observation,
        }
        return sample, pixels, overlay

    def _capture(self, request, response):
        """初始化完成后检查同步、标定臂静止与 PnP，再保存观测。

        After initialization, check sync, marker-arm stationarity, and PnP, then save observations.
        """
        try:
            sample, pixels, overlay = self.observe()
            stamp_ns = sample["image_stamp_ns"]
            path = self.writer.save(sample, pixels, overlay)
            self.saved_stamps.add(stamp_ns)
            response.success = True
            response.message = "Saved {} (PnP RMS {:.3f} px)".format(path, sample["pnp_rms_px"])
            self.get_logger().info(response.message)
        except (ValueError, KeyError, OSError, cv2.error, CvBridgeError, TransformException) as error:
            response.success = False
            response.message = str(error)
            self.get_logger().warning("Capture rejected: " + str(error))
        return response


def main(argv=None):
    """加载配置、初始化双臂一次，再采集；退出时清理节点。

    Load config, initialize both arms once, then collect; clean up the node on exit.
    """
    from ament_index_python.packages import get_package_share_directory

    parser = argparse.ArgumentParser(description="Stationary YuMi ChArUco sample collector")
    parser.add_argument("--config", type=Path, default=Path(
        get_package_share_directory("yumi_camera_calibration")) / "config/calibration.yaml")
    parser.add_argument("--session", type=Path, required=True)
    arguments = None if argv is None else [parser.prog, *argv]
    args = parser.parse_args(remove_ros_args(args=arguments)[1:])
    config = yaml.safe_load(args.config.expanduser().read_text(encoding="utf-8"))
    rclpy.init(args=argv)
    node = None
    try:
        node = CalibrationCollector(config, args.session)
        initialize_calibration_arms(node)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
