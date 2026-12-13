"""按本地 YuMi URDF 检查双臂路径、夹爪和标定板的离散碰撞。
Screen sampled dual-arm paths with local YuMi URDF, gripper and board bounds.

公开函数 / Public functions:
- check_path: 检查路径的关节限位和碰撞。 / Check joint limits and collisions along a path.
"""

from itertools import combinations
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def _origin(element):
    """读取 URDF 中的固定变换。 / Read a fixed transform from the URDF."""
    origin = element.find("origin")
    pose = np.eye(4)
    pose[:3, 3] = np.fromstring(origin.attrib["xyz"], sep=" ")
    pose[:3, :3] = Rotation.from_euler("xyz", np.fromstring(origin.attrib["rpy"], sep=" ")).as_matrix()
    return pose


def _geometry(root, link, joint, directory):
    """读取二进制 STL，夹指覆盖从闭合到全开的行程。
    Read a binary STL, including the full prismatic finger travel.
    """
    collision, = root.find(f"link[@name='{link}']").findall("collision")
    mesh = collision.find("geometry/mesh")
    if not mesh.attrib["filename"].startswith("package://yumi_description/"):
        raise ValueError(f"Unknown collision mesh for {link}")
    path = directory / mesh.attrib["filename"].removeprefix("package://yumi_description/")
    records = np.fromfile(path, dtype="<3f4,(3,3)<f4,<u2", offset=84)
    if len(records) != np.fromfile(path, dtype="<u4", offset=80, count=1).item():
        raise ValueError(f"Incomplete collision mesh for {link}")
    vertices = records["f1"].reshape(-1, 3) * np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
    pose = _origin(collision)
    points = vertices @ pose[:3, :3].T + pose[:3, 3]
    if not len(points) or not np.isfinite(points).all():
        raise ValueError(f"Invalid collision mesh for {link}")
    if joint.get("type") != "prismatic":
        return points.reshape(-1, 3, 3), np.zeros(3)
    axis = np.fromstring(joint.find("axis").attrib["xyz"], sep=" ")
    travel = np.array([float(joint.find("limit").attrib[k]) for k in ("lower", "upper")])
    offset = travel[:, None] * axis
    low = points.min(axis=0) + offset.min(axis=0)
    high = points.max(axis=0) + offset.max(axis=0)
    return high - low, (low + high) / 2


def check_path(urdf, robot, path, planner=None):
    """检查每段至少 31 个状态，过渡用配置板盒，采集用首帧估计板盒。
    Check at least 31 states per segment with a configured or first-view board box.
    """
    try:
        from yumi_calib_collision import first_contact
    except ImportError as error:
        raise RuntimeError("请在标定包目录执行 python3 setup.py build_ext --inplace") from error
    root = ET.parse(urdf).getroot()
    names = robot["joint_names"]
    path = np.asarray(path, dtype=float)
    if path.ndim != 2 or len(path) < 2 or path.shape[1] != 14 or not np.isfinite(path).all():
        raise ValueError("Expected a finite dual-arm path")
    if names != [f"yumi_joint_{i}_{s}" for s in "lr" for i in (1, 2, 7, 3, 4, 5, 6)]:
        raise ValueError("Unexpected YuMi joint order")
    for name, q in zip(names, path.T):
        limits = root.find(f"joint[@name='{name}']/limit").attrib
        if not float(limits["lower"]) <= min(q) <= max(q) <= float(limits["upper"]):
            raise ValueError(f"URDF joint limit exceeded: {name}")
    states = np.vstack([np.linspace(a, b, max(31, 1 + int(np.ceil(max(abs(b-a)) / .01))))
                        for a, b in zip(path, path[1:])])
    poses = {"world": np.broadcast_to(np.eye(4), (len(states), 4, 4))}
    shapes = {}
    transforms = {}
    adjacent = set()
    for joint in root.findall("joint"):
        parent, child = (joint.find(tag).attrib["link"] for tag in ("parent", "child"))
        adjacent.add(frozenset((parent, child)))
        pose = poses[parent] @ _origin(joint)
        if joint.get("type") == "revolute":
            q = states[:, names.index(joint.attrib["name"])]
            axis = np.fromstring(joint.find("axis").attrib["xyz"], sep=" ")
            pose[:, :3, :3] = pose[:, :3, :3] @ Rotation.from_rotvec(q[:, None] * axis).as_matrix()
        poses[child] = pose
        if child != robot["base_frame"]:
            shapes[child], center = _geometry(root, child, joint, Path(urdf).parent.parent)
            transforms[child] = pose.copy()
            transforms[child][:, :3, 3] += pose[:, :3, :3] @ center
            if child != "yumi_body":
                shape = shapes[child]
                if shape.ndim == 1:
                    low, high = -shape/2, shape/2
                else:
                    low, high = shape.min(axis=(0, 1)), shape.max(axis=(0, 1))
                z = pose[:, 2, :3]
                bottom = transforms[child][:, 2, 3] + np.minimum(z * low, z * high).sum(axis=1)
                if np.any(bottom <= 0):
                    raise ValueError(f"{child} envelope reaches world z=0")

    wrist = robot["end_effector_frames"]["left"]
    mounted = robot.get("board_mounted", True)
    if type(mounted) is not bool or (planner is not None and not mounted):
        raise ValueError("Invalid board_mounted setting")
    if mounted:
        mount = poses[wrist].copy()
        if planner is None:
            bounds = robot["transition_box"]
            center, size = np.array(bounds["center_m"]), np.array(bounds["size_m"])
        else:
            mount = mount @ planner.mount
            center = np.array([planner.width/2, planner.height/2, 0.])
            size = np.array([planner.width+.05, planner.height+.05, .055])
        if center.shape != (3,) or size.shape != (3,) or np.any(size <= 0):
            raise ValueError("Invalid board envelope")
        mount[:, :3, 3] += mount[:, :3, :3] @ center
        transforms["board"] = mount
        shapes["board"] = size
        if np.any(mount[:, 2, 3] <= abs(mount[:, 2, :3]) @ (size / 2)):
            raise ValueError("Board reaches world z=0")
        if not np.isfinite(size).all():
            raise ValueError("Invalid board size")
    ## 检查非相邻连杆，排除同一夹爪内部以及板与其安装件的预期接触。
    ## Check nonadjacent links, excluding internal gripper and board mounting contacts.
    links = list(shapes)
    pairs = []
    for i, j in combinations(range(len(links)), 2):
        a, b = links[i], links[j]
        if frozenset((a, b)) in adjacent:
            continue
        if b == "board" and (a == wrist or a.startswith("gripper_l_")):
            continue
        if a.startswith("gripper_") and b.startswith(a[:10]):
            continue
        pairs.append((i, j))
    frames = np.stack([transforms[link] for link in links])
    if not np.isfinite(frames).all():
        raise ValueError("Invalid collision geometry")
    contact = first_contact(list(shapes.values()), frames, pairs)
    if contact:
        index, i, j = contact
        if links[j] == "board":
            raise ValueError(f"标定板可能与 {links[i]} 碰撞（路径采样点 {index}），已中止")
        raise ValueError(f"Possible collision at sample {index}: {links[i]}, {links[j]}")
    return len(states)
