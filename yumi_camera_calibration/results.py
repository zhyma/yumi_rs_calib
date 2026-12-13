"""按相机、参数类型和时间归档并匹配 RGB 内参。
Archive by camera, parameter type and time, and match RGB intrinsics.

公开函数 / Public functions:
- archive: 排他保存带质量状态的结果。 / Archive results with quality status without overwriting.
- select_intrinsics: 为外参采集选择通过检查的内参。 / Select passing intrinsics for extrinsic acquisition.
"""

from datetime import datetime
from pathlib import Path
import re

import numpy as np
import yaml


def _name(camera):
    """从配置或旧光学帧名获得文件名前缀。 / Derive a filename prefix from config or a legacy optical frame."""
    name = camera.get("name") or camera["optical_frame"].removesuffix("_color_optical_frame")
    if not re.fullmatch(r"[a-zA-Z0-9_-]+", name):
        raise ValueError("Invalid camera name")
    return name


def archive(source, camera, kind, session, directory=None):
    """项目 data 下的结果存到包根目录，其他会话可指定归档目录。
    Use the project root for data sessions, with an optional archive directory override.
    """
    session = Path(session).expanduser().resolve()
    root = session.parent.parent if session.parent.name == "data" else session
    root = Path(directory or root).expanduser().resolve()
    root.mkdir(parents=True, exist_ok=True)
    stamp = datetime.fromtimestamp(source.stat().st_mtime).astimezone().strftime("%Y%m%d_%H%M%S_%f%z")
    target = root / f"{_name(camera)}_{kind}_{stamp}.yaml"
    with target.open("xb") as stream:
        stream.write(source.read_bytes())
    print(f"Archived {target}")
    return target


def select_intrinsics(camera, root):
    """只接受同相机、话题、光学帧且通过质量检查的 K 和 D，采图时再核对分辨率。
    Require passing K and D for the same camera, topic and optical frame. Check size at capture.
    """
    choice = camera.get("intrinsics", "camera_info")
    if choice == "camera_info":
        return None
    if choice == "auto":
        paths = sorted(root.glob(f"{_name(camera)}_intrinsics_*.yaml"), reverse=True)
    else:
        paths = [root / Path(choice).expanduser()]
    for path in paths:
        data = yaml.safe_load(path.read_text())
        if (data.get("quality_passed") is not True or data.get("parameter_type") != "intrinsics"
                or data.get("camera_name") != _name(camera)
                or data.get("camera_frame") != camera["optical_frame"]
                or data.get("image_topic") != camera["image_topic"]):
            continue
        k, d = np.asarray(data["camera_matrix"], float), np.asarray(data["distortion"], float)
        if (k.shape != (3, 3) or d.shape != (5,) or not np.isfinite(k).all()
                or not np.isfinite(d).all() or min(k[0, 0], k[1, 1]) <= 0):
            raise ValueError(f"Invalid intrinsics in {path}")
        return {key: data[key] for key in ("camera_matrix", "distortion", "image_size_wh")} | {
            "source": str(path.resolve())}
    if paths:
        raise ValueError("没有匹配且通过检查的内参，请重新标定或显式选择 camera_info")
    return None
