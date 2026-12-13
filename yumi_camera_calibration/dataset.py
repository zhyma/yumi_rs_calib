"""保存不可覆盖的采集会话与独立样本。 / Save non-overwriting sessions and separate samples.

公开函数 / Public functions:
- load_session: 读取配置快照和已完成样本。 / Read the config snapshot and complete samples.
"""

import json
from pathlib import Path
from uuid import uuid4

import cv2
import yaml


class SessionWriter:
    """创建新会话；样本完成后才移入可读取目录。 / Create a session and expose only completed samples."""

    def __init__(self, directory, config):
        """以排他方式创建会话目录。 / Create the session directory exclusively."""
        self.directory = Path(directory).expanduser().resolve()
        self.directory.mkdir(parents=True, exist_ok=False)
        (self.directory / "samples").mkdir()
        (self.directory / "config.yaml").write_text(
            yaml.safe_dump(config, sort_keys=False), encoding="utf-8")

    def save(self, sample, image, overlay):
        """用临时目录写图像和 JSON，再原子改名。 / Write images and JSON, then rename atomically."""
        sample_id = uuid4().hex
        staging = self.directory / (".pending_" + sample_id)
        staging.mkdir()
        for name, pixels in (("color.png", image), ("detection.png", overlay)):
            if not cv2.imwrite(str(staging / name), pixels):
                raise OSError("Cannot write {}".format(staging / name))
        (staging / "sample.json").write_text(
            json.dumps(sample, indent=2, allow_nan=False), encoding="utf-8")
        destination = self.directory / "samples" / sample_id
        staging.rename(destination)
        return destination


def load_session(directory):
    """按图像时间读取已提交样本，忽略未完成目录。 / Read committed samples in image-time order, ignoring pending directories."""
    directory = Path(directory).expanduser().resolve()
    config = yaml.safe_load((directory / "config.yaml").read_text(encoding="utf-8"))
    samples = []
    for path in sorted((directory / "samples").glob("*/sample.json")):
        sample = json.loads(path.read_text(encoding="utf-8"))
        sample["sample_id"] = path.parent.name
        samples.append(sample)
    samples.sort(key=lambda item: item["image_stamp_ns"])
    return config, samples
