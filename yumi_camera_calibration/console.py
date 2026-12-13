"""YuMi 标定命令行。菜单空闲时不连接 ROS，选择动作后再读取实测关节。
YuMi calibration CLI. The idle menu has no ROS connection. Read actual joints per command.

公开函数 / Public functions:
- target_for: 核对起始状态并选择关节目标。 / Check the starting state and select a joint target.
- main: 循环提供四个选项和退出命令。 / Offer four commands and exit in a loop.
"""

import argparse
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from .results import select_intrinsics


_MENU = """
YuMi camera calibration   [{camera}]
  1. Goto work init pose     工作初始姿态
  2. Goto joint calib pose   机械臂关节标定姿态
  3. Calibrate intrinsics    RGB 内参重标定（从 work init 开始）
  4. Calibrate extrinsics    RGB → world 外参（从 work init 开始）
  0. Exit                    退出
四项均先闭合左夹爪。1、2 闭合后卸力，3、4 保持闭合力。
输入编号并回车将执行所选动作 > """


def _root():
    """优先使用源码包，支持从工作空间或安装入口查找源码目录。
    Locate the source package from a checkout, workspace or installed command.
    """
    for base in [Path(__file__).resolve().parents[1], Path.cwd(), *Path.cwd().parents]:
        for path in (base, base / "yumi_camera_calibration", base / "src/yumi_camera_calibration"):
            if (path / "config/calibration.yaml").is_file() and (path / "yumi_camera_calibration").is_dir():
                return path
    return Path.cwd()


def _execute(choice, config, root):
    """检查文件、准备新会话，按选择加载 ROS 动作接口。
    Check files, prepare a fresh session and load ROS interfaces on demand.
    """
    urdf = root.parent / "yumi/yumi_description/urdf/yumi.urdf"
    if not urdf.is_file():
        raise FileNotFoundError(urdf)
    args = None
    if choice in ("3", "4"):
        kind = "intrinsics" if choice == "3" else "extrinsics"
        stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f%z")
        args = SimpleNamespace(kind=kind, execute=True, archive_dir=root,
                               session=root / "data" / f"{kind}_{stamp}",
                               urdf=urdf,
                               prior=root.parent / "wrap_the_bear/config/chest_camera.yaml")
        if not args.prior.is_file():
            raise FileNotFoundError(args.prior)
        config.pop("active_intrinsics", None)
        if choice == "4":
            model = select_intrinsics(config["camera"], root)
            if model:
                config["active_intrinsics"] = model
            print("RGB 内参来源", model["source"] if model else "CameraInfo")
        print("会话目录", args.session)
    from .transitions import execute
    return execute(choice, config, args, urdf)


def target_for(choice, robot, current):
    """选择关节目标，内外参标定均须先核实全部 14 轴处于工作初始姿态。
    Select a target and require all 14 joints at work init for both calibration modes.
    """
    if robot["arm"] != "left" or robot["joint_names"] != [
            f"yumi_joint_{i}_{side}" for side in "lr" for i in (1, 2, 7, 3, 4, 5, 6)]:
        raise ValueError("Unexpected YuMi joint order")
    poses = np.array([current, robot["work_init_rad"], robot["joint_calib_rad"],
                      robot["initial_positions_rad"]], dtype=float)
    if poses.shape != (4, 14) or not np.isfinite(poses).all():
        raise ValueError("Expected finite dual-arm poses")
    actual, work, mechanical, start = poses
    tol = robot["pose_tolerance_rad"]
    if not 0 < tol <= .01:
        raise ValueError("Invalid start tolerance")
    if choice == "1":
        return work
    if choice == "2":
        return mechanical
    if choice not in ("3", "4"):
        raise ValueError("Unknown command")
    if robot.get("board_mounted", True) is not True:
        raise ValueError("标定需要在左手安装标定板并设置 board_mounted: true")
    if np.max(abs(actual - work)) > tol:
        raise ValueError("当前未在 work init pose。请先选 1，本次未发送运动命令。")
    return start


def main(argv=None):
    """每次选择重读配置，退出或无效输入不启动机器人接口。
    Reload settings per choice. Exit and invalid input never initialize robot interfaces.
    """
    parser = argparse.ArgumentParser(description="YuMi camera calibration menu")
    parser.add_argument("--root", type=Path, default=_root(), help="yumi_camera_calibration source directory")
    root = parser.parse_args(argv).root.expanduser().resolve()
    path = root / "config/calibration.yaml"
    while True:
        try:
            config = yaml.safe_load(path.read_text())
            menu = _MENU.format(camera=config["camera"]["name"])
        except (OSError, yaml.YAMLError, TypeError, KeyError) as error:
            parser.error(f"无法读取 {path}，请核对 --root 和配置。{error}")
        try:
            choice = input(menu).strip().lower()
            if choice in ("0", "q", "quit"):
                return 0
            if choice not in ("1", "2", "3", "4"):
                print("请输入 0 到 4。")
                continue
            status = _execute(choice, config, root)
            print("结果已保存，质量检查未通过。" if status == 2 else "完成。")
        except (EOFError, KeyboardInterrupt):
            print("退出标定菜单。")
            return 0
        except Exception as error:
            print(f"操作中止，未自动重试。{error}")


if __name__ == "__main__":
    raise SystemExit(main())
