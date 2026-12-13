"""离线检查外参姿态替换及相邻过渡。 / Check extrinsic view replacement and transitions offline.

公开函数 / Public functions:
- test_replace_view: 只替换匹配的采样点并筛查两侧过渡。 / Replace only matching views and screen both transitions.
- test_reject_replacement: 无合格替代点时中止。 / Stop when no replacement qualifies.
"""

from unittest.mock import Mock

import numpy as np
import pytest

from yumi_camera_calibration.planning import ViewPlanner


def _planner():
    """构造候选姿态和可见性替身，不连接硬件。 / Create a hardware-free visibility double."""
    planner = Mock(avoid=np.zeros(7), fk=lambda q: q)
    planner.visible.side_effect = lambda q: q[:, 4] < .12
    return planner


def test_replace_view():
    """按位置匹配乱序后的姿态，拒绝相近、重复和不可见的候选。
    Match by position after reordering and reject close, duplicate and invisible candidates.
    """
    planner = _planner()
    path = [np.full(7, -.3), np.full(7, .001), np.full(7, -.1), np.full(7, -.3)]
    original = np.array(path)
    candidates = np.zeros((4, 7))
    candidates[:, 4] = [.09, .13, -.16, -.1]
    candidates[3] = path[2]
    ViewPlanner._replace_view(planner, path, candidates)
    np.testing.assert_array_equal(path[1], candidates[2])
    np.testing.assert_array_equal(np.array(path)[[0, 2, 3]], original[[0, 2, 3]])
    transitions = planner.visible.call_args.args[0]
    np.testing.assert_array_equal(transitions[[0, 30, 31, 61]], [path[0], path[1], path[1], path[2]])


def test_reject_replacement():
    """候选姿态太近时拒绝继续。 / Reject a candidate too close to the excluded pose."""
    path = [np.ones(7), np.zeros(7), np.ones(7)]
    with pytest.raises(ValueError, match="No distinct visible replacement"):
        ViewPlanner._replace_view(_planner(), path, np.zeros((1, 7)))
