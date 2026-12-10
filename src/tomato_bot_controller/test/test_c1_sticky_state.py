# 中文说明：C1 sticky / rear_turn 控制状态机纯函数单测（无 ROS 节点自旋）。
# 覆盖：真身后判定、前方堵塞屏蔽 rear_turn、全拒锁号、单帧假 survivor 不退出。

from __future__ import annotations

import numpy as np

from tomato_bot_controller.c1_control_state import (
    is_rear_goal,
    should_block_rear_turn,
    update_c1_sticky,
)


def test_is_rear_goal_requires_rear_bearing():
    # 正后方（方位角 >=100°）才算身后
    assert is_rear_goal(np.array([-1.0, 0.1]))
    assert is_rear_goal(np.array([-1.0, -0.5]))
    # 正侧方（±90° 附近）不触发 U-turn：交给 C1/NavDP 按 BEV 空旷度绕行
    assert not is_rear_goal(np.array([-0.1, 1.0]))
    assert not is_rear_goal(np.array([-0.23, 3.06]))
    assert not is_rear_goal(np.array([0.0, -2.0]))
    assert not is_rear_goal(np.array([-0.23, 3.06]))


def test_should_block_rear_turn_by_sticky_or_front():
    assert should_block_rear_turn(True, 1.0)
    assert should_block_rear_turn(False, 0.0, front_free_min=0.20)
    assert should_block_rear_turn(False, 0.19, front_free_min=0.20)
    assert not should_block_rear_turn(False, 0.20, front_free_min=0.20)
    assert not should_block_rear_turn(False, float("nan"))
    assert not should_block_rear_turn(False, None)


def test_update_c1_sticky_locks_sign_and_debounces_survivor():
    sticky, sign, streak, do_rot = update_c1_sticky(
        False, 0, n_survivor=0, want_rotate=True, force_forward=False,
        suggest_sign=-1, rotate_sign=1, min_survivor_frames=2,
    )
    assert sticky and do_rot and sign == -1 and streak == 0

    # 单帧 survivor：仍 sticky 同向转
    sticky, sign, streak, do_rot = update_c1_sticky(
        True, 0, n_survivor=1, want_rotate=False, force_forward=False,
        suggest_sign=1, rotate_sign=-1, min_survivor_frames=2,
    )
    assert sticky and do_rot and sign == -1 and streak == 1

    # 第二帧 survivor：解除
    sticky, sign, streak, do_rot = update_c1_sticky(
        True, 1, n_survivor=1, want_rotate=False, force_forward=False,
        suggest_sign=1, rotate_sign=-1, min_survivor_frames=2,
    )
    assert (not sticky) and (not do_rot) and sign == -1 and streak == 2


def test_update_c1_sticky_force_forward_clears_immediately():
    sticky, sign, streak, do_rot = update_c1_sticky(
        True, 0, n_survivor=0, want_rotate=True, force_forward=True,
        suggest_sign=-1, rotate_sign=-1, min_survivor_frames=2,
    )
    assert (not sticky) and (not do_rot) and streak == 0 and sign == -1


def test_update_c1_sticky_keeps_sign_across_reject_frames():
    sticky, sign, streak, do_rot = update_c1_sticky(
        True, 0, n_survivor=0, want_rotate=True, force_forward=False,
        suggest_sign=1, rotate_sign=-1, min_survivor_frames=2,
    )
    assert sticky and do_rot and sign == -1 and streak == 0
