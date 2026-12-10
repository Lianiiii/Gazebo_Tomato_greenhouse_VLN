# 中文说明：C1 sticky / drive_hold / rear_turn 门控纯函数单测（无 ROS 依赖）。

from __future__ import annotations

from tomato_bot_controller.c1_control_state import (
    is_rear_goal,
    should_block_rear_turn,
    update_c1_drive_hold,
    update_c1_sticky,
)


def test_update_c1_drive_hold_resets_on_can_drive():
    streak, allow = update_c1_drive_hold(5, can_drive=True, want_rotate=True, min_reject_frames=3)
    assert streak == 0
    assert allow is False


def test_update_c1_drive_hold_needs_n_frames():
    streak, allow = update_c1_drive_hold(0, can_drive=False, want_rotate=True, min_reject_frames=3)
    assert streak == 1
    assert allow is False
    streak, allow = update_c1_drive_hold(streak, can_drive=False, want_rotate=True, min_reject_frames=3)
    assert streak == 2
    assert allow is False
    streak, allow = update_c1_drive_hold(streak, can_drive=False, want_rotate=True, min_reject_frames=3)
    assert streak == 3
    assert allow is True


def test_update_c1_drive_hold_interrupted_by_can_drive():
    streak, allow = update_c1_drive_hold(0, False, True, 3)
    streak, allow = update_c1_drive_hold(streak, False, True, 3)
    assert streak == 2 and allow is False
    streak, allow = update_c1_drive_hold(streak, can_drive=True, want_rotate=True, min_reject_frames=3)
    assert streak == 0 and allow is False
    streak, allow = update_c1_drive_hold(streak, False, True, 3)
    assert streak == 1 and allow is False


def test_update_c1_sticky_force_forward_clears():
    sticky, sign, surv, do_rot = update_c1_sticky(
        True, 0, 0, True, True, suggest_sign=-1, rotate_sign=1, min_survivor_frames=2
    )
    assert sticky is False
    assert do_rot is False
    assert surv == 0
    assert sign == 1  # force_forward 不改写已有 sign


def test_is_rear_goal_requires_rear_bearing():
    # 真身后：方位角 |atan2(y,x)| >= 100°
    assert is_rear_goal([-0.5, 0.1]) is True     # bearing≈169°
    assert is_rear_goal([-0.3, -0.1]) is True    # bearing≈-162°
    # 侧方稍偏后不算身后（旧判据只看 rel_x<=0，会误触发 rear_turn）
    assert is_rear_goal([-0.1, 1.0]) is False    # bearing≈96°
    assert is_rear_goal([-0.23, 3.06]) is False  # bearing≈94°（实测误判点）
    # 正前方永远不是身后
    assert is_rear_goal([0.2, 2.0]) is False


def test_should_block_rear_turn_when_sticky_or_front_blocked():
    assert should_block_rear_turn(True, 1.0) is True
    assert should_block_rear_turn(False, 0.05, front_free_min=0.20) is True
    assert should_block_rear_turn(False, 0.5, front_free_min=0.20) is False
