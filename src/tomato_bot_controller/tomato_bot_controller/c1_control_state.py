# 中文说明：C1 sticky / rear_turn / drive_hold 控制状态机纯函数（无 ROS 依赖）。
# 供 navdp_pointgoal_client 规划环调用；单测可直接导入验证防抖与门控。

from __future__ import annotations

import math
from typing import Optional, Tuple, Union


def is_rear_goal(rel_goal, bearing_thr=None) -> bool:
    """真身后目标：仅 rel_x<=0。

    bearing_thr 保留兼容旧调用，不再参与判定——躲障侧向转时 |bearing|
    常 >70° 但 x>0，若用 bearing 会误抢 C1 探路旋转。
    """
    _ = bearing_thr
    return float(rel_goal[0]) <= 0.0


def update_c1_sticky(
    sticky,
    survivor_streak,
    n_survivor,
    want_rotate,
    force_forward,
    suggest_sign,
    rotate_sign,
    min_survivor_frames=2,
) -> Tuple[bool, int, int, bool]:
    """C1 粘滞旋转状态更新。

    返回 (sticky, rotate_sign, survivor_streak, do_rotate)。
    - force_forward：立刻解除，前进
    - 连续 min_survivor_frames 帧有 survivor：解除，前进
    - 否则全拒/要转：首次锁号后保持同向转
    """
    sticky = bool(sticky)
    streak = int(survivor_streak)
    sign = 1 if int(rotate_sign) >= 0 else -1
    sug = 1 if int(suggest_sign) >= 0 else -1

    if force_forward:
        return False, sign, 0, False

    if int(n_survivor) > 0 and not want_rotate:
        streak += 1
        if streak >= int(min_survivor_frames):
            return False, sign, streak, False
        # 防抖窗口内：若已在 sticky，继续同向转，忽略单帧假 survivor
        if sticky:
            return True, sign, streak, True
        return False, sign, streak, False

    streak = 0
    if want_rotate or int(n_survivor) == 0:
        if not sticky:
            sticky = True
            sign = sug
        return True, sign, streak, True

    return sticky, sign, streak, False


def update_c1_drive_hold(
    reject_streak: int,
    can_drive: bool,
    want_rotate: bool,
    min_reject_frames: int = 3,
) -> Tuple[int, bool]:
    """前进粘滞：可走时清零；真正全堵需连续 N 帧才允许重新原地转。

    返回 (reject_streak, allow_rotate)。
    - can_drive（硬 survivor / soft_accept / force_forward）：streak=0，不允许转
    - 否则若 want_rotate：streak+1；达到 min_reject_frames 才 allow_rotate
    """
    if bool(can_drive):
        return 0, False
    streak = int(reject_streak)
    if bool(want_rotate):
        streak += 1
        return streak, streak >= int(min_reject_frames)
    return streak, False


def should_block_rear_turn(
    rotate_sticky,
    front_clearance: Optional[Union[float, int]],
    front_free_min: float = 0.20,
) -> bool:
    """C1 探路中，或上一拍前方仍堵时，禁止 rear_turn 抢方向盘。"""
    if bool(rotate_sticky):
        return True
    if front_clearance is None:
        return False
    try:
        fc = float(front_clearance)
    except (TypeError, ValueError):
        return False
    if not math.isfinite(fc):
        return False
    return fc < float(front_free_min)
