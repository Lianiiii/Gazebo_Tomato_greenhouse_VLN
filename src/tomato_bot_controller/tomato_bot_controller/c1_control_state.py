# 中文说明：C1 sticky / rear_turn / drive_hold 控制状态机纯函数（无 ROS 依赖）。
# 供 navdp_pointgoal_client 规划环调用；单测可直接导入验证防抖与门控。

from __future__ import annotations

import math
from typing import Optional, Tuple, Union


def is_rear_goal(rel_goal, bearing_thr=None) -> bool:
    """真身后目标：|方位角| 落在 (bearing_thr, 180°]，默认 >100°。

    旧判据只看 rel_x<=0，会把「目标在正侧方稍偏后」也当成身后：
    实测 rel_goal=(-0.23, 3.06)（方位 +94°，目标其实在左侧）被误判成身后，
    触发 rear_turn 抢方向盘原地右转，正是“前面明明很宽却不敢走”的成因之一。
    正侧方（±90° 附近）也确实需要转向，但那属于 C1/NavDP 的绕行职责，
    交给它们按 BEV 空旷度决定转向方向，而不是无条件 U-turn。
    """
    thr = 100.0 if bearing_thr is None else float(bearing_thr)
    bearing_deg = math.degrees(math.atan2(float(rel_goal[1]), float(rel_goal[0])))
    return abs(bearing_deg) >= thr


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
        # 防抖窗口内：若已在 sticky，继续同向转，忽略单帧假 survivor。
        # 但窗口只应防“旋转中扫过障碍的假 survivor”，不能拖成不敢走：
        # 因此仅在确实还在转（sticky）时才多转这一帧，且把默认窗口降到 1 帧
        # 由客户端显式传参控制（用户要求“有安全轨迹就走”）。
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
