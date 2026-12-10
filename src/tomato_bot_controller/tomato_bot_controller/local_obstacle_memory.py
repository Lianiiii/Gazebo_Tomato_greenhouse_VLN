# 中文说明：近场障碍记忆，专补相机“脚下盲区”（防拐弯/贴边时撞低矮苗床、metal 横梁被推翻）。
# 相机离地 0.70m、垂直半视场约 32°：离地 0.26m 的 metal 横梁 0.71m 内、
# 0.40m 高的苗床 0.48m 内就完全掉出画面。车头却只有 0.16m，于是“看着空旷”
# 却会撞上去。做法：把历史帧看到的近场障碍按里程计记到世界系，之后按 TTL
# 投影回当前机器人系补洞。
#
# 关键约束（防死锁）：记忆只用于“判断能不能向前开”，绝不参与“要不要原地转”。
# 若把记忆并进旋转判定，原地转时侧方障碍会一直留在记忆里，导致永远全拒。
# 由客户端在 rerank 返回 rotate=True 时改用不含记忆的结果。
#
# 纯 numpy，无 ROS 依赖。

from __future__ import annotations

import math

import numpy as np

from tomato_bot_controller.safe_traj_rerank import depth_to_bev_cost


def _robot_to_world(x: float, y: float, pose) -> tuple[float, float]:
    bx, by, byaw = float(pose[0]), float(pose[1]), float(pose[2])
    c, s = math.cos(byaw), math.sin(byaw)
    return bx + c * x - s * y, by + s * x + c * y


def _world_to_robot(wx: float, wy: float, pose) -> tuple[float, float]:
    bx, by, byaw = float(pose[0]), float(pose[1]), float(pose[2])
    c, s = math.cos(byaw), math.sin(byaw)
    dx, dy = wx - bx, wy - by
    return c * dx + s * dy, -s * dx + c * dy


class LocalObstacleMemory:
    """滚动障碍记忆：世界坐标点 + 栅格去重。

    裁剪策略按“离车最近”保留，而不是按时间：机器人前进时每帧都会登记大量新点
    （车前方 0~1m），若按时间保留，会把侧后方那块即将进入视线盲区的苗床挤掉——
    实测在距苗床 0.33m（已进入 0.48m 盲区）时记忆里苗床点数降为 0，随后撞角翻车。
    """

    # 裁剪时只保留近场这个半径内的点（沿行驶方向前后都算）
    KEEP_RADIUS = 2.0

    def __init__(self, ttl: float = 4.0, max_points: int = 20000):
        self.ttl = float(ttl)
        self.max_points = int(max_points)
        # key=(ix,iy) 世界栅格 1cm；value=(wx, wy, last_seen)
        self._pts: dict[tuple[int, int], tuple[float, float, float]] = {}

    def clear(self) -> None:
        self._pts.clear()

    def add_robot_point(self, x: float, y: float, pose, now: float) -> None:
        """登记一个机器人系障碍点（调试/单测用）。"""
        wx, wy = _robot_to_world(float(x), float(y), pose)
        self._pts[(int(round(wx * 100)), int(round(wy * 100)))] = (wx, wy, float(now))

    def observe(self, depth_m, intrinsic, pose, now: float, bev_z_min: float,
                bev_z_max: float, res: float, x_max: float, y_half: float,
                cam_height: float) -> None:
        """把本帧近场障碍登记到世界系，并清掉过期/驶离的点。"""
        bev = depth_to_bev_cost(
            depth_m, intrinsic, z_min=bev_z_min, z_max=bev_z_max,
            res=res, x_max=x_max, y_half=y_half, cam_height=cam_height,
        )
        rows, cols = np.nonzero(bev.occ)
        for r, c in zip(rows.tolist(), cols.tolist()):
            x = r * res + 0.5 * res
            y = (c * res - y_half) + 0.5 * res
            wx, wy = _robot_to_world(x, y, pose)
            self._pts[(int(round(wx * 100)), int(round(wy * 100)))] = (wx, wy, now)

        self._prune_points(pose, now, x_max, y_half)

    def _prune_points(self, pose, now: float, x_max: float, y_half: float) -> None:
        """老化 + 裁剪：超时/驶离的删掉；超量时保留离车最近的。

        保留窗口收紧到“车体近场”：只有可能马上撞上的障碍才值得记住。
        原来的 (-1.0, x_max+1.0, y±(y_half+1)) 会记住大量已驶离的走廊点，
        这些点投影回当前车体后会把不少本来可走的轨迹压成擦边。
        """
        keep = {}
        for key, (wx, wy, ts) in self._pts.items():
            if now - ts > self.ttl:
                continue
            rx, ry = _world_to_robot(wx, wy, pose)
            # 身后只留 0.4m（车尾），前方留到 x_max，侧向 = 车身半宽 + 0.5m
            if rx < -0.4 or rx > x_max or abs(ry) > y_half:
                continue
            keep[key] = (wx, wy, ts)
        if len(keep) > self.max_points:
            # 保留“离车最近”的 max_points 个（按时间保留会挤掉即将进盲区的侧方障碍）
            bx, by = float(pose[0]), float(pose[1])
            items = sorted(
                keep.items(),
                key=lambda kv: (kv[1][0] - bx) ** 2 + (kv[1][1] - by) ** 2,
            )[: self.max_points]
            keep = dict(items)
        self._pts = keep

    def memory_occ(self, pose, res: float, x_max: float, y_half: float) -> np.ndarray:
        """把记忆点投影回当前机器人系占用栅格 (H, W)。"""
        n_rows = max(int(math.ceil(x_max / res)), 1)
        n_cols = max(int(math.ceil(2.0 * y_half / res)), 1)
        occ = np.zeros((n_rows, n_cols), dtype=np.uint8)
        for wx, wy, _ in self._pts.values():
            rx, ry = _world_to_robot(wx, wy, pose)
            if rx < 0.0 or rx >= x_max or ry <= -y_half or ry >= y_half:
                continue
            r = int(rx / res)
            c = int((ry + y_half) / res)
            if 0 <= r < n_rows and 0 <= c < n_cols:
                occ[r, c] = 1
        return occ
