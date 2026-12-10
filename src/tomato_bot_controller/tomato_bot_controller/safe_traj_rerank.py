# 中文说明：C1 Safe Trajectory Re-ranking（Phase1 几何 + Phase2 重排）。
# 用客户端 raw depth（米）建固定窗口局部 BEV 代价，对候选轨迹做左右轮迹 clearance，
# 再 hard reject + soft fuse 选轨。纯函数，无 ROS 依赖；由 PointGoal 客户端钩入。
#
# 轴约定（写死，勿擅自镜像）：
#   Optical（深度相机）：x 右，y 下，z 前
#   BEV / 轨迹水平系：X = z_cam（前），Y = -x_cam（左为正），高度 Z_up = -y_cam
#   与 navdp_pointgoal_client.transform_traj_camera_to_world 的 p[0],p[1] 一致
#
# 高度带语义（重要）：
#   z_min / z_max 是「地面以上高度」（米），不是相机系 Z_up。
#   相机光心离地 cam_height（默认 0.70m），因此内部换算：
#       Z_up ∈ [z_min - cam_height, z_max - cam_height]
#   若误把地面高度直接当 Z_up（旧实现），会漏掉脚下 0.75m 以下的 soilbed /
#   metal 横梁等真实障碍，把撞障轨迹判成“安全”。
#
# 栅格约定：
#   行 → X∈[0, x_max]，行 0 近端；列 → Y∈[-y_half, y_half]，列中心为 Y=0
#
# 近场盲区（重要）：
#   相机离地 0.70m、垂直半视场 ~32°，离地 0.26m 的 metal 横梁在 0.71m 内
#   就掉出画面下沿；车头仅 0.16m。因此纯单帧深度永远看不到“脚下 0.2~0.7m”
#   的障碍——需要把历史帧按里程计投影进当前 BEV（见 projector）。

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Optional, Tuple

import math

import cv2
import numpy as np

from tomato_bot_controller.robot_geometry import RobotGeom


@dataclass
class BevCost:
    """局部 BEV 占用与距离场。"""

    occ: np.ndarray  # (H, W) uint8，1=占用，0=空闲
    dist: np.ndarray  # (H, W) float32，到最近障碍的距离（米）
    res: float
    x_max: float
    y_half: float

    @property
    def shape(self) -> Tuple[int, int]:
        return int(self.occ.shape[0]), int(self.occ.shape[1])


@dataclass
class RerankResult:
    """C1 重排结果（相机系选中轨迹 + 诊断字段）。"""

    traj_cam: np.ndarray  # (T, 2+)
    chosen_idx: int
    clearances: np.ndarray  # (N,)
    fused_scores: np.ndarray  # (N,)
    rejected_mask: np.ndarray  # (N,) bool
    v_max_scale: float  # 正常 1.0；全拒降速 <1；极低旋转时 0
    debug: Dict[str, Any] = field(default_factory=dict)


def depth_to_bev_cost(
    depth_m: np.ndarray,
    intrinsic: np.ndarray,
    z_min: float = 0.05,
    z_max: float = 0.60,
    res: float = 0.05,
    x_max: float = 4.0,
    y_half: float = 2.0,
    cam_height: float = 0.0,
) -> BevCost:
    """raw depth（米）→ 固定窗口 BEV 占用 + 距离变换。

    depth==0 / 非有限值视为无效，不当作障碍。
    z_min/z_max 为地面以上高度；cam_height 为相机光心离地高度，
    相机会把这两项平移到相机系（cam_height=0 等价于旧的相机系语义）。
    """
    depth = np.asarray(depth_m, dtype=np.float32)
    if depth.ndim == 3:
        depth = depth[:, :, 0]
    K = np.asarray(intrinsic, dtype=np.float64).reshape(3, 3)
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])

    h_img, w_img = depth.shape
    uu, vv = np.meshgrid(np.arange(w_img, dtype=np.float32), np.arange(h_img, dtype=np.float32))
    z = depth
    valid = (z > 0.0) & np.isfinite(z) & (z < 10.0)
    x_cam = (uu - cx) * z / fx
    y_cam = (vv - cy) * z / fy

    # Optical → BEV / 水平系
    X = z[valid]  # forward
    Y = -x_cam[valid]  # left +
    Z_up = -y_cam[valid]

    height_ok = (Z_up >= float(z_min) - float(cam_height)) & (
        Z_up <= float(z_max) - float(cam_height)
    )
    X = X[height_ok]
    Y = Y[height_ok]

    n_rows = int(np.ceil(float(x_max) / float(res)))
    n_cols = int(np.ceil(2.0 * float(y_half) / float(res)))
    n_rows = max(n_rows, 1)
    n_cols = max(n_cols, 1)
    occ = np.zeros((n_rows, n_cols), dtype=np.uint8)

    if X.size > 0:
        in_win = (X >= 0.0) & (X < float(x_max)) & (Y >= -float(y_half)) & (Y < float(y_half))
        Xw = X[in_win]
        Yw = Y[in_win]
        rows = np.floor(Xw / float(res)).astype(np.int32)
        cols = np.floor((Yw + float(y_half)) / float(res)).astype(np.int32)
        rows = np.clip(rows, 0, n_rows - 1)
        cols = np.clip(cols, 0, n_cols - 1)
        occ[rows, cols] = 1

    # OpenCV: 非零=可通行，零=障碍；输出像素距离
    if not np.any(occ):
        # 完全没有障碍：distanceTransform 会输出极大值（看到过 1.7e37），
        # 直接返回一个“足够安全”的有限距离场（窗口对角长度），避免污染打分/阈值比较。
        far = float(np.hypot(x_max, 2.0 * y_half))
        return BevCost(
            occ=occ,
            dist=np.full(occ.shape, far, dtype=np.float32),
            res=float(res),
            x_max=float(x_max),
            y_half=float(y_half),
        )
    return _occ_to_bev(occ, res=res, x_max=x_max, y_half=y_half)

def _occ_to_bev(occ: np.ndarray, res: float, x_max: float, y_half: float) -> BevCost:
    """占用栅格 → BevCost（含欧氏距离场）。"""
    occ = (np.asarray(occ) > 0).astype(np.uint8)
    free = np.where(occ > 0, 0, 255).astype(np.uint8)
    dist_px = cv2.distanceTransform(free, cv2.DIST_L2, 3)
    dist_m = dist_px.astype(np.float32) * float(res)
    return BevCost(occ=occ, dist=dist_m, res=float(res), x_max=float(x_max), y_half=float(y_half))


def fuse_occ(bev: BevCost, extra_occ: np.ndarray) -> BevCost:
    """把外部占用（近场障碍记忆）并入 BEV，并重算距离场。"""
    extra = np.asarray(extra_occ)
    if extra.shape != bev.occ.shape:
        return bev
    return _occ_to_bev(
        np.maximum(bev.occ, extra.astype(np.uint8)),
        res=bev.res,
        x_max=bev.x_max,
        y_half=bev.y_half,
    )


def _world_to_grid(x: float, y: float, bev: BevCost) -> Optional[Tuple[int, int]]:
    """BEV 米制坐标 → 栅格 (row, col)；窗外返回 None。"""
    if x < 0.0 or x >= bev.x_max or y < -bev.y_half or y >= bev.y_half:
        return None
    row = int(np.floor(x / bev.res))
    col = int(np.floor((y + bev.y_half) / bev.res))
    h, w = bev.shape
    if row < 0 or row >= h or col < 0 or col >= w:
        return None
    return row, col


def _sample_dist(x: float, y: float, bev: BevCost) -> float:
    """查询距离场；窗外按 0（保守）。"""
    idx = _world_to_grid(x, y, bev)
    if idx is None:
        return 0.0
    return float(bev.dist[idx[0], idx[1]])


def trajectory_clearance(
    traj_cam: np.ndarray,
    bev: BevCost,
    geom: RobotGeom,
    x_min: float = 0.0,
    x_horizon: float = 1.5,
) -> float:
    """对一条相机系折线做车体 footprint clearance（米）。

    只评估 x_min ≤ X ≤ x_horizon 的近场段，避免远端弯进障碍把近场可走轨全拒掉。
    返回 max(0, min_over_samples - inflate)。
    航向由相邻点差分；横向单位向量取航向逆时针 90°（左为正，与 +Y 一致）。

    采样点除左右轮迹外，还加上车体前后缘 ±(base_x/2) × 左右半宽：
    只采两条轮迹线会漏掉「车体中部压在悬空横梁角上」这一类碰擦——
    实测 metal 横梁离地 0.14~0.36m、恰好落在高度带内，但轨迹从它边角擦过时
    clearance 仍显示 0.39~0.64（轮迹线没采到），随后车轮骑上横梁侧翻。
    """
    traj = np.asarray(traj_cam, dtype=np.float64)
    if traj.ndim != 2 or traj.shape[0] < 1 or traj.shape[1] < 2:
        return 0.0

    half_track = 0.5 * float(geom.wheel_separation)
    half_len = 0.5 * float(geom.base_x)
    half_wid = 0.5 * float(geom.base_y)
    inflate = float(geom.inflate)
    # 横向采样偏置：轮迹 + 车身外侧
    lat_offsets = (-half_track, half_track, -half_wid, half_wid)
    # 纵向采样偏置：车体中心、前后缘（按航向方向）
    lon_offsets = (-half_len, 0.0, half_len)
    x_lo = float(x_min)
    x_hi = float(x_horizon)
    if x_hi < x_lo:
        x_lo, x_hi = x_hi, x_lo
    min_d = float("inf")
    sampled = False

    n = traj.shape[0]
    for i in range(n):
        px, py = float(traj[i, 0]), float(traj[i, 1])
        if px < x_lo or px > x_hi:
            continue
        if i + 1 < n:
            dx = float(traj[i + 1, 0] - px)
            dy = float(traj[i + 1, 1] - py)
        elif i > 0:
            dx = float(px - traj[i - 1, 0])
            dy = float(py - traj[i - 1, 1])
        else:
            dx, dy = 1.0, 0.0
        norm = float(np.hypot(dx, dy))
        if norm < 1e-6:
            dx, dy = 1.0, 0.0
            norm = 1.0
        dx /= norm
        dy /= norm
        # 左法向（CCW 90°）：(-dy, dx)
        nx, ny = -dy, dx
        for lon in lon_offsets:
            cx = px + lon * dx
            cy = py + lon * dy
            for lat in lat_offsets:
                sx = cx + lat * nx
                sy = cy + lat * ny
                # 车体前后缘会让采样点落到 BEV 窗口外（x<0 或超出 x_max）。
                # _sample_dist 对窗外一律返回 0（保守），会把「车尾在车后」也判成
                # 紧贴障碍、把整条轨迹压成 clearance=0。这里只采窗口内的点心，
                # 窗外视为「没有额外信息」而跳过。
                if sx < 0.0 or sx >= float(bev.x_max):
                    continue
                if sy <= -float(bev.y_half) or sy >= float(bev.y_half):
                    continue
                d = _sample_dist(sx, sy, bev)
                if d < min_d:
                    min_d = d
        sampled = True

    if not sampled or not np.isfinite(min_d):
        return 0.0
    return float(max(0.0, min_d - inflate))


def clearances_for_trajectories(
    all_traj: np.ndarray,
    bev: BevCost,
    geom: RobotGeom,
    x_min: float = 0.0,
    x_horizon: float = 1.5,
) -> np.ndarray:
    """批量计算 clearance，输入 (N,T,>=2) 或 (1,N,T,>=2)。"""
    trajs = np.asarray(all_traj)
    if trajs.ndim == 4:
        trajs = trajs[0]
    if trajs.ndim != 3:
        raise ValueError(f"all_traj 期望 (N,T,C) 或 (1,N,T,C)，得到 {trajs.shape}")
    out = np.zeros((trajs.shape[0],), dtype=np.float64)
    for i in range(trajs.shape[0]):
        out[i] = trajectory_clearance(
            trajs[i],
            bev,
            geom,
            x_min=x_min,
            x_horizon=x_horizon,
        )
    return out


def _minmax_norm(x: np.ndarray) -> np.ndarray:
    """对一维数组做 min-max；全相等或空则返回 0.5 常量。"""
    x = np.asarray(x, dtype=np.float64).reshape(-1)
    if x.size == 0:
        return x
    lo = float(np.min(x))
    hi = float(np.max(x))
    if not np.isfinite(lo) or not np.isfinite(hi) or abs(hi - lo) < 1e-12:
        return np.full_like(x, 0.5)
    return (x - lo) / (hi - lo)


def navdp_traj_rotate_sign(
    trajs: np.ndarray,
    values: np.ndarray,
    min_turn_deg: float = 12.0,
) -> int:
    """按 NavDP 候选轨迹的“转向意图”决定原地旋转方向。

    取 critic 最高（且非塌缩）候选，看它相对车头的横向偏转 yaw=atan2(y_end,x_end)：
    明显偏左则 +1（左转），明显偏右则 -1（右转），无明显偏转返回 0（交回 BEV 判断）。
    这样原地旋转会朝着 NavDP 想走的一侧转，而不是按左右空旷度来回翻号。
    """
    trajs = np.asarray(trajs, dtype=np.float64)
    values = np.asarray(values, dtype=np.float64).reshape(-1)
    if trajs.ndim != 3 or trajs.shape[0] < 1 or values.size == 0:
        return 0
    spans = np.max(np.linalg.norm(trajs[:, :, :2], axis=2), axis=1)
    usable = np.flatnonzero(spans > 0.2)
    if usable.size == 0:
        return 0
    best = int(usable[int(np.argmax(values[usable]))])
    end = trajs[best, -1, :2]
    if float(np.hypot(end[0], end[1])) < 1e-3:
        return 0
    yaw = math.atan2(float(end[1]), float(end[0]))
    if abs(yaw) < math.radians(min_turn_deg):
        return 0
    return 1 if yaw > 0.0 else -1


def preferred_rotate_sign(
    bev: BevCost,
    x_near: float = 1.5,
    goal_y: Optional[float] = None,
    goal_bias_thr: float = 0.15,
    free_margin: float = 0.05,
) -> int:
    """选原地旋转方向：优先明显更空旷的一侧，否则朝 goal 侧，避免正对墙时来回翻号。

    返回 +1 = 左转/CCW（朝 +Y），-1 = 右转/CW（朝 -Y）。
    列约定：小列号 = Y<0（右），大列号 = Y>0（左）。
    """
    left_score = 0.0
    right_score = 0.0
    if bev.dist.size > 0:
        n_rows = int(min(bev.shape[0], max(1, int(np.floor(float(x_near) / float(bev.res))))))
        mid = int(bev.shape[1] // 2)
        if mid > 0:
            left = bev.dist[:n_rows, mid:]
            right = bev.dist[:n_rows, :mid]
            left_score = float(np.mean(left)) if left.size else 0.0
            right_score = float(np.mean(right)) if right.size else 0.0
            if not np.isfinite(left_score):
                left_score = 0.0
            if not np.isfinite(right_score):
                right_score = 0.0

    # 左右空旷度差够大：跟 BEV，避免转到更堵的一侧
    if abs(left_score - right_score) >= float(free_margin):
        return 1 if left_score > right_score else -1

    # 否则朝目标侧转，减少背对 goal 空转/转过头
    if goal_y is not None and abs(float(goal_y)) >= float(goal_bias_thr):
        return 1 if float(goal_y) >= 0.0 else -1

    return 1 if left_score >= right_score else -1


def front_corridor_clearance(
    bev: BevCost,
    x0: float = 0.20,
    x1: float = 0.90,
    y_half_corridor: float = 0.14,
) -> float:
    """前方窄走廊的 BEV 距离场最小值（米）；无有效格子则 0。

    用于全拒旋转时判断「是否已经转到可前进朝向」：候选轨迹可能全是短塌缩轨，
    clearance 会一直低于阈值，但车头前方走廊本身已经空了。

    y_half_corridor 默认取「车体半宽 + inflate」= 0.09 + 0.05 ≈ 0.14。
    旧默认 0.35 比车体(0.18 宽)宽一倍多，加密种植带里几乎每帧都有东西落进
    这个过宽的窗口，导致 front 恒为 0、force_forward 永不触发（实测 0/110 帧）。

    注意返回的是「窗口内各格到最近障碍的最小距离」，不是「窗口是否被占」。
    车体半宽 + inflate 已经体现在 y_half_corridor 上，因此判定阈值不宜再取
    0.20（等于要求两侧各留 0.20m，比车身还宽）；调用方应使用约 0.10。
    """
    if bev.dist.size == 0:
        return 0.0
    x_lo = max(0.0, float(x0))
    x_hi = min(float(bev.x_max), float(x1))
    y_half = min(float(bev.y_half), float(y_half_corridor))
    if x_hi <= x_lo or y_half <= 0.0:
        return 0.0
    r0 = int(np.floor(x_lo / float(bev.res)))
    r1 = int(np.ceil(x_hi / float(bev.res)))
    c0 = int(np.floor((-y_half + float(bev.y_half)) / float(bev.res)))
    c1 = int(np.ceil((y_half + float(bev.y_half)) / float(bev.res)))
    h, w = bev.shape
    r0 = max(0, min(h, r0))
    r1 = max(0, min(h, r1))
    c0 = max(0, min(w, c0))
    c1 = max(0, min(w, c1))
    if r1 <= r0 or c1 <= c0:
        return 0.0
    patch = bev.dist[r0:r1, c0:c1]
    if patch.size == 0:
        return 0.0
    val = float(np.min(patch))
    return val if np.isfinite(val) else 0.0


def _squeeze_trajs(all_traj: np.ndarray) -> np.ndarray:
    """统一为 (N,T,C)。"""
    trajs = np.asarray(all_traj)
    if trajs.ndim == 4:
        trajs = trajs[0]
    if trajs.ndim != 3:
        raise ValueError(f"all_traj 期望 (N,T,C) 或 (1,N,T,C)，得到 {trajs.shape}")
    return trajs


def _pick_among(
    idxs: np.ndarray,
    values: np.ndarray,
    clearances: np.ndarray,
    fused_scores: np.ndarray,
    mode: str,
    alpha: float,
    beta: float,
) -> int:
    """在候选下标 idxs 上按 mode 选一条，并写回 fused_scores[idxs]。"""
    idxs = np.asarray(idxs, dtype=np.int64).reshape(-1)
    if idxs.size < 1:
        raise ValueError("候选为空")
    if mode == "critic":
        local = values[idxs]
        chosen_idx = int(idxs[int(np.argmax(local))])
        fused_scores[idxs] = values[idxs]
    elif mode == "clearance":
        local = clearances[idxs]
        chosen_idx = int(idxs[int(np.argmax(local))])
        fused_scores[idxs] = clearances[idxs]
    else:  # fused
        nc = _minmax_norm(values[idxs])
        ncl = _minmax_norm(clearances[idxs])
        scores = float(alpha) * nc + float(beta) * ncl
        fused_scores[idxs] = scores
        chosen_idx = int(idxs[int(np.argmax(scores))])
    return chosen_idx


def rerank_trajectories(
    all_traj: np.ndarray,
    all_values: np.ndarray,
    depth_m: np.ndarray,
    intrinsic: np.ndarray,
    robot_geom: RobotGeom,
    mode: str = "fused",
    clearance_min: float = 0.10,
    alpha: float = 0.5,
    beta: float = 0.5,
    bev_z_min: float = 0.05,
    bev_z_max: float = 0.60,
    bev_res: float = 0.05,
    bev_x_max: float = 4.0,
    bev_y_half: float = 2.0,
    fallback_v_scale: float = 0.3,
    fallback_clearance_eps: float = 0.02,
    clearance_horizon: float = 1.5,
    goal_y: Optional[float] = None,
    front_free_min: float = 0.20,
    soft_min: float = 0.08,
    cam_height: float = 0.0,
    memory_occ: Optional[np.ndarray] = None,
    follow_min_span: float = 1.2,
) -> RerankResult:
    """对 16 条候选做 hard reject + soft fuse 重排。

    mode:
      - raw: 等价 critic argmax，不做 reject（便于单测；线上客户端可短路）
      - critic / clearance / fused: 先 clearance < clearance_min 硬拒绝，再按模式选
    全拒 fallback:
      1) 若前方窄走廊 BEV 已空旷（front_corridor_clearance >= front_free_min），
         强制退出旋转，改跟 critic top-1 前进（短塌缩轨会导致 clearance 永远过不了阈值）。
      2) 否则若仍有 clearance >= soft_min 的近场轨：软接受降速跟轨（soft_accept）。
      3) 再否则原地旋转探路；rotate_sign 先看 NavDP 最优候选的偏转方向，
         无明确偏转时退回 BEV 空旷度 + goal 侧。
    memory_occ: 近场障碍记忆栅格（补脚下盲区）。注意：仅当本次判定“不旋转”时才并入，
      不参与全拒/旋转判定，避免原地转时侧方障碍长期占据记忆导致永远全拒。
    fallback_clearance_eps 保留兼容。
    """
    mode = str(mode).strip().lower()
    if mode not in ("raw", "critic", "clearance", "fused"):
        raise ValueError(f"未知 safe mode: {mode}")

    trajs = _squeeze_trajs(all_traj)
    values = np.asarray(all_values, dtype=np.float64).reshape(-1)
    n = int(trajs.shape[0])
    if values.size != n:
        m = min(n, int(values.size))
        trajs = trajs[:m]
        values = values[:m]
        n = m
    if n < 1:
        raise ValueError("all_traj 为空")

    fused_scores = np.full((n,), -np.inf, dtype=np.float64)
    rejected_mask = np.zeros((n,), dtype=bool)
    debug: Dict[str, Any] = {
        "mode": mode,
        "fallback": False,
        "rotate": False,
        "n_reject": 0,
        "n_survivor": 0,
        "front_clearance": 0.0,
        "force_forward": False,
        "soft_accept": False,
        "long_follow": False,
    }

    if mode == "raw":
        chosen_idx = int(np.argmax(values)) if n > 0 else 0
        clearances = np.zeros((n,), dtype=np.float64)
        fused_scores = values.copy()
        debug["chosen_clearance"] = 0.0
        debug["max_clearance"] = 0.0
        return RerankResult(
            traj_cam=np.asarray(trajs[chosen_idx]),
            chosen_idx=chosen_idx,
            clearances=clearances,
            fused_scores=fused_scores,
            rejected_mask=rejected_mask,
            v_max_scale=1.0,
            debug=debug,
        )

    bev = depth_to_bev_cost(
        depth_m,
        intrinsic,
        z_min=bev_z_min,
        z_max=bev_z_max,
        res=bev_res,
        x_max=bev_x_max,
        y_half=bev_y_half,
        cam_height=cam_height,
    )
    # 近场障碍记忆：只在“判断能否向前开”时并入（补脚下盲区）。
    # 先只用当前帧判定是否旋转：若当前帧就已全拒，走旋转逻辑，此时忽略记忆，
    # 避免侧方障碍长期驻留记忆导致永远全拒死锁。
    bev_mem = fuse_occ(bev, memory_occ) if memory_occ is not None else bev
    clearances = clearances_for_trajectories(
        trajs,
        bev,
        robot_geom,
        x_horizon=float(clearance_horizon),
    )
    cur_survivors = int((clearances >= float(clearance_min)).sum())
    if cur_survivors > 0 and memory_occ is not None:
        # 当前帧有可走轨 → 用含记忆的 clearance 再做一次硬拒/选轨，防止撞脚下盲区障碍
        clearances = clearances_for_trajectories(
            trajs,
            bev_mem,
            robot_geom,
            x_horizon=float(clearance_horizon),
        )
    rejected_mask = clearances < float(clearance_min)
    survivors = np.flatnonzero(~rejected_mask)
    debug["n_reject"] = int(rejected_mask.sum())
    debug["n_survivor"] = int(survivors.size)
    debug["max_clearance"] = float(np.max(clearances)) if n > 0 else 0.0
    debug["bev_occ_cells"] = int(bev.occ.sum())
    front_clear = front_corridor_clearance(bev_mem)
    debug["front_clearance"] = float(front_clear)

    if survivors.size == 0:
        _ = fallback_clearance_eps  # 兼容旧 CLI/单测参数
        # 前方走廊已空：短塌缩轨仍可能全拒，强制跟 critic top-1 前进，退出无限转
        if float(front_clear) >= float(front_free_min):
            chosen_idx = int(np.argmax(values))
            fused_scores[chosen_idx] = float(values[chosen_idx])
            debug["fallback"] = True
            debug["rotate"] = False
            debug["force_forward"] = True
            debug["chosen_clearance"] = float(clearances[chosen_idx])
            return RerankResult(
                traj_cam=np.asarray(trajs[chosen_idx]),
                chosen_idx=chosen_idx,
                clearances=clearances,
                fused_scores=fused_scores,
                rejected_mask=rejected_mask,
                v_max_scale=1.0,
                debug=debug,
            )

        # 全硬拒但仍有接近可走轨：软接受降速跟，避免立刻原地转打断 NavDP 绕行
        soft = np.flatnonzero(clearances >= float(soft_min))
        if soft.size > 0:
            chosen_idx = _pick_among(
                soft, values, clearances, fused_scores, mode, alpha, beta
            )
            debug["fallback"] = True
            debug["rotate"] = False
            debug["soft_accept"] = True
            debug["n_soft"] = int(soft.size)
            debug["chosen_clearance"] = float(clearances[chosen_idx])
            return RerankResult(
                traj_cam=np.asarray(trajs[chosen_idx]),
                chosen_idx=chosen_idx,
                clearances=clearances,
                fused_scores=fused_scores,
                rejected_mask=rejected_mask,
                v_max_scale=float(max(0.0, min(1.0, fallback_v_scale))),
                debug=debug,
            )

        # 全拒且前方窄走廊本身空旷（无真实障碍），但候选轨近场仍采不到点：
        # 这种情况原地转没用（转完还是看不到），跟随 NavDP 长轨迹更划算。
        spans = np.max(np.linalg.norm(trajs[:, :, :2], axis=2), axis=1)
        long_ok = spans >= float(follow_min_span)
        if float(front_clear) >= float(front_free_min) and bool(np.any(long_ok)):
            idxs = np.flatnonzero(long_ok)
            chosen_idx = _pick_among(
                idxs, values, clearances, fused_scores, mode, alpha, beta
            )
            debug["fallback"] = True
            debug["rotate"] = False
            debug["soft_accept"] = True
            debug["long_follow"] = True
            debug["chosen_clearance"] = float(clearances[chosen_idx])
            return RerankResult(
                traj_cam=np.asarray(trajs[chosen_idx]),
                chosen_idx=chosen_idx,
                clearances=clearances,
                fused_scores=fused_scores,
                rejected_mask=rejected_mask,
                v_max_scale=float(max(0.0, min(1.0, fallback_v_scale))),
                debug=debug,
            )

        # 前方仍堵且无软接受候选：原地旋转探路
        chosen_idx = int(np.argmax(clearances))
        # 旋转方向优先级：
        #   1) NavDP 最优候选的偏转方向（它知道该往哪绕）
        #   2) 目标方位（goal_y 明显偏一侧时朝目标转，避免转身背离目标）
        #   3) 最后才用 BEV 左右空旷度
        rotate_sign = navdp_traj_rotate_sign(trajs, values, min_turn_deg=6.0)
        debug["nav_rotate_sign"] = int(rotate_sign)
        if rotate_sign == 0:
            rotate_sign = preferred_rotate_sign(bev, goal_y=goal_y)
        fused_scores[chosen_idx] = float(clearances[chosen_idx])
        debug["fallback"] = True
        debug["rotate"] = True
        debug["rotate_sign"] = int(rotate_sign)
        debug["chosen_clearance"] = float(clearances[chosen_idx])
        return RerankResult(
            traj_cam=np.asarray(trajs[chosen_idx]),
            chosen_idx=chosen_idx,
            clearances=clearances,
            fused_scores=fused_scores,
            rejected_mask=rejected_mask,
            v_max_scale=0.0,
            debug=debug,
        )

    chosen_idx = _pick_among(
        survivors, values, clearances, fused_scores, mode, alpha, beta
    )

    debug["chosen_clearance"] = float(clearances[chosen_idx])
    return RerankResult(
        traj_cam=np.asarray(trajs[chosen_idx]),
        chosen_idx=chosen_idx,
        clearances=clearances,
        fused_scores=fused_scores,
        rejected_mask=rejected_mask,
        v_max_scale=1.0,
        debug=debug,
    )
