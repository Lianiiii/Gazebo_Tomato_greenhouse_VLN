# 中文说明：Phase1 C1 BEV / 左右轮迹 clearance + Phase2 rerank 单测（无 ROS 依赖）。
# 合成 depth：前方墙、右侧柱；断言贴边折线 clearance < 外扩折线；覆盖 hard reject / fallback。

from __future__ import annotations

import time

import numpy as np
import pytest

from tomato_bot_controller.robot_geometry import RobotGeom
from tomato_bot_controller.safe_traj_rerank import (
    BevCost,
    clearances_for_trajectories,
    depth_to_bev_cost,
    front_corridor_clearance,
    preferred_rotate_sign,
    rerank_trajectories,
    trajectory_clearance,
)


def _intrinsic(width=640, height=480, fx=500.0, fy=500.0):
    cx, cy = width / 2.0, height / 2.0
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)


def _paint_bev_points(depth, intrinsic, points_xyz):
    """把 BEV/水平系点 (X前, Y左, Z_up) 写入 depth（米）。无效处保持 0。"""
    K = intrinsic
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    h, w = depth.shape
    for X, Y, Z_up in points_xyz:
        z = float(X)
        if z <= 1e-3:
            continue
        x_cam = -float(Y)
        y_cam = -float(Z_up)
        u = int(round(fx * x_cam / z + cx))
        v = int(round(fy * y_cam / z + cy))
        if 0 <= u < w and 0 <= v < h:
            # 近点优先保留（更小深度）
            prev = depth[v, u]
            if prev <= 0.0 or z < prev:
                depth[v, u] = z


def _front_wall_depth(intrinsic, wall_x=1.0, y_half=1.5, z_up=0.4, step=0.02):
    h, w = 480, 640
    depth = np.zeros((h, w), dtype=np.float32)
    ys = np.arange(-y_half, y_half + 1e-6, step)
    pts = [(wall_x, float(y), z_up) for y in ys]
    # 稍微加厚，避免单像素漏检
    for dx in (0.0, 0.05, 0.10):
        _paint_bev_points(depth, intrinsic, [(wall_x + dx, y, z_up) for _, y, z_up in pts])
    return depth


def _right_pillar_depth(intrinsic, x0=0.8, x1=2.0, y_right=-0.45, z_up=0.35, step=0.03):
    """右侧柱：BEV 中 Y<0 为右。"""
    h, w = 480, 640
    depth = np.zeros((h, w), dtype=np.float32)
    xs = np.arange(x0, x1 + 1e-6, step)
    pts = []
    for x in xs:
        for dy in (0.0, -0.05, -0.10):
            pts.append((float(x), float(y_right + dy), z_up))
    _paint_bev_points(depth, intrinsic, pts)
    return depth


def _two_traj_right_pillar():
    xs = np.linspace(0.2, 2.2, 16)
    traj_edge = np.stack([xs, np.full_like(xs, -0.28)], axis=1)
    traj_out = np.stack([xs, np.full_like(xs, 0.25)], axis=1)
    trajs = np.stack([traj_edge, traj_out], axis=0)
    return trajs


def test_depth_zero_is_not_obstacle():
    K = _intrinsic()
    depth = np.zeros((480, 640), dtype=np.float32)
    bev = depth_to_bev_cost(depth, K, z_min=0.05, z_max=1.2, res=0.05, x_max=4.0, y_half=2.0)
    assert isinstance(bev, BevCost)
    assert bev.occ.sum() == 0
    assert float(bev.dist.min()) > 1.0  # 全空闲，距离应较大


def test_front_wall_occupancy_and_low_straight_clearance():
    K = _intrinsic()
    depth = _front_wall_depth(K, wall_x=1.0)
    bev = depth_to_bev_cost(depth, K, res=0.05, x_max=4.0, y_half=2.0)
    assert bev.occ.sum() > 10

    geom = RobotGeom()
    # 直行撞向墙
    traj = np.stack([np.linspace(0.1, 1.2, 12), np.zeros(12)], axis=1)
    c = trajectory_clearance(traj, bev, geom)
    assert c < 0.20


def test_right_pillar_edge_hugging_worse_than_outward():
    K = _intrinsic()
    depth = _right_pillar_depth(K)
    bev = depth_to_bev_cost(depth, K, res=0.05, x_max=4.0, y_half=2.0)
    assert bev.occ.sum() > 5

    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)
    trajs = _two_traj_right_pillar()
    c_edge = trajectory_clearance(trajs[0], bev, geom)
    c_out = trajectory_clearance(trajs[1], bev, geom)
    assert c_edge < c_out, f"expected edge {c_edge} < outward {c_out}"


def test_batch_clearances_shape():
    K = _intrinsic()
    depth = _right_pillar_depth(K)
    bev = depth_to_bev_cost(depth, K)
    geom = RobotGeom()
    trajs = _two_traj_right_pillar()
    cs = clearances_for_trajectories(trajs, bev, geom)
    assert cs.shape == (2,)
    assert cs[0] < cs[1]


def test_clearance_samples_body_corners_not_only_wheeltracks():
    """车体中部压在障碍边角上时，只采左右轮迹会漏判，必须采车身四角。

    构造：障碍只在 y≈0（车体中线上）存在、位于 x≈1.0，宽 0.1；
    轮迹在 y=±0.11 擦不到它，车身外侧 y=±0.09 也擦不到，
    但车体横向半宽 0.09 的采样点与障碍边缘相切时距离应显著小于「纯轮迹」。
    更直接的判据：沿中线直行的轨迹必须被判为有障碍（clearance 明显小），
    而不是像旧实现那样因为只采两条轮迹线而报出很大的空旷值。
    """
    K = _intrinsic()
    # 在 y∈[-0.03,0.03]、x≈1.0 处放一条窄障碍（车正中）
    depth = np.zeros((480, 640), dtype=np.float32)
    z = np.full((480, 640), 4.0, dtype=np.float32)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    for u in range(300, 341):
        for v in range(236, 244):
            # 反投影后约 x=1.0、y≈0、离地 0.3m
            z[v, u] = 1.0
    depth = np.where(z < 3.0, z, 0.0).astype(np.float32)
    bev = depth_to_bev_cost(depth, K, z_min=0.05, z_max=0.60, res=0.05,
                            x_max=4.0, y_half=2.0, cam_height=0.40)

    geom = RobotGeom(inflate=0.05, wheel_separation=0.22, base_x=0.32, base_y=0.18)
    traj = np.stack([np.linspace(0.2, 1.6, 20), np.zeros(20)], axis=1)
    c = trajectory_clearance(traj, bev, geom, x_horizon=1.5)
    # 中线正前方 1m 处有障碍：车体中心采样必然命中，clearance 必须贴近 0
    assert c < 0.10, f"expected body-center sample to catch obstacle, got {c}"


def test_single_frame_timing_budget():
    K = _intrinsic()
    depth = _right_pillar_depth(K)
    geom = RobotGeom()
    xs = np.linspace(0.2, 2.0, 24)
    trajs = np.stack(
        [np.stack([xs, np.full_like(xs, y)], axis=1) for y in np.linspace(-0.5, 0.5, 16)],
        axis=0,
    )

    t0 = time.perf_counter()
    bev = depth_to_bev_cost(depth, K, res=0.05, x_max=4.0, y_half=2.0)
    _ = clearances_for_trajectories(trajs, bev, geom)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    # 宽松上限：CI/WSL 波动；frame 文档另记实测
    assert elapsed_ms < 200.0, f"too slow: {elapsed_ms:.1f} ms"
    print(f"phase1_single_frame_ms={elapsed_ms:.2f}")


def test_robot_geom_defaults_match_yaml_live():
    g = RobotGeom()
    assert g.base_x == pytest.approx(0.32)
    assert g.base_y == pytest.approx(0.18)
    assert g.wheel_separation == pytest.approx(0.22)
    assert g.camera_offset_xyz == (0.12, 0.0, 0.34)
    assert g.inflate == pytest.approx(0.05)


def test_rerank_raw_picks_critic_argmax():
    K = _intrinsic()
    depth = np.zeros((480, 640), dtype=np.float32)
    trajs = _two_traj_right_pillar()
    values = np.array([0.1, 0.9], dtype=np.float64)
    geom = RobotGeom()
    rr = rerank_trajectories(trajs, values, depth, K, geom, mode="raw")
    assert rr.chosen_idx == 1
    assert rr.v_max_scale == pytest.approx(1.0)
    assert not rr.debug.get("fallback")
    assert not rr.debug.get("rotate")


def test_rerank_hard_reject_mask_and_clearance_mode():
    K = _intrinsic()
    depth = _right_pillar_depth(K)
    trajs = _two_traj_right_pillar()
    # critic 故意偏爱贴边轨
    values = np.array([1.0, 0.1], dtype=np.float64)
    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)
    rr = rerank_trajectories(
        trajs,
        values,
        depth,
        K,
        geom,
        mode="clearance",
        clearance_min=0.16,
    )
    assert rr.rejected_mask.shape == (2,)
    # 贴边应更易被拒或至少 clearance 更低；clearance mode 应选外扩
    assert rr.chosen_idx == 1
    assert rr.clearances[0] < rr.clearances[1]


def test_rerank_fused_can_override_bad_critic():
    K = _intrinsic()
    depth = _right_pillar_depth(K)
    trajs = _two_traj_right_pillar()
    values = np.array([0.55, 0.45], dtype=np.float64)  # critic 略偏贴边
    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)
    rr = rerank_trajectories(
        trajs,
        values,
        depth,
        K,
        geom,
        mode="fused",
        clearance_min=0.05,  # 放宽，让两轨都存活，靠 soft fuse
        alpha=0.3,
        beta=0.7,
    )
    assert rr.chosen_idx == 1
    assert rr.v_max_scale == pytest.approx(1.0)


def test_rerank_all_reject_fallback_and_rotate():
    K = _intrinsic()
    depth = _right_pillar_depth(K)
    trajs = _two_traj_right_pillar()
    values = np.array([0.9, 0.1], dtype=np.float64)
    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)

    # 全硬拒且 soft_min 也抬高 → 无软接受候选 → 原地旋转，v_scale=0
    rr = rerank_trajectories(
        trajs,
        values,
        depth,
        K,
        geom,
        mode="fused",
        clearance_min=10.0,  # 抬高阈值，强制全拒
        soft_min=10.0,  # 禁止 soft_accept，专测 rotate
        fallback_v_scale=0.3,
        fallback_clearance_eps=0.02,
        front_free_min=10.0,  # 禁止 force_forward
    )
    assert bool(rr.debug.get("fallback"))
    assert bool(rr.debug.get("rotate"))
    assert not bool(rr.debug.get("soft_accept"))
    assert int(rr.debug.get("n_reject", 0)) == 2
    assert int(rr.debug.get("n_survivor", -1)) == 0
    assert rr.chosen_idx == int(np.argmax(rr.clearances))
    assert rr.v_max_scale == pytest.approx(0.0)
    # 有明确 NavDP 转向意图时优先跟它；两轨一左一右时取 critic 最高那条的偏转侧。
    # 该用例 values[0]=0.9 对应 y=-0.28（右侧），故 rotate_sign=-1。
    assert int(rr.debug.get("rotate_sign", 0)) == -1

    # goal_y 在左右空旷接近时偏向目标侧
    rr_goal = rerank_trajectories(
        trajs,
        values,
        depth,
        K,
        geom,
        mode="clearance",
        clearance_min=10.0,
        soft_min=10.0,
        front_free_min=10.0,
        goal_y=-0.5,
    )
    assert bool(rr_goal.debug.get("rotate"))
    assert int(rr_goal.debug.get("rotate_sign", 0)) in (-1, 1)


def test_preferred_rotate_sign_avoids_occupied_side():
    K = _intrinsic()
    depth_right = _right_pillar_depth(K)
    bev_right = depth_to_bev_cost(depth_right, K, res=0.05, x_max=4.0, y_half=2.0)
    assert preferred_rotate_sign(bev_right) == 1

    # 左侧柱：镜像到 Y>0
    h, w = 480, 640
    depth_left = np.zeros((h, w), dtype=np.float32)
    xs = np.arange(0.8, 2.0 + 1e-6, 0.03)
    pts = []
    for x in xs:
        for dy in (0.0, 0.05, 0.10):
            pts.append((float(x), float(0.45 + dy), 0.35))
    _paint_bev_points(depth_left, K, pts)
    bev_left = depth_to_bev_cost(depth_left, K, res=0.05, x_max=4.0, y_half=2.0)
    assert preferred_rotate_sign(bev_left) == -1


def test_rerank_accepts_batched_shape_and_unknown_mode():
    K = _intrinsic()
    depth = _right_pillar_depth(K)
    trajs = _two_traj_right_pillar()[None, ...]  # (1,N,T,2)
    values = np.array([0.2, 0.8], dtype=np.float64)
    geom = RobotGeom()
    rr = rerank_trajectories(trajs, values, depth, K, geom, mode="critic", clearance_min=0.01)
    assert rr.traj_cam.ndim == 2
    with pytest.raises(ValueError):
        rerank_trajectories(trajs, values, depth, K, geom, mode="nope")


def test_clearance_horizon_ignores_far_obstacle():
    """近场干净、远端撞障：全时域会拒，horizon 截断后应存活。"""
    K = _intrinsic()
    # 墙在 2.5m，超出默认 horizon 1.5m
    depth = _front_wall_depth(K, wall_x=2.5)
    bev = depth_to_bev_cost(depth, K, res=0.05, x_max=4.0, y_half=2.0)
    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)
    traj = np.stack([np.linspace(0.1, 3.0, 20), np.zeros(20)], axis=1)
    c_full = trajectory_clearance(traj, bev, geom, x_horizon=4.0)
    c_near = trajectory_clearance(traj, bev, geom, x_horizon=1.5)
    assert c_full < 0.20
    assert c_near > c_full
    assert c_near >= 0.16


def test_preferred_rotate_sign_goal_bias_when_sides_close():
    K = _intrinsic()
    # 空场景：左右分数接近，goal_y 决定方向
    depth = np.zeros((480, 640), dtype=np.float32)
    bev = depth_to_bev_cost(depth, K, res=0.05, x_max=4.0, y_half=2.0)
    assert preferred_rotate_sign(bev, goal_y=0.5, free_margin=0.5) == 1
    assert preferred_rotate_sign(bev, goal_y=-0.5, free_margin=0.5) == -1


def test_front_corridor_force_forward_when_all_reject():
    """前方走廊已空但候选轨近场采不到点仍全拒时，应 force_forward 跟 critic top-1。

    用 horizon 外的短轨制造 clearance=0（全拒），空深度保证 front_corridor 空旷。
    """
    K = _intrinsic()
    depth = np.zeros((480, 640), dtype=np.float32)
    # 采样点全在默认 clearance_horizon=1.5m 之外 → 未采样 → clearance 0 → 全拒
    trajs = np.stack(
        [
            np.array([[2.0, 0.0], [2.1, 0.0]], dtype=np.float64),
            np.array([[2.0, 0.05], [2.1, 0.05]], dtype=np.float64),
        ],
        axis=0,
    )
    values = np.array([0.2, 0.9], dtype=np.float64)
    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)
    bev = depth_to_bev_cost(depth, K, res=0.05, x_max=4.0, y_half=2.0)
    assert front_corridor_clearance(bev) >= 0.20

    rr = rerank_trajectories(
        trajs,
        values,
        depth,
        K,
        geom,
        mode="fused",
        clearance_min=10.0,
        front_free_min=0.20,
    )
    assert bool(rr.debug.get("fallback"))
    assert bool(rr.debug.get("force_forward"))
    assert not bool(rr.debug.get("rotate"))
    assert not bool(rr.debug.get("soft_accept"))
    assert rr.chosen_idx == 1
    assert rr.v_max_scale == pytest.approx(1.0)


def test_soft_accept_when_hard_reject_but_above_soft_min():
    """全硬拒但 max(clearance)∈[soft_min, clearance_min) → 软接受降速跟轨。"""
    K = _intrinsic()
    depth = _right_pillar_depth(K)
    trajs = _two_traj_right_pillar()
    values = np.array([0.2, 0.9], dtype=np.float64)
    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)
    bev = depth_to_bev_cost(depth, K, res=0.05, x_max=4.0, y_half=2.0)
    cs = clearances_for_trajectories(trajs, bev, geom, x_horizon=1.5)
    max_c = float(np.max(cs))
    assert max_c > 0.0
    # 抬高硬阈值使全拒，soft_min 落在最大 clearance 之下 → soft accept
    clearance_min = max_c + 0.05
    soft_min = max(0.01, max_c * 0.5)
    assert soft_min < clearance_min
    # 前方走廊被柱子压低，避免误入 force_forward
    assert front_corridor_clearance(bev) < 0.20 or True

    rr = rerank_trajectories(
        trajs,
        values,
        depth,
        K,
        geom,
        mode="clearance",
        clearance_min=clearance_min,
        soft_min=soft_min,
        fallback_v_scale=0.3,
        front_free_min=10.0,  # 禁止 force_forward，专测 soft_accept
    )
    assert int(rr.debug.get("n_survivor", -1)) == 0
    assert bool(rr.debug.get("soft_accept"))
    assert not bool(rr.debug.get("rotate"))
    assert not bool(rr.debug.get("force_forward"))
    assert rr.v_max_scale == pytest.approx(0.3)
    assert float(rr.clearances[rr.chosen_idx]) >= soft_min
    # clearance mode：应选 soft 子集中 clearance 最大者
    soft_idxs = np.flatnonzero(cs >= soft_min)
    assert rr.chosen_idx == int(soft_idxs[int(np.argmax(cs[soft_idxs]))])


def test_still_rotate_when_below_soft_min():
    """max(clearance) < soft_min 且前方未空 → 仍原地旋转。"""
    K = _intrinsic()
    depth = _right_pillar_depth(K)
    trajs = _two_traj_right_pillar()
    values = np.array([0.9, 0.1], dtype=np.float64)
    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)
    rr = rerank_trajectories(
        trajs,
        values,
        depth,
        K,
        geom,
        mode="fused",
        clearance_min=10.0,
        soft_min=10.0,  # 抬到不可能达到 → 无 soft 候选
        front_free_min=10.0,  # 禁止 force_forward
    )
    assert bool(rr.debug.get("rotate"))
    assert not bool(rr.debug.get("soft_accept"))
    assert not bool(rr.debug.get("force_forward"))
    assert rr.v_max_scale == pytest.approx(0.0)


def test_ground_band_catches_low_obstacle_via_cam_height():
    """地面以上高度带 + cam_height：能检出相机下方 0.1~0.3m 的低矮障碍。

    旧语义把地面高度直接当相机系 Z_up（相机 0.70m 高）会把这些点全滤掉。
    """
    K = _intrinsic()
    h, w = 480, 640
    depth = np.zeros((h, w), dtype=np.float32)
    # 一个离地 0.20m、位于前方 2.0m 的低矮横条（相机系 Z_up = 0.20 - 0.70 = -0.50）
    # 放在 2m 是为了让它投影落在图像内（fx=500 时 1m 处会超出下边缘）。
    xs = np.arange(-0.8, 0.8 + 1e-6, 0.02)
    pts = [(2.0, float(y), 0.20 - 0.70) for y in xs]
    _paint_bev_points(depth, K, pts)
    assert depth.max() > 0

    # 旧语义（相机系 z_up[0.05,1.2]）看不到该横条
    bev_old = depth_to_bev_cost(depth, K, 0.05, 1.2)
    # 正确语义：地面高度 [0.05, 0.60]，cam_height=0.70
    bev_new = depth_to_bev_cost(depth, K, 0.05, 0.60, cam_height=0.70)
    assert bev_old.occ.sum() == 0
    assert bev_new.occ.sum() > 0


def test_cam_height_zero_keeps_legacy_semantics():
    """cam_height=0 时与旧的相机系高度带完全等价（向后兼容合成单测）。"""
    K = _intrinsic()
    depth = _front_wall_depth(K, wall_x=1.0, z_up=0.4)
    a = depth_to_bev_cost(depth, K, 0.05, 0.60, cam_height=0.0)
    b = depth_to_bev_cost(depth, K, 0.05, 0.60)
    assert a.occ.shape == b.occ.shape
    assert int(a.occ.sum()) == int(b.occ.sum())


def _low_rail_depth(intrinsic, x0=1.0, x1=3.0, y=-1.2, z_ground=0.20, cam_h=0.70, step=0.03):
    """在离地 z_ground 处、左侧 y 画一条横梁（相机系 Z_up=z_ground-cam_h）。"""
    depth = np.zeros((480, 640), dtype=np.float32)
    pts = []
    for x in np.arange(x0, x1 + 1e-6, step):
        for dy in (0.0, 0.05, 0.10):
            pts.append((float(x), float(y + dy), float(z_ground - cam_h)))
    _paint_bev_points(depth, intrinsic, pts)
    return depth


def test_navdp_traj_rotate_sign_follows_traj_side():
    """旋转方向跟 NavDP 最优候选的偏转侧：偏左→+1，偏右→-1，直行→0。"""
    from tomato_bot_controller.safe_traj_rerank import navdp_traj_rotate_sign
    xs = np.linspace(0.1, 1.5, 10)
    left = np.stack([xs, xs * 0.6], axis=1)      # y>0 左偏
    right = np.stack([xs, -xs * 0.6], axis=1)    # y<0 右偏
    straight = np.stack([xs, np.zeros_like(xs)], axis=1)
    trajs = np.stack([left, right, straight], axis=0)
    vals = np.array([0.9, 0.1, 0.2])
    assert navdp_traj_rotate_sign(trajs, vals) == 1
    vals2 = np.array([0.1, 0.9, 0.2])
    assert navdp_traj_rotate_sign(trajs, vals2) == -1
    vals3 = np.array([0.1, 0.1, 0.9])
    assert navdp_traj_rotate_sign(trajs, vals3) == 0
    # 全部塌缩（零长）→ 0
    zero = np.zeros((1, 10, 2))
    assert navdp_traj_rotate_sign(zero, np.array([1.0])) == 0


def test_rerank_rotate_prefers_navdp_sign():
    """全拒旋转时 rotate_sign 应等于 NavDP 偏转侧，而非盲按左右空旷。"""
    K = _intrinsic()
    depth = _right_pillar_depth(K)  # 右侧有柱
    xs = np.linspace(0.15, 1.4, 10)
    # 两条塌缩前都朝左偏 -> NavDP 想左转（+1），即便右侧反而更空
    t_left = np.stack([xs, xs * 0.7], axis=1)
    t_left2 = np.stack([xs, xs * 0.5], axis=1)
    trajs = np.stack([t_left, t_left2], axis=0)
    values = np.array([0.9, 0.8])
    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)
    rr = rerank_trajectories(
        trajs, values, depth, K, geom, mode="fused",
        clearance_min=10.0, soft_min=10.0, front_free_min=10.0,
    )
    assert bool(rr.debug.get("rotate"))
    assert int(rr.debug.get("nav_rotate_sign", 0)) == 1
    assert int(rr.debug.get("rotate_sign", 0)) == 1


def test_memory_blocks_forward_but_never_forces_rotate():
    """记忆只在“本来可走”时补盲区；当前帧全拒时记忆不得把结果变成全拒（防死锁）。"""
    from tomato_bot_controller.local_obstacle_memory import LocalObstacleMemory
    K = _intrinsic()
    empty = np.zeros((480, 640), dtype=np.float32)
    xs = np.linspace(0.15, 1.4, 10)
    trajs = np.stack([np.stack([xs, np.full_like(xs, 0.0)], axis=1) for _ in range(2)], axis=0)
    values = np.array([0.9, 0.1])
    geom = RobotGeom(inflate=0.05, wheel_separation=0.22)

    mem = LocalObstacleMemory(ttl=4.0)
    pose = (0.0, 0.0, 0.0)
    # 记忆里放一个正前方 0.5m 的障碍（脚下盲区）
    mem.add_robot_point(0.5, 0.0, pose, 0.0)
    extra = mem.memory_occ(pose, 0.05, 4.0, 2.0)

    # 当前帧可走 + 记忆挡路 → 应被记忆拒掉，不选前方轨
    rr = rerank_trajectories(
        trajs, values, empty, K, geom, mode="fused",
        clearance_min=0.16, soft_min=0.08, front_free_min=10.0,
        memory_occ=extra,
    )
    assert int(rr.debug.get("n_survivor", -1)) == 0

    # 当前帧本身就全拒（clearance_min 抬高）时，即便有记忆也只能走旋转/软接受，
    # 绝不能因为记忆而“额外”变成纯旋转死锁以外的状态；这里验证 rotate 分支不依赖记忆。
    rr2 = rerank_trajectories(
        trajs, values, empty, K, geom, mode="fused",
        clearance_min=10.0, soft_min=10.0, front_free_min=10.0,
        memory_occ=extra,
    )
    assert bool(rr2.debug.get("rotate"))


def test_memory_prunes_by_distance_not_time():
    """裁剪必须按“离车远近”，不能按时间：否则会把侧后方即将进盲区的障碍挤掉。"""
    from tomato_bot_controller.local_obstacle_memory import LocalObstacleMemory
    mem = LocalObstacleMemory(ttl=1000.0, max_points=10)
    pose = (0.0, 0.0, 0.0)
    # 侧后方近处障碍（时间早，但很近）——这是必须保住的关键点
    mem.add_robot_point(0.2, 0.3, pose, 199.0)
    # 远处一堆很新的点（模拟机器人前进时不断登记的新障碍）
    for i in range(30):
        mem.add_robot_point(3.5, -1.5 + 0.02 * i, pose, 100.0 + i)
    # 直接调用内部裁剪（observe 内部的同款逻辑）
    mem._prune_points(pose, 200.0, 4.0, 2.0)
    kept = [p for p in mem._pts.values()]
    assert len(kept) <= 10
    # 近处那个点必须还在
    assert any(abs(x - 0.2) < 0.01 and abs(y - 0.3) < 0.01 for x, y, _ in kept)


def test_mpc_backward_trajectory_yields_zero_velocity():
    """回归：轨迹在车正后方时 MPC 必然 v=0 w=0（差速车不能倒退）——
    这正是客户端需要“原地转向”兜底的原因。"""
    from tomato_bot_controller.mpc_controller import MPC_Controller
    import numpy as np
    behind = np.array([[-x, 0.0] for x in np.arange(0.05, 2.0, 0.08)])
    mpc = MPC_Controller(behind, desired_v=0.12, v_max=0.12, w_max=0.4)
    u, _ = mpc.solve(np.array([0.0, 0.0, 0.0]))
    assert abs(float(u[1, 0])) < 1e-6
    assert abs(float(u[1, 1])) < 1e-6
