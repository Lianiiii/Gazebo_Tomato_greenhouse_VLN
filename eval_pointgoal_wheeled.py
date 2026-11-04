#!/usr/bin/env python3
# 中文说明：Agri PointGoal 一键评测脚本（Gazebo Classic + TomatoBot）。
# 接口对齐 NavDP/InternVLA-N1 的 eval_pointgoal_wheeled.py：
#   --scene_dir / --scene_index / --num_episodes / --speed / --port / --stop_threshold
# 场景资产：assets/agri_scenes/<scene>/<difficulty>/pointgoal_start_goal_pairs.npy
#   列定义与 N1 相同：(N,5) = [start_x, start_y, goal_x, goal_y, init_yaw]
# 复位：/gazebo/set_entity_state 瞬移到起点；因 diff-drive /odom 不随瞬移清零，
#       用「世界系相对 goal → 当前 odom」补偿，保证客户端仍吃 odom 系目标。
# 控制：轨迹与 MPC 状态均用 camera 水平位姿（对齐手测客户端）；规划异步，控制续发上一拍。
# 失败：世界位姿卡住 + 前方 depth 贴障 → collision/stuck（不加 Gazebo contact）。
# 指标：success / SPL / distance，写入 results/.../metric.csv
#
# ROS 接口：
#   订阅 /camera/image_raw, /camera/depth/image_raw, /camera/camera_info, /odom
#   发布 /cmd_vel (geometry_msgs/Twist)
#   服务 /gazebo/set_entity_state, /gazebo/get_entity_state (gazebo_msgs)
# HTTP：
#   POST localhost:{port}/navigator_reset
#   POST localhost:{port}/pointgoal_step

from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import message_filters
import numpy as np
import requests
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


# ---------------------------------------------------------------------------
# CLI：刻意贴近 N1 eval_pointgoal_wheeled.py
# ---------------------------------------------------------------------------
parser = argparse.ArgumentParser(
    description='Agri PointGoal eval (Gazebo) — CLI aligned with NavDP eval_pointgoal_wheeled.py'
)
parser.add_argument(
    '--scene_dir',
    type=str,
    default='./assets/agri_scenes/single_tomato',
    help='场景类别目录（其下为 easy/middle/high），或直接指向含 npy 的难度目录',
)
parser.add_argument(
    '--scene_index',
    type=int,
    default=0,
    help='当 scene_dir 是类别目录时，取排序后子目录的下标（与 N1 一致）',
)
parser.add_argument('--num_episodes', type=int, default=-1, help='评测集数；-1=跑完该 npy 全部')
parser.add_argument('--speed', type=float, default=0.5, help='MPC 期望/最大线速度')
parser.add_argument('--port', type=int, default=8888, help='NavDP server 端口')
parser.add_argument('--stop_threshold', type=float, default=-3.0, help='传给 navigator_reset')
parser.add_argument(
    '--arrive_dist',
    type=float,
    default=1.0,
    help='成功距离阈值(m)；论文/SR 建议 1.0，手测客户端默认曾是 0.3',
)
parser.add_argument('--max_steps', type=int, default=2000, help='单集最大控制步（约 10Hz）')
parser.add_argument('--stuck_timeout', type=float, default=15.0, help='近零速持续秒数判 stuck（兼容保留；主判定改用位姿卡住）')
parser.add_argument('--pose_stuck_dist', type=float, default=0.05, help='世界位姿卡住位移阈值(m)')
parser.add_argument('--pose_stuck_time', type=float, default=8.0, help='世界位姿卡住持续时间(s)')
parser.add_argument('--near_obstacle_dist', type=float, default=0.35, help='前方贴障判定距离(m)')
parser.add_argument('--http_timeout', type=float, default=30.0, help='单次 NavDP HTTP 请求超时(s)')
parser.add_argument('--plan_timeout', type=float, default=60.0, help='连续无有效规划超过该秒数判 plan_timeout')
parser.add_argument('--entity', type=str, default='tomato_bot', help='Gazebo 实体名')
parser.add_argument('--spawn_z', type=float, default=0.25, help='复位高度(m)')
parser.add_argument(
    '--navdp_root',
    type=str,
    default='/home/ylubt2204/agri_navdp/NavDP',
    help='NavDP 仓库根目录（导入 utils_tasks.client_utils）',
)
parser.add_argument(
    '--save_dir',
    type=str,
    default='',
    help='指标输出目录；空则 ./results/agri_pointgoal/<algo>_<safe_mode>/<scene_id>/',
)
parser.add_argument(
    '--safe_mode',
    type=str,
    default='raw',
    choices=['raw', 'critic', 'clearance', 'fused'],
    help='测评模式：raw=原始NavDP；critic/clearance/fused=客户端C1安全重排',
)
parser.add_argument('--rgb_topic', type=str, default='/camera/image_raw')
parser.add_argument('--depth_topic', type=str, default='/camera/depth/image_raw')
parser.add_argument('--camera_info_topic', type=str, default='/camera/camera_info')
parser.add_argument('--episode_start', type=int, default=0, help='从第 k 条 episode 开始（0-based）')
parser.add_argument(
    '--rear_turn_enable',
    action=argparse.BooleanOptionalAction,
    default=True,
    help='身后/大偏角目标先原地旋转再调 NavDP（对齐手测客户端）',
)
parser.add_argument('--rear_turn_bearing', type=float, default=1.2, help='rear_turn 触发方位角阈值(rad)')
parser.add_argument('--rear_turn_w', type=float, default=0.8, help='rear_turn 角速度')
parser.add_argument(
    '--no_server_video',
    action='store_true',
    help='评测时关闭 NavDP server 自动回放视频（server 默认仍开启）',
)
args_cli = parser.parse_args()


# ---------------------------------------------------------------------------
# 路径 / 资产解析（对齐 N1 find_usd_path 习惯）
# ---------------------------------------------------------------------------
def find_pointgoal_npy(scene_path: Path) -> Path:
    """在场景目录下找 pointgoal*.npy；优先精确名 pointgoal_start_goal_pairs.npy。"""
    exact = scene_path / 'pointgoal_start_goal_pairs.npy'
    if exact.is_file():
        return exact
    cands = sorted(scene_path.glob('*pointgoal*.npy'))
    if not cands:
        raise FileNotFoundError(f'未找到 pointgoal npy: {scene_path}')
    return cands[0]


def resolve_scene_path(scene_dir: str, scene_index: int) -> Path:
    """
    - 若 scene_dir 下直接有 pointgoal npy → 当作场景实例目录
    - 否则按 N1：取排序后子目录[scene_index]
    """
    root = Path(scene_dir).expanduser().resolve()
    if not root.is_dir():
        raise FileNotFoundError(f'scene_dir 不存在: {root}')
    try:
        find_pointgoal_npy(root)
        return root
    except FileNotFoundError:
        pass
    subdirs = sorted([p for p in root.iterdir() if p.is_dir()])
    if not subdirs:
        raise FileNotFoundError(f'scene_dir 下无子目录也无 npy: {root}')
    if scene_index < 0 or scene_index >= len(subdirs):
        raise IndexError(
            f'scene_index={scene_index} 越界，可选 0..{len(subdirs)-1}: '
            + ', '.join(p.name for p in subdirs)
        )
    scene_path = subdirs[scene_index]
    find_pointgoal_npy(scene_path)  # 校验
    return scene_path


def write_metrics(metrics, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)) or '.', exist_ok=True)
    with open(path, mode='w', newline='', encoding='utf-8') as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(metrics[0].keys()))
        writer.writeheader()
        writer.writerows(metrics)


def quat_to_yaw(qx, qy, qz, qw) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quat(yaw: float):
    """返回 geometry_msgs 可用的 (x,y,z,w)。"""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def world_goal_to_robot(goal_x, goal_y, robot_x, robot_y, robot_yaw):
    dx = goal_x - robot_x
    dy = goal_y - robot_y
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    rel_x = c * dx + s * dy
    rel_y = -s * dx + c * dy
    return np.array([rel_x, rel_y], dtype=np.float64)


def robot_to_world(rel_x, rel_y, robot_x, robot_y, robot_yaw):
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    return robot_x + c * rel_x - s * rel_y, robot_y + s * rel_x + c * rel_y


def goal_bearing_robot(rel_goal):
    """机器人系目标方位角 atan2(y,x)，前方为 0，左正右负。"""
    return math.atan2(float(rel_goal[1]), float(rel_goal[0]))


def is_rear_goal(rel_goal, bearing_thr):
    """身后/大偏角：x<=0 或 |bearing| > thr。"""
    x = float(rel_goal[0])
    bearing = abs(goal_bearing_robot(rel_goal))
    return (x <= 0.0) or (bearing > float(bearing_thr))


def intrinsic_from_fov(width=640, height=480, hfov=1.3962634):
    fx = width / (2.0 * math.tan(hfov / 2.0))
    return np.array([[fx, 0.0, width / 2.0], [0.0, fx, height / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def camera_pose_from_base(base_x, base_y, base_yaw, cam_dx=0.12, cam_dy=0.0):
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    return base_x + c * cam_dx - s * cam_dy, base_y + s * cam_dx + c * cam_dy, base_yaw


def transform_traj_camera_to_world(traj_camera, cam_x, cam_y, cam_yaw):
    c, s = math.cos(cam_yaw), math.sin(cam_yaw)
    rot = np.array([[c, -s], [s, c]], dtype=np.float64)
    pts = []
    for p in traj_camera:
        local = np.array([float(p[0]), float(p[1])], dtype=np.float64)
        pts.append(rot @ local + np.array([cam_x, cam_y], dtype=np.float64))
    return np.asarray(pts, dtype=np.float64)


def front_near_obstacle(depth, near_dist=0.35, roi_frac=(0.35, 0.75, 0.30, 0.70), min_ratio=0.02):
    """用前方 ROI 近距像素比例粗判贴障；depth 单位米，0/无效忽略。"""
    if depth is None:
        return False
    d = np.asarray(depth, dtype=np.float32)
    if d.ndim == 3:
        d = d[:, :, 0]
    if d.size == 0:
        return False
    h, w = d.shape[:2]
    r0, r1, c0, c1 = roi_frac
    y0, y1 = int(h * r0), int(h * r1)
    x0, x1 = int(w * c0), int(w * c1)
    roi = d[y0:y1, x0:x1]
    valid = np.isfinite(roi) & (roi > 0.05) & (roi < 10.0)
    if not np.any(valid):
        return False
    near = valid & (roi < float(near_dist))
    return float(np.count_nonzero(near)) >= float(min_ratio) * float(np.count_nonzero(valid))


# ---------------------------------------------------------------------------
# 评测节点
# ---------------------------------------------------------------------------
class AgriPointGoalEval(Node):
    def __init__(self, pairs: np.ndarray, scene_id: str):
        super().__init__('agri_pointgoal_eval')
        self.bridge = CvBridge()
        self.pairs = np.asarray(pairs, dtype=np.float64)
        self.scene_id = scene_id
        self.entity = args_cli.entity
        self.arrive_dist = float(args_cli.arrive_dist)
        self.speed = float(args_cli.speed)
        self.port = int(args_cli.port)
        self.max_steps = int(args_cli.max_steps)
        self.stuck_timeout = float(args_cli.stuck_timeout)
        self.pose_stuck_dist = float(args_cli.pose_stuck_dist)
        self.pose_stuck_time = float(args_cli.pose_stuck_time)
        self.near_obstacle_dist = float(args_cli.near_obstacle_dist)
        self.spawn_z = float(args_cli.spawn_z)
        self.safe_mode = str(args_cli.safe_mode)
        self.http_timeout = float(args_cli.http_timeout)
        self.plan_timeout = float(args_cli.plan_timeout)
        self.rear_turn_enable = bool(args_cli.rear_turn_enable)
        self.rear_turn_bearing = float(args_cli.rear_turn_bearing)
        self.rear_turn_w = float(args_cli.rear_turn_w)
        self.save_fps_video = not bool(args_cli.no_server_video)

        navdp_root = os.path.expanduser(args_cli.navdp_root)
        if navdp_root not in sys.path:
            sys.path.insert(0, navdp_root)
        from utils_tasks.client_utils import navigator_reset, pointgoal_step

        self._navigator_reset = navigator_reset
        self._pointgoal_step = pointgoal_step

        # 可选 C1
        from tomato_bot_controller.mpc_controller import MPC_Controller
        from tomato_bot_controller.robot_geometry import RobotGeom
        from tomato_bot_controller.safe_traj_rerank import rerank_trajectories

        self.MPC_Controller = MPC_Controller
        self.rerank_trajectories = rerank_trajectories
        self._robot_geom = RobotGeom.from_defaults(
            base_x=0.32, base_y=0.18, wheel_separation=0.22, inflate=0.05,
            camera_offset_xyz=(0.12, 0.0, 0.64),
        )

        self._lock = threading.Lock()
        self.latest_rgb = None
        self.latest_depth = None
        self.pose = None  # odom (x,y,yaw)
        self.intrinsic = None
        self._server_ready = False
        self.mpc = None
        self._last_cmd = Twist()
        self._has_cmd = False
        self._override_cmd = None
        self._rotate_sticky = False
        self._rotate_sign = 1
        self._rear_turn_active = False
        self._plan_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='agri_plan')
        self._plan_future = None
        self._plan_result = None
        self._plan_error = None
        self._planning = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(CameraInfo, args_cli.camera_info_topic, self._info_cb, 10)
        rgb_sub = message_filters.Subscriber(self, Image, args_cli.rgb_topic)
        depth_sub = message_filters.Subscriber(self, Image, args_cli.depth_topic)
        sync = message_filters.ApproximateTimeSynchronizer([rgb_sub, depth_sub], 10, 0.1)
        sync.registerCallback(self._image_cb)

        self.set_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.get_cli = self.create_client(GetEntityState, '/gazebo/get_entity_state')

        self.get_logger().info(
            f'Agri eval: scene={scene_id}, episodes={len(self.pairs)}, '
            f'arrive={self.arrive_dist}, safe_mode={self.safe_mode}, port={self.port}, '
            f'rear_turn={self.rear_turn_enable}, server_video={self.save_fps_video}'
        )

    def _odom_cb(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        with self._lock:
            self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _info_cb(self, msg: CameraInfo):
        if self.intrinsic is None:
            self.intrinsic = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.get_logger().info(f'camera_info fx={self.intrinsic[0, 0]:.1f}')

    def _image_cb(self, rgb_msg: Image, depth_msg: Image):
        try:
            rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='rgb8')
            if depth_msg.encoding in ('32FC1', '32FC'):
                depth = np.asarray(self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='32FC1'), dtype=np.float32)
            elif depth_msg.encoding in ('16UC1', 'mono16'):
                depth = np.asarray(self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='16UC1'), dtype=np.float32) / 1000.0
            else:
                depth = np.asarray(self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough'), dtype=np.float32)
                if depth_msg.encoding.lower().startswith('16'):
                    depth = depth / 1000.0
            depth = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
            depth = np.clip(depth, 0.0, 10.0)
            with self._lock:
                self.latest_rgb = rgb
                self.latest_depth = depth
        except Exception as exc:
            self.get_logger().error(f'图像转换失败: {exc}')

    def _publish_stop(self):
        # Ctrl+C / shutdown 后 context 可能已失效，避免二次异常掩盖主因
        stop = Twist()
        try:
            if rclpy.ok():
                self.cmd_pub.publish(stop)
        except Exception:
            pass
        with self._lock:
            self.mpc = None
            self._override_cmd = None
            self._last_cmd = stop
            self._has_cmd = False
        self._rotate_sticky = False
        self._rear_turn_active = False

    def _publish_cmd(self, twist: Twist):
        with self._lock:
            self._last_cmd = twist
            self._has_cmd = True
        try:
            if rclpy.ok():
                self.cmd_pub.publish(twist)
        except Exception:
            pass

    def _wait_services(self, timeout=30.0):
        t0 = time.time()
        while rclpy.ok():
            ok_set = self.set_cli.wait_for_service(timeout_sec=1.0)
            ok_get = self.get_cli.wait_for_service(timeout_sec=0.1)
            if ok_set and ok_get:
                return
            if time.time() - t0 > timeout:
                raise TimeoutError('等待 /gazebo/set_entity_state 或 get_entity_state 超时；请先启动仿真')
            self.get_logger().warn('等待 Gazebo state 服务...')

    def _clear_obs(self):
        """清空上一集残留的观测，避免复位后拿旧帧/旧 odom 误判为就绪。"""
        with self._lock:
            self.latest_rgb = None
            self.latest_depth = None
            self.pose = None

    def _cancel_plan(self):
        fut = self._plan_future
        self._plan_future = None
        self._plan_result = None
        self._plan_error = None
        self._planning = False
        if fut is not None and not fut.done():
            fut.cancel()

    def destroy_node(self):
        self._cancel_plan()
        try:
            self._plan_executor.shutdown(wait=False, cancel_futures=True)
        except TypeError:
            self._plan_executor.shutdown(wait=False)
        except Exception:
            pass
        super().destroy_node()

    def _wait_obs(self, timeout=60.0):
        """等待 /odom 与同步后的 RGB-D。必须 spin，否则订阅回调不会触发。"""
        t0 = time.time()
        last_log = 0.0
        while rclpy.ok():
            # 主线程无后台 executor，这里必须主动处理回调
            rclpy.spin_once(self, timeout_sec=0.05)
            with self._lock:
                has_pose = self.pose is not None
                has_rgb = self.latest_rgb is not None
                has_depth = self.latest_depth is not None
                ready = has_pose and has_rgb and has_depth
            if ready:
                if self.intrinsic is None:
                    self.intrinsic = intrinsic_from_fov()
                    self.get_logger().warn('未收到 camera_info，使用 FOV 推算内参')
                return
            now = time.time()
            if now - t0 > timeout:
                raise TimeoutError(
                    f'等待 /odom 或 RGB-D 超时 '
                    f'(odom={has_pose}, rgb={has_rgb}, depth={has_depth}); '
                    f'请确认仿真已开，且话题 {args_cli.rgb_topic} / {args_cli.depth_topic} / /odom 有数据'
                )
            if now - last_log >= 5.0:
                last_log = now
                self.get_logger().warn(
                    f'等待观测中... odom={has_pose}, rgb={has_rgb}, depth={has_depth}'
                )

    def get_world_pose(self):
        req = GetEntityState.Request()
        req.name = self.entity
        req.reference_frame = 'world'
        fut = self.get_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if res is None or not res.success:
            raise RuntimeError(f'GetEntityState 失败: {None if res is None else res.status_message}')
        p = res.state.pose.position
        q = res.state.pose.orientation
        return p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w)

    def set_world_pose(self, x, y, yaw, z=None):
        if z is None:
            z = self.spawn_z
        qx, qy, qz, qw = yaw_to_quat(yaw)
        state = EntityState()
        state.name = self.entity
        state.reference_frame = 'world'
        state.pose.position.x = float(x)
        state.pose.position.y = float(y)
        state.pose.position.z = float(z)
        state.pose.orientation.x = qx
        state.pose.orientation.y = qy
        state.pose.orientation.z = qz
        state.pose.orientation.w = qw
        # twist 全 0：刹住
        state.twist = Twist()
        req = SetEntityState.Request()
        req.state = state
        fut = self.set_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if res is None or not res.success:
            raise RuntimeError('SetEntityState 失败')

    def ensure_server(self):
        reset_kwargs = dict(
            stop_threshold=args_cli.stop_threshold,
            batch_size=1,
            port=self.port,
            timeout=self.http_timeout,
            save_fps_video=self.save_fps_video,
        )
        if self._server_ready:
            # 每集仍 reset 一次，清 NavDP 内部状态
            self._navigator_reset(self.intrinsic, **reset_kwargs)
            return
        algo = self._navigator_reset(self.intrinsic, **reset_kwargs)
        self._server_ready = True
        self.algo_name = str(algo)
        self.get_logger().info(f'NavDP reset ok, algo={algo}, server_video={self.save_fps_video}')

    def compensated_goal_odom(self, start_xy_yaw, goal_xy):
        """世界系 start/goal → 当前 odom 系下的 goal。"""
        sx, sy, syaw = start_xy_yaw
        gx, gy = goal_xy
        rel = world_goal_to_robot(gx, gy, sx, sy, syaw)
        with self._lock:
            ox, oy, oyaw = self.pose
        return robot_to_world(rel[0], rel[1], ox, oy, oyaw)

    def reset_episode(self, pair):
        sx, sy, gx, gy, yaw = [float(v) for v in pair]
        self._publish_stop()
        self._cancel_plan()
        self._clear_obs()
        # 连续写两次，减轻瞬移后弹跳
        for _ in range(2):
            self.set_world_pose(sx, sy, yaw)
            time.sleep(0.15)
        # 等物理与里程计刷新
        time.sleep(0.4)
        self._wait_obs(timeout=10.0)
        wx, wy, wyaw = self.get_world_pose()
        err = math.hypot(wx - sx, wy - sy)
        if err > 0.35:
            self.get_logger().warn(
                f'复位偏差较大: want=({sx:.2f},{sy:.2f}) got=({wx:.2f},{wy:.2f}) err={err:.2f}'
            )
        goal_odom = self.compensated_goal_odom((sx, sy, yaw), (gx, gy))
        euclidean = float(math.hypot(gx - sx, gy - sy))
        self.ensure_server()
        self.mpc = None
        self._override_cmd = None
        self._rotate_sticky = False
        self._rear_turn_active = False
        return {
            'start': (sx, sy, yaw),
            'goal_world': (gx, gy),
            'goal_odom': goal_odom,
            'euclidean': euclidean,
            'world_start': (wx, wy),
        }

    def _one_plan(self, goal_odom):
        with self._lock:
            if self.latest_rgb is None or self.latest_depth is None or self.pose is None:
                return None
            rgb = self.latest_rgb.copy()
            depth = self.latest_depth.copy()
            ox, oy, oyaw = self.pose
        rel = world_goal_to_robot(goal_odom[0], goal_odom[1], ox, oy, oyaw)
        dist = float(np.linalg.norm(rel))
        if dist < self.arrive_dist:
            return {'arrived': True, 'dist': dist, 'pose': (ox, oy, oyaw)}

        # 身后 U-turn：先转正再调 NavDP，避免 server 把 goal_x clip 成 >=0
        if self.rear_turn_enable and is_rear_goal(rel, self.rear_turn_bearing):
            if not self._rotate_sticky:
                self._rotate_sticky = True
                self._rotate_sign = 1 if float(rel[1]) >= 0.0 else -1
                self._rear_turn_active = True
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = float(self.rear_turn_w) * float(self._rotate_sign)
            with self._lock:
                self._override_cmd = twist
                self.mpc = None
            return {
                'arrived': False,
                'dist': dist,
                'pose': (ox, oy, oyaw),
                'rear_turn': True,
                'rel': rel,
            }

        if self._rear_turn_active:
            bearing = goal_bearing_robot(rel)
            self.get_logger().info(
                f'rear_turn exit: rel_goal=({rel[0]:.2f},{rel[1]:.2f}) '
                f'bearing={math.degrees(bearing):+.1f}deg → resume NavDP'
            )
            self._rear_turn_active = False
            self._rotate_sticky = False
            with self._lock:
                self._override_cmd = None

        result = self._pointgoal_step(
            rel.reshape(1, 2), rgb[None, ...], depth[None, ...],
            port=self.port, timeout=self.http_timeout,
        )
        traj_cam = np.asarray(result[0])
        all_traj = np.asarray(result[1])
        all_values = np.asarray(result[2]).reshape(-1)
        if all_traj.ndim == 4:
            all_traj = all_traj[0]
        if traj_cam.ndim == 3:
            traj_cam = traj_cam[0]
        chosen = traj_cam
        if self.safe_mode != 'raw' and self.intrinsic is not None and all_traj.size > 0:
            rr = self.rerank_trajectories(
                all_traj, all_values, depth, self.intrinsic, self._robot_geom,
                mode=self.safe_mode, clearance_min=0.16, alpha=0.5, beta=0.5,
                bev_z_min=0.05, bev_z_max=1.2, bev_res=0.05, bev_x_max=4.0, bev_y_half=2.0,
                fallback_v_scale=0.3, fallback_clearance_eps=0.02, clearance_horizon=1.5,
                goal_y=float(rel[1]),
            )
            chosen = np.asarray(all_traj[int(rr.chosen_idx)])
        cam_x, cam_y, cam_yaw = camera_pose_from_base(ox, oy, oyaw)
        traj_world = transform_traj_camera_to_world(chosen, cam_x, cam_y, cam_yaw)
        mpc = self.MPC_Controller(
            traj_world, desired_v=self.speed, v_max=self.speed, w_max=self.speed
        )
        with self._lock:
            self.mpc = mpc
            self._override_cmd = None
        return {'arrived': False, 'dist': dist, 'pose': (ox, oy, oyaw), 'rear_turn': False}

    def _submit_plan(self, goal_odom):
        if self._planning or self._plan_future is not None:
            return
        self._planning = True
        self._plan_error = None

        def _job():
            try:
                return self._one_plan(goal_odom)
            finally:
                self._planning = False

        self._plan_future = self._plan_executor.submit(_job)

    def _poll_plan(self):
        """返回 (plan, exc, harvested)。harvested=True 表示本轮收割到了一次已完成的规划调用。"""
        fut = self._plan_future
        if fut is None or not fut.done():
            return None, None, False
        self._plan_future = None
        try:
            plan = fut.result()
            self._plan_result = plan
            self._plan_error = None
            return plan, None, True
        except Exception as exc:
            self._plan_error = exc
            return None, exc, True

    def _one_control(self):
        with self._lock:
            pose = self.pose
            override = self._override_cmd
            mpc = self.mpc
            last_cmd = self._last_cmd
            has_cmd = self._has_cmd
        if pose is None:
            self._publish_cmd(Twist())
            return 0.0

        if override is not None:
            self._publish_cmd(override)
            return abs(float(override.linear.x))

        ox, oy, oyaw = pose
        if mpc is None:
            if has_cmd:
                self._publish_cmd(last_cmd)
                return abs(float(last_cmd.linear.x))
            self._publish_cmd(Twist())
            return 0.0

        # 与轨迹同一坐标系：camera 水平位姿
        cam_x, cam_y, cam_yaw = camera_pose_from_base(ox, oy, oyaw)
        try:
            opt_u, _ = mpc.solve(np.array([cam_x, cam_y, cam_yaw], dtype=np.float64))
            v, w = float(opt_u[1, 0]), float(opt_u[1, 1])
            twist = Twist()
            twist.linear.x = v
            twist.angular.z = w
            self._publish_cmd(twist)
            return abs(v)
        except Exception:
            if has_cmd:
                self._publish_cmd(last_cmd)
                return abs(float(last_cmd.linear.x))
            self._publish_cmd(Twist())
            return 0.0

    def run_episode(self, ep_idx: int) -> dict:
        pair = self.pairs[ep_idx % len(self.pairs)]
        self.get_logger().info(f'[ep {ep_idx}] 开始复位 → start=({float(pair[0]):.2f},{float(pair[1]):.2f})')
        info = self.reset_episode(pair)
        goal_odom = info['goal_odom']
        euclidean = info['euclidean']
        traj_len = 0.0
        last_xy = None
        status = 'timeout'
        final_dist = euclidean
        plan_every = 0.10
        last_plan_t = 0.0
        plan = None
        last_ok_plan_t = time.time()
        n_plan_err = 0
        pose_stuck_t0 = None
        last_world_xy = None
        last_world_check_t = 0.0

        sx, sy, syaw = info['start']
        self.get_logger().info(
            f'[ep {ep_idx}] start=({sx:.2f},{sy:.2f},yaw={syaw:.2f}) '
            f'goal_w=({info["goal_world"][0]:.2f},{info["goal_world"][1]:.2f}) '
            f'goal_o=({goal_odom[0]:.2f},{goal_odom[1]:.2f}) dist={euclidean:.2f}m'
        )

        for step in range(self.max_steps):
            if not rclpy.ok():
                status = 'abort'
                break
            # 让 executor 处理订阅
            rclpy.spin_once(self, timeout_sec=0.0)
            now = time.time()

            # 收割异步规划结果；规划阻塞时控制环继续发上一拍
            new_plan, plan_exc, harvested = self._poll_plan()
            if harvested:
                if plan_exc is not None:
                    n_plan_err += 1
                    if isinstance(plan_exc, requests.exceptions.Timeout):
                        self.get_logger().error(
                            f'[ep {ep_idx}] planning HTTP 超时(>{self.http_timeout:.0f}s)，累计 {n_plan_err} 次'
                        )
                    elif isinstance(plan_exc, requests.exceptions.RequestException):
                        self.get_logger().error(f'[ep {ep_idx}] planning HTTP 失败: {plan_exc}')
                    else:
                        self.get_logger().error(f'planning 失败: {plan_exc}')
                else:
                    last_ok_plan_t = now
                    if new_plan is not None:
                        plan = new_plan
                        if plan.get('arrived'):
                            status = 'success'
                            final_dist = float(plan['dist'])
                            break
                        final_dist = float(plan['dist'])
                        if plan.get('rear_turn') and (step % 20 == 0):
                            rel = plan.get('rel', [0.0, 0.0])
                            self.get_logger().warn(
                                f'[ep {ep_idx}] rear_turn: rel=({float(rel[0]):.2f},{float(rel[1]):.2f}) '
                                f'w={self.rear_turn_w * self._rotate_sign:.2f}'
                            )

            if (not self._planning) and (now - last_plan_t >= plan_every):
                last_plan_t = now
                self._submit_plan(goal_odom)

            if now - last_ok_plan_t >= self.plan_timeout:
                status = 'plan_timeout'
                self.get_logger().error(
                    f'[ep {ep_idx}] 连续 {now - last_ok_plan_t:.0f}s 无有效规划，结束本集'
                )
                break

            self._one_control()
            with self._lock:
                pose = self.pose
                depth = None if self.latest_depth is None else self.latest_depth.copy()
            if pose is not None:
                if last_xy is not None:
                    traj_len += math.hypot(pose[0] - last_xy[0], pose[1] - last_xy[1])
                last_xy = (pose[0], pose[1])

            # 世界/odom 位姿卡住 + 贴障 → collision/stuck（不依赖 commanded v）
            # 这里用 odom 差分：物理移动会反映到 /odom，且不阻塞控制环
            if pose is not None and now - last_world_check_t >= 0.2:
                last_world_check_t = now
                world_xy = (pose[0], pose[1])
                if last_world_xy is None:
                    last_world_xy = world_xy
                    pose_stuck_t0 = None
                else:
                    moved = math.hypot(world_xy[0] - last_world_xy[0], world_xy[1] - last_world_xy[1])
                    if moved < self.pose_stuck_dist:
                        if pose_stuck_t0 is None:
                            pose_stuck_t0 = now
                        elif now - pose_stuck_t0 >= self.pose_stuck_time:
                            near = front_near_obstacle(depth, near_dist=self.near_obstacle_dist)
                            status = 'collision' if near else 'stuck'
                            self.get_logger().warn(
                                f'[ep {ep_idx}] {status}: 位姿不动>{self.pose_stuck_time:.1f}s '
                                f'delta<{self.pose_stuck_dist:.2f}m near_obs={near}'
                            )
                            break
                    else:
                        pose_stuck_t0 = None
                        last_world_xy = world_xy

            time.sleep(0.02)
        else:
            status = 'timeout'

        self._publish_stop()
        self._cancel_plan()
        success = 1.0 if status == 'success' else 0.0
        spl = float(np.clip(euclidean / max(traj_len, 1e-3), 0.0, 1.0) * success)
        row = {
            'episode': ep_idx,
            'success': success,
            'spl': spl,
            'distance': euclidean,
            'traj_length': traj_len,
            'final_dist': final_dist,
            'status': status,
            'start_x': info['start'][0],
            'start_y': info['start'][1],
            'goal_x': info['goal_world'][0],
            'goal_y': info['goal_world'][1],
            'init_yaw': info['start'][2],
        }
        self.get_logger().info(
            f'[ep {ep_idx}] {status} success={success} spl={spl:.3f} '
            f'traj={traj_len:.2f} final_dist={final_dist:.2f}'
        )
        return row


def main():
    scene_path = resolve_scene_path(args_cli.scene_dir, args_cli.scene_index)
    npy_path = find_pointgoal_npy(scene_path)
    pairs = np.load(npy_path)
    if pairs.ndim != 2 or pairs.shape[1] != 5:
        raise ValueError(f'npy 期望 (N,5)，实际 {pairs.shape}: {npy_path}')

    # scene_id 用于结果路径：single_tomato/easy
    try:
        rel = scene_path.resolve().relative_to(
            Path('/home/ylubt2204/tomato_ws/assets/agri_scenes').resolve()
        )
        scene_id = str(rel).replace('\\', '/')
    except Exception:
        scene_id = f'{scene_path.parent.name}/{scene_path.name}'

    n_total = len(pairs)
    n_eps = n_total if args_cli.num_episodes < 0 else int(args_cli.num_episodes)
    start_k = max(0, int(args_cli.episode_start))

    print(f'[eval] scene_path={scene_path}')
    print(f'[eval] npy={npy_path} shape={pairs.shape}')
    print(f'[eval] scene_id={scene_id} episodes={n_eps} start={start_k}')

    rclpy.init()
    node = AgriPointGoalEval(pairs, scene_id=scene_id)
    metrics = []
    try:
        node._wait_services()
        node._wait_obs()
        node.ensure_server()
        algo = getattr(node, 'algo_name', 'navdp')
        save_dir = args_cli.save_dir.strip()
        if not save_dir:
            # 按模式分目录，避免 raw/critic/fused/clearance 互相覆盖
            save_dir = f'./results/agri_pointgoal/{algo}_{node.safe_mode}/{scene_id}/'
        os.makedirs(save_dir, exist_ok=True)
        metric_path = os.path.join(save_dir, 'metric.csv')
        print(f'[eval] safe_mode={node.safe_mode} save_dir={save_dir}')

        for i in range(n_eps):
            ep_idx = start_k + i
            try:
                row = node.run_episode(ep_idx)
            except Exception as exc:
                # 单集异常不终止整轮评测
                node.get_logger().error(f'[ep {ep_idx}] 异常终止: {type(exc).__name__}: {exc}')
                node._publish_stop()
                pair = node.pairs[ep_idx % len(node.pairs)]
                row = {
                    'episode': ep_idx,
                    'success': 0.0,
                    'spl': 0.0,
                    'distance': float(math.hypot(pair[2] - pair[0], pair[3] - pair[1])),
                    'traj_length': float('nan'),
                    'final_dist': float('nan'),
                    'status': f'error:{type(exc).__name__}',
                    'start_x': float(pair[0]),
                    'start_y': float(pair[1]),
                    'goal_x': float(pair[2]),
                    'goal_y': float(pair[3]),
                    'init_yaw': float(pair[4]),
                }
            metrics.append(row)
            write_metrics(metrics, metric_path)
            # 集间刹停
            node._publish_stop()
            time.sleep(0.5)

        succ = float(np.mean([m['success'] for m in metrics])) if metrics else 0.0
        spl = float(np.mean([m['spl'] for m in metrics])) if metrics else 0.0
        print(f'[eval] done. N={len(metrics)} SR={succ:.3f} SPL={spl:.3f}')
        print(f'[eval] metric: {metric_path}')
    finally:
        node._publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
