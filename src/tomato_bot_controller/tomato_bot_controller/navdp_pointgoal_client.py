# 中文说明：NavDP PointGoal ROS2 客户端。
# 从 TomatoBot 取 RGB-D 与里程计，调用 NavDP server 的 /pointgoal_step，
# 再用官方风格 MPC 跟踪返回轨迹，发布差速速度指令。
# Phase2：可选 C1 安全重排（--safe_mode），用客户端 raw depth 对 16 条候选
# 做左右轮迹 clearance 硬拒绝 + soft fuse，替换盲选 top-1。
# Phase2 debug：全拒时粘滞同向旋转（BEV 空旷度 + goal 侧定符号）。
# 连续 >=2 帧 survivor 才解除 sticky；force_forward / soft_accept 立刻走。
# 前进粘滞：连续 N 帧真堵才允许重新原地转，避免 soft 跟轨 ↔ 左旋摇摆。
# 身后 goal：仅 rel_x<=0 触发客户端 U-turn（--rear_turn_enable，默认开）。
# C1 sticky / rear_turn 状态拆开；前方仍堵时禁止 rear_turn 抢方向盘。
# raw/MPC 前进：控制线程求解后直接 publish /cmd_vel，避免主 executor
# 被图像回调堵住时 10Hz timer 发不出速度（旋转路径本就直接 publish）。
#
# ROS 接口：
#   订阅 /camera/image_raw (sensor_msgs/Image)  【兼容别名 /camera/color/image_raw】
#   订阅 /camera/depth/image_raw (sensor_msgs/Image)
#   订阅 /camera/camera_info (sensor_msgs/CameraInfo，可选)
#   订阅 /odom (nav_msgs/Odometry)
#   发布 /cmd_vel (geometry_msgs/Twist)
# HTTP：
#   POST localhost:{port}/navigator_reset
#   POST localhost:{port}/pointgoal_step
#
# --server_backend 选择推理服务端：
#   navdp  （默认）NavDP server，reset 带 stop_threshold，step 只发 RGB-D + 目标
#   xnavdp         X-NavDP policy server，reset 无 stop_threshold，step 额外发
#                  /odom 的 base 位姿（robot_pos + xyzw 四元数）以启用 temporal guidance

import argparse
import csv
import importlib.util
import math
import os
import sys
import threading
import time

import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from tomato_bot_controller.c1_control_state import (
    is_rear_goal,
    should_block_rear_turn,
    update_c1_drive_hold,
    update_c1_sticky,
)
from tomato_bot_controller.local_obstacle_memory import LocalObstacleMemory
from tomato_bot_controller.mpc_controller import MPC_Controller
from tomato_bot_controller.robot_geometry import RobotGeom
from tomato_bot_controller.safe_traj_rerank import rerank_trajectories


# xacro 中 camera_link 相对 base_link 的固定外参（米）
CAMERA_OFFSET_X = 0.12
CAMERA_OFFSET_Y = 0.0
# camera_height(0.40) - wheel_radius(0.06) = 0.34；相机调低后同步（原 0.70→0.64）
# 0.40m 对齐 NavDP Dingo 训练相机高度（base_link+0.3 + base 离地 0.1）
CAMERA_OFFSET_Z = 0.34
DEFAULT_HFORD = 1.3962634
DEFAULT_WIDTH = 640
DEFAULT_HEIGHT = 480


def quat_to_yaw(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_to_tilt_deg(qx, qy, qz, qw):
    """机体相对重力方向的倾角（度）。正常行驶应接近 0；翻车后趋近 90+。"""
    # 机体 z 轴在世界系中的 z 分量（旋转矩阵第三行第三列）
    r33 = 1.0 - 2.0 * (qx * qx + qy * qy)
    r33 = max(-1.0, min(1.0, float(r33)))
    return math.degrees(math.acos(r33))


def yaw_to_rot2d(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]], dtype=np.float64)


def world_goal_to_robot(goal_x, goal_y, robot_x, robot_y, robot_yaw):
    dx = goal_x - robot_x
    dy = goal_y - robot_y
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    rel_x = c * dx + s * dy
    rel_y = -s * dx + c * dy
    return np.array([rel_x, rel_y], dtype=np.float64)


def goal_bearing_robot(rel_goal):
    """机器人系目标方位角 atan2(y,x)，前方为 0，左正右负。"""
    return math.atan2(float(rel_goal[1]), float(rel_goal[0]))


def intrinsic_from_fov(width=DEFAULT_WIDTH, height=DEFAULT_HEIGHT, hfov=DEFAULT_HFORD):
    fx = width / (2.0 * math.tan(hfov / 2.0))
    fy = fx
    cx = width / 2.0
    cy = height / 2.0
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)


def load_xnavdp_client_utils(xnavdp_root):
    """从 X-NavDP 自带的 eval/src/client_utils.py 按路径加载 reset/step 接口。

    该模块不在 ROS 包内，且 reset/step 签名与 NavDP utils_tasks 版本不同
    （reset 无 stop_threshold；step 支持 robot_pos/robot_quat），因此单独加载。
    """
    path = os.path.join(xnavdp_root, 'eval', 'src', 'client_utils.py')
    if not os.path.isfile(path):
        raise RuntimeError(f'未找到 X-NavDP 客户端接口: {path}')
    spec = importlib.util.spec_from_file_location('xnavdp_client_utils', path)
    modules = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(modules)
    return modules.navigator_reset, modules.pointgoal_step


def camera_pose_from_base(base_x, base_y, base_yaw):
    """用 base_link odom + 固定外参近似相机水平位姿。"""
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    cam_x = base_x + c * CAMERA_OFFSET_X - s * CAMERA_OFFSET_Y
    cam_y = base_y + s * CAMERA_OFFSET_X + c * CAMERA_OFFSET_Y
    return cam_x, cam_y, base_yaw


def transform_traj_camera_to_world(traj_camera, cam_x, cam_y, cam_yaw):
    """traj_camera: (N, >=2) 相机系点 -> (N, 2) 世界/odom 系。"""
    rot = yaw_to_rot2d(cam_yaw)
    pts = []
    for p in traj_camera:
        local = np.array([float(p[0]), float(p[1])], dtype=np.float64)
        world = rot @ local + np.array([cam_x, cam_y], dtype=np.float64)
        pts.append(world)
    return np.asarray(pts, dtype=np.float64)


class NavDPPointGoalClient(Node):
    """PointGoal 导航客户端：观测 -> NavDP -> MPC -> /cmd_vel。"""

    def __init__(self, args):
        super().__init__('navdp_pointgoal_client')
        self.bridge = CvBridge()
        self.port = int(args.port)
        self.speed = float(args.speed)
        self.stop_threshold = float(args.stop_threshold)
        self.arrive_dist = float(args.arrive_dist)
        self.goal_x = float(args.goal_x)
        self.goal_y = float(args.goal_y)
        self.tilt_stop_deg = float(getattr(args, 'tilt_stop_deg', 55.0))
        # 近目标兜底：NavDP 在离目标 ~0.5m 时常给出全零/塌缩轨迹（server 行为），
        # 此时客户端直接朝目标做短程收敛，避免 MPC 输出 v=0 永久卡住。
        self.goal_servo_dist = float(getattr(args, 'goal_servo_dist', 1.0))
        self.goal_servo_v = float(getattr(args, 'goal_servo_v', 0.25))
        self._goal_servo_active = False
        # 轨迹落在车后方时原地转向（MPC 不能倒退）；默认开启
        self._in_place_turn_enable = bool(getattr(args, 'in_place_turn_enable', True))
        # 卡死看门狗：MPC 持续输出 v≈0 w≈0 超过该秒数就原地转向目标
        self.stuck_timeout_s = float(getattr(args, 'stuck_timeout_s', 1.5))
        self.escape_rotate_s = float(getattr(args, 'escape_rotate_s', 1.2))
        self.reverse_after_stalls = int(getattr(args, 'reverse_after_stalls', 2))
        self.near_slow_clearance = float(getattr(args, 'near_slow_clearance', 0.30))
        self.reverse_speed = float(getattr(args, 'reverse_speed', 0.12))
        self._stuck_count = 0
        self._stuck_since = None
        self._stuck_pos = None
        self._last_plan_v = float(self.speed)  # 规划环最近一次将下达的线速度（停滞判据用）
        self.stall_ratio = float(getattr(args, 'stall_ratio', 0.5))
        self.stall_min_move = float(getattr(args, 'stall_min_move', 0.06))
        self._escape_until = 0.0  # 脱困原地转的截止时刻（期间其它规划不得覆盖）
        # 近场障碍记忆：补相机脚下盲区（0.4m 苗床 0.48m 内看不见），防贴边/拐弯撞翻。
        self.memory_enable = bool(getattr(args, 'memory_enable', True))
        self._obstacle_memory = LocalObstacleMemory(
            ttl=float(getattr(args, 'memory_ttl', 4.0))
        )
        # 原地旋转方向保持：同一方向累计转过 rotate_hold_s 秒仍全拒才换向。
        # 必须 >= 转一整圈的时间（2π/fallback_w≈15.7s，w=0.4），否则会在没转完
        # 一圈前就换向，形成左右抽搐。默认 16s 略多于整圈。
        self._hold_sign = 0
        self._rotate_spin_s = 0.0
        self._last_rotate_t = 0.0
        self._hold_drive_frames = 0
        self.rotate_hold_s = float(getattr(args, 'rotate_hold_s', 32.0))
        self.hold_release_frames = int(getattr(args, 'hold_release_frames', 10))

        navdp_root = os.path.expanduser(args.navdp_root)
        if navdp_root not in sys.path:
            sys.path.insert(0, navdp_root)
        self.server_backend = str(getattr(args, 'server_backend', 'navdp') or 'navdp').strip().lower()
        self.xnavdp_guidance = bool(getattr(args, 'xnavdp_guidance', True))
        self._robot_quat = None
        if self.server_backend == 'xnavdp':
            xnavdp_root = os.path.expanduser(getattr(args, 'xnavdp_root', ''))
            try:
                self._navigator_reset, self._pointgoal_step = load_xnavdp_client_utils(
                    xnavdp_root
                )
            except (OSError, AttributeError, ImportError) as exc:
                raise RuntimeError(
                    f'无法加载 X-NavDP 客户端接口（xnavdp_root={xnavdp_root}）: {exc}'
                ) from exc
        else:
            try:
                from utils_tasks.client_utils import navigator_reset, pointgoal_step
            except ImportError as exc:
                raise RuntimeError(
                    f'无法从 {navdp_root} 导入 utils_tasks.client_utils: {exc}'
                ) from exc
            self._navigator_reset = navigator_reset
            self._pointgoal_step = pointgoal_step

        self._data_lock = threading.Lock()
        self._mpc_lock = threading.Lock()
        self.latest_rgb = None  # RGB HxWx3 uint8
        self.latest_depth = None  # HxW float meters
        self.pose = None  # (x, y, yaw)
        self._robot_tilt_deg = 0.0
        self._tilt_fault = False
        self.camera_info = None
        self.intrinsic = None
        self.mpc = None
        self.arrived = False
        self.is_running = True
        self._server_ready = False
        self._last_reset_error_t = 0.0
        self._last_cmd = Twist()  # 最近一次有效速度，用于平滑续发
        self._has_cmd = False
        self._navigating = False  # 仅在真正开始导航后才占用 /cmd_vel
        self._last_baseline_log_t = 0.0
        self._last_safe_log_t = 0.0
        self._last_mpc_log_t = 0.0
        self._override_cmd = None  # Phase2 fallback 原地旋转时覆盖 MPC
        # C1 粘滞旋转（仅服务 fallback rotate，不与 rear_turn 共用符号）
        # 连续 >=2 帧 survivor 才解除；前进粘滞：连续 N 帧真堵才允许再转
        self._rotate_sticky = False
        self._rotate_sign = 1
        self._survivor_streak = 0
        self._reject_streak = 0
        self._last_front_clearance = float('nan')
        self._last_bev_occ_cells = -1
        self._c1_can_drive = False
        # 前方走廊空旷阈值：front_corridor_clearance 返回「窗口内格子到最近障碍
        # 的最小距离」，窗口半宽已按车体半宽+inflate(0.14) 取。
        # 实测 0.10 太松：force_forward 会在 clearance=0.000（轨迹实际全拒）的帧
        # 触发，车跟着一条不可行轨迹硬顶障碍 → 停滞 → 原地转，成功率反而崩。
        # 0.20 是第 3 轮验证能到达、且不会在真堵时骗自己“前方很空”的值。
        self.front_free_min = float(getattr(args, 'front_free_min', 0.20))
        self.survivor_sticky_frames = int(getattr(args, 'survivor_sticky_frames', 1))
        self.drive_hold_frames = int(getattr(args, 'drive_hold_frames', 3))
        self.soft_min = float(getattr(args, 'soft_min', 0.08))
        self.safe_mode = str(getattr(args, 'safe_mode', 'raw') or 'raw').strip().lower()
        self.clearance_min = float(getattr(args, 'clearance_min', 0.10))
        self.alpha = float(getattr(args, 'alpha', 0.5))
        self.beta = float(getattr(args, 'beta', 0.5))
        self.bev_z_min = float(getattr(args, 'bev_z_min', 0.05))
        self.bev_z_max = float(getattr(args, 'bev_z_max', 0.60))
        # 相机光心离地高度 = wheel_radius(0.06) + CAMERA_OFFSET_Z(0.34)
        self.bev_cam_height = float(
            getattr(args, 'bev_cam_height', CAMERA_OFFSET_Z + 0.06)
        )
        self.bev_res = float(getattr(args, 'bev_res', 0.05))
        self.bev_x_max = float(getattr(args, 'bev_x_max', 4.0))
        self.bev_y_half = float(getattr(args, 'bev_y_half', 2.0))
        self.fallback_v_scale = float(getattr(args, 'fallback_v_scale', 0.3))
        self.fallback_clearance_eps = float(getattr(args, 'fallback_clearance_eps', 0.02))
        self.fallback_w = float(getattr(args, 'fallback_w', 0.4))
        self.clearance_horizon = float(getattr(args, 'clearance_horizon', 1.0))
        # 身后目标先行 U-turn：独立状态，不改写 C1 sticky/sign；仅 rel_x<=0 触发
        self.rear_turn_enable = bool(getattr(args, 'rear_turn_enable', True))
        # rear_turn 触发阈值：现在按“目标方位角(度)”判定真身后，默认 100°
        self.rear_turn_bearing_deg = float(
            getattr(args, 'rear_turn_bearing_deg', 100.0)
        )
        rear_w = getattr(args, 'rear_turn_w', None)
        # 默认贴近 keyboard_control(0.8)；仅 --rear_turn_w 显式传入时覆盖
        self.rear_turn_w = float(0.8 if rear_w is None else rear_w)
        self._rear_turn_active = False
        self._last_rear_log_t = 0.0
        self._robot_geom = RobotGeom.from_defaults(
            base_x=float(getattr(args, 'robot_base_x', 0.32)),
            base_y=float(getattr(args, 'robot_base_y', 0.18)),
            wheel_separation=float(getattr(args, 'wheel_separation', 0.22)),
            inflate=float(getattr(args, 'inflate', 0.05)),
            camera_offset_xyz=(CAMERA_OFFSET_X, CAMERA_OFFSET_Y, CAMERA_OFFSET_Z),
        )
        self._baseline_csv_path = str(getattr(args, 'baseline_csv', '') or '').strip()
        self._baseline_csv_lock = threading.Lock()
        if self._baseline_csv_path:
            csv_dir = os.path.dirname(os.path.abspath(self._baseline_csv_path))
            if csv_dir:
                os.makedirs(csv_dir, exist_ok=True)
            write_header = not os.path.exists(self._baseline_csv_path) or (
                os.path.getsize(self._baseline_csv_path) == 0
            )
            with open(self._baseline_csv_path, 'a', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                if write_header:
                    writer.writerow(
                        [
                            't',
                            'latency',
                            'critic_argmax',
                            'all_traj_shape',
                            'all_values_shape',
                            'max_critic',
                            'dist',
                        ]
                    )

        self.rgb_topic = args.rgb_topic
        self.depth_topic = args.depth_topic
        self.camera_info_topic = args.camera_info_topic

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(CameraInfo, self.camera_info_topic, self._info_cb, 10)

        self.rgb_sub = message_filters.Subscriber(self, Image, self.rgb_topic)
        self.depth_sub = message_filters.Subscriber(self, Image, self.depth_topic)
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], queue_size=10, slop=0.1
        )
        self.ts.registerCallback(self._image_cb)

        self.get_logger().info(
            f'PointGoal client 启动: goal=({self.goal_x:.2f}, {self.goal_y:.2f}), '
            f'port={self.port}, speed={self.speed}, arrive={self.arrive_dist}, '
            f'backend={self.server_backend}'
        )
        self.get_logger().info(
            f'话题: rgb={self.rgb_topic}, depth={self.depth_topic}, info={self.camera_info_topic}'
        )
        self.get_logger().info(
            f'C1 safe_mode={self.safe_mode}, clearance_min={self.clearance_min:.3f}, '
            f'soft_min={self.soft_min:.3f}, alpha={self.alpha:.2f}, beta={self.beta:.2f}, '
            f'inflate={self._robot_geom.inflate:.3f}'
        )
        self.get_logger().info(
            f'rear_turn_enable={self.rear_turn_enable}, trigger=rel_x<=0, '
            f'w={self.rear_turn_w:.2f}, front_free_min={self.front_free_min:.2f}, '
            f'survivor_sticky_frames={self.survivor_sticky_frames}, '
            f'drive_hold_frames={self.drive_hold_frames}'
        )
        self.get_logger().info(
            '等待 RGB-D / odom / camera_info ...（未开始导航前不发布 /cmd_vel，避免抢占键盘）'
        )
        if self._baseline_csv_path:
            self.get_logger().info(f'Phase0 基线 CSV: {self._baseline_csv_path}')
        else:
            self.get_logger().info('Phase0 基线 CSV 未启用（可用 --baseline_csv PATH）')

        self._init_timer = self.create_timer(0.5, self._try_init_server)
        self.plan_thread = threading.Thread(target=self._planning_loop, daemon=True)
        self.plan_thread.start()
        # MPC.solve 放到独立线程，避免卡住 ROS executor 导致图像/里程计卡顿
        self.control_thread = threading.Thread(target=self._control_worker, daemon=True)
        self.control_thread.start()
        # 10Hz 只续发最近速度指令，保证 /cmd_vel 连续
        self.control_timer = self.create_timer(0.1, self._control_publish)

    def _info_cb(self, msg: CameraInfo):
        if self.camera_info is None:
            self.camera_info = msg
            k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.intrinsic = k
            self.get_logger().info(f'收到 camera_info, fx={k[0, 0]:.1f}, fy={k[1, 1]:.1f}')

    def _odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        tilt = quat_to_tilt_deg(q.x, q.y, q.z, q.w)
        with self._data_lock:
            self.pose = (x, y, yaw)
            self._robot_tilt_deg = tilt
            # X-NavDP guidance 需要完整四元数（xyzw，与 scipy 一致）
            self._robot_quat = np.array([q.x, q.y, q.z, q.w], dtype=np.float64)
        # 机体翻倒：立即停车并停止导航，避免侧躺后继续发速度/无意义旋转
        if tilt > self.tilt_stop_deg and not self._tilt_fault:
            self._tilt_fault = True
            self.get_logger().error(
                f'检测到机体倾角 {tilt:.1f}deg > {self.tilt_stop_deg:.0f}deg，'
                f'判定翻车，已停车（pose=({x:.2f},{y:.2f})）'
            )
            if self._navigating:
                self._publish_stop()
            self.arrived = True

    def _image_cb(self, rgb_msg: Image, depth_msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
            rgb = bgr[:, :, ::-1].copy()

            if depth_msg.encoding in ('32FC1', '32FC'):
                depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='32FC1')
                depth = np.asarray(depth, dtype=np.float32)
            elif depth_msg.encoding in ('16UC1', 'mono16'):
                depth_raw = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='16UC1')
                depth = np.asarray(depth_raw, dtype=np.float32) / 1000.0
            else:
                depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
                depth = np.asarray(depth, dtype=np.float32)
                if depth_msg.encoding.lower().startswith('16'):
                    depth = depth / 1000.0

            depth = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
            depth = np.clip(depth, 0.0, 10.0)

            with self._data_lock:
                self.latest_rgb = rgb
                self.latest_depth = depth
        except Exception as exc:
            self.get_logger().error(f'图像转换失败: {exc}')

    def _try_init_server(self):
        if self._server_ready:
            return
        if self.intrinsic is None:
            # 等一会儿 camera_info；超时则用 FOV 推算
            if self.camera_info is None and self.latest_rgb is not None:
                self.intrinsic = intrinsic_from_fov()
                self.get_logger().warn('未收到 camera_info，使用 FOV 推算内参')
            else:
                return
        if self.pose is None or self.latest_rgb is None or self.latest_depth is None:
            return

        try:
            if self.server_backend == 'xnavdp':
                # X-NavDP reset 无 stop_threshold（停车判定改由客户端 arrive_dist 负责）
                algo = self._navigator_reset(
                    self.intrinsic,
                    batch_size=1,
                    port=self.port,
                )
            else:
                algo = self._navigator_reset(
                    self.intrinsic,
                    stop_threshold=self.stop_threshold,
                    batch_size=1,
                    port=self.port,
                )
            self._server_ready = True
            self._init_timer.cancel()
            self.get_logger().info(f'{self.server_backend} reset 成功, algo={algo}')
        except Exception as exc:
            now = time.time()
            if now - self._last_reset_error_t > 5.0:
                self._last_reset_error_t = now
                self.get_logger().error(
                    f'连接 {self.server_backend} server 失败(port={self.port}): {exc}；'
                    f'请确认 server 已启动'
                )

    def _planning_loop(self):
        while self.is_running and rclpy.ok():
            if not self._server_ready or self.arrived:
                time.sleep(0.05)
                continue

            with self._data_lock:
                if self.latest_rgb is None or self.latest_depth is None or self.pose is None:
                    time.sleep(0.05)
                    continue
                rgb = self.latest_rgb.copy()
                depth = self.latest_depth.copy()
                base_x, base_y, base_yaw = self.pose

            rel_goal = world_goal_to_robot(self.goal_x, self.goal_y, base_x, base_y, base_yaw)
            dist = float(np.linalg.norm(rel_goal))
            if dist < self.arrive_dist:
                if not self.arrived:
                    self.arrived = True
                    self.get_logger().info(
                        f'到达目标附近, pose=({base_x:.2f},{base_y:.2f}) '
                        f'goal=({self.goal_x:.2f},{self.goal_y:.2f}) '
                        f'dist={dist:.3f}m < {self.arrive_dist}'
                    )
                    self._publish_stop()
                continue

            # 身后 U-turn：独立于 C1 sticky。C1 探路中、上一拍前方堵、或上一拍
            # C1 仍在正常前进（有可跟轨迹）时都禁止抢方向盘——否则 C1 左转绕障、
            # rear_turn 朝目标右转，两者交替发布相反 w，实测原地对转 113 次。
            block_rear = should_block_rear_turn(
                self._rotate_sticky,
                self._last_front_clearance,
                front_free_min=self.front_free_min,
            ) or bool(getattr(self, '_c1_can_drive', False))
            if (
                self.rear_turn_enable
                and not block_rear
                and is_rear_goal(rel_goal, self.rear_turn_bearing_deg)
            ):
                rear_sign = 1 if float(rel_goal[1]) >= 0.0 else -1
                if not self._rear_turn_active:
                    self._rear_turn_active = True
                w_cmd = float(self.rear_turn_w) * float(rear_sign)
                twist = Twist()
                twist.linear.x = 0.0
                twist.angular.z = w_cmd
                with self._mpc_lock:
                    self.mpc = None
                    self._override_cmd = twist
                    self._last_cmd = twist
                    self._has_cmd = True
                self._navigating = True
                # 规划线程直接发布，避免 executor 被图像回调堵住时 timer 发不出 /cmd_vel
                self.cmd_pub.publish(twist)
                now = time.time()
                if now - self._last_rear_log_t >= 1.0:
                    self._last_rear_log_t = now
                    bearing = goal_bearing_robot(rel_goal)
                    self.get_logger().warn(
                        f'rear_turn: rel_goal=({rel_goal[0]:.2f},{rel_goal[1]:.2f}) '
                        f'bearing={math.degrees(bearing):+.1f}deg dist={dist:.2f} '
                        f'w={w_cmd:.2f} sign={rear_sign} blocked_by_c1=0 pub=1'
                    )
                time.sleep(0.05)
                continue

            if self._rear_turn_active:
                bearing = goal_bearing_robot(rel_goal)
                self.get_logger().info(
                    f'rear_turn exit: rel_goal=({rel_goal[0]:.2f},{rel_goal[1]:.2f}) '
                    f'bearing={math.degrees(bearing):+.1f}deg → resume NavDP'
                )
                # 只清 rear_turn 自身，不动 C1 sticky/sign
                self._rear_turn_active = False
                with self._mpc_lock:
                    self._override_cmd = None

            cam_x, cam_y, cam_yaw = camera_pose_from_base(base_x, base_y, base_yaw)
            goal_batch = rel_goal.reshape(1, 2)
            rgb_batch = rgb[None, ...]
            depth_batch = depth[None, ...]

            try:
                t0 = time.time()
                if self.server_backend == 'xnavdp' and self.xnavdp_guidance:
                    # X-NavDP 用 world 系位姿做 temporal guidance / stuck 检测；
                    # 四元数需 xyzw（scipy）顺序，与 odom 一致。
                    with self._data_lock:
                        robot_quat = self._robot_quat
                    step_kwargs = dict(port=self.port)
                    if robot_quat is not None:
                        step_kwargs['robot_pos'] = np.array(
                            [base_x, base_y, 0.0], dtype=np.float64
                        ).reshape(1, 3)
                        step_kwargs['robot_quat'] = robot_quat.reshape(1, 4)
                    result = self._pointgoal_step(
                        goal_batch, rgb_batch, depth_batch, **step_kwargs
                    )
                else:
                    result = self._pointgoal_step(goal_batch, rgb_batch, depth_batch, port=self.port)
                # 兼容 3/4 元组：只用前三项；控制仍取 top-1
                traj_cam = result[0]
                all_traj = np.asarray(result[1])
                all_values = np.asarray(result[2]).reshape(-1)
                latency = time.time() - t0

                if all_traj.ndim == 4:
                    all_traj = all_traj[0]
                critic_argmax = int(np.argmax(all_values)) if all_values.size > 0 else -1
                max_critic = float(all_values[critic_argmax]) if critic_argmax >= 0 else float('nan')
                now = time.time()
                if now - self._last_baseline_log_t >= 1.0:
                    self._last_baseline_log_t = now
                    self.get_logger().info(
                        f'Phase0 all_* shapes: all_traj={tuple(all_traj.shape)} '
                        f'all_values={tuple(all_values.shape)} '
                        f'critic_argmax={critic_argmax} max_critic={max_critic:.3f} '
                        f'latency={latency:.3f}s'
                    )
                if self._baseline_csv_path:
                    with self._baseline_csv_lock:
                        with open(self._baseline_csv_path, 'a', newline='', encoding='utf-8') as f:
                            csv.writer(f).writerow(
                                [
                                    f'{now:.3f}',
                                    f'{latency:.4f}',
                                    critic_argmax,
                                    str(tuple(all_traj.shape)),
                                    str(tuple(all_values.shape)),
                                    f'{max_critic:.6f}',
                                    f'{dist:.4f}',
                                ]
                            )

                if traj_cam is None or len(traj_cam) == 0:
                    self.get_logger().warn('NavDP 返回空轨迹')
                    time.sleep(0.1)
                    continue

                # batch 维: (1, T, 2+) 或 (T, 2+)；raw 保持 Phase0 top-1
                traj = np.asarray(traj_cam)
                if traj.ndim == 3:
                    traj = traj[0]
                v_scale = 1.0
                chosen_idx = critic_argmax
                chosen_clearance = float('nan')
                n_reject = 0
                fallback = False
                # NavDP 近目标轨迹塌缩（长度≈0）：本拍直接交给目标直服，
                # 不再让 C1 出 rotate 指令——否则两个控制器交替发相反 w，
                # 实测末段 129s 原地对转、始终到不了。
                traj_span_now = float(np.max(np.linalg.norm(traj[:, :2], axis=1)))
                goal_servo_now = (
                    dist < self.goal_servo_dist and traj_span_now < 0.10
                )

                if self.safe_mode != 'raw':
                    if self.intrinsic is None:
                        self.get_logger().warn('无 intrinsic，跳过 C1 重排，沿用 top-1')
                    else:
                        # 近场障碍记忆：登记本帧障碍，取出历史记忆栅格供 rerank 补盲区。
                        # 原地旋转时跳过登记：车身侧扫到的东西不是“即将撞上的障碍”，
                        # 记进去会让 360° 全变成障碍，之后永远出不去。
                        mem_occ = None
                        rotating = bool(self._rotate_sticky or self._override_cmd is not None)
                        if self.memory_enable and not rotating:
                            try:
                                self._obstacle_memory.observe(
                                    depth, self.intrinsic, (base_x, base_y, base_yaw),
                                    now, self.bev_z_min, self.bev_z_max,
                                    self.bev_res, self.bev_x_max, self.bev_y_half,
                                    self.bev_cam_height,
                                )
                                mem_occ = self._obstacle_memory.memory_occ(
                                    (base_x, base_y, base_yaw),
                                    self.bev_res, self.bev_x_max, self.bev_y_half,
                                )
                            except Exception as exc:
                                self.get_logger().warn(f'障碍记忆更新失败: {exc}')
                        rr = rerank_trajectories(
                            all_traj,
                            all_values,
                            depth,
                            self.intrinsic,
                            self._robot_geom,
                            mode=self.safe_mode,
                            clearance_min=self.clearance_min,
                            alpha=self.alpha,
                            beta=self.beta,
                            bev_z_min=self.bev_z_min,
                            bev_z_max=self.bev_z_max,
                            bev_res=self.bev_res,
                            bev_x_max=self.bev_x_max,
                            bev_y_half=self.bev_y_half,
                            fallback_v_scale=self.fallback_v_scale,
                            fallback_clearance_eps=self.fallback_clearance_eps,
                            clearance_horizon=self.clearance_horizon,
                            goal_y=float(rel_goal[1]),
                            front_free_min=self.front_free_min,
                            soft_min=self.soft_min,
                            cam_height=self.bev_cam_height,
                            memory_occ=mem_occ,
                        )
                        chosen_idx = int(rr.chosen_idx)
                        chosen_clearance = float(rr.debug.get('chosen_clearance', float('nan')))
                        n_reject = int(rr.debug.get('n_reject', 0))
                        n_survivor = int(rr.debug.get('n_survivor', 0))
                        fallback = bool(rr.debug.get('fallback', False))
                        v_scale = float(rr.v_max_scale)
                        want_rotate = bool(rr.debug.get('rotate', False))
                        force_forward = bool(rr.debug.get('force_forward', False))
                        soft_accept = bool(rr.debug.get('soft_accept', False))
                        front_clearance = float(rr.debug.get('front_clearance', float('nan')))
                        bev_occ_cells = int(rr.debug.get('bev_occ_cells', -1))
                        self._last_bev_occ_cells = bev_occ_cells
                        suggest_sign = int(rr.debug.get('rotate_sign', 1))
                        if suggest_sign == 0:
                            suggest_sign = 1
                        self._last_front_clearance = front_clearance
                        # 供下一拍 rear_turn 判断是否该让位：C1 有可跟轨迹时不让抢
                        self._c1_can_drive = bool(n_survivor > 0) and not bool(want_rotate)

                        # 硬 survivor / soft_accept / force_forward 都算可走，打断真堵计数
                        can_drive = (
                            (n_survivor > 0 and not want_rotate)
                            or force_forward
                            or soft_accept
                        )
                        # soft_accept / force_forward 当作 sticky 出口的 force_forward
                        sticky_force = force_forward or soft_accept

                        # 原地旋转方向保持：整段旋转期间锁定同一方向，直到
                        #   ①累计转过 rotate_hold_s 秒（>=整圈 2π/fallback_w）后仍全拒才换向；
                        #   ②或连续 hold_release_frames 帧真的“硬 survivor”（有可行轨、
                        #     非 soft_accept/force_forward）才解除。
                        # soft/force 只是降级跟轨（clearance 仍低于硬阈值），用它解锁会让
                        # 车在龟速挪动几帧后把旋转方向清掉，下一次全拒按 BEV 重选、方向翻号，
                        # 形成左右摆动——第 4 轮实测 rotate=176、stall=76 的主因之一。
                        hard_survivor = bool(n_survivor > 0) and not bool(want_rotate) and not (
                            soft_accept or force_forward
                        )
                        if hard_survivor:
                            self._hold_drive_frames += 1
                        else:
                            self._hold_drive_frames = 0
                        if self._hold_drive_frames >= self.hold_release_frames:
                            self._rotate_spin_s = 0.0
                            self._hold_sign = 0
                            self._hold_drive_frames = 0
                        elif want_rotate or n_survivor == 0:
                            if self._hold_sign not in (1, -1):
                                self._hold_sign = suggest_sign
                                self._rotate_spin_s = 0.0
                                self._last_rotate_t = now
                            else:
                                dt = max(0.0, now - self._last_rotate_t)
                                self._last_rotate_t = now
                                self._rotate_spin_s += dt
                                if self._rotate_spin_s >= self.rotate_hold_s:
                                    # 已朝同一方向转够一圈仍无路：允许换到建议方向
                                    self._hold_sign = suggest_sign
                                    self._rotate_spin_s = 0.0
                            suggest_sign = self._hold_sign

                        # C1 sticky：force_forward/soft_accept 立刻走；连续 N 帧 survivor 才解除；
                        # 全拒则锁同向转。rear_turn 不改写这里的 sign。
                        (
                            self._rotate_sticky,
                            self._rotate_sign,
                            self._survivor_streak,
                            do_rotate,
                        ) = update_c1_sticky(
                            self._rotate_sticky,
                            self._survivor_streak,
                            n_survivor,
                            want_rotate,
                            sticky_force,
                            suggest_sign,
                            self._rotate_sign,
                            min_survivor_frames=self.survivor_sticky_frames,
                        )
                        self._reject_streak, allow_rotate = update_c1_drive_hold(
                            self._reject_streak,
                            can_drive,
                            want_rotate or do_rotate,
                            min_reject_frames=self.drive_hold_frames,
                        )
                        # 近目标塌缩：旋转权归目标直服（下方单独处理），C1 不要抢方向盘。
                        # 同时清掉 C1 旋转状态，避免直服结束后仍残留 sticky/streak。
                        if goal_servo_now:
                            do_rotate = False
                            allow_rotate = False
                            can_drive = False
                            self._rotate_sticky = False
                            self._survivor_streak = 0
                            self._reject_streak = 0
                            self._hold_sign = 0
                            self._rotate_spin_s = 0.0
                        if do_rotate and allow_rotate:
                            w_cmd = float(self.fallback_w) * float(self._rotate_sign)
                            twist = Twist()
                            twist.linear.x = 0.0
                            twist.angular.z = w_cmd
                            with self._mpc_lock:
                                self.mpc = None
                                self._override_cmd = twist
                                self._last_cmd = twist
                                self._has_cmd = True
                            self._navigating = True
                            self.cmd_pub.publish(twist)
                            if now - self._last_safe_log_t >= 1.0:
                                self._last_safe_log_t = now
                                self.get_logger().warn(
                                    f'C1 fallback rotate: mode={self.safe_mode} '
                                    f'chosen={chosen_idx} critic_argmax={critic_argmax} '
                                    f'n_reject={n_reject} n_survivor={n_survivor} '
                                    f'clearance={chosen_clearance:.3f} '
                                    f'front={front_clearance:.3f} '
                                    f'occ={bev_occ_cells} '
                                    f'w={w_cmd:.2f} sign={self._rotate_sign} '
                                    f'sticky=1 streak={self._survivor_streak} '
                                    f'reject_streak={self._reject_streak}'
                                )
                            time.sleep(0.05)
                            continue

                        # sticky 想转但 drive_hold 未满：先原地停住，禁止沿用上一拍前进速度，
                        # 否则会在接近障碍时以旧 v 继续前冲（“原地转却翻兜”）。
                        if do_rotate and not allow_rotate and not can_drive:
                            stop = Twist()
                            with self._mpc_lock:
                                self.mpc = None
                                self._override_cmd = stop
                                self._last_cmd = stop
                                self._has_cmd = True
                            self._navigating = True
                            self.cmd_pub.publish(stop)
                            if now - self._last_safe_log_t >= 1.0:
                                self._last_safe_log_t = now
                                self.get_logger().warn(
                                    f'C1 drive_hold: reject_streak={self._reject_streak}/'
                                    f'{self.drive_hold_frames} stop-before-rotate '
                                    f'n_survivor={n_survivor} clearance={chosen_clearance:.3f}'
                                )
                            time.sleep(0.05)
                            continue

                        # 稳定可走 / force_forward / soft_accept：跟轨前进，清 rear_turn 覆盖
                        self._rear_turn_active = False
                        traj = np.asarray(rr.traj_cam)
                        if traj.ndim == 3:
                            traj = traj[0]
                        if (force_forward or soft_accept) and now - self._last_safe_log_t >= 1.0:
                            self._last_safe_log_t = now
                            tag = 'soft_accept' if soft_accept else 'force_forward'
                            self.get_logger().warn(
                                f'C1 {tag}: mode={self.safe_mode} '
                                f'chosen={chosen_idx} critic_argmax={critic_argmax} '
                                f'n_reject={n_reject} front={front_clearance:.3f} '
                                f'clearance={chosen_clearance:.3f} '
                                f'v_scale={v_scale:.2f} streak={self._survivor_streak}'
                            )

                if traj.shape[0] < 2:
                    self.get_logger().warn(f'轨迹点过少: {traj.shape}')
                    time.sleep(0.1)
                    continue

                # NavDP 近目标轨迹塌缩（长度≈0）时改用目标直服，避免 MPC 输出 v=0 卡死
                traj_span = float(np.max(np.linalg.norm(traj[:, :2], axis=1)))
                if dist < self.goal_servo_dist and traj_span < 0.10:
                    bearing = goal_bearing_robot(rel_goal)
                    # 偏航角大时不要原地猛转：限幅到 ±0.8 rad/s，并在 |bearing|<90°
                    # 时保留前进分量。原来 w=clip(1.5*bearing,-1,1) 在大偏角下直接
                    # 饱和成 ±1.0 纯旋转，cos(bearing)<=0 → v=0，实测原地转了 129s。
                    w_cmd = float(np.clip(1.5 * bearing, -0.8, 0.8))
                    cos_b = math.cos(bearing)
                    v_cmd = float(self.goal_servo_v) * max(0.0, cos_b)
                    # 反方向（目标在背后）先低速转，前进量强制为 0
                    if cos_b <= 0.0:
                        v_cmd = 0.0
                    twist = Twist()
                    twist.linear.x = v_cmd
                    twist.angular.z = w_cmd
                    with self._mpc_lock:
                        self.mpc = None
                        self._override_cmd = twist
                        self._last_cmd = twist
                        self._has_cmd = True
                    self._navigating = True
                    self.cmd_pub.publish(twist)
                    if (not self._goal_servo_active) or now - self._last_safe_log_t >= 1.0:
                        self._last_safe_log_t = now
                        self._goal_servo_active = True
                        self.get_logger().warn(
                            f'NavDP 轨迹塌缩，切换目标直服: dist={dist:.2f} '
                            f'bearing={math.degrees(bearing):+.0f}deg span={traj_span:.2f} '
                            f'v={twist.linear.x:.2f} w={w_cmd:.2f}'
                        )
                    time.sleep(0.05)
                    continue
                self._goal_servo_active = False

                traj_world = transform_traj_camera_to_world(traj, cam_x, cam_y, cam_yaw)
                v_cap = max(0.05, float(self.speed) * float(max(v_scale, 0.0)))

                # 软接受下限：v_scale 与 near_slow 两个降速因子会叠乘（实测 0.4×0.3×0.6
                # = 0.072m/s），低于停滞判据的位移地板（stall_min_move/stuck_timeout_s
                # = 0.06/1.5 = 0.04m/s）时一打滑就被判“卡死”→ 原地转 → 踱步。
                # 给软接受一个略高于判据下限的速度，保证真的在动。
                if soft_accept:
                    stall_floor_v = float(self.stall_min_move) / max(
                        float(self.stuck_timeout_s), 1e-6
                    )
                    v_cap = max(v_cap, 1.8 * stall_floor_v)

                # 近场限速：选中轨迹的实际 clearance 很小（擦着苗床/桁架走）时降速，
                # 避免像实测那样以 0.4m/s 贴着苗床边缘冲而侧翻。clearance 越小越慢，
                # 下限保留 30% 车速以便脱困。
                near_stop = float(self.near_slow_clearance)
                if np.isfinite(chosen_clearance) and chosen_clearance < near_stop:
                    # 下限 0.6：太慢一方面效率极低，另一方面容易和停滞判据打架
                    ratio = max(0.60, chosen_clearance / max(near_stop, 1e-6))
                    v_cap = max(0.05, v_cap * ratio)

                # MPC 无法倒退，且参考点从“离机器人最近的点”开始取：
                # 只要轨迹的最近点落在车后方（或侧后方），参考点全在身后，
                # 代价最优点必为 v=0 w=0，于是永久卡死。
                # 判据用轨迹上离机器人最近的点，而不是最远的点。
                d2 = traj[:, 0] ** 2 + traj[:, 1] ** 2
                nearest = traj[int(np.argmin(d2))]
                # 若最近点就是轨迹起点且它在前方，说明轨迹从车头开始，无需转身
                bearing_near = math.atan2(float(nearest[1]), float(nearest[0]))
                # 轨迹主体方向：取轨迹末端判定整体朝向
                tgt = traj[int(np.argmax(d2))]
                bearing = math.atan2(float(tgt[1]), float(tgt[0]))
                # 只有“轨迹整体确实朝车后走”才原地转。
                # 原判据 `nearest[0] < 0.6` 恒真（NavDP 轨迹从相机/车体附近起步），
                # 只要末端稍偏后就会触发，导致明明能走也一直转 —— 这是“原地踱步”的主因。
                # 现在要求：末端在车后（x<0）且方位角超过 100°，两者同时满足。
                traj_behind = (
                    float(tgt[0]) < 0.0 and abs(bearing) > math.radians(100.0)
                )
                if traj_behind and self._in_place_turn_enable:
                    turn_sign = 1.0 if bearing >= 0.0 else -1.0
                    # 目标在正后方时按较近的一侧转（避免总是同一方向绕远）
                    if abs(bearing) > math.radians(150.0):
                        turn_sign = 1.0 if float(tgt[1]) >= 0.0 else -1.0
                    w_cmd = float(self.fallback_w) * turn_sign
                    twist = Twist()
                    twist.linear.x = 0.0
                    twist.angular.z = w_cmd
                    with self._mpc_lock:
                        self.mpc = None
                        self._override_cmd = twist
                        self._last_cmd = twist
                        self._has_cmd = True
                    self._navigating = True
                    self.cmd_pub.publish(twist)
                    if now - self._last_safe_log_t >= 1.0:
                        self._last_safe_log_t = now
                        self.get_logger().warn(
                            f'轨迹在车后方，原地转向: bearing={math.degrees(bearing):+.0f}deg '
                            f'w={w_cmd:.2f} traj_head=({tgt[0]:.2f},{tgt[1]:.2f})'
                        )
                    time.sleep(0.05)
                    continue

                # 正常/全拒降速：仅构造 MPC 时注入一次 v_max
                mpc = MPC_Controller(
                    traj_world,
                    desired_v=v_cap,
                    v_max=v_cap,
                    w_max=self.speed,
                )
                # 记录本段期望速度，供控制线程判断“是否真的走不动”
                self._last_plan_v = float(v_cap)
                with self._mpc_lock:
                    self.mpc = mpc
                    if time.time() >= self._escape_until:
                        self._override_cmd = None
                self._navigating = True

                if now - self._last_safe_log_t >= 1.0:
                    self._last_safe_log_t = now
                    self.get_logger().info(
                        f'规划完成 latency={latency:.3f}s '
                        f'pose=({base_x:.2f},{base_y:.2f}) '
                        f'rel_goal=({rel_goal[0]:.2f},{rel_goal[1]:.2f}) '
                        f'dist={dist:.2f} traj_n={traj_world.shape[0]} '
                        f'mode={self.safe_mode} chosen={chosen_idx} '
                        f'critic_argmax={critic_argmax} n_reject={n_reject} '
                        f'clearance={chosen_clearance:.3f} v_scale={v_scale:.2f} '
                        f'fallback={fallback}'
                    )
            except Exception as exc:
                self.get_logger().error(f'pointgoal 推理失败: {exc}')
                time.sleep(0.5)
                continue

            # 规划本身耗时已提供节奏；额外短睡降低 CPU
            time.sleep(0.05)

    def _control_worker(self):
        """独立线程求解 MPC；结果写入 _last_cmd，由定时器平滑续发。"""
        while self.is_running and rclpy.ok():
            if self.arrived:
                if self._navigating:
                    self._publish_stop()
                    self._navigating = False
                time.sleep(0.05)
                continue

            if not self._server_ready or not self._navigating:
                time.sleep(0.05)
                continue

            with self._data_lock:
                pose = self.pose
            if pose is None:
                time.sleep(0.05)
                continue

            base_x, base_y, base_yaw = pose
            dist = float(np.linalg.norm(
                world_goal_to_robot(self.goal_x, self.goal_y, base_x, base_y, base_yaw)
            ))
            if dist < self.arrive_dist:
                self.arrived = True
                self.get_logger().info(
                    f'控制环判定到达，停车: pose=({base_x:.2f},{base_y:.2f}) '
                    f'goal=({self.goal_x:.2f},{self.goal_y:.2f}) dist={dist:.3f}m'
                )
                self._publish_stop()
                self._navigating = False
                continue

            # Phase2 / rear_turn 原地旋转：优先覆盖，不求解前进 MPC；直接发布防 timer 卡顿
            with self._mpc_lock:
                override = self._override_cmd
                if override is not None:
                    self._last_cmd = override
                    self._has_cmd = True
            if override is not None:
                self.cmd_pub.publish(override)
                time.sleep(0.05)
                continue

            cam_x, cam_y, cam_yaw = camera_pose_from_base(base_x, base_y, base_yaw)
            with self._mpc_lock:
                mpc = self.mpc
            if mpc is None:
                time.sleep(0.05)
                continue

            # 位移看门狗：判定“真的走不动”，而不是“走得慢”。
            # 之前的固定阈值 0.30m/1.5s 会把 v=0.12m/s 的正常慢速前进也算成停滞，
            # 导致降速后立刻被判定卡死→转/倒车→永远不敢走。
            # 现在按“期望位移”自适应：只有实际位移不到期望的 stall_ratio，
            # 且绝对值足够小，才算卡死。
            now_t = time.time()
            if self._stuck_pos is None:
                self._stuck_pos = (base_x, base_y, now_t, self._last_plan_v)
            moved = math.hypot(base_x - self._stuck_pos[0], base_y - self._stuck_pos[1])
            elapsed = now_t - self._stuck_pos[2]
            # 期望速度取“本段起始规划速度”和“当前规划速度”的较小者：
            # 若规划中途降速（0.40→0.24），用起始的 0.40 去要求位移会误判停滞
            # （实测 1.5s 走了 0.30m 仍被判卡死）。取较小者才反映车真实该走多快。
            expect_v = max(min(float(self._stuck_pos[3]), float(self._last_plan_v)), 0.05)
            expect_move = expect_v * elapsed
            # 期望位移小于噪声地板时，用固定的极小阈值（避免 0.05m/s 时误判）
            stall_floor = max(float(self.stall_min_move), expect_move * float(self.stall_ratio))
            # 绝对位移太小才可能是真卡死；只要挪动了超过车身尺度就不再触发，
            # 避免窄道里贴边慢速蹭行被反复打断（打断一次就丢一轮绕行进度）。
            if moved < stall_floor and elapsed >= self.stuck_timeout_s and moved < 0.15:
                bearing = goal_bearing_robot(
                    world_goal_to_robot(self.goal_x, self.goal_y, base_x, base_y, base_yaw)
                )
                # 连续停滞 N 次说明“原地转”也没用（车头顶着苗床/桁架，转不开）：
                # 改用低速倒车后退一段，给下一次转向腾出空间。
                self._stuck_count += 1
                if self._stuck_count >= int(self.reverse_after_stalls):
                    v_back = -float(self.reverse_speed)
                    twist = Twist()
                    twist.linear.x = v_back
                    twist.angular.z = 0.0
                    self._stuck_count = 0
                    tag = '倒车脱困'
                else:
                    # 脱困转向：优先朝 NavDP 当前建议的旋转方向（它知道哪侧有路），
                    # 没有建议时才朝目标方位。否则在“目标在侧后方”的夹角里会
                    # 反复朝目标转而那些方向恰好是堵的，转多久都出不来。
                    sign = int(self._rotate_sign) if self._rotate_sign in (1, -1) else (
                        1 if bearing >= 0.0 else -1
                    )
                    twist = Twist()
                    twist.linear.x = 0.0
                    twist.angular.z = float(self.fallback_w) * float(sign)
                    tag = f'原地转脱困 sign={sign}'
                with self._mpc_lock:
                    self.mpc = None
                    self._override_cmd = twist
                    self._last_cmd = twist
                    self._has_cmd = True
                self.cmd_pub.publish(twist)
                self._stuck_since = None
                self._stuck_pos = None
                self._escape_until = now_t + self.escape_rotate_s
                if now_t - self._last_mpc_log_t >= 0.5:
                    self._last_mpc_log_t = now_t
                    self.get_logger().warn(
                        f'位置停滞 {elapsed:.1f}s（移动 {moved:.2f}m），{tag}: '
                        f'goal_bearing={math.degrees(bearing):+.0f}deg '
                        f'v={twist.linear.x:.2f} w={twist.angular.z:.2f}'
                    )
                time.sleep(0.05)
                continue
            if moved >= stall_floor:
                self._stuck_pos = (base_x, base_y, now_t, self._last_plan_v)
                self._stuck_count = 0

            try:
                opt_u, _ = mpc.solve(np.array([cam_x, cam_y, cam_yaw], dtype=np.float64))
                # 与官方一致取第 2 步控制量
                v = float(opt_u[1, 0])
                w = float(opt_u[1, 1])
                # 卡死看门狗：MPC 真的想原地不动（v≈0 且 |w|≈0）而还没到目标，
                # 说明参考轨迹在车后/侧后（差速车不能倒退）。持续超过 stuck_timeout_s
                # 就朝目标方位原地转，打断 v=0 w=0 死循环。
                if abs(v) < 1e-3 and abs(w) < 1e-3:
                    now_t = time.time()
                    if self._stuck_since is None:
                        self._stuck_since = now_t
                    elif now_t - self._stuck_since >= self.stuck_timeout_s:
                        bearing = goal_bearing_robot(
                            world_goal_to_robot(self.goal_x, self.goal_y, base_x, base_y, base_yaw)
                        )
                        w_break = float(self.fallback_w) * (1.0 if bearing >= 0.0 else -1.0)
                        twist = Twist()
                        twist.linear.x = 0.0
                        twist.angular.z = w_break
                        with self._mpc_lock:
                            self.mpc = None
                            self._override_cmd = twist
                            self._last_cmd = twist
                            self._has_cmd = True
                        self.cmd_pub.publish(twist)
                        self._stuck_since = None
                        if now_t - self._last_mpc_log_t >= 0.5:
                            self._last_mpc_log_t = now_t
                            self.get_logger().warn(
                                f'MPC 持续输出 0，判定卡死，朝目标原地转: '
                                f'bearing={math.degrees(bearing):+.0f}deg w={w_break:.2f}'
                            )
                        time.sleep(0.05)
                        continue
                else:
                    self._stuck_since = None
                twist = Twist()
                v_out = max(0.0, min(self.speed, v))
                w_out = max(-self.speed, min(self.speed, w))
                # 差速车满速+满舵急转会把内侧轮抬起（实测 b5 在
                # v=0.400/w=-0.400 后翻车，倾角 55.8°）。按「转弯半径不因转向而
                # 变小」约束降速：|w| 达到 w_max 时线速度压到 40%，线性插值。
                if self.speed > 1e-6:
                    w_frac = min(1.0, abs(w_out) / float(self.speed))
                    v_out = min(v_out, float(self.speed) * (1.0 - 0.6 * w_frac))
                twist.linear.x = v_out
                twist.angular.z = w_out
                with self._mpc_lock:
                    self._last_cmd = twist
                    self._has_cmd = True
                # 与 rotate/rear_turn 对齐：控制线程直接发，不依赖可能被图像回调饿死的 timer
                self.cmd_pub.publish(twist)
                now = time.time()
                if now - self._last_mpc_log_t >= 1.0:
                    self._last_mpc_log_t = now
                    self.get_logger().info(
                        f'MPC cmd pub: v={twist.linear.x:.3f} w={twist.angular.z:.3f} '
                        f'mode={self.safe_mode}'
                    )
            except Exception as exc:
                self.get_logger().warn(f'MPC 求解失败，续发上一拍速度: {exc}')
                with self._mpc_lock:
                    if self._has_cmd:
                        twist = self._last_cmd
                    else:
                        twist = None
                if twist is not None:
                    self.cmd_pub.publish(twist)

            time.sleep(0.05)

    def _control_publish(self):
        """10Hz 发布最近速度；未开始导航时不碰 /cmd_vel。"""
        if self.arrived:
            return
        if not self._navigating:
            return
        with self._mpc_lock:
            if not self._has_cmd:
                return
            twist = self._last_cmd
        self.cmd_pub.publish(twist)

    def _publish_stop(self):
        stop = Twist()
        with self._mpc_lock:
            self._last_cmd = stop
            self._has_cmd = False
            self._override_cmd = None
        self._rotate_sticky = False
        self._survivor_streak = 0
        self._reject_streak = 0
        self._last_front_clearance = float('nan')
        self._rear_turn_active = False
        self._hold_sign = 0
        self._rotate_spin_s = 0.0
        self._hold_drive_frames = 0
        self._stuck_since = None
        self._stuck_pos = None
        self._escape_until = 0.0
        self._stuck_count = 0
        self._obstacle_memory.clear()
        try:
            self.cmd_pub.publish(stop)
        except Exception:
            # 收到 SIGTERM/timeout 后 rclpy context 可能已失效，停车发布失败可忽略
            pass

    def destroy_node(self):
        self.is_running = False
        try:
            if self._navigating or self.arrived:
                self._publish_stop()
        except Exception:
            pass
        try:
            super().destroy_node()
        except Exception:
            pass


def build_arg_parser():
    parser = argparse.ArgumentParser(description='NavDP PointGoal ROS2 client for TomatoBot')
    parser.add_argument('--goal_x', type=float, required=True, help='目标点世界/odom 系 X')
    parser.add_argument('--goal_y', type=float, required=True, help='目标点世界/odom 系 Y')
    parser.add_argument('--port', type=int, default=8888, help='NavDP server 端口')
    parser.add_argument('--speed', type=float, default=0.5, help='MPC 期望/最大速度')
    parser.add_argument('--stop_threshold', type=float, default=-3.0, help='传给 NavDP reset')
    parser.add_argument('--arrive_dist', type=float, default=0.3, help='到达判定距离(m)')
    parser.add_argument(
        '--navdp_root',
        type=str,
        default=os.path.expanduser('~/NavDP'),
        help='NavDP 仓库根目录，用于导入 utils_tasks.client_utils',
    )
    parser.add_argument(
        '--server_backend',
        type=str,
        default='navdp',
        choices=['navdp', 'xnavdp'],
        help='推理服务端：navdp=原 NavDP server；xnavdp=X-NavDP policy server',
    )
    parser.add_argument(
        '--xnavdp_root',
        type=str,
        default=os.path.expanduser('~/agri_navdp/NavDP/baselines/x-navdp'),
        help='X-NavDP baseline 根目录，用于加载 eval/src/client_utils.py',
    )
    parser.add_argument(
        '--xnavdp_guidance',
        action=argparse.BooleanOptionalAction,
        default=True,
        help='xnavdp 后端是否把 /odom 位姿发给 server 启用 temporal guidance / stuck 检测',
    )
    parser.add_argument(
        '--rgb_topic',
        type=str,
        default='/camera/image_raw',
        help='RGB 图像话题（当前仿真为 /camera/image_raw）',
    )
    parser.add_argument(
        '--depth_topic',
        type=str,
        default='/camera/depth/image_raw',
        help='Depth 图像话题',
    )
    parser.add_argument(
        '--camera_info_topic',
        type=str,
        default='/camera/camera_info',
        help='CameraInfo 话题',
    )
    parser.add_argument(
        '--baseline_csv',
        type=str,
        default='',
        help='Phase0 可选：把 all_* 基线日志追加写入该 CSV 路径；空则不写',
    )
    # Phase2 C1：默认硬编码对齐 config/safe_nav_defaults.yaml 现值（运行时不读 yaml）
    parser.add_argument(
        '--safe_mode',
        type=str,
        default='raw',
        choices=['raw', 'critic', 'clearance', 'fused'],
        help='C1 重排模式；raw=Phase0 top-1 回归',
    )
    parser.add_argument('--clearance_min', type=float, default=0.10, help='轮迹 clearance 硬拒绝阈值(m)')
    parser.add_argument('--inflate', type=float, default=0.05, help='足迹外扩安全裕度(m)')
    parser.add_argument('--alpha', type=float, default=0.5, help='fused 中 critic 权重')
    parser.add_argument('--beta', type=float, default=0.5, help='fused 中 clearance 权重')
    parser.add_argument(
        '--bev_z_min',
        type=float,
        default=0.05,
        help='BEV 高度带下限（地面以上高度, m）',
    )
    parser.add_argument(
        '--bev_z_max',
        type=float,
        default=0.60,
        help='BEV 高度带上限（地面以上高度, m）；须覆盖车体能撞到的地台/横梁',
    )
    parser.add_argument(
        '--bev_cam_height',
        type=float,
        default=CAMERA_OFFSET_Z + 0.06,
        help='相机光心离地高度(m)，用于把地面高度带换算到相机系',
    )
    parser.add_argument('--bev_res', type=float, default=0.05, help='BEV 分辨率(m)')
    parser.add_argument('--bev_x_max', type=float, default=4.0, help='BEV 前方窗口(m)')
    parser.add_argument('--bev_y_half', type=float, default=2.0, help='BEV 侧向半宽(m)')
    parser.add_argument('--robot_base_x', type=float, default=0.32, help='车体长度(m)')
    parser.add_argument('--robot_base_y', type=float, default=0.18, help='车体宽度(m)')
    parser.add_argument('--wheel_separation', type=float, default=0.22, help='轮距(m)')
    parser.add_argument('--clearance_horizon', type=float, default=1.0, help='clearance 近场评估距离(m)；过大会把远处植株也算进硬拒导致窄道死锁')
    parser.add_argument(
        '--fallback_v_scale',
        type=float,
        default=0.3,
        help='全拒 fallback 时强制降速比例',
    )
    parser.add_argument(
        '--fallback_clearance_eps',
        type=float,
        default=0.02,
        help='全拒后 clearance 仍低于该值则原地旋转',
    )
    parser.add_argument(
        '--fallback_w',
        type=float,
        default=0.4,
        help='fallback 原地旋转角速度(rad/s)',
    )
    parser.add_argument(
        '--rear_turn_enable',
        action=argparse.BooleanOptionalAction,
        default=True,
        help='目标真在身后（方位角 >= rear_turn_bearing_deg）时先原地转向目标侧，再调用 NavDP',
    )
    parser.add_argument(
        '--rear_turn_bearing_deg',
        type=float,
        default=100.0,
        help='rear_turn 触发阈值(度)：目标方位角绝对值 >= 该值才算真身后；'
             '太小会把正侧方目标误判成身后而抢方向盘',
    )
    parser.add_argument(
        '--rear_turn_w',
        type=float,
        default=None,
        help='身后 U-turn 角速度；默认 0.8（对齐 keyboard_control）',
    )
    parser.add_argument(
        '--front_free_min',
        type=float,
        default=0.20,
        help='前方走廊空旷阈值(m)：front_corridor_clearance 的最小距离场值；'
             '低于 0.2 会在轨迹实际全拒(clearance=0)的帧误触发 force_forward',
    )
    parser.add_argument(
        '--survivor_sticky_frames',
        type=int,
        default=1,
        help='C1 sticky 解除所需连续 survivor 帧数；1=有安全轨迹立刻走（默认）',
    )
    parser.add_argument(
        '--soft_min',
        type=float,
        default=0.08,
        help='全硬拒时软接受 clearance 下限(m)；>=soft_min 则降速跟轨而非立刻旋转',
    )
    parser.add_argument(
        '--drive_hold_frames',
        type=int,
        default=3,
        help='前进粘滞：连续真堵帧数达到后才允许重新原地转',
    )
    parser.add_argument(
        '--goal_servo_dist',
        type=float,
        default=1.0,
        help='距目标小于该值且 NavDP 轨迹塌缩时，改为直接朝目标收敛(m)',
    )
    parser.add_argument(
        '--goal_servo_v',
        type=float,
        default=0.25,
        help='目标直服的线速度(m/s)',
    )
    parser.add_argument(
        '--near_slow_clearance', type=float, default=0.30,
        help='选中轨迹 clearance 低于该值(m)时按比例降速，避免贴障高速侧翻',
    )
    parser.add_argument(
        '--stall_ratio', type=float, default=0.5,
        help='停滞判据：实际位移 < 期望位移×该比例 才算卡死（避免慢速前进被误判）',
    )
    parser.add_argument(
        '--stall_min_move', type=float, default=0.06,
        help='停滞判据的绝对位移下限(m)；期望位移很小时采用该值',
    )
    parser.add_argument(
        '--reverse_after_stalls', type=int, default=2,
        help='连续停滞次数达到后改为倒车脱困（车头顶死时原地转没用）',
    )
    parser.add_argument(
        '--reverse_speed', type=float, default=0.12,
        help='倒车脱困线速度(m/s)，负方向；取小值避免二次碰撞',
    )
    parser.add_argument(
        '--escape_rotate_s',
        type=float,
        default=1.2,
        help='停滞脱困原地转持续时间(s)；期间不做前进规划，避免边转边顶',
    )
    parser.add_argument(
        '--stuck_timeout_s',
        type=float,
        default=1.5,
        help='MPC 持续输出 v≈0 超过该秒数则朝目标原地转向（打断卡死）',
    )
    parser.add_argument(
        '--rotate_hold_s',
        type=float,
        default=32.0,
        help='原地旋转同向保持时间(s)，须>=转一圈(2π/fallback_w)；期内不换向，防抽搐',
    )
    parser.add_argument(
        '--memory_enable',
        action=argparse.BooleanOptionalAction,
        default=True,
        help='启用近场障碍记忆（补相机脚下盲区，防贴边/拐弯撞翻）',
    )
    parser.add_argument(
        '--memory_ttl',
        type=float,
        default=4.0,
        help='障碍记忆保留时间(s)',
    )
    parser.add_argument(
        '--tilt_stop_deg',
        type=float,
        default=55.0,
        help='机体倾角超过该值判定翻车并立即停车（度）',
    )
    return parser


def main(args=None):
    # 允许 ros2 run ... -- --goal_x 1.0 --goal_y 2.0
    parser = build_arg_parser()
    cli_args, ros_args = parser.parse_known_args(args=args)

    rclpy.init(args=ros_args)
    node = NavDPPointGoalClient(cli_args)
    try:
        # 到达目标后自动结束进程（原实现会一直空转到外部 timeout 杀进程，
        # 导致批量评测里 rc=124、成功被判成超时）。轮询 0.2s 足够。
        while rclpy.ok() and not node.arrived:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.is_running = False
        # destroy_node 内会按需停车，避免未导航时误发零速抢占键盘
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
