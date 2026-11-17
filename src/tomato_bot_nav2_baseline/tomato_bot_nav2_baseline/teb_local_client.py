# 中文说明：无地图 TEB 客户端。
# 用 /odom 当前位姿到 goal 的直线作为参考路径，调用 FollowPath，
# 由 controller_server 内的 TEB 插件沿局部代价地图避障跟踪。
#
# ROS 接口：
#   订阅 /odom (nav_msgs/Odometry)
#   发布 /teb_local/reference_path (nav_msgs/Path，调试用)
#   Action：follow_path (nav2_msgs/action/FollowPath)
# 目标坐标约定：与 NavDP PointGoal 相同，odom 世界系 --goal_x/--goal_y。

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class TebLocalClient(Node):
    """直线参考路径 + FollowPath，驱动无地图 TEB。"""

    def __init__(self, args):
        super().__init__('teb_local_client')
        self.goal_x = float(args.goal_x)
        self.goal_y = float(args.goal_y)
        self.arrive_dist = float(args.arrive_dist)
        self.path_step = float(args.path_step)
        self.refresh_period = float(args.refresh_period)
        self.goal_yaw = None if args.yaw is None else float(args.yaw)
        self.controller_id = str(args.controller_id)
        self.goal_checker_id = str(args.goal_checker_id)

        self._pose = None  # (x, y, yaw)
        self._done = False
        self._ok = False
        self._goal_handle = None
        self._sending = False
        self._last_send_t = 0.0
        self._last_fb_log = 0.0

        # 对齐 tomato_bot_diff_drive：RELIABLE KEEP_LAST(1) VOLATILE
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Odometry, '/odom', self._odom_cb, qos)
        self._path_pub = self.create_publisher(Path, '/teb_local/reference_path', 10)
        self._client = ActionClient(self, FollowPath, 'follow_path')
        self.create_timer(0.2, self._tick)

        self.get_logger().info(
            f'TEB local client: goal=({self.goal_x:.2f}, {self.goal_y:.2f}) odom, '
            f'arrive={self.arrive_dist:.2f}m'
        )

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        self._pose = (float(p.x), float(p.y), float(yaw))

    def _dist_to_goal(self) -> float | None:
        if self._pose is None:
            return None
        dx = self.goal_x - self._pose[0]
        dy = self.goal_y - self._pose[1]
        return math.hypot(dx, dy)

    def _build_straight_path(self) -> Path:
        assert self._pose is not None
        x0, y0, _ = self._pose
        dx = self.goal_x - x0
        dy = self.goal_y - y0
        dist = math.hypot(dx, dy)
        if self.goal_yaw is None:
            yaw = math.atan2(dy, dx) if dist > 1e-6 else self._pose[2]
        else:
            yaw = self.goal_yaw
        qx, qy, qz, qw = yaw_to_quat(yaw)

        n = max(2, int(math.ceil(dist / max(self.path_step, 0.05))) + 1)
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'odom'
        for i in range(n):
            t = i / float(n - 1)
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x0 + t * dx
            pose.pose.position.y = y0 + t * dy
            pose.pose.position.z = 0.0
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            path.poses.append(pose)
        return path

    def _tick(self):
        if self._done:
            return

        dist = self._dist_to_goal()
        if dist is None:
            return

        if dist < self.arrive_dist:
            self.get_logger().info(
                f'到达目标: dist={dist:.3f}m < {self.arrive_dist:.3f}m'
            )
            self._cancel_and_finish(ok=True)
            return

        if not self._client.server_is_ready():
            if not self._client.wait_for_server(timeout_sec=0.0):
                return

        now = time.monotonic()
        # 注意：新 goal 会把正在跑的旧 goal 立刻 abort（Nav2 抢占）。
        # 若 abort 后一看到 _goal_handle 为空就立刻重发，会形成每 tick
        # 一次的 abort/重发风暴，TEB 的内部轨迹被反复打断，绕障根本收敛不出来。
        # 所以无论是否有在跑的 goal，两次下发之间都必须间隔 refresh_period。
        gap = max(self.refresh_period, 0.5) if self.refresh_period > 0.0 else 0.5
        need_refresh = (now - self._last_send_t) >= gap
        if need_refresh and not self._sending:
            self._send_path()

    def _send_path(self):
        path = self._build_straight_path()
        self._path_pub.publish(path)

        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = self.controller_id
        goal.goal_checker_id = self.goal_checker_id

        self._sending = True
        self._last_send_t = time.monotonic()
        self.get_logger().info(
            f'发送 FollowPath: {len(path.poses)} poses, '
            f'end=({self.goal_x:.2f},{self.goal_y:.2f})'
        )
        send_future = self._client.send_goal_async(
            goal, feedback_callback=self._on_feedback)
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        self._sending = False
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'FollowPath 发送失败: {exc}')
            self._done = True
            return
        if not goal_handle.accepted:
            self.get_logger().error('FollowPath 被拒绝')
            self._done = True
            return
        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        now = time.monotonic()
        if now - self._last_fb_log > 2.0:
            self._last_fb_log = now
            self.get_logger().info(
                f'FollowPath feedback: dist_to_goal={fb.distance_to_goal:.2f} '
                f'speed={fb.speed:.2f}'
            )

    def _on_result(self, future):
        if self._done:
            return
        try:
            status = future.result().status
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'FollowPath 结果异常: {exc}')
            self._done = True
            return
        # 4 = STATUS_SUCCEEDED；刷新 Path 时旧 goal 可能被 abort，不算失败
        if status == 4:
            dist = self._dist_to_goal()
            if dist is not None and dist < self.arrive_dist * 1.5:
                self.get_logger().info('FollowPath 成功到达')
                self._ok = True
                self._done = True
            else:
                self.get_logger().info(
                    'FollowPath 结束但未到 arrive_dist，将重发直线路径'
                )
                self._goal_handle = None
        else:
            # aborted/canceled：若未到达则允许下一轮 tick 重发
            self.get_logger().warn(f'FollowPath 结束 status={status}，准备重试')
            self._goal_handle = None

    def _cancel_and_finish(self, ok: bool):
        self._ok = ok
        self._done = True
        gh = self._goal_handle
        self._goal_handle = None
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description='无地图 TEB：odom 直线参考路径 + FollowPath')
    p.add_argument('--goal_x', type=float, required=True, help='目标 odom 系 X')
    p.add_argument('--goal_y', type=float, required=True, help='目标 odom 系 Y')
    p.add_argument('--yaw', type=float, default=None,
                   help='终点朝向；默认指向目标')
    p.add_argument('--arrive_dist', type=float, default=0.3,
                   help='到达判定距离(m)')
    p.add_argument('--path_step', type=float, default=0.25,
                   help='直线路径采样间隔(m)')
    p.add_argument('--refresh_period', type=float, default=2.0,
                   help='参考直线刷新周期(s)；<=0 不刷新')
    p.add_argument('--controller_id', type=str, default='FollowPath')
    p.add_argument('--goal_checker_id', type=str, default='general_goal_checker')
    return p.parse_args(argv)


def main(argv=None):
    # 允许 ros2 run ... -- --goal_x ...
    if argv is None:
        argv = sys.argv[1:]
    if argv and argv[0] == '--':
        argv = argv[1:]

    args = parse_args(argv)
    rclpy.init(args=None)
    node = TebLocalClient(args)
    try:
        while rclpy.ok() and not node._done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info('用户中断')
        node._cancel_and_finish(ok=False)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if node._ok else 1)


if __name__ == '__main__':
    main()
