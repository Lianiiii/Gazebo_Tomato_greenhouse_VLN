#!/usr/bin/env python3
# 中文说明：X-NavDP 大棚点目标导航端到端验证（单集）。
# 用 /gazebo/set_entity_state 把机器人瞬移到评测集起点，把世界系目标换算到当前
# odom 系后交给 navdp_pointgoal_client（backend=xnavdp）跑完一集，统计是否到达。
# ROS 接口：
#   服务 /gazebo/set_entity_state, /gazebo/get_entity_state (gazebo_msgs/srv)
#   订阅 /odom (nav_msgs/Odometry)、/camera/image_raw、/camera/depth/image_raw
#   发布 /cmd_vel (geometry_msgs/Twist)  —— 由客户端节点负责，本脚本只做复位与监测

import argparse
import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import GetEntityState, SetEntityState


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def quat_to_yaw(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


class Monitor(Node):
    def __init__(self, entity):
        super().__init__('xnavdp_e2e_monitor')
        self.entity = entity
        self.pose = None
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.set_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def set_world_pose(self, x, y, yaw, z):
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
        state.twist = Twist()
        req = SetEntityState.Request()
        req.state = state
        fut = self.set_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if res is None or not res.success:
            raise RuntimeError('SetEntityState 失败')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pairs', required=True, help='pointgoal_start_goal_pairs.npy')
    ap.add_argument('--index', type=int, default=0)
    ap.add_argument('--port', type=int, default=19999)
    ap.add_argument('--speed', type=float, default=0.4)
    ap.add_argument('--arrive_dist', type=float, default=1.0)
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--spawn_z', type=float, default=0.25)
    ap.add_argument('--entity', type=str, default='tomato_bot')
    args = ap.parse_args()

    pairs = np.load(args.pairs)
    sx, sy, gx, gy, yaw = [float(v) for v in pairs[args.index]]
    print(f'episode {args.index}: start=({sx:.2f},{sy:.2f},{yaw:.2f}) goal=({gx:.2f},{gy:.2f})')

    rclpy.init()
    node = Monitor(args.entity)
    if not node.set_cli.wait_for_service(timeout_sec=10.0):
        print('ERROR: /gazebo/set_entity_state 不可用')
        return 1
    node.set_world_pose(sx, sy, yaw, args.spawn_z)
    time.sleep(0.5)
    t0 = time.time()
    while node.pose is None and time.time() - t0 < 10:
        rclpy.spin_once(node, timeout_sec=0.1)
    print('odom pose after reset:', None if node.pose is None else np.round(node.pose, 3).tolist())

    # 世界系 goal → 当前 odom 系。
    # gazebo 瞬移不会清零 diff-drive 的 /odom，因此 odom 与 world 存在固定刚体变换：
    #   p_odom = R(oyaw) @ R(yaw)^T @ (p_world - start_xy) + odom_xy
    odom_pose = node.pose
    dyaw = odom_pose[2] - yaw
    c, s = math.cos(dyaw), math.sin(dyaw)
    dx, dy = gx - sx, gy - sy
    goal_odom_x = odom_pose[0] + c * dx - s * dy
    goal_odom_y = odom_pose[1] + s * dx + c * dy
    print(f'goal in odom frame: ({goal_odom_x:.2f}, {goal_odom_y:.2f})')

    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    cmd = [
        os.path.join(root, 'run_xnavdp_pointgoal_client.sh'),
        '--goal_x', f'{goal_odom_x:.4f}',
        '--goal_y', f'{goal_odom_y:.4f}',
        '--port', str(args.port),
        '--speed', str(args.speed),
        '--arrive_dist', str(args.arrive_dist),
    ]
    print('launch:', ' '.join(cmd))
    log_path = '/tmp/xnavdp_e2e_client.log'
    log_file = open(log_path, 'w', encoding='utf-8')
    proc = subprocess.Popen(cmd, stdout=log_file, stderr=subprocess.STDOUT, text=True)
    arrived = False
    min_dist = float('inf')
    start = time.time()
    while time.time() - start < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.pose is not None:
            cur_odom = node.pose
            # 用 odom 系目标距离判断到达（与客户端一致）
            dist = math.hypot(goal_odom_x - cur_odom[0], goal_odom_y - cur_odom[1])
            min_dist = min(min_dist, dist)
            if dist <= args.arrive_dist:
                arrived = True
                break
        if proc.poll() is not None:
            break
    print(f'arrived={arrived} min_dist={min_dist:.2f} elapsed={time.time()-start:.1f}s')
    log_file.write(f'\n=== arrived={arrived} min_dist={min_dist:.3f} ===\n')
    log_file.close()

    proc.terminate()
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
    print('client log:', log_path)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if arrived else 2


if __name__ == '__main__':
    sys.exit(main())