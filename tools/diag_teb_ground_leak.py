#!/usr/bin/env python3
# 中文说明：诊断 /camera/points 变换到 odom 后的高度分布，以及 costmap 占用是否像“整片地面”。
# ROS 接口：订阅 /camera/points、/local_costmap/costmap；查 TF odom<-camera_depth_optical_frame。

from __future__ import annotations

import math
import struct
import time

import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  # register PointStamped


def _quat_rotate(q, v):
    # q=(x,y,z,w), v=(x,y,z)
    qx, qy, qz, qw = q
    x, y, z = v
    # t = 2 * cross(q_vec, v)
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    # v' = v + qw*t + cross(q_vec, t)
    return (
        x + qw * tx + (qy * tz - qz * ty),
        y + qw * ty + (qz * tx - qx * tz),
        z + qw * tz + (qx * ty - qy * tx),
    )


def analyze_points(seconds=6.0):
    rclpy.init()
    node = rclpy.create_node('diag_points_height')
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    buf = Buffer(cache_time=Duration(seconds=20.0))
    TransformListener(buf, node)
    got = {'msg': None}

    def cb(msg: PointCloud2):
        if got['msg'] is None:
            got['msg'] = msg

    node.create_subscription(PointCloud2, '/camera/points', cb, qos_profile_sensor_data)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds and got['msg'] is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    # keep spinning a bit for TF
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.05)

    msg = got['msg']
    if msg is None:
        print('POINTS: NO_MSG')
        node.destroy_node()
        rclpy.shutdown()
        return

    stamp = rclpy.time.Time.from_msg(msg.header.stamp)
    try:
        tf = buf.lookup_transform('odom', msg.header.frame_id, stamp, timeout=Duration(seconds=0.5))
    except Exception:
        try:
            tf = buf.lookup_transform('odom', msg.header.frame_id, rclpy.time.Time())
            print('TF: used latest (stamp lookup failed)')
        except Exception as e:
            print('TF_FAIL', e)
            node.destroy_node()
            rclpy.shutdown()
            return

    tr = tf.transform.translation
    rq = tf.transform.rotation
    q = (rq.x, rq.y, rq.z, rq.w)
    tvec = (tr.x, tr.y, tr.z)
    print(f'POINTS frame={msg.header.frame_id} n={msg.width*msg.height}')
    print(f'TF odom<-{msg.header.frame_id}: t=({tvec[0]:.3f},{tvec[1]:.3f},{tvec[2]:.3f})')

    offs = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    step = max(1, n // 4000)
    zs = []
    xy_near_ground = 0
    total_valid = 0
    bins = {f'{lo:.2f}-{lo+0.05:.2f}': 0 for lo in [i * 0.05 for i in range(0, 30)]}
    for i in range(0, n, step):
        b = i * msg.point_step
        try:
            x = struct.unpack_from('<f', msg.data, b + offs['x'])[0]
            y = struct.unpack_from('<f', msg.data, b + offs['y'])[0]
            z = struct.unpack_from('<f', msg.data, b + offs['z'])[0]
        except Exception:
            continue
        if not (x == x and y == y and z == z):
            continue
        # 光学系：x右 y下 z前；变换到 odom
        rx, ry, rz = _quat_rotate(q, (x, y, z))
        ox, oy, oz = rx + tvec[0], ry + tvec[1], rz + tvec[2]
        if not (ox == ox and oy == oy and oz == oz):
            continue
        if abs(ox) > 1e3 or abs(oy) > 1e3 or abs(oz) > 1e3:
            continue
        total_valid += 1
        zs.append(oz)
        if oz < 0.0:
            bins.setdefault('lt0', 0)
            bins['lt0'] += 1
        else:
            key = max(0, min(29, int(oz / 0.05)))
            lo = key * 0.05
            bins[f'{lo:.2f}-{lo+0.05:.2f}'] += 1
        if 0.0 <= oz < 0.12:
            xy_near_ground += 1

    zs.sort()
    def pct(p):
        if not zs:
            return None
        return zs[min(len(zs) - 1, int(p * (len(zs) - 1)))]

    if not zs:
        print('valid_sampled=0')
    else:
        print(f'valid_sampled={total_valid} z_odom min/p10/p50/p90/max='
              f'{zs[0]:.3f}/{pct(0.1):.3f}/{pct(0.5):.3f}/{pct(0.9):.3f}/{zs[-1]:.3f}')
        print(f'points with 0<=z<0.12 (likely ground-ish): {xy_near_ground}/{total_valid} '
              f'({100.0*xy_near_ground/max(total_valid,1):.1f}%)')
        # 统计若用不同 min_obstacle_height 会剩多少点
        for thr in (0.06, 0.10, 0.15, 0.20, 0.25, 0.30):
            kept = sum(1 for z in zs if thr <= z <= 1.40)
            print(f'  keep if min_h={thr:.2f}: {kept}/{total_valid} ({100.0*kept/total_valid:.1f}%)')
        print('z histogram (odom):')
        for k, v in bins.items():
            if v:
                print(f'  {k}: {v}')

    node.destroy_node()
    rclpy.shutdown()


def analyze_costmap(seconds=5.0):
    rclpy.init()
    node = rclpy.create_node('diag_costmap_spread')
    got = {}

    def cb(msg: OccupancyGrid):
        if got:
            return
        w, h = msg.info.width, msg.info.height
        res = msg.info.resolution
        data = list(msg.data)
        nz = [(i, v) for i, v in enumerate(data) if v > 0]
        lethal = [i for i, v in data if False]
        lethal = [i for i, v in enumerate(data) if v >= 99]
        # occupied cell bounding box in map index
        if nz:
            xs = [i % w for i, _ in nz]
            ys = [i // w for i, _ in nz]
            bbox = (min(xs), max(xs), min(ys), max(ys))
            cover = len(nz) / float(w * h)
        else:
            bbox = None
            cover = 0.0
        got.update(
            frame=msg.header.frame_id,
            wh=(w, h, res),
            nz=len(nz),
            lethal=len(lethal),
            cover=cover,
            bbox_idx=bbox,
            origin=(msg.info.origin.position.x, msg.info.origin.position.y),
        )

    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    for topic in ('/local_costmap/costmap', '/controller_server/local_costmap/costmap'):
        got.clear()
        sub = node.create_subscription(OccupancyGrid, topic, cb, qos)
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds and not got:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_subscription(sub)
        print('COSTMAP', topic, got or 'NO_MSG')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    analyze_points()
    analyze_costmap()
