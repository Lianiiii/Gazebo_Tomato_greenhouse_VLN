#!/usr/bin/env python3
# 中文说明：临时验证 /camera/points、TF、并可选摘要 costmap。
# 接口：订阅 /camera/points、/local_costmap/costmap；查 TF。

import struct
import time
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener


def check_points(seconds=5.0):
    rclpy.init()
    node = rclpy.create_node('tmp_check_points')
    got = {}

    def cb(msg: PointCloud2):
        offs = {f.name: f.offset for f in msg.fields}
        n = msg.width * msg.height
        if not all(k in offs for k in ('x', 'y', 'z')):
            got.update(frame=msg.header.frame_id, n=n, err='no xyz')
            return
        zs = []
        step = max(1, n // 1500)
        for i in range(0, n, step):
            b = i * msg.point_step
            try:
                x = struct.unpack_from('<f', msg.data, b + offs['x'])[0]
                y = struct.unpack_from('<f', msg.data, b + offs['y'])[0]
                z = struct.unpack_from('<f', msg.data, b + offs['z'])[0]
            except Exception:
                continue
            if x == x and y == y and z == z:
                zs.append(z)
        got.update(
            frame=msg.header.frame_id,
            n=n,
            sampled=len(zs),
            zmin=(min(zs) if zs else None),
            zmax=(max(zs) if zs else None),
        )

    node.create_subscription(PointCloud2, '/camera/points', cb, qos_profile_sensor_data)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds and not got:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    print('POINTS', got or 'NO_MSG')
    return bool(got)


def check_tf(seconds=4.0):
    rclpy.init()
    node = rclpy.create_node('tmp_check_tf')
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    buf = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buf, node)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    pairs = [
        ('odom', 'base_link'),
        ('base_link', 'camera_link'),
        ('camera_link', 'camera_depth_optical_frame'),
        ('odom', 'camera_depth_optical_frame'),
    ]
    for a, b in pairs:
        try:
            t = buf.lookup_transform(a, b, rclpy.time.Time())
            tr = t.transform.translation
            print(f'TF_OK {a}->{b}: ({tr.x:.3f},{tr.y:.3f},{tr.z:.3f})')
        except Exception as e:
            print(f'TF_FAIL {a}->{b}: {e}')
    node.destroy_node()
    rclpy.shutdown()


def check_costmap(topic='/local_costmap/costmap', seconds=5.0):
    rclpy.init()
    node = rclpy.create_node('tmp_check_costmap')
    got = {}

    def cb(msg: OccupancyGrid):
        data = list(msg.data)
        got.update(
            frame=msg.header.frame_id,
            wh=(msg.info.width, msg.info.height, msg.info.resolution),
            nz=sum(1 for v in data if v > 0),
            lethal=sum(1 for v in data if v >= 99),
            unk=sum(1 for v in data if v < 0),
            origin=(msg.info.origin.position.x, msg.info.origin.position.y),
        )

    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(OccupancyGrid, topic, cb, qos)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds and not got:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    print('COSTMAP', topic, got or 'NO_MSG')
    return bool(got)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'all'
    if mode in ('all', 'points'):
        check_points()
    if mode in ('all', 'tf'):
        check_tf()
    if mode in ('all', 'costmap'):
        check_costmap('/local_costmap/costmap')
        check_costmap('/controller_server/local_costmap/costmap')


if __name__ == '__main__':
    main()
