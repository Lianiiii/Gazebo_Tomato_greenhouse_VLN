#!/usr/bin/env python3
# 中文说明：将 /camera/points 按离地高度过滤并降采样，供 TEB local_costmap 使用。
# 目的：
#   1) 去掉地面点（避免 costmap 整片铺灰）
#   2) 大幅减点，避免 VoxelLayer 处理 30 万点卡死
# 重要：
#   - 输出仍在相机光学系，便于 costmap 从真实传感器原点 raytrace；
#     高度判断在 odom 系完成。
#   - 有序点云必须先过滤完整幅，再均匀降到 max_points；
#     若边扫边截断，会只剩图像上方高处点，脚下 short_metal 会丢光。
# ROS 接口：
#   订阅 /camera/points (sensor_msgs/PointCloud2, RELIABLE)
#   发布 /teb/filtered_points (sensor_msgs/PointCloud2, frame=camera_depth_optical_frame)
#   TF：odom <- camera_depth_optical_frame
from __future__ import annotations

import struct
from typing import Tuple

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener


def _quat_rotate(q: Tuple[float, float, float, float], v: Tuple[float, float, float]):
    qx, qy, qz, qw = q
    x, y, z = v
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    return (
        x + qw * tx + (qy * tz - qz * ty),
        y + qw * ty + (qz * tx - qx * tz),
        z + qw * tz + (qx * ty - qy * tx),
    )


class PointsHeightFilter(Node):
    def __init__(self):
        super().__init__('teb_points_height_filter')
        self.declare_parameter('input_topic', '/camera/points')
        self.declare_parameter('output_topic', '/teb/filtered_points')
        self.declare_parameter('height_frame', 'odom')
        # 地面实测 z≈0.10；默认 0.12 留 2cm 余量。勿用 -0.20：
        # world 里 metal 的 -0.34 是模型 pose.z，不是实体高度（实体 0.136~0.356）。
        self.declare_parameter('min_height', 0.12)
        self.declare_parameter('max_height', 1.20)
        self.declare_parameter('min_range', 0.35)
        self.declare_parameter('max_range', 4.5)
        self.declare_parameter('stride', 6)
        self.declare_parameter('max_points', 2500)

        self.input_topic = str(self.get_parameter('input_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.height_frame = str(self.get_parameter('height_frame').value)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.stride = max(1, int(self.get_parameter('stride').value))
        self.max_points = max(100, int(self.get_parameter('max_points').value))

        self._buf = Buffer(cache_time=Duration(seconds=10.0))
        self._listener = TransformListener(self._buf, self)

        # Gazebo 深度点云通常是 RELIABLE；用 RELIABLE 订阅避免收不到。
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
        )
        # 发布用 sensor data（BEST_EFFORT），兼容 RViz / costmap
        self._pub = self.create_publisher(PointCloud2, self.output_topic, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.input_topic, self._cb, sub_qos)

        self._tf_warn_t = 0.0
        self._in_count = 0
        self._out_count = 0
        self._last_stat_t = 0.0
        self.get_logger().info(
            f'points filter: {self.input_topic} -> {self.output_topic} '
            f'z_in_{self.height_frame}=[{self.min_height:.2f},{self.max_height:.2f}] '
            f'stride={self.stride} (output keeps sensor frame)'
        )

    def _cb(self, msg: PointCloud2):
        self._in_count += 1
        try:
            self._process(msg)
        except Exception as e:
            self.get_logger().error(f'filter exception: {e}')

    def _process(self, msg: PointCloud2):
        offs = {f.name: f.offset for f in msg.fields}
        if not all(k in offs for k in ('x', 'y', 'z')):
            return

        try:
            tf = self._buf.lookup_transform(
                self.height_frame,
                msg.header.frame_id,
                rclpy.time.Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.05),
            )
        except Exception:
            try:
                tf = self._buf.lookup_transform(
                    self.height_frame,
                    msg.header.frame_id,
                    rclpy.time.Time(),
                )
            except Exception as e:
                now = self.get_clock().now().nanoseconds * 1e-9
                if now - self._tf_warn_t > 2.0:
                    self.get_logger().warn(
                        f'TF {self.height_frame}<-{msg.header.frame_id} 失败: {e}'
                    )
                    self._tf_warn_t = now
                return

        tr = tf.transform.translation
        rq = tf.transform.rotation
        q = (rq.x, rq.y, rq.z, rq.w)
        tvec = (tr.x, tr.y, tr.z)

        n = msg.width * msg.height
        # 重要：有序深度点云按行优先；若边扫边在 max_points 处截断，
        # 只会留下图像上方（高处）点，脚下 short_metal 会被整块丢掉。
        # 正确做法：stride 扫完整幅 → 高度/距离过滤 → 再均匀降到 max_points。
        candidates: list[tuple[float, float, float]] = []
        min_r2 = self.min_range * self.min_range
        max_r2 = self.max_range * self.max_range
        for i in range(0, n, self.stride):
            base = i * msg.point_step
            try:
                x = struct.unpack_from('<f', msg.data, base + offs['x'])[0]
                y = struct.unpack_from('<f', msg.data, base + offs['y'])[0]
                z = struct.unpack_from('<f', msg.data, base + offs['z'])[0]
            except Exception:
                continue
            if not (x == x and y == y and z == z):
                continue
            r2 = x * x + y * y + z * z
            if r2 < min_r2 or r2 > max_r2:
                continue
            rx, ry, rz = _quat_rotate(q, (x, y, z))
            oz = rz + tvec[2]
            if not (oz == oz):
                continue
            if oz < self.min_height or oz > self.max_height:
                continue
            # 输出保留传感器坐标系，供 costmap 正确 raytrace
            candidates.append((x, y, z))

        kept_n = len(candidates)
        if kept_n > self.max_points:
            step = kept_n / float(self.max_points)
            selected = [candidates[int(i * step)] for i in range(self.max_points)]
        else:
            selected = candidates

        out = bytearray()
        for x, y, z in selected:
            out.extend(struct.pack('<fff', x, y, z))
        kept = len(selected)

        out_msg = PointCloud2()
        out_msg.header.stamp = msg.header.stamp
        out_msg.header.frame_id = msg.header.frame_id
        out_msg.height = 1
        out_msg.width = kept
        out_msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        out_msg.is_bigendian = False
        out_msg.point_step = 12
        out_msg.row_step = 12 * kept
        out_msg.is_dense = True
        out_msg.data = bytes(out)
        self._pub.publish(out_msg)
        self._out_count += 1

        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_stat_t > 3.0:
            self.get_logger().info(
                f'filter ok: in={self._in_count} out_msgs={self._out_count} '
                f'last_candidates={kept_n} last_kept={kept}'
            )
            self._last_stat_t = now

def main():
    rclpy.init()
    node = PointsHeightFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
