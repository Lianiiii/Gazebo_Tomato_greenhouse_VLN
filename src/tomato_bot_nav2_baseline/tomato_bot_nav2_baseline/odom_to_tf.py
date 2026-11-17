# 中文说明：从 /odom 发布 TF odom→base_link。
# 用途：Gazebo 偶发未及时提供 odom TF 时，保证 local_costmap / TEB 能激活。
# 若系统里已有同名 TF，TF 树会出现多源警告；优先依赖仿真原生 TF，本节点作兜底。
#
# ROS 接口：
#   订阅 /odom (nav_msgs/Odometry)
#   发布 TF（tf2_ros.TransformBroadcaster）：header.frame_id → child_frame_id
#     默认 odom → base_link

from __future__ import annotations

import argparse
import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from tf2_ros import TransformBroadcaster


class OdomToTf(Node):
    """把 Odometry 位姿转成 TF。"""

    def __init__(self, odom_topic: str, prefer_msg_frames: bool):
        super().__init__('teb_odom_to_tf')
        self._prefer_msg_frames = prefer_msg_frames
        self._odom_frame = 'odom'
        self._base_frame = 'base_link'
        self._br = TransformBroadcaster(self)
        # 对齐 tomato_bot_diff_drive：RELIABLE KEEP_LAST(1) VOLATILE
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Odometry, odom_topic, self._cb, qos)
        self.get_logger().info(
            f'odom→TF 中继: sub={odom_topic}, default frames '
            f'{self._odom_frame}→{self._base_frame}'
        )

    def _cb(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        if self._prefer_msg_frames and msg.header.frame_id:
            t.header.frame_id = msg.header.frame_id
        else:
            t.header.frame_id = self._odom_frame
        if self._prefer_msg_frames and msg.child_frame_id:
            t.child_frame_id = msg.child_frame_id
        else:
            t.child_frame_id = self._base_frame
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self._br.sendTransform(t)


def main(argv=None):
    if argv is None:
        argv = sys.argv[1:]
    if argv and argv[0] == '--':
        argv = argv[1:]
    p = argparse.ArgumentParser(description='Publish TF from /odom')
    p.add_argument('--odom_topic', default='/odom')
    p.add_argument(
        '--prefer_msg_frames', action='store_true', default=True,
        help='使用 Odometry 中的 frame_id/child_frame_id')
    p.add_argument(
        '--no_prefer_msg_frames', action='store_false', dest='prefer_msg_frames')
    args, ros_args = p.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = OdomToTf(args.odom_topic, args.prefer_msg_frames)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
