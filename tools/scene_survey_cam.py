#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 中文说明：在 Gazebo 场景里临时放一个俯视相机，用来"看"大棚布局并截图。
# 依赖：gazebo_ros_camera 插件（/opt/ros/humble/lib/libgazebo_ros_camera.so）
# 话题：/survey_cam/image_raw（sensor_msgs/Image）
# 用法：python3 tools/scene_survey_cam.py <x> <y> <z> <pitch> <yaw> <out.png> [fov]
#       pitch 单位为弧度，+1.5708 表示垂直向下；fov 为水平视场角（弧度，默认 1.6）。
import sys
import time
import subprocess

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv_bridge

from gazebo_msgs.srv import SpawnEntity, DeleteEntity

NAME = "survey_cam"

SDF_TMPL = """<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <pose>{x} {y} {z} 0 {pitch} {yaw}</pose>
    <link name="link">
      <gravity>false</gravity>
      <inertial>
        <mass>0.01</mass>
        <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <sensor name="cam" type="camera">
        <update_rate>5</update_rate>
        <camera>
          <horizontal_fov>{fov}</horizontal_fov>
          <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>200</far></clip>
        </camera>
        <plugin name="cam_plugin" filename="libgazebo_ros_camera.so">
          <ros>
            <namespace>/survey_cam</namespace>
          </ros>
          <camera_name>cam</camera_name>
          <frame_name>survey_cam_link</frame_name>
        </plugin>
      </sensor>
    </link>
  </model>
</sdf>
"""


def main():
    x, y, z, pitch, yaw = (float(a) for a in sys.argv[1:6])
    out = sys.argv[6]
    fov = float(sys.argv[7]) if len(sys.argv) > 7 else 1.6
    rclpy.init()
    node = Node("scene_survey_cam")

    sdf = SDF_TMPL.format(name=NAME, x=x, y=y, z=z, pitch=pitch, yaw=yaw, fov=fov)

    # 先删掉可能残留的同名模型
    dcli = node.create_client(DeleteEntity, "/delete_entity")
    if dcli.wait_for_service(timeout_sec=5.0):
        dcli.call_async(DeleteEntity.Request(name=NAME))
        time.sleep(0.5)

    scli = node.create_client(SpawnEntity, "/spawn_entity")
    if not scli.wait_for_service(timeout_sec=10.0):
        print("spawn_entity 服务不可用")
        return 1
    req = SpawnEntity.Request()
    req.name = NAME
    req.xml = sdf
    req.robot_namespace = ""
    req.reference_frame = "world"
    fut = scli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
    print("spawn:", fut.result())

    bridge = cv_bridge.CvBridge()
    got = {}

    def cb(msg):
        if "img" in got:
            return
        got["img"] = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    node.create_subscription(Image, "/survey_cam/cam/image_raw", cb, 1)

    t0 = time.time()
    while "img" not in got and time.time() - t0 < 30.0:
        rclpy.spin_once(node, timeout_sec=0.2)

    if "img" in got:
        import cv2
        cv2.imwrite(out, got["img"])
        print("saved", out)
    else:
        print("没收到图像")

    # 清理临时相机
    dcli.call_async(DeleteEntity.Request(name=NAME))
    time.sleep(0.3)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
