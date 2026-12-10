#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 中文说明：按名字从 world 文件里挑出指定 include，单独 spawn 进运行中的 Gazebo。
#           用于补回热加载时偶发丢失的个别实体。
# 服务：/spawn_entity、/delete_entity
# 用法：python3 tools/respawn_named.py <world文件> <name1> [name2 ...]
import sys
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity, DeleteEntity

MODELS_ROOT = Path(
    "/home/ylubt2204/tomato_ws/install/tomato_farm_simulator/share/tomato_farm_simulator/models"
)


def main():
    world = sys.argv[1]
    wanted = set(sys.argv[2:])
    root = ET.parse(world).getroot()
    items = []
    for inc in root.iter("include"):
        name = (inc.findtext("name") or "").strip()
        if name in wanted:
            items.append((name, (inc.findtext("uri") or "").strip(), (inc.findtext("pose") or "").strip()))

    if not items:
        print("world 里没找到这些名字")
        return 1

    rclpy.init()
    node = Node("respawn_named")
    scli = node.create_client(SpawnEntity, "/spawn_entity")
    dcli = node.create_client(DeleteEntity, "/delete_entity")
    scli.wait_for_service(timeout_sec=10.0)
    dcli.wait_for_service(timeout_sec=10.0)

    def call(cli, req):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
        return fut.result()

    for name, uri, pose in items:
        call(dcli, DeleteEntity.Request(name=name))
        mname = uri[len("model://"):].split("/")[0]
        req = SpawnEntity.Request()
        req.name = name
        req.xml = (MODELS_ROOT / mname / "model.sdf").read_text(encoding="utf-8")
        req.robot_namespace = ""
        req.reference_frame = "world"
        vals = [float(v) for v in pose.split()]
        req.initial_pose.position.x, req.initial_pose.position.y, req.initial_pose.position.z = vals[:3]
        r, p, y = vals[3:6]
        cy, sy = math.cos(y / 2), math.sin(y / 2)
        cp, sp = math.cos(p / 2), math.sin(p / 2)
        cr, sr = math.cos(r / 2), math.sin(r / 2)
        req.initial_pose.orientation.x = sr * cp * cy - cr * sp * sy
        req.initial_pose.orientation.y = cr * sp * cy + sr * cp * sy
        req.initial_pose.orientation.z = cr * cp * sy - sr * sp * cy
        req.initial_pose.orientation.w = cr * cp * cy + sr * sp * sy
        res = call(scli, req)
        print(f"{name}: {res.success} {res.status_message if not res.success else ''}")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
