#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 中文说明：把 world 里带标记区块中的 include 逐条 spawn 进"正在运行"的 Gazebo，
#           用于不重启仿真就预览布局。配合 tools/extend_strip_trusses.py 使用。
# 服务：/spawn_entity（gazebo_msgs/srv/SpawnEntity）、/delete_entity
# 用法：python3 tools/hotload_world_block.py <world文件>
#       python3 tools/hotload_world_block.py <world文件> --delete   # 只删除已热加载的实体
import sys
import time
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity, DeleteEntity

MARK_BEGIN = "<!-- BEGIN extended-strip-trusses"
MARK_END = "<!-- END extended-strip-trusses -->"

MODELS_ROOT = Path(
    "/home/ylubt2204/tomato_ws/install/tomato_farm_simulator/share/tomato_farm_simulator/models"
)


def read_block(world):
    text = Path(world).read_text(encoding="utf-8")
    i = text.index(MARK_BEGIN)
    j = text.index(MARK_END) + len(MARK_END)
    return text[i:j]


def model_sdf(uri):
    name = uri[len("model://"):].split("/")[0]
    return (MODELS_ROOT / name / "model.sdf").read_text(encoding="utf-8")


def main():
    world = sys.argv[1]
    delete_only = "--delete" in sys.argv[2:]

    block = read_block(world)
    root = ET.fromstring(f"<world>{block}</world>")
    items = []
    for inc in root.iter("include"):
        items.append(
            (
                (inc.findtext("name") or "").strip(),
                (inc.findtext("uri") or "").strip(),
                (inc.findtext("pose") or "").strip(),
            )
        )

    rclpy.init()
    node = Node("world_block_hotloader")
    scli = node.create_client(SpawnEntity, "/spawn_entity")
    dcli = node.create_client(DeleteEntity, "/delete_entity")
    scli.wait_for_service(timeout_sec=10.0)
    dcli.wait_for_service(timeout_sec=10.0)

    def call(cli, req):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
        return fut.result()

    if delete_only:
        for name, _, _ in items:
            r = call(dcli, DeleteEntity.Request(name=name))
            print(f"delete {name}: {r.success}")
        return 0

    ok = 0
    for name, uri, pose in items:
        # 先删同名残留
        call(dcli, DeleteEntity.Request(name=name))
        req = SpawnEntity.Request()
        req.name = name
        req.xml = model_sdf(uri)
        req.robot_namespace = ""
        req.reference_frame = "world"
        req.initial_pose.position.x, req.initial_pose.position.y, req.initial_pose.position.z = (
            float(v) for v in pose.split()[:3]
        )
        r, p, y = (float(v) for v in pose.split()[3:6])
        import math

        cy, sy = math.cos(y / 2), math.sin(y / 2)
        cp, sp = math.cos(p / 2), math.sin(p / 2)
        cr, sr = math.cos(r / 2), math.sin(r / 2)
        req.initial_pose.orientation.x = sr * cp * cy - cr * sp * sy
        req.initial_pose.orientation.y = cr * sp * cy + sr * cp * sy
        req.initial_pose.orientation.z = cr * cp * sy - sr * sp * cy
        req.initial_pose.orientation.w = cr * cp * cy + sr * sp * sy

        res = call(scli, req)
        ok += 1 if res.success else 0
        if not res.success:
            print(f"[FAIL] {name}: {res.status_message}")

    print(f"spawn 成功 {ok}/{len(items)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
