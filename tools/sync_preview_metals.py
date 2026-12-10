#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 中文说明：把"运行中 Gazebo"里用户手工拖出的 metal 布局，同步成 world 文件里的布局。
#   用户在 GUI 里把 metal c0 从 x≈-0.0066 拖到了 x≈1.238，原位留了一个 clone；
#   其余 7 个 clone 是用户新增的穿插 metal（现已写进 world 的 fill0~fill7）。
#   本脚本：
#     1) 把 c0 移回 world 里的原位置 (-0.006561, 4.960466)；
#     2) 删除用户拖出来的 8 个 clone metal（它们的位置已由 fill0~fill7 覆盖）。
#   服务：/gazebo/set_entity_state、/delete_entity
# 用法：python3 tools/sync_preview_metals.py
import sys
import math

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import DeleteEntity, SetEntityState
from gazebo_msgs.msg import EntityState

C0_NAME = "metal_234053_sm4col__c0"
C0_POSE = (-0.006561, 4.960466, -0.340000, 0.0, 0.0, -1.563800)

CLONES = [
    "metal_234053_sm4col__c0_clone_0",
    "metal_234053_sm4col__c0_clone",
    "metal_234053_sm4col__c0_clone_clone",
    "metal_234053_sm4col__c0_clone_clone_clone",
    "metal_234053_sm4col__c0_clone_clone_clone_clone",
    "metal_234053_sm4col__c0_clone_clone_clone_clone_clone",
    "metal_234053_sm4col__c0_clone_clone_clone_clone_clone_clone",
    "metal_234053_sm4col__c0_clone_clone_clone_clone_clone_clone_clone",
]


def main():
    rclpy.init()
    node = Node("sync_preview_metals")

    scli = node.create_client(SetEntityState, "/gazebo/set_entity_state")
    dcli = node.create_client(DeleteEntity, "/delete_entity")
    scli.wait_for_service(timeout_sec=10.0)
    dcli.wait_for_service(timeout_sec=10.0)

    def call(cli, req):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
        return fut.result()

    # 1) c0 移回 world 原位
    x, y, z, r, p, yaw = C0_POSE
    st = EntityState()
    st.name = C0_NAME
    st.reference_frame = "world"
    st.pose.position.x, st.pose.position.y, st.pose.position.z = x, y, z
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    st.pose.orientation.x = sr * cp * cy - cr * sp * sy
    st.pose.orientation.y = cr * sp * cy + sr * cp * sy
    st.pose.orientation.z = cr * cp * sy - sr * sp * cy
    st.pose.orientation.w = cr * cp * cy + sr * sp * sy
    req = SetEntityState.Request()
    req.state = st
    res = call(scli, req)
    print(f"set {C0_NAME}: success={res.success}")

    # 2) 删除 clone metal
    for name in CLONES:
        res = call(dcli, DeleteEntity.Request(name=name))
        print(f"delete {name}: success={res.success}")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
