#!/usr/bin/env python3
# 中文说明：从 world 文件构建 2D 平面占用图（按指定高度带），用于离线核对
# 车体可达空间与“前方走廊”是否真有障碍，无需 Gazebo 运行。
# 用法：python3 tools/offline_map.py <world> [z_lo] [z_hi]
import math
import sys
import xml.etree.ElementTree as ET

import numpy as np

RES = 0.05
X0, X1 = -3.0, 9.0
Y0, Y1 = 2.0, 10.0


def model_box(path):
    """返回 (sx, sy, sz, cx, cy, cz) 碰撞盒；读不到返回 None。"""
    root = ET.parse(path).getroot()
    for col in root.iter('collision'):
        box = col.find('geometry/box')
        if box is None:
            continue
        sx, sy, sz = (float(v) for v in box.findtext('size').split())
        pose = col.find('pose')
        cx = cy = cz = 0.0
        if pose is not None and pose.text:
            vals = [float(v) for v in pose.text.split()]
            cx, cy, cz = vals[0], vals[1], vals[2]
        return sx, sy, sz, cx, cy, cz
    return None


def main():
    world = sys.argv[1]
    z_lo = float(sys.argv[2]) if len(sys.argv) > 2 else 0.25
    z_hi = float(sys.argv[3]) if len(sys.argv) > 3 else 0.60
    root = ET.parse(world).getroot()

    nx = int((X1 - X0) / RES)
    ny = int((Y1 - Y0) / RES)
    occ = np.zeros((nx, ny), dtype=np.uint8)

    import os
    model_root = os.path.join(os.path.dirname(world), '..', '..', 'models')

    n_used = 0
    for inc in root.iter('include'):
        uri = inc.findtext('uri') or ''
        if not uri.startswith('model://'):
            continue
        pose_txt = inc.findtext('pose') or '0 0 0 0 0 0'
        pv = [float(v) for v in pose_txt.split()] + [0.0] * 6
        px, py, pz, roll, pitch, yaw = pv[:6]
        name = uri.replace('model://', '').split('/')[0]
        sdf = os.path.join(model_root, name, 'model.sdf')
        if not os.path.isfile(sdf):
            continue
        mb = model_box(sdf)
        if mb is None:
            continue
        sx, sy, sz, cx, cy, cz = mb
        # 高度带相交判定（世界系）
        wz_lo = pz + cz - sz / 2.0
        wz_hi = pz + cz + sz / 2.0
        if wz_hi < z_lo or wz_lo > z_hi:
            continue
        n_used += 1
        # 世界系中心
        c, s = math.cos(yaw), math.sin(yaw)
        wcx = px + c * cx - s * cy
        wcy = py + s * cx + c * cy
        # 旋转后 AABB 半长（绕 z 旋转）
        hx = abs(c) * sx / 2.0 + abs(s) * sy / 2.0
        hy = abs(s) * sx / 2.0 + abs(c) * sy / 2.0
        i0 = max(0, int((wcx - hx - X0) / RES))
        i1 = min(nx, int(math.ceil((wcx + hx - X0) / RES)))
        j0 = max(0, int((wcy - hy - Y0) / RES))
        j1 = min(ny, int(math.ceil((wcy + hy - Y0) / RES)))
        if i1 > i0 and j1 > j0:
            occ[i0:i1, j0:j1] = 1

    print('obstacles in band [%.2f,%.2f]: %d models' % (z_lo, z_hi, n_used))

    def probe(x, y, label):
        i = int((x - X0) / RES)
        j = int((y - Y0) / RES)
        blocked = occ[i, j]
        print('  %-22s (%.2f, %.2f): %s' % (label, x, y, 'OCCUPIED' if blocked else 'free'))
        return blocked

    print('\n机器人出生点与目标:')
    probe(-1.32, 6.13, 'spawn')
    probe(2.15, 5.91, 'goal')

    # 打印出生点周围 y=6.1 一行的 x 方向占用剖面
    print('\ny=6.10 行的 x 占用剖面 (spawn x=-1.32 → goal x=2.15):')
    yy = 6.10
    j = int((yy - Y0) / RES)
    runs = []
    cur = None
    for i in range(int((-2.0 - X0) / RES), int((4.0 - X0) / RES)):
        x = X0 + i * RES
        v = occ[i, j]
        if v != cur:
            runs.append([v, x, x])
            cur = v
        else:
            runs[-1][2] = x
    for v, xa, xb in runs:
        print('  x %6.2f..%6.2f  %s' % (xa, xb, 'BLOCK' if v else 'free'))

    # 沿 x 的不同 y 行长
    for yy in (5.5, 5.9, 6.1, 6.5):
        j = int((yy - Y0) / RES)
        free_x = [X0 + i * RES for i in range(int((-2.0 - X0) / RES), int((4.0 - X0) / RES))
                  if not occ[i, j]]
        if free_x:
            print('y=%.2f: free x span %.2f..%.2f (%d cells)' % (yy, min(free_x), max(free_x), len(free_x)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
