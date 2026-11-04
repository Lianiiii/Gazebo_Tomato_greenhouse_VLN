#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 中文说明：静态校验新增的 3 个复杂化场景 world。
# 检查项：XML 可解析 / include 的 model:// 都能在 models 目录找到 /
#         include 的 <name> 全局唯一 / 每个 prop 模型有 model.config + model.sdf。
# 不启动 Gazebo，纯文件检查。用法：python3 tools/validate_complex_scenes.py
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

WS = Path("/home/ylubt2204/tomato_ws")
SRC = WS / "src/aoc_tomato_farm/tomato_farm_simulator"
MODELS = SRC / "models"
SCENES = ["complex_water", "complex_clutter", "complex_mixed"]
BASE = SRC / "worlds/short_metal_4pack/tomato_farm_short_metal_4pack_gazebo_classic.world"


def check(world_path, report):
    root = ET.parse(world_path).getroot()
    names = []
    for inc in root.iter("include"):
        uri = (inc.findtext("uri") or "").strip()
        name = (inc.findtext("name") or "").strip()
        pose = (inc.findtext("pose") or "").strip()
        names.append(name)

        if not uri.startswith("model://"):
            report.append(f"  [FAIL] 非 model:// URI: {uri}")
            continue
        model_name = uri[len("model://"):].split("/")[0]
        mdir = MODELS / model_name
        if not mdir.is_dir():
            report.append(f"  [FAIL] 模型目录不存在: {mdir}")
            continue
        if not (mdir / "model.sdf").is_file():
            report.append(f"  [FAIL] 缺 model.sdf: {mdir}")
        if not (mdir / "model.config").is_file():
            report.append(f"  [FAIL] 缺 model.config: {mdir}")
        if len(pose.split()) != 6:
            report.append(f"  [FAIL] pose 不是 6 个数: {name} -> {pose!r}")

    dups = {n for n in names if names.count(n) > 1}
    if dups:
        report.append(f"  [FAIL] 重复的 include name: {sorted(dups)}")
    return len(names)


def main():
    if not BASE.is_file():
        print(f"找不到基础 world: {BASE}")
        return 1
    base_root = ET.parse(BASE).getroot()
    base_names = {(i.findtext("name") or "").strip() for i in base_root.iter("include")}

    ok = True
    for scene in SCENES:
        world = SRC / "worlds" / scene / f"tomato_farm_{scene}_gazebo_classic.world"
        print(f"\n=== {scene} ===")
        if not world.is_file():
            print(f"  [FAIL] world 不存在: {world}")
            ok = False
            continue
        report = []
        try:
            total = check(world, report)
        except ET.ParseError as exc:
            print(f"  [FAIL] XML 解析失败: {exc}")
            ok = False
            continue

        inst = WS / "install/tomato_farm_simulator/share/tomato_farm_simulator/worlds" / scene / world.name
        if inst.is_file() and inst.read_bytes() == world.read_bytes():
            print(f"  [OK] install 同步一致")
        else:
            print(f"  [FAIL] install 未同步或内容不同: {inst}")
            ok = False

        root = ET.parse(world).getroot()
        names = [(i.findtext("name") or "").strip() for i in root.iter("include")]
        props = [(i.findtext("name"), i.findtext("pose")) for i in root.iter("include")
                 if "prop_" in (i.findtext("uri") or "")]
        print(f"  include 总数: {total}（基础 world {len(base_names)}，新增 {len(props)}）")
        for n, p in props:
            print(f"    + {n:24s} {p}")

        if report:
            ok = False
            for line in report:
                print(line)
        else:
            print("  [OK] 所有 model:// 均可解析，name 唯一，pose 合法")

    print("\n结论:", "全部通过" if ok else "存在问题")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
