#!/usr/bin/env python3
"""generate_separate_urdfs_left.py — 生成独立的左手灵巧手 URDF

输出：
  - urdf/ghand5_left.urdf : GHand5 左手（18 关节）

将 effort=0 / velocity=0 改为 100，网格路径替换为项目内路径。
"""

from pathlib import Path
import re

PKG_ROOT = Path(__file__).resolve().parents[1]

# 源文件 — 左手原始 URDF
HAND_SRC = Path.home() / "rmg_ws/src/ghand_assets/ghand5_system/urdf/G5_left.urdf"

# 输出文件
HAND_OUT = PKG_ROOT / "urdf/ghand5_left.urdf"

# 网格路径替换
HAND_MESH_OLD = "ghand5_system/meshes/hands/visual/left/"
HAND_MESH_NEW = "package://RMGhand/meshes/hand/left/"


def generate_hand() -> None:
    if not HAND_SRC.exists():
        # 备选：从已有的左手 URDF 读取
        alt = PKG_ROOT / "urdf/ghand5_left.urdf"
        if alt.exists():
            print(f"[INFO] Source not found, using existing: {alt}")
            return
        raise FileNotFoundError(f"Left hand source not found: {HAND_SRC}")

    text = HAND_SRC.read_text(encoding="utf-8")

    # 1. 网格路径替换
    text = text.replace(HAND_MESH_OLD, HAND_MESH_NEW)

    # 2. effort/velocity 从 0 改为 100
    text = re.sub(r'effort="0"', 'effort="100"', text)
    text = re.sub(r'velocity="0"', 'velocity="100"', text)

    # 3. 改 robot 名
    text = re.sub(r'name="G5-left"', 'name="ghand5_left"', text)
    text = re.sub(r'name="ghand5-left"', 'name="ghand5_left"', text)

    HAND_OUT.write_text(text, encoding="utf-8")
    print(f"[INFO] Wrote left hand URDF: {HAND_OUT}")


def main() -> None:
    generate_hand()

    # 简单验证
    import xml.etree.ElementTree as ET
    if HAND_OUT.exists():
        root = ET.parse(HAND_OUT).getroot()
        joints = [j.get("name") for j in root.findall("joint")]
        print(f"[INFO] {HAND_OUT.name}: {len(joints)} joints -> {joints}")


if __name__ == "__main__":
    main()