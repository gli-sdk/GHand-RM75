#!/usr/bin/env python3
"""generate_separate_urdfs.py — 生成独立的机械臂和灵巧手 URDF

输出：
  - /home/gl/RMGhand/urdf/rm75b_arm.urdf    : RM75-B 机械臂（7 关节）
  - /home/gl/RMGhand/urdf/ghand5_right.urdf : GHand5 右手（18 关节，官方命名）

灵巧手 URDF 使用 ghand-ros2 官方关节名（index_mcp_aa / thumb_dip），
网格路径指向 ghand_description 包（已含官方网格），
并保留 effort=100 / velocity=100 的限位，避免和真实硬件驱动不匹配。

机械臂 URDF 网格路径使用 file:// 绝对路径，Isaac Lab 和 ROS2 都能解析。
"""

from pathlib import Path
import re

# 源文件
ARM_SRC = Path("/home/gl/RM75-B/urdf/RM75-B.urdf")
HAND_SRC = Path("/home/gl/rmg_ws/src/ghand_assets/ghand5_system/urdf/G5_right.urdf")

# 输出文件
ARM_OUT = Path("/home/gl/RMGhand/urdf/rm75b_arm.urdf")
HAND_OUT = Path("/home/gl/RMGhand/urdf/ghand5_right.urdf")

# 网格路径替换
ARM_MESH_OLD = "package://RM75-B/meshes/"
ARM_MESH_NEW = "file:///home/gl/RMGhand/meshes/arm/"

HAND_MESH_OLD = "ghand5_system/meshes/hands/visual/right/"
HAND_MESH_NEW = "package://ghand_description/meshes/hands/visual/right/"


def generate_arm() -> None:
    text = ARM_SRC.read_text(encoding="utf-8")
    text = text.replace(ARM_MESH_OLD, ARM_MESH_NEW)
    text = text.replace('name="RM75-B"', 'name="rm75b_arm"')
    ARM_OUT.write_text(text, encoding="utf-8")
    print(f"[INFO] Wrote arm URDF : {ARM_OUT}")


def generate_hand() -> None:
    text = HAND_SRC.read_text(encoding="utf-8")

    # 1. 网格路径换成 ghand_description 包路径
    text = text.replace(HAND_MESH_OLD, HAND_MESH_NEW)

    # 2. 把 effort="0" velocity="0" 改成 100，避免 Isaac Lab / Gazebo 无法驱动
    text = re.sub(r'effort="0"', 'effort="100"', text)
    text = re.sub(r'velocity="0"', 'velocity="100"', text)

    # 3. 改 robot 名
    text = text.replace('name="G5-right"', 'name="ghand5_right"')

    HAND_OUT.write_text(text, encoding="utf-8")
    print(f"[INFO] Wrote hand URDF: {HAND_OUT}")


def main() -> None:
    if not ARM_SRC.exists():
        raise FileNotFoundError(f"Arm source not found: {ARM_SRC}")
    if not HAND_SRC.exists():
        raise FileNotFoundError(f"Hand source not found: {HAND_SRC}")

    generate_arm()
    generate_hand()

    # 简单验证
    import xml.etree.ElementTree as ET
    for path in (ARM_OUT, HAND_OUT):
        root = ET.parse(path).getroot()
        joints = [j.get("name") for j in root.findall("joint")]
        print(f"[INFO] {path.name}: {len(joints)} joints -> {joints}")


if __name__ == "__main__":
    main()
