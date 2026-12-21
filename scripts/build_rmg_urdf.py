#!/usr/bin/env python3
"""Merge RM75-B arm URDF with GHand5 right hand URDF into a single RMGhand.urdf.

The hand's root link is renamed from ``base_link`` to ``hand_base_link`` to avoid
conflict with the arm's ``base_link``. A fixed ``hand_mount`` joint is inserted
between ``link_7`` and ``hand_base_link``. Tune ``HAND_MOUNT_XYZ/RPY`` below to
align the palm with the arm wrist flange.
"""

from __future__ import annotations

import argparse
import re
import xml.etree.ElementTree as ET
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]

# ---------------------------------------------------------------------------
# Tune these to calibrate the hand orientation on the RM75-B wrist.
# ---------------------------------------------------------------------------
HAND_MOUNT_XYZ = (0.0, 0.0, 0.0)
HAND_MOUNT_RPY = (0.0, 0.0, 0.0)

HAND_EFFORT = 100.0
HAND_VELOCITY = 100.0

ARM_PACKAGE_PREFIX = "package://RM75-B/meshes/"
ARM_NEW_PREFIX = "package://RMGhand/meshes/arm/"

HAND_MESH_PREFIX_OLD = "ghand5_system/meshes/hands/visual/right/"
HAND_MESH_PREFIX_NEW = "package://RMGhand/meshes/hand/right/"

HAND_OLD_BASE = "base_link"
HAND_NEW_BASE = "hand_base_link"


def indent(elem: ET.Element, level: int = 0) -> None:
    """Add pretty-print indentation to an ElementTree element."""
    i = "\n" + "  " * level
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = i + "  "
        if not elem.tail or not elem.tail.strip():
            elem.tail = i
        for child in elem:
            indent(child, level + 1)
        if not child.tail or not child.tail.strip():
            child.tail = i
    else:
        if level and (not elem.tail or not elem.tail.strip()):
            elem.tail = i


def rename_base_link(text: str, old: str, new: str) -> str:
    """Rename URDF link references robustly.

    Matches ``name="base_link"``, ``link="base_link"`` and ``<link name="base_link">``.
    """
    text = re.sub(rf'(<link\s+name="){old}(")', rf"\g<1>{new}\g<2>", text)
    text = re.sub(rf'(link="){old}(")', rf"\g<1>{new}\g<2>", text)
    text = re.sub(rf'(name="){old}(")', rf"\g<1>{new}\g<2>", text)
    return text


def load_arm_urdf(path: Path) -> ET.Element:
    text = path.read_text(encoding="utf-8")
    text = text.replace(ARM_PACKAGE_PREFIX, ARM_NEW_PREFIX)
    root = ET.fromstring(text)
    # Rename root robot name later; keep arm subtree as-is.
    return root


def load_hand_urdf(path: Path) -> ET.Element:
    text = path.read_text(encoding="utf-8")
    text = text.replace(HAND_MESH_PREFIX_OLD, HAND_MESH_PREFIX_NEW)
    text = rename_base_link(text, HAND_OLD_BASE, HAND_NEW_BASE)
    root = ET.fromstring(text)
    return root


def patch_hand_limits(root: ET.Element) -> None:
    """Set non-zero effort/velocity limits so the USD importer creates usable drives."""
    for joint in root.findall("joint"):
        limit = joint.find("limit")
        if limit is None:
            continue
        # Only patch when current values are zero/empty for both effort and velocity.
        eff = limit.get("effort")
        vel = limit.get("velocity")
        try:
            if eff is not None and float(eff) == 0.0 and vel is not None and float(vel) == 0.0:
                limit.set("effort", str(HAND_EFFORT))
                limit.set("velocity", str(HAND_VELOCITY))
        except ValueError:
            pass


def build_merged_urdf(
    arm_path: Path,
    hand_path: Path,
    output_path: Path,
    mount_xyz: tuple[float, float, float] | None = None,
    mount_rpy: tuple[float, float, float] | None = None,
) -> None:
    arm_root = load_arm_urdf(arm_path)
    hand_root = load_hand_urdf(hand_path)
    patch_hand_limits(hand_root)

    out_root = ET.Element("robot", {"name": "RMGhand"})

    # Copy arm links and joints.
    for elem in arm_root:
        if elem.tag in ("link", "joint", "material"):
            out_root.append(elem)

    # Insert fixed hand mount joint.
    mount_xyz = mount_xyz or HAND_MOUNT_XYZ
    mount_rpy = mount_rpy or HAND_MOUNT_RPY
    mount_joint = ET.SubElement(out_root, "joint", {"name": "hand_mount", "type": "fixed"})
    ET.SubElement(
        mount_joint,
        "origin",
        {
            "xyz": f"{mount_xyz[0]} {mount_xyz[1]} {mount_xyz[2]}",
            "rpy": f"{mount_rpy[0]} {mount_rpy[1]} {mount_rpy[2]}",
        },
    )
    ET.SubElement(mount_joint, "parent", {"link": "link_7"})
    ET.SubElement(mount_joint, "child", {"link": HAND_NEW_BASE})

    # Copy hand links and joints.
    for elem in hand_root:
        if elem.tag in ("link", "joint", "material"):
            out_root.append(elem)

    indent(out_root)
    tree = ET.ElementTree(out_root)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_path, encoding="utf-8", xml_declaration=True)
    print(f"[INFO] Wrote merged URDF: {output_path}")
    print(f"[INFO] hand_mount origin xyz={mount_xyz} rpy={mount_rpy}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Build merged RMGhand URDF")
    parser.add_argument("--arm", type=Path, default=Path.home() / "RM75-B/urdf/RM75-B.urdf")
    parser.add_argument("--hand", type=Path, default=Path.home() / "GHand/ghand-assets/ghand5_system/urdf/ghand5_right.urdf")
    parser.add_argument("--out", type=Path, default=PKG_ROOT / "urdf/RMGhand.urdf")
    parser.add_argument("--mount-xyz", type=float, nargs=3, default=None)
    parser.add_argument("--mount-rpy", type=float, nargs=3, default=None)
    args = parser.parse_args()

    build_merged_urdf(
        args.arm,
        args.hand,
        args.out,
        mount_xyz=tuple(args.mount_xyz) if args.mount_xyz else None,
        mount_rpy=tuple(args.mount_rpy) if args.mount_rpy else None,
    )


if __name__ == "__main__":
    main()
