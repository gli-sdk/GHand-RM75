#!/usr/bin/env python3
"""RM75-B + GHand5 LEFT hand pick-and-place demo in Isaac Lab.

Left-hand version of run_rmg_pick_place.py.
All control/state files use separate paths to allow simultaneous right/left operation.

Run:
    /home/gl/isaac-sim-6.0.1/python.sh -u /home/gl/RMGhand/scripts/run_rmg_left_pick_place.py --mode gui --viz kit

GUI:
    python3 /home/gl/RMGhand/scripts/control_rmg_left_gui.py

FIX: ff_mcp_aa AND index_mcp always use position-teleport instead of PD control.

TABLE SIDE:
    --table-side +x   (default, original side)
    --table-side -x   (opposite side)
    --table-side +y   (left side when facing +x)
    --table-side -y   (right side when facing +x)
    Table surface is flush with pedestal top.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--mode", choices=["auto", "gui"], default="auto")
parser.add_argument("--config", type=str, default="/home/gl/RMGhand/config/pick_place_poses.yaml")
parser.add_argument("--usd", type=str, default="/home/gl/RMGhand/usd/RMGhand_left/RMGhand_left.usda")
parser.add_argument("--control-file", type=str, default="/tmp/rmg_left_control.json")
parser.add_argument("--state-file", type=str, default="/tmp/rmg_left_state.json")
parser.add_argument("--obj-control-file", type=str, default="/tmp/rmg_left_object_ctrl.json")
parser.add_argument("--obj-state-file", type=str, default="/tmp/rmg_left_object_state.json")
parser.add_argument("--record-file", type=str, default="/home/gl/RMGhand/config/rmg_left_recording.json")
parser.add_argument("--enable-ros2", action="store_true",
                    help="Publish joint states to ROS2 for real hardware sync")
parser.add_argument("--table-side", choices=["front", "back", "left", "right"],
                    default="front",
                    help="Which side of pedestal to place the table: "
                         "front=+x (default), back=-x, left=+y, right=-y")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import numpy as np
import torch
import warp as wp
import yaml
import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg, RigidObject, RigidObjectCfg
from isaaclab.controllers import DifferentialIKController, DifferentialIKControllerCfg
from isaaclab.sim import SimulationContext
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

# ---------------------------------------------------------------------------
# Physics constants (same as right hand)
# ---------------------------------------------------------------------------
HAND_SOLVER_POS_ITER = 48
HAND_SOLVER_VEL_ITER = 12
OBJ_SOLVER_POS_ITER = 48
OBJ_SOLVER_VEL_ITER = 12
MAX_DEPEN_VEL = 0.1

ARM_STIFFNESS = 800.0
ARM_DAMPING = 100.0
HAND_STIFFNESS = 200.0
HAND_DAMPING = 100.0
HAND_ARMATURE = 0.05

FRICTION_STATIC = 25.0
FRICTION_DYNAMIC = 18.0
RESTITUTION = 0.0

SMOOTH_ALPHA_SLIDER = 0.85
SMOOTH_ALPHA_ARM = 0.30
SMOOTH_ALPHA_PRESET = 0.85

BOTTLE_RADIUS = 0.023
BOTTLE_HEIGHT = 0.182
BOTTLE_MASS = 0.37
BOTTLE_USD_PATH = Path("/home/gl/RMGhand/meshes/water_bottle.usda")

TABLE_DEPTH = 0.5
TABLE_WIDTH = 0.6
TABLE_THICKNESS = 0.03

# ---------------------------------------------------------------------------
# Paths — LEFT hand versions
# ---------------------------------------------------------------------------
PKG_ROOT = Path("/home/gl/RMGhand")
URDF_PATH = PKG_ROOT / "urdf" / "RMGhand_left.urdf"


def load_config(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def load_joint_limits(urdf_path: Path) -> dict[str, tuple[float, float]]:
    root = ET.parse(urdf_path).getroot()
    limits: dict[str, tuple[float, float]] = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        limit = joint.find("limit")
        if limit is None or name is None:
            continue
        lo = float(limit.get("lower", "-3.14159265"))
        hi = float(limit.get("upper", "3.14159265"))
        limits[name] = (lo, hi)
    return limits


def parse_adjacent_link_pairs(urdf_path: Path) -> list[tuple[str, str]]:
    root = ET.parse(urdf_path).getroot()
    pairs: list[tuple[str, str]] = []
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        pairs.append((parent.get("link"), child.get("link")))
    return pairs


def find_prims_by_name(stage, root_path: str, names: set[str]) -> dict[str, Usd.Prim]:
    root = stage.GetPrimAtPath(root_path)
    result: dict[str, Usd.Prim] = {}
    if not root or not root.IsValid():
        return result
    for prim in Usd.PrimRange(root):
        n = prim.GetName()
        if n in names and n not in result:
            result[n] = prim
    return result


def setup_friction_materials(stage, robot_prim_path, obj_prim_path):
    mat = UsdShade.Material.Define(stage, "/World/HighFrictionMat")
    mapi = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    mapi.CreateStaticFrictionAttr().Set(FRICTION_STATIC)
    mapi.CreateDynamicFrictionAttr().Set(FRICTION_DYNAMIC)
    mapi.CreateRestitutionAttr().Set(RESTITUTION)
    prim = stage.GetPrimAtPath(obj_prim_path)
    if prim and prim.IsValid():
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            mat, UsdShade.Tokens.strongerThanDescendants, "physics")
    robot = stage.GetPrimAtPath(robot_prim_path)
    if robot and robot.IsValid():
        count = 0
        for prim in Usd.PrimRange(robot):
            n = prim.GetName()
            if n.endswith("_link") or n in ("base_link", "hand_base_link"):
                try:
                    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                        mat, UsdShade.Tokens.strongerThanDescendants, "physics")
                    count += 1
                except Exception:
                    pass
        print(f"[INFO] High-friction material bound to {count} robot links")


def setup_adjacent_link_filtering(stage, robot_prim_path, pairs):
    root = stage.GetPrimAtPath(robot_prim_path)
    if not root or not root.IsValid():
        return
    name_to_prim = find_prims_by_name(stage, robot_prim_path, {n for p in pairs for n in p})
    api = UsdPhysics.FilteredPairsAPI.Apply(root)
    targets, count = [], 0
    for a_name, b_name in pairs:
        pa, pb = name_to_prim.get(a_name), name_to_prim.get(b_name)
        if pa and pa.IsValid() and pb and pb.IsValid():
            targets += [pa.GetPath(), pb.GetPath()]
            count += 1
    if targets:
        api.CreateFilteredPairsRel().SetTargets(targets)
        print(f"[INFO] Filtered {count} adjacent link collision pairs")


def setup_thumb_index_filtering(stage, robot_prim_path):
    root = stage.GetPrimAtPath(robot_prim_path)
    if not root or not root.IsValid():
        return
    thumb_prims, index_prims = [], []
    for prim in Usd.PrimRange(root):
        n = prim.GetName()
        if n.startswith("thumb") and n.endswith("_link"):
            thumb_prims.append(prim)
        elif n.startswith("index") and n.endswith("_link"):
            index_prims.append(prim)
    if not thumb_prims or not index_prims:
        return
    api = UsdPhysics.FilteredPairsAPI.Apply(root)
    targets, count = [], 0
    for tp in thumb_prims:
        for ip in index_prims:
            targets += [tp.GetPath(), ip.GetPath()]
            count += 1
    if targets:
        api.CreateFilteredPairsRel().SetTargets(targets)
        print(f"[INFO] Filtered {count} thumb-index collision pairs")


def _apply_contact_offsets(prim, contact_offset, rest_offset):
    if not prim.HasAPI(UsdPhysics.CollisionAPI):
        UsdPhysics.CollisionAPI.Apply(prim)
    pc = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    pc.CreateContactOffsetAttr().Set(contact_offset)
    pc.CreateRestOffsetAttr().Set(rest_offset)


def enable_ccd(prim):
    if not prim or not prim.IsValid():
        return
    attr = prim.GetAttribute("physxRigidBody:disableCCD")
    if not attr or not attr.IsValid():
        attr = prim.CreateAttribute("physxRigidBody:disableCCD", Sdf.ValueTypeNames.Bool)
    attr.Set(False)
    print("[INFO] CCD enabled on", prim.GetPath())


def setup_robot_link_collision_properties(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        return
    count = 0
    for p in Usd.PrimRange(prim):
        if p.IsA(UsdGeom.Gprim) and p.HasAPI(UsdPhysics.CollisionAPI):
            name = p.GetName()
            if any(x in name for x in ("thumb", "index", "middle", "ring", "little")):
                _apply_contact_offsets(p, 0.02, 0.003)
            else:
                _apply_contact_offsets(p, 0.01, 0.001)
            count += 1
    print(f"[INFO] Robot collision offsets set on {count} geometry prim(s)")


def name_to_index(joint_names, name):
    for i, jn in enumerate(joint_names):
        if jn == name:
            return i
    pat = re.compile(r"(?:^|_)" + re.escape(name) + r"(?:$|_)")
    for i, jn in enumerate(joint_names):
        if pat.search(jn):
            return i
    return None


def build_dof_name_map(joint_names, names):
    m = {}
    for name in names:
        idx = name_to_index(joint_names, name)
        if idx is not None:
            m[name] = idx
        else:
            print(f"[WARN] Joint '{name}' not found")
    return m


def make_pose_tensor(joint_names, pose, device):
    arr = np.zeros(len(joint_names), dtype=np.float32)
    for name, val in pose.items():
        idx = name_to_index(joint_names, name)
        if idx is not None:
            arr[idx] = float(val)
    return torch.from_numpy(arr).unsqueeze(0).to(device)


def apply_dip_coupling(tensor, joint_names, ratio=0.67):
    out = tensor.clone()
    for dip, pip in [("index_dip", "index_pip"), ("middle_dip", "middle_pip"),
                     ("ring_dip", "ring_pip"), ("little_dip", "little_pip"),
                     ("thumb_ip", "thumb_mcp")]:
        di, pi = name_to_index(joint_names, dip), name_to_index(joint_names, pip)
        if di is not None and pi is not None:
            out[0, di] = max(0.0, min(1.5708, ratio * float(out[0, pi])))
    return out


def clamp_tensor(tensor, joint_names, limits):
    out = tensor.clone()
    for i, name in enumerate(joint_names):
        if name in limits:
            lo, hi = limits[name]
            out[0, i] = float(np.clip(out[0, i].item(), lo, hi))
    return out


def interpolate_poses(a, b, alpha):
    out = dict(a)
    for k, vb in b.items():
        va = a.get(k, vb)
        out[k] = va + alpha * (vb - va)
    return out


def read_ctrl(path):
    try:
        if os.path.isfile(path):
            with open(path, "r") as f:
                return json.load(f)
    except Exception:
        pass
    return {}


def write_ctrl(path, data):
    tmp = path + ".tmp"
    try:
        with open(tmp, "w") as f:
            json.dump(data, f, indent=2)
        os.replace(tmp, path)
    except Exception as e:
        print(f"[WARN] write_ctrl: {e}")


def write_state(joint_names, positions, path):
    try:
        arr = positions[0].cpu().numpy()
        d = {
            "joint_names": list(joint_names),
            "joint_positions_by_index": {str(i): float(v) for i, v in enumerate(arr)},
        }
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(d, f)
        os.replace(tmp, path)
    except Exception as e:
        print(f"[WARN] write_state: {e}")


def freeze_obj(obj, device):
    pos = obj.data.root_link_pos_w.clone()
    quat = obj.data.root_link_quat_w.clone()
    vel = torch.zeros((1, 6), dtype=torch.float32, device=device)
    obj.write_root_com_velocity_to_sim(vel)
    obj.write_root_link_pose_to_sim(torch.cat([pos, quat], dim=1))


def unfreeze_obj(obj, device):
    vel = torch.zeros((1, 6), dtype=torch.float32, device=device)
    obj.write_root_com_velocity_to_sim(vel)


class JointRecorder:
    IDLE_THRESHOLD = 0.0015

    def __init__(self):
        self.trajectory: list = []
        self.recording = False

    def start(self):
        self.trajectory = []
        self.recording = True

    def stop(self):
        self.recording = False

    def record(self, targets: torch.Tensor, grasp_force: bool, bottle_frozen: bool):
        if not self.recording:
            return
        self.trajectory.append({
            "joints": [float(v) for v in targets.cpu().numpy()],
            "grasp_force": grasp_force,
            "bottle_frozen": bottle_frozen,
        })

    def _get_joints(self, frame) -> list[float]:
        if isinstance(frame, dict):
            return frame["joints"]
        return frame

    def _get_meta(self, frame) -> dict:
        if isinstance(frame, dict):
            return {
                "grasp_force": frame.get("grasp_force", False),
                "bottle_frozen": frame.get("bottle_frozen", True),
            }
        return {"grasp_force": False, "bottle_frozen": True}

    def compress(self):
        if len(self.trajectory) < 3:
            return
        original_len = len(self.trajectory)
        compressed = [self.trajectory[0]]
        last_kept = np.array(self._get_joints(self.trajectory[0]), dtype=np.float32)
        last_meta = self._get_meta(self.trajectory[0])

        for i in range(1, len(self.trajectory) - 1):
            cur_joints = np.array(self._get_joints(self.trajectory[i]), dtype=np.float32)
            cur_meta = self._get_meta(self.trajectory[i])
            max_delta = float(np.max(np.abs(cur_joints - last_kept)))
            meta_changed = (cur_meta.get("grasp_force") != last_meta.get("grasp_force") or
                            cur_meta.get("bottle_frozen") != last_meta.get("bottle_frozen"))
            if max_delta > self.IDLE_THRESHOLD or meta_changed:
                compressed.append(self.trajectory[i])
                last_kept = cur_joints
                last_meta = cur_meta

        compressed.append(self.trajectory[-1])
        self.trajectory = compressed
        print(f"[RECORD] Compressed: {original_len} → {len(self.trajectory)} frames")

    def save(self, path: str):
        data = {
            "format_version": 2,
            "hand": "left",
            "sim_dt": 1.0 / 240.0,
            "record_hz": 60,
            "joint_count": len(self._get_joints(self.trajectory[0])) if self.trajectory else 0,
            "frame_count": len(self.trajectory),
            "trajectory": self.trajectory,
        }
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f)
        os.replace(tmp, path)
        print(f"[RECORD] Saved {len(self.trajectory)} frames to {path}")

    def load(self, path: str) -> bool:
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            self.trajectory = data.get("trajectory", [])
            self.recording = False
            version = data.get("format_version", 1)
            hand = data.get("hand", "unknown")
            print(f"[RECORD] Loaded {len(self.trajectory)} frames from {path} (v{version}, {hand})")
            return bool(self.trajectory)
        except Exception as e:
            print(f"[WARN] Failed to load recording: {e}")
            return False

    def get_frame(self, idx: int, device):
        if not self.trajectory or idx >= len(self.trajectory):
            return None, None
        frame = self.trajectory[idx]
        joints = self._get_joints(frame)
        meta = self._get_meta(frame)
        arr = np.array(joints, dtype=np.float32)
        return torch.from_numpy(arr).to(device), meta


# ---------------------------------------------------------------------------
# Table placement helper
# ---------------------------------------------------------------------------
def compute_table_layout(table_side: str, ped_pos, ped_size, pedestal_top_z):
    """Compute table, support-leg, and bottle positions for the chosen side.

    The table surface is flush with the pedestal top.
    A support leg is placed at the far edge of the table, running from
    the ground plane (z=0) up to the table bottom.

    Returns:
        dict with keys: table_size, table_pos, support_size, support_pos,
                        bottle_spawn_pos, table_surface_z
    """
    ped_x, ped_y, _ = ped_pos[0], ped_pos[1], ped_pos[2]
    ped_sx, ped_sy = ped_size[0], ped_size[1]

    # Table surface flush with pedestal top
    table_surface_z = pedestal_top_z
    table_center_z = table_surface_z - TABLE_THICKNESS / 2.0

    # Support leg: from ground (z=0) to table bottom
    support_thickness = 0.03
    table_bottom_z = table_surface_z - TABLE_THICKNESS
    support_height = max(0.02, table_bottom_z)  # guard against near-zero
    support_center_z = support_height / 2.0

    if table_side == "front":
        # Table extends in +X direction from pedestal
        t_size = (TABLE_DEPTH, TABLE_WIDTH, TABLE_THICKNESS)
        t_x = ped_x + ped_sx / 2.0 + TABLE_DEPTH / 2.0
        t_y = ped_y
        s_size = (support_thickness, TABLE_WIDTH, support_height)
        s_x = ped_x + ped_sx / 2.0 + TABLE_DEPTH - support_thickness / 2.0
        s_y = ped_y

    elif table_side == "back":
        # Table extends in -X direction from pedestal
        t_size = (TABLE_DEPTH, TABLE_WIDTH, TABLE_THICKNESS)
        t_x = ped_x - ped_sx / 2.0 - TABLE_DEPTH / 2.0
        t_y = ped_y
        s_size = (support_thickness, TABLE_WIDTH, support_height)
        s_x = ped_x - ped_sx / 2.0 - TABLE_DEPTH + support_thickness / 2.0
        s_y = ped_y

    elif table_side == "left":
        # Table extends in +Y direction from pedestal
        t_size = (TABLE_WIDTH, TABLE_DEPTH, TABLE_THICKNESS)
        t_x = ped_x
        t_y = ped_y + ped_sy / 2.0 + TABLE_DEPTH / 2.0
        s_size = (TABLE_WIDTH, support_thickness, support_height)
        s_x = ped_x
        s_y = ped_y + ped_sy / 2.0 + TABLE_DEPTH - support_thickness / 2.0

    elif table_side == "right":
        # Table extends in -Y direction from pedestal
        t_size = (TABLE_WIDTH, TABLE_DEPTH, TABLE_THICKNESS)
        t_x = ped_x
        t_y = ped_y - ped_sy / 2.0 - TABLE_DEPTH / 2.0
        s_size = (TABLE_WIDTH, support_thickness, support_height)
        s_x = ped_x
        s_y = ped_y - ped_sy / 2.0 - TABLE_DEPTH + support_thickness / 2.0

    else:
        raise ValueError(f"Unknown table_side: {table_side!r}")

    table_pos = (t_x, t_y, table_center_z)
    support_pos = (s_x, s_y, support_center_z)
    bottle_spawn = (t_x, t_y, table_surface_z + BOTTLE_HEIGHT / 2.0 + 0.002)

    return {
        "table_size": t_size,
        "table_pos": table_pos,
        "support_size": s_size,
        "support_pos": support_pos,
        "support_height": support_height,
        "bottle_spawn_pos": bottle_spawn,
        "table_surface_z": table_surface_z,
    }


def main():
    cfg = load_config(args_cli.config)
    limits = load_joint_limits(URDF_PATH)
    adjacent_pairs = parse_adjacent_link_pairs(URDF_PATH)

    recorder = JointRecorder()
    if os.path.isfile(args_cli.record_file):
        recorder.load(args_cli.record_file)

    arm_poses = cfg["arm_poses"]
    hand_poses = cfg["hand_poses"]
    timings = cfg["timings"]
    home_arm = arm_poses["home"]
    home_hand = hand_poses["open"]
    pregrasp_arm = arm_poses["pregrasp"]
    pregrasp_hand = hand_poses.get("pregrasp", home_hand)
    grasp_hand = hand_poses["grasp"]
    bottle_grasp_hand = hand_poses.get("bottle_grasp", grasp_hand)
    initial_pose = {**home_arm, **home_hand}

    sim_cfg = sim_utils.SimulationCfg(dt=1.0 / 240.0, render_interval=1, gravity=(0.0, 0.0, -9.81))
    sim = SimulationContext(sim_cfg)
    sim_dt = sim.get_physics_dt()
    sim.set_camera_view(eye=[0.8, -0.5, 0.6], target=[0.4, 0.0, 0.3])
    stage = sim.stage

    sim_utils.GroundPlaneCfg().func("/World/GroundPlane", sim_utils.GroundPlaneCfg())
    sim_utils.DomeLightCfg(intensity=2000.0).func("/World/Light", sim_utils.DomeLightCfg(intensity=2000.0))

    pedestal_cfg = RigidObjectCfg(
        prim_path="/World/Pedestal",
        spawn=sim_utils.CuboidCfg(
            size=tuple(cfg["scene"]["pedestal"]["size"]),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True, kinematic_enabled=True),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=0.005, rest_offset=0.0),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.35, 0.35, 0.35)),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(cfg["scene"]["pedestal"]["pos"])),
    )
    pedestal = RigidObject(pedestal_cfg)

    ped_pos = cfg["scene"]["pedestal"]["pos"]
    ped_size = cfg["scene"]["pedestal"]["size"]
    pedestal_top_z = ped_pos[2] + ped_size[2] / 2.0

    # -----------------------------------------------------------------------
    # Compute table / support / bottle positions based on --table-side
    # -----------------------------------------------------------------------
    layout = compute_table_layout(args_cli.table_side, ped_pos, ped_size, pedestal_top_z)

    table_size = layout["table_size"]
    table_pos = layout["table_pos"]
    support_size = layout["support_size"]
    support_pos = layout["support_pos"]
    support_height = layout["support_height"]
    bottle_spawn_pos = layout["bottle_spawn_pos"]
    table_height = layout["table_surface_z"]

    print(f"[INFO] LEFT HAND simulation")
    print(f"[INFO] Pedestal top Z: {pedestal_top_z:.3f}")
    print(f"[INFO] Table side: {args_cli.table_side}")
    print(f"[INFO] Table surface Z: {table_height:.3f}  (flush with pedestal)")
    print(f"[INFO] Table pos: ({table_pos[0]:.3f}, {table_pos[1]:.3f}, {table_pos[2]:.3f})")
    print(f"[INFO] Table size: ({table_size[0]:.3f}, {table_size[1]:.3f}, {table_size[2]:.3f})")
    print(f"[INFO] Support pos: ({support_pos[0]:.3f}, {support_pos[1]:.3f}, {support_pos[2]:.3f})")
    print(f"[INFO] Bottle spawn: ({bottle_spawn_pos[0]:.3f}, {bottle_spawn_pos[1]:.3f}, {bottle_spawn_pos[2]:.3f})")

    support_cfg = RigidObjectCfg(
        prim_path="/World/TableSupport",
        spawn=sim_utils.CuboidCfg(
            size=support_size,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True, kinematic_enabled=True),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=0.005, rest_offset=0.0),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.55, 0.40, 0.28)),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=support_pos),
    )
    support = RigidObject(support_cfg)

    table_cfg = RigidObjectCfg(
        prim_path="/World/Table",
        spawn=sim_utils.CuboidCfg(
            size=table_size,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True, kinematic_enabled=True),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=0.005, rest_offset=0.0),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.6, 0.45, 0.3)),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=table_pos),
    )
    table = RigidObject(table_cfg)

    robot_prim_path = "/World/RMGhand"
    usd_path = os.path.abspath(args_cli.usd)
    if not os.path.isfile(usd_path):
        raise FileNotFoundError(f"USD not found: {usd_path}")

    robot_root_pos = cfg["scene"].get("robot_root_pos", [0.0, 0.0, 0.0])
    robot_root_rot = cfg["scene"].get("robot_root_rot", [1.0, 0.0, 0.0, 0.0])

    robot_cfg = ArticulationCfg(
        prim_path=robot_prim_path,
        spawn=sim_utils.UsdFileCfg(
            usd_path=usd_path, activate_contact_sensors=False,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=False, max_depenetration_velocity=MAX_DEPEN_VEL),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=True,
                solver_position_iteration_count=HAND_SOLVER_POS_ITER,
                solver_velocity_iteration_count=HAND_SOLVER_VEL_ITER),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=tuple(robot_root_pos), rot=tuple(robot_root_rot),
            joint_pos={**home_arm, **home_hand}),
        actuators={
            "arm": ImplicitActuatorCfg(
                joint_names_expr=["joint_[1-7]"],
                stiffness=ARM_STIFFNESS, damping=ARM_DAMPING,
                effort_limit_sim=60.0, velocity_limit_sim=6.28),
            "hand": ImplicitActuatorCfg(
                joint_names_expr=[".*(thumb|index|middle|ring|little|ff_mcp).*"],
                stiffness=HAND_STIFFNESS, damping=HAND_DAMPING, armature=HAND_ARMATURE,
                effort_limit_sim=30.0, velocity_limit_sim=10.0),
        },
    )
    robot = Articulation(robot_cfg)

    obj_cfg = RigidObjectCfg(
        prim_path="/World/Object",
        spawn=sim_utils.UsdFileCfg(
            usd_path=str(BOTTLE_USD_PATH),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=bottle_spawn_pos),
    )
    obj = RigidObject(obj_cfg)

    setup_robot_link_collision_properties(stage, robot_prim_path)
    sim.reset()
    setup_friction_materials(stage, robot_prim_path, "/World/Object")
    enable_ccd(stage.GetPrimAtPath("/World/Object"))
    setup_adjacent_link_filtering(stage, robot_prim_path, adjacent_pairs)
    setup_thumb_index_filtering(stage, robot_prim_path)

    n = robot.num_joints
    joint_names = list(robot.joint_names)
    device = robot.device
    print(f"[INFO] Robot (LEFT): {n} joints, device={device}")
    print(f"[INFO] joint_names={joint_names}")

    FF_MCP_AA_IDX = name_to_index(joint_names, "ff_mcp_aa")
    INDEX_MCP_IDX = name_to_index(joint_names, "index_mcp")
    TELEPORT_IDXS = [i for i in [FF_MCP_AA_IDX, INDEX_MCP_IDX] if i is not None]
    print(f"[FIX] Teleport joints: ff_mcp_aa={FF_MCP_AA_IDX}, index_mcp={INDEX_MCP_IDX}")

    arm_names = cfg["arm_joints"]
    hand_names = cfg["hand_active_joints"]
    dof_name_map = build_dof_name_map(joint_names, arm_names + hand_names)

    # ROS2 bridge
    ros2_enabled = args_cli.enable_ros2
    ros_node = None
    sim_joint_pub = None
    _ros2_last_pos = None

    if ros2_enabled:
        try:
            import rclpy
            from sensor_msgs.msg import JointState
            from std_msgs.msg import Header
            rclpy.init()
            ros_node = rclpy.create_node("isaac_lab_sim_bridge_left")
            sim_joint_pub = ros_node.create_publisher(
                JointState, "/sim/joint_states_left", 10)
            print("[ROS2] LEFT hand bridge — publishing to /sim/joint_states_left at 60 Hz")
        except Exception as e:
            print(f"[WARN] ROS2 init failed: {e}. Running sim-only.")
            ros2_enabled = False

    _ros2_arm_mask = np.zeros(n, dtype=bool)
    _ros2_hand_mask = np.zeros(n, dtype=bool)
    for i, jn in enumerate(joint_names):
        if any(x in jn for x in ("thumb", "index", "middle", "ring", "little", "ff_mcp")):
            _ros2_hand_mask[i] = True
        else:
            _ros2_arm_mask[i] = True

    def publish_ros2_joints(pos_np, vel_limit_arm, vel_limit_hand):
        nonlocal _ros2_last_pos
        if not ros2_enabled or sim_joint_pub is None:
            return
        if _ros2_last_pos is None:
            _ros2_last_pos = pos_np.copy()
        delta = pos_np - _ros2_last_pos
        per_joint_limit = np.full(n, vel_limit_arm, dtype=np.float64)
        per_joint_limit[_ros2_hand_mask] = vel_limit_hand
        delta_clipped = np.clip(delta, -per_joint_limit, per_joint_limit)
        cmd_pos = _ros2_last_pos + delta_clipped
        _ros2_last_pos = cmd_pos.copy()
        try:
            msg = JointState()
            msg.header = Header()
            import rclpy.clock
            msg.header.stamp = ros_node.get_clock().now().to_msg()
            msg.name = joint_names
            msg.position = [float(v) for v in cmd_pos]
            msg.velocity = []
            msg.effort = []
            sim_joint_pub.publish(msg)
            import rclpy
            rclpy.spin_once(ros_node, timeout_sec=0)
        except Exception as e:
            print(f"[WARN] ROS2 publish failed: {e}")

    current_target = make_pose_tensor(joint_names, initial_pose, device)
    current_target = apply_dip_coupling(current_target, joint_names, cfg["dip_coupling_ratio"])
    current_target = clamp_tensor(current_target, joint_names, limits)

    def set_joints_instant(target):
        target = apply_dip_coupling(target, joint_names, cfg["dip_coupling_ratio"])
        target = clamp_tensor(target, joint_names, limits)
        t = target.contiguous().to(device)
        vel = torch.zeros_like(t)
        if hasattr(robot, "write_joint_position_to_sim_index"):
            robot.write_joint_position_to_sim_index(position=t)
            robot.write_joint_velocity_to_sim_index(velocity=vel)
        else:
            robot.write_joint_state_to_sim(t, vel)
        robot.set_joint_position_target_index(target=wp.from_torch(t, dtype=wp.float32))
        robot.write_data_to_sim()

    print("[INIT] Settling LEFT hand robot at home pose (30 frames)...")
    for _ in range(30):
        set_joints_instant(current_target)
        sim.step()
        robot.update(sim_dt)
        obj.update(sim_dt)
        table.update(sim_dt)
        support.update(sim_dt)
        pedestal.update(sim_dt)

    obj_prim = stage.GetPrimAtPath("/World/Object")
    obj_gravity_enabled = False
    bottle_frozen = True
    obj_initial_pos = torch.tensor(bottle_spawn_pos, dtype=torch.float32, device=device)

    body_names = robot.data.body_names
    palm_body_ids, _ = robot.find_bodies(
        ["thumb_tmc_aa_link", "index_mcp_link", "middle_mcp_link",
         "ring_mcp_link", "little_mcp_link"])
    tip_names = ["index_dip_link", "middle_dip_link", "ring_dip_link", "little_dip_link"]
    tip_body_ids, _ = robot.find_bodies(tip_names)
    thumb_body_ids, _ = robot.find_bodies(["thumb_ip_link"])
    ee_body_ids, _ = robot.find_bodies(["link_7"])
    ee_body_id = ee_body_ids[0]
    ee_jacobi_id = ee_body_id - 1
    arm_joint_ids, _ = robot.find_joints(cfg["arm_joints"])

    def get_palm():
        return robot.data.body_pos_w[0, palm_body_ids].mean(dim=0)

    def get_ee_pos():
        return robot.data.body_pos_w[0, ee_body_id]

    def get_ee_quat():
        return robot.data.body_quat_w[0, ee_body_id]

    def get_obj():
        return obj.data.root_link_pos_w[0]

    diff_ik = DifferentialIKController(
        DifferentialIKControllerCfg(
            command_type="pose", use_relative_mode=False,
            ik_method="dls", ik_params={"lambda_val": 0.01}),
        num_envs=1, device=device)

    IK_ALPHA = 0.06

    hand_joint_mask = torch.zeros(n, dtype=torch.bool, device=device)
    for i, jn in enumerate(joint_names):
        if any(x in jn for x in ("thumb", "index", "middle", "ring", "little", "ff_mcp")):
            hand_joint_mask[i] = True
    arm_joint_mask = ~hand_joint_mask

    teleport_mask = torch.zeros(n, dtype=torch.bool, device=device)
    for idx in TELEPORT_IDXS:
        teleport_mask[idx] = True

    GRASP_FORCE_EXTRA = 0.0
    GRASP_FORCE_JOINTS = [
        "thumb_mcp", "thumb_tmc_fe", "thumb_tmc_ps",
        "index_pip", "index_mcp",
        "middle_pip", "middle_mcp",
        "ring_pip", "ring_mcp",
        "little_pip", "little_mcp",
    ]
    grasp_force_mask = torch.zeros(n, dtype=torch.bool, device=device)
    for name in GRASP_FORCE_JOINTS:
        idx = name_to_index(joint_names, name)
        if idx is not None:
            grasp_force_mask[idx] = True

    print(f"[INFO] Hand joints: {hand_joint_mask.sum().item()}, "
          f"Arm joints: {arm_joint_mask.sum().item()}, "
          f"Teleport joints: {teleport_mask.sum().item()}")

    grasp_contact_phase = True
    prev_grasp_force = True
    grasp_force_blend = 1.0

    def set_joint_targets(target, hard_write=False):
        target = apply_dip_coupling(target, joint_names, cfg["dip_coupling_ratio"])
        target = clamp_tensor(target, joint_names, limits)
        t = target.contiguous().to(device)
        cur_pos = robot.data.joint_pos.clone()

        if hard_write:
            write_pos = t.clone()
            write_vel = torch.zeros_like(t)
            if hasattr(robot, "write_joint_position_to_sim_index"):
                robot.write_joint_position_to_sim_index(position=write_pos)
                robot.write_joint_velocity_to_sim_index(velocity=write_vel)
            else:
                robot.write_joint_state_to_sim(write_pos, write_vel)

        elif not grasp_contact_phase:
            write_pos = cur_pos.clone()
            write_vel = cur_pos.clone().zero_()
            write_pos[0, hand_joint_mask] = t[0, hand_joint_mask]
            write_vel[0, hand_joint_mask] = 0.0
            if hasattr(robot, "write_joint_position_to_sim_index"):
                robot.write_joint_position_to_sim_index(position=write_pos)
                robot.write_joint_velocity_to_sim_index(velocity=write_vel)
            else:
                robot.write_joint_state_to_sim(write_pos, write_vel)

        else:
            if TELEPORT_IDXS:
                write_pos = cur_pos.clone()
                write_vel = robot.data.joint_vel.clone()
                for idx in TELEPORT_IDXS:
                    write_pos[0, idx] = t[0, idx]
                    write_vel[0, idx] = 0.0
                if hasattr(robot, "write_joint_position_to_sim_index"):
                    robot.write_joint_position_to_sim_index(position=write_pos)
                    robot.write_joint_velocity_to_sim_index(velocity=write_vel)
                else:
                    robot.write_joint_state_to_sim(write_pos, write_vel)

        pd_target = t.clone()

        if grasp_contact_phase and not hard_write:
            curl_targets = t[0, grasp_force_mask]
            squeeze = curl_targets > 0.35
            if squeeze.any():
                alpha = grasp_force_blend
                tighter = curl_targets.clone()
                tighter[squeeze] = tighter[squeeze] + GRASP_FORCE_EXTRA
                pd_target[0, grasp_force_mask] = (
                    (1.0 - alpha) * cur_pos[0, grasp_force_mask] +
                    alpha * tighter)
                pd_target = clamp_tensor(pd_target, joint_names, limits)

        robot.set_joint_position_target_index(
            target=wp.from_torch(pd_target, dtype=wp.float32))
        robot.write_data_to_sim()

    def enable_obj_gravity():
        nonlocal obj_gravity_enabled
        if obj_gravity_enabled:
            return
        if obj_prim and obj_prim.IsValid():
            try:
                a = obj_prim.GetAttribute("physxRigidBody:disableGravity")
                if not a or not a.IsValid():
                    a = obj_prim.CreateAttribute("physxRigidBody:disableGravity",
                                                  Sdf.ValueTypeNames.Bool)
                a.Set(False)
                obj_gravity_enabled = True
                print("[INFO] Bottle gravity enabled")
            except Exception as e:
                print(f"[WARN] enable gravity: {e}")

    actual = robot.data.joint_pos[0].cpu().numpy()
    write_ctrl(args_cli.control_file, {
        "mode": args_cli.mode, "auto_command": "none",
        "record_command": "none",
        "joint_targets_by_index": {str(i): float(v) for i, v in enumerate(actual)},
        "dof_name_map": dof_name_map,
        "grasp_force": True,
        "hand_preset": "open", "arm_preset": "home", "sim_phase": "idle",
    })

    current_target = robot.data.joint_pos.clone().to(device)

    phase = "idle" if args_cli.mode == "auto" else "manual"
    phase_frame = 0
    running_demo = False
    prev_mode = args_cli.mode
    pose_start = current_target.clone()
    pose_end = current_target.clone()
    smooth_target = robot.data.joint_pos.clone().to(device)
    palm_down_quat = None
    lift_start_pos = None
    replay_frame_idx = 0

    if args_cli.mode == "auto" and recorder.trajectory:
        print(f"[INFO] Recording found ({len(recorder.trajectory)} frames) → auto-replay")
        running_demo = True
        replay_frame_idx = 0
        phase = "replay"
        phase_frame = 0
    elif args_cli.mode == "auto":
        running_demo = True
        phase = "home"
        phase_frame = 0
        pose_start = make_pose_tensor(joint_names, {**home_arm, **home_hand}, device)
        pose_end = make_pose_tensor(joint_names, {**home_arm, **home_hand}, device)

    def start_phase(new_phase, pose_a, pose_b):
        nonlocal phase, phase_frame, pose_start, pose_end
        phase, phase_frame = new_phase, 0
        pose_start = make_pose_tensor(joint_names, pose_a, device)
        pose_end = make_pose_tensor(joint_names, pose_b, device)
        print(f"[PHASE] → {phase}")

    def start_cl(new_phase):
        nonlocal phase, phase_frame
        phase, phase_frame = new_phase, 0
        print(f"[PHASE] → {phase}")

    def interp_phase(duration):
        nonlocal current_target, phase_frame
        a = min(1.0, (phase_frame + 1) / max(1, duration))
        current_target = pose_start + a * (pose_end - pose_start)
        phase_frame += 1
        return a >= 1.0

    def arm_dict():
        v = robot.data.joint_pos[0, arm_joint_ids].cpu().numpy()
        return {name: float(v[i]) for i, name in enumerate(cfg["arm_joints"])}

    def make_full_target(arm_j, hand_dict):
        t = current_target.clone()
        if arm_j is not None:
            t[0, arm_joint_ids] = arm_j
        for nm, v in hand_dict.items():
            idx = name_to_index(joint_names, nm)
            if idx is not None:
                t[0, idx] = float(v)
        t = apply_dip_coupling(t, joint_names, cfg["dip_coupling_ratio"])
        return clamp_tensor(t, joint_names, limits)

    frame = 0
    while simulation_app.is_running():
        # Object control
        obj_cmd = read_ctrl(args_cli.obj_control_file)
        if obj_cmd:
            oc = obj_cmd.get("command", "")
            if oc == "reset":
                obj.write_root_link_pose_to_sim(torch.cat([obj_initial_pos.unsqueeze(0),
                    torch.tensor([[1, 0, 0, 0]], dtype=torch.float32, device=device)], dim=1))
                obj.write_root_com_velocity_to_sim(torch.zeros((1, 6), dtype=torch.float32, device=device))
                bottle_frozen = True
            elif oc == "freeze":
                bottle_frozen = True
            elif oc == "unfreeze":
                bottle_frozen = False
                unfreeze_obj(obj, device)
                enable_obj_gravity()
            elif oc == "set_pos":
                np_ = obj_cmd.get("position")
                if np_ and len(np_) == 3:
                    obj.write_root_link_pose_to_sim(torch.cat([
                        torch.tensor([np_], dtype=torch.float32, device=device),
                        torch.tensor([[1, 0, 0, 0]], dtype=torch.float32, device=device)], dim=1))
                    obj.write_root_com_velocity_to_sim(torch.zeros((1, 6), dtype=torch.float32, device=device))
            elif oc == "delta_pos":
                d = obj_cmd.get("delta")
                if d and len(d) == 3:
                    np_ = (obj.data.root_link_pos_w[0] + torch.tensor(d, dtype=torch.float32, device=device)).unsqueeze(0)
                    obj.write_root_link_pose_to_sim(torch.cat([np_,
                        torch.tensor([[1, 0, 0, 0]], dtype=torch.float32, device=device)], dim=1))
                    obj.write_root_com_velocity_to_sim(torch.zeros((1, 6), dtype=torch.float32, device=device))
            if oc:
                write_ctrl(args_cli.obj_control_file, {})

        cmd = read_ctrl(args_cli.control_file)
        mode = cmd.get("mode", args_cli.mode)
        auto_cmd = cmd.get("auto_command", "none")

        if auto_cmd in ("run_demo", "stop") and recorder.recording:
            recorder.stop()
            if recorder.trajectory:
                recorder.compress()
                recorder.save(args_cli.record_file)

        if auto_cmd == "run_demo":
            running_demo = True
            cmd["auto_command"] = "none"
            write_ctrl(args_cli.control_file, cmd)
            if os.path.isfile(args_cli.record_file):
                recorder.load(args_cli.record_file)
            if recorder.trajectory:
                replay_frame_idx = 0
                obj.write_root_link_pose_to_sim(torch.cat([obj_initial_pos.unsqueeze(0),
                    torch.tensor([[1, 0, 0, 0]], dtype=torch.float32, device=device)], dim=1))
                obj.write_root_com_velocity_to_sim(torch.zeros((1, 6), dtype=torch.float32, device=device))
                bottle_frozen = True
                obj_gravity_enabled = False
                if obj_prim and obj_prim.IsValid():
                    try:
                        a = obj_prim.GetAttribute("physxRigidBody:disableGravity")
                        if a and a.IsValid():
                            a.Set(True)
                    except Exception:
                        pass
                start_cl("replay")
            else:
                start_phase("home", {**home_arm, **home_hand}, {**home_arm, **home_hand})
        elif auto_cmd == "stop":
            running_demo = False
            phase = "manual"
            cmd["auto_command"] = "none"
            write_ctrl(args_cli.control_file, cmd)

        # MANUAL MODE
        if mode == "manual":
            running_demo = False
            prev_mode = "manual"

            current_grasp_force = bool(cmd.get("grasp_force", False))

            if current_grasp_force and not prev_grasp_force:
                grasp_force_blend = 0.0
            elif not current_grasp_force and prev_grasp_force:
                grasp_force_blend = 0.0

            grasp_contact_phase = current_grasp_force
            prev_grasp_force = current_grasp_force

            if grasp_contact_phase and grasp_force_blend < 1.0:
                grasp_force_blend = min(1.0, grasp_force_blend + 1.0 / 60.0)

            rec_cmd = cmd.get("record_command", "")
            if rec_cmd == "start_record":
                recorder.start()
                cmd["record_command"] = ""
                write_ctrl(args_cli.control_file, cmd)
            elif rec_cmd == "stop_record":
                recorder.stop()
                if recorder.trajectory:
                    recorder.compress()
                    recorder.save(args_cli.record_file)
                cmd["record_command"] = ""
                write_ctrl(args_cli.control_file, cmd)
            elif rec_cmd == "clear_record":
                recorder.stop()
                recorder.trajectory = []
                if os.path.isfile(args_cli.record_file):
                    os.remove(args_cli.record_file)
                cmd["record_command"] = ""
                write_ctrl(args_cli.control_file, cmd)

            if "joint_targets_by_index" in cmd:
                jt = cmd.get("joint_targets_by_index") or {}
                t = current_target.clone()
                for s, v in jt.items():
                    i = int(s)
                    if 0 <= i < n:
                        t[0, i] = float(v)
                t = apply_dip_coupling(t, joint_names, cfg["dip_coupling_ratio"])
                t = clamp_tensor(t, joint_names, limits)
                smooth_target[0, arm_joint_mask] = (
                    smooth_target[0, arm_joint_mask] +
                    SMOOTH_ALPHA_ARM * (t[0, arm_joint_mask] - smooth_target[0, arm_joint_mask]))
                smooth_target[0, hand_joint_mask] = (
                    smooth_target[0, hand_joint_mask] +
                    SMOOTH_ALPHA_SLIDER * (t[0, hand_joint_mask] - smooth_target[0, hand_joint_mask]))
                current_target = smooth_target.clone()
            else:
                hp, ap = cmd.get("hand_preset"), cmd.get("arm_preset")
                if hp or ap:
                    pose = {}
                    if ap and ap in arm_poses:
                        pose.update(arm_poses[ap])
                    if hp and hp in hand_poses:
                        pose.update(hand_poses[hp])
                    if pose:
                        t = make_pose_tensor(joint_names, pose, device)
                        t = apply_dip_coupling(t, joint_names, cfg["dip_coupling_ratio"])
                        t = clamp_tensor(t, joint_names, limits)
                        smooth_target = smooth_target + SMOOTH_ALPHA_PRESET * (t - smooth_target)
                        current_target = smooth_target.clone()

            if frame % 4 == 0:
                recorder.record(current_target[0], grasp_contact_phase, bottle_frozen)

        # AUTO / REPLAY
        elif running_demo:
            prev_mode = "auto"

            if phase == "replay":
                phase_frame += 1
                if phase_frame % 4 == 0:
                    replay_frame_idx += 1
                tgt, meta = recorder.get_frame(replay_frame_idx, device)
                if tgt is None:
                    print(f"[INFO] Replay finished ({replay_frame_idx} frames)")
                    phase = "idle"
                    running_demo = False
                else:
                    current_target = tgt.unsqueeze(0)
                    recorded_force = meta.get("grasp_force", True)
                    grasp_contact_phase = recorded_force
                    grasp_force_blend = 1.0 if recorded_force else 0.0

                    recorded_frozen = meta.get("bottle_frozen", True)
                    if recorded_frozen and not bottle_frozen:
                        bottle_frozen = True
                        freeze_obj(obj, device)
                    elif not recorded_frozen and bottle_frozen:
                        bottle_frozen = False
                        unfreeze_obj(obj, device)
                        enable_obj_gravity()

            elif phase == "home":
                if interp_phase(timings.get("home", 60)):
                    start_phase("reach_open", {**home_arm, **home_hand},
                                {**pregrasp_arm, **home_hand})

            elif phase == "reach_open":
                if interp_phase(timings.get("reach", 150)):
                    palm_down_quat = get_ee_quat().clone()
                    start_cl("idle")

            elif phase == "release":
                phase_frame += 1
                a = min(1.0, phase_frame / 90)
                hp = interpolate_poses(grasp_hand, home_hand, a)
                current_target = make_full_target(
                    current_target[0, arm_joint_ids].clone(), hp)
                if phase_frame >= 130:
                    start_phase("reset", {**arm_dict(), **home_hand},
                                {**home_arm, **home_hand})

            elif phase == "reset":
                if interp_phase(timings.get("reset", 120)):
                    phase = "idle"
                    running_demo = False

            else:
                grasp_contact_phase = False
                grasp_force_blend = 0.0

        set_joint_targets(current_target, hard_write=False)

        if bottle_frozen:
            freeze_obj(obj, device)

        if frame % 5 == 0:
            write_state(joint_names, robot.data.joint_pos, args_cli.state_file)
            co = read_ctrl(args_cli.control_file)
            co["sim_phase"] = phase
            write_ctrl(args_cli.control_file, co)
            op = obj.data.root_link_pos_w[0].cpu().numpy()
            write_ctrl(args_cli.obj_state_file, {
                "position": [float(op[0]), float(op[1]), float(op[2])],
                "frozen": bottle_frozen,
                "frame": frame})

        if ros2_enabled and frame % 4 == 0:
            co = read_ctrl(args_cli.control_file)
            vel_limit_arm = float(co.get("ros2_vel_limit_arm", 0.02))
            vel_limit_hand = float(co.get("ros2_vel_limit_hand", 0.005))
            pos_np = robot.data.joint_pos[0].cpu().numpy()
            publish_ros2_joints(pos_np, vel_limit_arm, vel_limit_hand)

        sim.step()
        robot.update(sim.get_physics_dt())
        obj.update(sim.get_physics_dt())
        table.update(sim.get_physics_dt())
        support.update(sim.get_physics_dt())
        pedestal.update(sim.get_physics_dt())

        if frame > 0 and frame % 60 == 0:
            op = obj.data.root_link_pos_w[0].cpu().numpy()
            pp = get_palm().cpu().numpy()
            eep = get_ee_pos().cpu().numpy()
            d3 = torch.norm(get_palm() - get_obj()).item()
            fz = " [FROZEN]" if bottle_frozen else ""
            gf = " [GRASP_FORCE]" if grasp_contact_phase else ""
            print(
                f"[LEFT] f={frame} ph={phase} "
                f"bottle=({op[0]:.3f},{op[1]:.3f},{op[2]:.3f}){fz} "
                f"palm=({pp[0]:.3f},{pp[1]:.3f},{pp[2]:.3f}) "
                f"ee=({eep[0]:.3f},{eep[1]:.3f},{eep[2]:.3f}) "
                f"palm-obj={d3:.4f}{gf}")

        frame += 1

    if recorder.recording and recorder.trajectory:
        recorder.stop()
        recorder.compress()
        recorder.save(args_cli.record_file)

    if ros2_enabled and ros_node is not None:
        ros_node.destroy_node()
        import rclpy
        rclpy.shutdown()

    simulation_app.close()


if __name__ == "__main__":
    main()