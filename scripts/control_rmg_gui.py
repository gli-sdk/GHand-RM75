#!/usr/bin/env python3
"""Tkinter control panel for RM75-B + GHand5 Isaac Lab demo.

Modified: Ball → Water Bottle labels, added bottle_grasp preset.
Modified: Split ROS2 velocity limit into separate arm/hand sliders.

Run in a normal terminal (no Isaac needed):
    python3 scripts/control_rmg_gui.py
"""

from __future__ import annotations

import json
import math
import os
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import yaml
import xml.etree.ElementTree as ET

PKG_ROOT = Path(__file__).resolve().parents[1]

CONTROL_FILE = Path("/tmp/rmg_control.json")
STATE_FILE = Path("/tmp/rmg_state.json")
OBJ_CONTROL_FILE = Path("/tmp/rmg_object_ctrl.json")
OBJ_STATE_FILE = Path("/tmp/rmg_object_state.json")
CONFIG_FILE = PKG_ROOT / "config/pick_place_poses.yaml"
URDF_FILE = PKG_ROOT / "urdf/RMGhand.urdf"
RECORD_FILE = PKG_ROOT / "config/rmg_recording.json"

GRIP_CURL_JOINTS = [
    "thumb_mcp", "thumb_tmc_fe",
    "index_pip", "index_mcp",
    "middle_pip", "middle_mcp",
    "ring_pip", "ring_mcp",
    "little_pip", "little_mcp",
]
GRIP_SKIP_PATTERNS = ["_aa", "tmc_ps", "joint_"]

# ── 硬件限位 (度) ──────────────────────────────────────
HAND_HW_LIMITS_DEG = {
    "thumb_mcp":    (0.0, 66.0),
    "thumb_tmc_fe": (0.0, 50.0),
    "thumb_tmc_aa": (20.0, 90.0),
    "thumb_tmc_ps": (-10.0, 60.0),
    "index_pip":    (0.0, 80.0),
    "index_mcp":    (0.0, 90.0),
    "ff_mcp_aa":    (-10.0, 10.0),
    "middle_pip":   (0.0, 90.0),
    "middle_mcp":   (0.0, 90.0),
    "ring_pip":     (0.0, 90.0),
    "ring_mcp":     (0.0, 90.0),
    "little_pip":   (0.0, 74.0),
    "little_mcp":   (0.0, 90.0),
}
HAND_HW_LIMITS_RAD = {k: (math.radians(v[0]), math.radians(v[1]))
                       for k, v in HAND_HW_LIMITS_DEG.items()}

ARM_HW_LIMITS_DEG = {
    "joint_1": (-178.0, 178.0),
    "joint_2": (-130.0, 130.0),
    "joint_3": (-178.0, 178.0),
    "joint_4": (-178.0, 178.0),
    "joint_5": (-178.0, 178.0),
    "joint_6": (-178.0, 178.0),
    "joint_7": (-178.0, 178.0),
}
ARM_HW_LIMITS_RAD = {k: (math.radians(v[0]), math.radians(v[1]))
                      for k, v in ARM_HW_LIMITS_DEG.items()}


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


def read_ctrl() -> dict:
    try:
        if CONTROL_FILE.is_file():
            with CONTROL_FILE.open("r", encoding="utf-8") as f:
                return json.load(f)
    except Exception:
        pass
    return {}


def write_ctrl(data: dict) -> None:
    tmp = CONTROL_FILE.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    os.replace(tmp, CONTROL_FILE)


def write_obj_ctrl(data: dict) -> None:
    tmp = OBJ_CONTROL_FILE.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    os.replace(tmp, OBJ_CONTROL_FILE)


def read_obj_state() -> dict:
    try:
        if OBJ_STATE_FILE.is_file():
            with OBJ_STATE_FILE.open("r", encoding="utf-8") as f:
                return json.load(f)
    except Exception:
        pass
    return {}


class ControlGUI:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("RM75-B + GHand5 Control — 水瓶抓取")
        self.limits = load_joint_limits(URDF_FILE)
        self.config = yaml.safe_load(CONFIG_FILE.read_text(encoding="utf-8"))
        self.arm_names = self.config["arm_joints"]
        self.hand_names = self.config["hand_active_joints"]
        self.dip_names = ["index_dip", "middle_dip", "ring_dip", "little_dip", "thumb_ip"]
        self.dof_map: dict[str, int] = {}
        self.targets: dict[int, float] = {}
        self.sliders: dict[str, tk.Scale] = {}
        self.slider_base: dict[str, float] = {}
        self.phase_var = tk.StringVar(value="waiting...")
        self.recording_var = tk.StringVar(value="")
        self.rec_file_var = tk.StringVar(value="")
        self.obj_status_var = tk.StringVar(value="已固定")
        self._grip_updating = False
        self._programmatic_update = False
        self._dragging: set[str] = set()
        self._last_grip_value = 0.0
        self.last_published: dict[int, float] = {}
        self._start_time = time.time()
        self._synced_session: float | None = None
        self._awaiting_fresh = False

        self._build_ui()
        self._update_rec_file_status()
        self._wait_for_dof_map()
        self._poll_state()

    def _build_ui(self):
        pad = {"padx": 6, "pady": 4}

        # --- Top bar ---
        top = ttk.Frame(self.root)
        top.pack(fill=tk.X, **pad)

        ttk.Label(top, text="Mode:").pack(side=tk.LEFT)
        self.mode_var = tk.StringVar(value="manual")
        ttk.Radiobutton(top, text="Manual", variable=self.mode_var, value="manual").pack(side=tk.LEFT)
        ttk.Radiobutton(top, text="Auto", variable=self.mode_var, value="auto").pack(side=tk.LEFT)

        ttk.Button(top, text="▶ 自动回放", command=self._start_demo).pack(side=tk.LEFT, **pad)
        ttk.Button(top, text="■ 停止", command=self._stop_demo).pack(side=tk.LEFT, **pad)
        ttk.Button(top, text="⟳ 重新同步", command=self._resync).pack(side=tk.LEFT, **pad)

        ttk.Label(top, text="Phase:").pack(side=tk.LEFT, padx=(20, 0))
        ttk.Label(top, textvariable=self.phase_var).pack(side=tk.LEFT)

        # --- Recording ---
        rec_frame = ttk.LabelFrame(self.root, text="录制控制 (Manual Mode — 录制含PD力控和物体状态)")
        rec_frame.pack(fill=tk.X, **pad)

        ttk.Button(rec_frame, text="● 开始录制", command=self._start_record).pack(side=tk.LEFT, **pad)
        ttk.Button(rec_frame, text="■ 停止录制", command=self._stop_record).pack(side=tk.LEFT, **pad)
        ttk.Button(rec_frame, text="✕ 清除录制", command=self._clear_recording).pack(side=tk.LEFT, **pad)

        ttk.Label(rec_frame, textvariable=self.recording_var, foreground="red",
                  font=("", 10, "bold")).pack(side=tk.LEFT, padx=10)
        ttk.Label(rec_frame, textvariable=self.rec_file_var, foreground="gray").pack(side=tk.LEFT, padx=5)

        # --- ROS2 虚实同步控制 (分离臂/手速度限制) ---
        ros2_frame = ttk.LabelFrame(self.root,
            text="虚实同步 / ROS2 (需启动 --enable-ros2 和 hw_bridge.py)")
        ros2_frame.pack(fill=tk.X, **pad)

        # ---- 机械臂速度限制滑块 ----
        # 0.005 rad/step @ 60Hz = 0.3 rad/s（极慢）
        # 0.02  rad/step @ 60Hz = 1.2 rad/s（正常慢速）
        # 0.08  rad/step @ 60Hz = 4.8 rad/s（较快）
        arm_vel_row = ttk.Frame(ros2_frame)
        arm_vel_row.pack(fill=tk.X, padx=4, pady=2)

        self.ros2_vel_limit_arm_var = tk.DoubleVar(value=0.02)
        self.ros2_vel_arm_label_var = tk.StringVar(value="0.020 rad/step (≈1.2 rad/s)")

        ttk.Label(arm_vel_row, text="机械臂速度限制:", width=16).pack(side=tk.LEFT)
        arm_vel_scale = tk.Scale(
            arm_vel_row, from_=0.005, to=0.08, resolution=0.001,
            orient=tk.HORIZONTAL, length=280, showvalue=False,
            variable=self.ros2_vel_limit_arm_var,
            command=self._on_vel_limit_arm_change,
        )
        arm_vel_scale.pack(side=tk.LEFT, padx=4)
        ttk.Label(arm_vel_row, textvariable=self.ros2_vel_arm_label_var,
                  width=28).pack(side=tk.LEFT, padx=4)

        # ---- 灵巧手速度限制滑块 ----
        # 灵巧手关节幅度小,速度应更低
        # 0.002 rad/step @ 60Hz = 0.12 rad/s（极慢,首次验证）
        # 0.005 rad/step @ 60Hz = 0.3 rad/s（正常慢速）
        # 0.03  rad/step @ 60Hz = 1.8 rad/s（较快,确认安全后用）
        hand_vel_row = ttk.Frame(ros2_frame)
        hand_vel_row.pack(fill=tk.X, padx=4, pady=2)

        self.ros2_vel_limit_hand_var = tk.DoubleVar(value=0.005)
        self.ros2_vel_hand_label_var = tk.StringVar(value="0.005 rad/step (≈0.3 rad/s)")

        ttk.Label(hand_vel_row, text="灵巧手速度限制:", width=16).pack(side=tk.LEFT)
        hand_vel_scale = tk.Scale(
            hand_vel_row, from_=0.002, to=0.03, resolution=0.001,
            orient=tk.HORIZONTAL, length=280, showvalue=False,
            variable=self.ros2_vel_limit_hand_var,
            command=self._on_vel_limit_hand_change,
        )
        hand_vel_scale.pack(side=tk.LEFT, padx=4)
        ttk.Label(hand_vel_row, textvariable=self.ros2_vel_hand_label_var,
                  width=28).pack(side=tk.LEFT, padx=4)

        # 同步开关：只有勾选时才允许真机运动
        sync_row = ttk.Frame(ros2_frame)
        sync_row.pack(fill=tk.X, padx=4, pady=2)

        self.ros2_sync_var = tk.BooleanVar(value=False)
        self.ros2_sync_btn = tk.Checkbutton(
            sync_row, text="允许真机同步",
            variable=self.ros2_sync_var,
            command=self._on_sync_toggle,
            fg="gray", font=("", 9))
        self.ros2_sync_btn.pack(side=tk.LEFT, padx=4)
        self.ros2_sync_status = ttk.Label(sync_row, text="● 同步未开启",
                                           foreground="gray")
        self.ros2_sync_status.pack(side=tk.LEFT, padx=6)

        # --- Object (bottle) control ---
        obj_frame = ttk.LabelFrame(self.root, text="物体控制 / 水瓶")
        obj_frame.pack(fill=tk.X, **pad)

        ttk.Button(obj_frame, text="固定水瓶", command=self._freeze_obj).pack(side=tk.LEFT, **pad)
        ttk.Button(obj_frame, text="释放水瓶", command=self._unfreeze_obj).pack(side=tk.LEFT, **pad)
        ttk.Button(obj_frame, text="重置水瓶", command=self._reset_obj).pack(side=tk.LEFT, **pad)

        ttk.Label(obj_frame, text="状态:").pack(side=tk.LEFT, padx=(15, 0))
        self.obj_status_label = ttk.Label(obj_frame, textvariable=self.obj_status_var,
                                           font=("", 10, "bold"))
        self.obj_status_label.pack(side=tk.LEFT, padx=5)

        self.obj_pos_var = tk.StringVar(value="pos: ---")
        ttk.Label(obj_frame, textvariable=self.obj_pos_var, foreground="gray").pack(side=tk.LEFT, padx=10)

        # --- Presets ---
        preset_frame = ttk.LabelFrame(self.root, text="姿态预设")
        preset_frame.pack(fill=tk.X, **pad)

        ttk.Button(preset_frame, text="Home",
                   command=lambda: self._apply_preset("home", "open")).pack(side=tk.LEFT, **pad)
        ttk.Button(preset_frame, text="Pregrasp",
                   command=lambda: self._apply_preset("pregrasp", "pregrasp")).pack(side=tk.LEFT, **pad)
        ttk.Button(preset_frame, text="Grasp",
                   command=lambda: self._apply_preset("pregrasp", "grasp")).pack(side=tk.LEFT, **pad)

        if "bottle_grasp" in self.config.get("hand_poses", {}):
            ttk.Button(preset_frame, text="Bottle Grasp",
                       command=lambda: self._apply_preset("pregrasp", "bottle_grasp")).pack(side=tk.LEFT, **pad)

        ttk.Button(preset_frame, text="Open Hand",
                   command=lambda: self._apply_preset(None, "open")).pack(side=tk.LEFT, **pad)

        ttk.Separator(preset_frame, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)
        release_btn = tk.Button(preset_frame, text="松手释放", bg="#FF5722", fg="white",
                                font=("", 10, "bold"), command=self._release_throw)
        release_btn.pack(side=tk.LEFT, **pad)

        # --- Grip slider ---
        grip_frame = ttk.LabelFrame(self.root, text="Grip Tightness / 抓握紧度")
        grip_frame.pack(fill=tk.X, **pad)

        self.grip_var = tk.DoubleVar(value=0.0)
        self.grip_label_var = tk.StringVar(value="0%")

        grip_scale = tk.Scale(
            grip_frame, from_=0.0, to=1.0, resolution=0.02,
            orient=tk.HORIZONTAL, length=400, showvalue=False,
            variable=self.grip_var, command=self._on_grip_change,
        )
        grip_scale.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)
        grip_scale.bind("<ButtonPress-1>", lambda _e: self._dragging.add("__grip__"))
        grip_scale.bind("<ButtonRelease-1>", lambda _e: self._dragging.discard("__grip__"))
        ttk.Label(grip_frame, textvariable=self.grip_label_var, width=6).pack(side=tk.LEFT, padx=4)

        # Grasp force toggle — default ON
        self.grasp_force_var = tk.BooleanVar(value=True)
        ttk.Separator(grip_frame, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)
        ttk.Checkbutton(grip_frame, text="力控模式",
                        variable=self.grasp_force_var,
                        command=self._publish_targets).pack(side=tk.LEFT, padx=4)
        self.grasp_force_hint = ttk.Label(grip_frame, text="(ON=手指有碰撞/夹紧力, OFF=手指自由传送)",
                                          foreground="gray")
        self.grasp_force_hint.pack(side=tk.LEFT)

        # --- Joint sliders ---
        notebook = ttk.Notebook(self.root)
        notebook.pack(fill=tk.BOTH, expand=True, **pad)

        self.arm_tab = ttk.Frame(notebook)
        self.hand_tab = ttk.Frame(notebook)
        notebook.add(self.arm_tab, text="Arm (7 DOF)")
        notebook.add(self.hand_tab, text="Hand (13 DOF)")

        self._build_joint_sliders(self.arm_tab, self.arm_names)
        self._build_joint_sliders(self.hand_tab, self.hand_names)

        # --- DIP readouts ---
        self.dip_frame = ttk.LabelFrame(self.root, text="Passive DIP (read-only)")
        self.dip_frame.pack(fill=tk.X, **pad)
        self.dip_labels: dict[str, ttk.Label] = {}
        for name in self.dip_names:
            f = ttk.Frame(self.dip_frame)
            f.pack(fill=tk.X)
            ttk.Label(f, text=name, width=18).pack(side=tk.LEFT)
            lbl = ttk.Label(f, text="0.000")
            lbl.pack(side=tk.LEFT)
            self.dip_labels[name] = lbl

        # --- Usage hints ---
        hint_frame = ttk.LabelFrame(self.root, text="使用流程提示")
        hint_frame.pack(fill=tk.X, **pad)
        hint_text = (
            "默认开启力控模式（手指有碰撞检测，不会穿过水瓶）\n"
            "1. 用滑块移动机械臂到水瓶附近，用Grip闭合手指包住瓶身\n"
            "2. 点击「释放水瓶」让水瓶受重力，手指夹紧力会托住瓶子\n"
            "3. 用臂部滑块提起水瓶\n"
            "4. 想张开手：点「Open Hand」→ 自动关闭力控 → 手指立刻张开\n"
            "5. 想重新抓：勾选「力控模式」→ 再闭合手指\n"
            "6. 整个过程可「开始录制」→「停止录制」→「自动回放」\n"
            "7. 虚实同步：机械臂和灵巧手速度分开设置，灵巧手幅度小建议低速"
        )
        ttk.Label(hint_frame, text=hint_text, justify=tk.LEFT,
                  foreground="gray").pack(padx=6, pady=4)

    def _build_joint_sliders(self, parent, names: list[str]):
        for name in names:
            if name in HAND_HW_LIMITS_RAD:
                lo, hi = HAND_HW_LIMITS_RAD[name]
            elif name in ARM_HW_LIMITS_RAD:
                lo, hi = ARM_HW_LIMITS_RAD[name]
            else:
                lo, hi = self.limits.get(name, (-1.0, 1.0))
            f = ttk.Frame(parent)
            f.pack(fill=tk.X, padx=4, pady=2)
            ttk.Label(f, text=name, width=20).pack(side=tk.LEFT)
            var = tk.DoubleVar(value=0.0)
            scale = tk.Scale(
                f, from_=lo, to=hi, resolution=0.001,
                orient=tk.HORIZONTAL, length=300,
                variable=var,
                command=lambda _v, n=name: self._on_slider(n),
            )
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
            scale.bind("<ButtonPress-1>", lambda _e, n=name: self._dragging.add(n))
            scale.bind("<ButtonRelease-1>", lambda _e, n=name: self._dragging.discard(n))
            self.sliders[name] = scale
            self.slider_base[name] = 0.0

    def _state_is_fresh(self) -> bool:
        try:
            if not STATE_FILE.is_file():
                return False
            if time.time() - STATE_FILE.stat().st_mtime > 2.5:
                return False
            with STATE_FILE.open("r", encoding="utf-8") as f:
                state = json.load(f)
            return state.get("sim_session") is not None
        except Exception:
            return False

    def _wait_for_dof_map(self):
        print("[INFO] Waiting for fresh dof_name_map from simulation...")
        fallback_at = self._start_time + 10.0
        while True:
            ctrl = read_ctrl()
            dof_map = ctrl.get("dof_name_map", {})
            if dof_map and self._state_is_fresh():
                self.dof_map = dof_map
                break
            if dof_map and time.time() >= fallback_at:
                print("[WARN] No fresh sim state after 10 s — using stale data. "
                      "Click 「重新同步」 once the simulation is running.")
                self.dof_map = dof_map
                self._awaiting_fresh = True
                break
            time.sleep(0.5)
        print(f"[INFO] Received {len(self.dof_map)} DOFs")
        self._sync_from_ctrl()

    def _sync_from_ctrl(self):
        state = {}
        try:
            if STATE_FILE.is_file():
                with STATE_FILE.open("r", encoding="utf-8") as f:
                    state = json.load(f)
        except Exception:
            pass

        phys_pos = state.get("joint_positions_by_index", {})
        if not phys_pos:
            ctrl = read_ctrl()
            phys_pos = ctrl.get("joint_targets_by_index", {})

        self._synced_session = state.get("sim_session")

        synced = 0
        self._programmatic_update = True
        for name, idx in self.dof_map.items():
            if name in self.sliders:
                val = float(phys_pos.get(str(idx), 0.0))
                self.sliders[name].set(val)
                self.slider_base[name] = val
                self.targets[idx] = val
                synced += 1
        self._programmatic_update = False
        self.last_published = dict(self.targets)
        self._awaiting_fresh = False
        print(f"[INFO] Synced {synced} sliders to physical joint positions")

    def _resync(self):
        ctrl = read_ctrl()
        new_map = ctrl.get("dof_name_map", {})
        if new_map:
            self.dof_map = new_map
        self._sync_from_ctrl()
        self.grip_var.set(0.0)
        self.grip_label_var.set("0%")
        self._last_grip_value = 0.0
        print("[INFO] Sliders re-synced to simulation")

    def _is_curl_joint(self, name: str) -> bool:
        return name in GRIP_CURL_JOINTS

    def _anchor_grip_base(self):
        state = {}
        try:
            if STATE_FILE.is_file():
                with STATE_FILE.open("r", encoding="utf-8") as f:
                    state = json.load(f)
        except Exception:
            pass
        phys = state.get("joint_positions_by_index", {})
        self._programmatic_update = True
        for name in self.hand_names:
            if not self._is_curl_joint(name):
                continue
            if name not in self.dof_map:
                continue
            val = float(phys.get(str(self.dof_map[name]), self.sliders[name].get()))
            self.slider_base[name] = val
        self._programmatic_update = False

    def _on_slider(self, name: str):
        if self._programmatic_update or self._grip_updating:
            return
        if name not in self.dof_map:
            return
        idx = self.dof_map[name]
        val = self.sliders[name].get()
        self.targets[idx] = val
        self.slider_base[name] = val
        self.grip_var.set(0.0)
        self.grip_label_var.set("0%")
        self._last_grip_value = 0.0
        self._publish_targets()

    def _on_grip_change(self, value: str):
        if self._programmatic_update:
            return
        grip = float(value)
        self.grip_label_var.set(f"{int(grip * 100)}%")
        if abs(self._last_grip_value) < 1e-6 and grip > 1e-6:
            self._anchor_grip_base()
        self._last_grip_value = grip
        self._apply_grip(grip)
        self._publish_targets()

    def _apply_grip(self, grip: float):
        self._grip_updating = True
        for name in self.hand_names:
            if not self._is_curl_joint(name):
                continue
            if name not in self.sliders:
                continue
            lo, hi = self.limits.get(name, (0.0, 1.5708))
            base = self.slider_base.get(name, 0.0)
            tightened = base + (hi - base) * grip
            tightened = max(lo, min(hi, tightened))
            self.sliders[name].set(tightened)
            if name in self.dof_map:
                self.targets[self.dof_map[name]] = tightened
        self._grip_updating = False

    def _publish_targets(self):
        jt: dict[str, float] = {}
        for idx, val in self.targets.items():
            last = self.last_published.get(idx)
            if last is None or abs(val - last) > 1e-5:
                jt[str(idx)] = float(val)

        ctrl = read_ctrl()
        ctrl["mode"] = self.mode_var.get()
        ctrl["joint_targets_by_index"] = jt
        ctrl["grasp_force"] = self.grasp_force_var.get()
        self._write_ctrl(ctrl)
        self.last_published.update({int(k): v for k, v in jt.items()})

    def _apply_preset(self, arm_preset: str | None, hand_preset: str):
        ctrl = read_ctrl()
        self._programmatic_update = True
        if arm_preset:
            ctrl["arm_preset"] = arm_preset
            for name, val in self.config["arm_poses"][arm_preset].items():
                if name in self.sliders and name in self.dof_map:
                    self.sliders[name].set(val)
                    self.slider_base[name] = val
                    self.targets[self.dof_map[name]] = val
        if hand_preset:
            ctrl["hand_preset"] = hand_preset
            pose_data = self.config.get("hand_poses", {}).get(hand_preset, {})
            for name, val in pose_data.items():
                if name in self.sliders and name in self.dof_map:
                    self.sliders[name].set(val)
                    self.slider_base[name] = val
                    self.targets[self.dof_map[name]] = val
        self._programmatic_update = False
        self.grip_var.set(0.0)
        self.grip_label_var.set("0%")
        self._last_grip_value = 0.0
        if hand_preset == "open":
            self.grasp_force_var.set(False)
        self._publish_targets()

    def _on_vel_limit_arm_change(self, value: str):
        """Update arm velocity limit label and write to control file."""
        v = float(value)
        rad_per_sec = v * 60.0
        self.ros2_vel_arm_label_var.set(f"{v:.3f} rad/step (≈{rad_per_sec:.1f} rad/s)")
        if self.ros2_sync_var.get():
            ctrl = read_ctrl()
            ctrl["ros2_vel_limit_hand"] = self.ros2_vel_limit_hand_var.get()
            self._write_ctrl(ctrl)

    def _on_vel_limit_hand_change(self, value: str):
        """Update hand velocity limit label and write to control file."""
        v = float(value)
        rad_per_sec = v * 60.0
        self.ros2_vel_hand_label_var.set(f"{v:.3f} rad/step (≈{rad_per_sec:.1f} rad/s)")
        if self.ros2_sync_var.get():
            ctrl = read_ctrl()
            ctrl["ros2_vel_limit_hand"] = v
            self._write_ctrl(ctrl)

    def _on_sync_toggle(self):
        """Enable/disable real hardware sync."""
        enabled = self.ros2_sync_var.get()
        if enabled:
            self.ros2_sync_status.config(text="● 同步已开启", foreground="red")
            self.ros2_sync_btn.config(fg="red", font=("", 9, "bold"))
        else:
            self.ros2_sync_status.config(text="● 同步未开启", foreground="gray")
            self.ros2_sync_btn.config(fg="gray", font=("", 9))
        ctrl = read_ctrl()
        if enabled:
            ctrl["ros2_vel_limit_hand"] = self.ros2_vel_limit_hand_var.get()
        else:
            # zero → hw_bridge holds position
            ctrl["ros2_vel_limit_hand"] = 0.0
        self._write_ctrl(ctrl)
        print(f"[GUI] 真机同步: {'开启' if enabled else '关闭'}")

    def _write_ctrl(self, ctrl: dict):
        # 回放和录制命令不能沿用上一次会话的实机同步设置。
        ctrl["ros2_vel_limit_arm"] = self.ros2_vel_limit_arm_var.get() if self.ros2_sync_var.get() else 0.0
        ctrl.pop("arm_real_speed", None)
        write_ctrl(ctrl)

    def _start_demo(self):
        ctrl = read_ctrl()
        ctrl["mode"] = "auto"
        ctrl["auto_command"] = "run_demo"
        self._write_ctrl(ctrl)
        self.mode_var.set("auto")

    def _stop_demo(self):
        ctrl = read_ctrl()
        ctrl["mode"] = "manual"
        ctrl["auto_command"] = "stop"
        self._write_ctrl(ctrl)
        self.mode_var.set("manual")

    def _start_record(self):
        ctrl = read_ctrl()
        ctrl["mode"] = "manual"
        ctrl["record_command"] = "start_record"
        self._write_ctrl(ctrl)
        self.mode_var.set("manual")
        self.recording_var.set("● REC")

    def _stop_record(self):
        ctrl = read_ctrl()
        ctrl["record_command"] = "stop_record"
        self._write_ctrl(ctrl)
        self.recording_var.set("")
        self._update_rec_file_status()

    def _clear_recording(self):
        ctrl = read_ctrl()
        ctrl["record_command"] = "clear_record"
        self._write_ctrl(ctrl)
        self.recording_var.set("")
        self.rec_file_var.set("No recording")

    def _release_throw(self):
        self.grasp_force_var.set(False)
        self._apply_preset(None, "open")
        self.grip_var.set(0.0)
        self.grip_label_var.set("0%")

    def _freeze_obj(self):
        write_obj_ctrl({"command": "freeze"})

    def _unfreeze_obj(self):
        write_obj_ctrl({"command": "unfreeze"})

    def _reset_obj(self):
        write_obj_ctrl({"command": "reset"})

    def _update_rec_file_status(self):
        if RECORD_FILE.exists():
            try:
                data = json.loads(RECORD_FILE.read_text())
                n = data.get("frame_count", 0)
                version = data.get("format_version", 1)
                self.rec_file_var.set(f"Recording: {n} frames (v{version})")
            except Exception:
                self.rec_file_var.set("Recording: exists")
        else:
            self.rec_file_var.set("No recording")

    def _poll_state(self):
        try:
            ctrl = read_ctrl()
            phase = ctrl.get("sim_phase", "unknown")
            self.phase_var.set(phase)
            self._update_rec_file_status()

            sess = ctrl.get("sim_session")
            session_changed = (sess is not None
                               and (self._synced_session is None
                                    or float(sess) != float(self._synced_session)))
            if session_changed and not self._dragging:
                print(f"[INFO] New sim session detected ({sess}) — re-syncing sliders")
                self._resync()

            # Auto/replay 模式：刷新滑块显示当前仿真实际位置
            if (ctrl.get("mode") == "auto"
                    and self.dof_map
                    and self._state_is_fresh()):
                try:
                    with STATE_FILE.open("r", encoding="utf-8") as f:
                        state = json.load(f)
                    phys = state.get("joint_positions_by_index", {})
                    if phys:
                        self._programmatic_update = True
                        try:
                            for name, idx in self.dof_map.items():
                                if name in self.sliders:
                                    val = float(phys.get(str(idx), self.sliders[name].get()))
                                    self.sliders[name].set(val)
                                    self.slider_base[name] = val
                                    self.targets[idx] = val
                        finally:
                            self._programmatic_update = False
                except Exception:
                    pass

            obj_state = read_obj_state()
            if obj_state:
                frozen = obj_state.get("frozen", False)
                self.obj_status_var.set("已固定" if frozen else "自由")
                pos = obj_state.get("position")
                if pos and len(pos) == 3:
                    self.obj_pos_var.set(f"pos: ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})")

            ratio = self.config.get("dip_coupling_ratio", 0.67)
            pip_map = {
                "index_dip": "index_pip", "middle_dip": "middle_pip",
                "ring_dip": "ring_pip", "little_dip": "little_pip",
                "thumb_ip": "thumb_mcp",
            }
            for dip, pip in pip_map.items():
                if pip in self.sliders:
                    val = max(0.0, min(1.5708, ratio * self.sliders[pip].get()))
                    self.dip_labels[dip].config(text=f"{val:.3f}")
        except Exception:
            pass
        self.root.after(150, self._poll_state)


def main():
    root = tk.Tk()
    app = ControlGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()