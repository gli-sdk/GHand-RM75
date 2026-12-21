#!/usr/bin/env python3
"""Tkinter control panel for RM75-B + GHand5 LEFT hand Isaac Lab demo.

控制流程：
  滑块拖动 -> 写JSON -> 仿真读JSON运动 -> _poll_state读仿真状态 -> SDK发给实机
  实机完全跟随仿真关节位置，滑块不直接发实机。
"""

from __future__ import annotations

import json
import logging
import math
import os
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import yaml
import xml.etree.ElementTree as ET

PKG_ROOT = Path(__file__).resolve().parents[1]

try:
    from ghand import JointCommand, JointId, ProductType, configure_logging
    from ghand.ghand import CommType, GHand
    configure_logging(level=logging.INFO)
    HAS_GHAND_SDK = True
except ImportError:
    HAS_GHAND_SDK = False

CONTROL_FILE     = Path("/tmp/rmg_left_control.json")
STATE_FILE       = Path("/tmp/rmg_left_state.json")
OBJ_CONTROL_FILE = Path("/tmp/rmg_left_object_ctrl.json")
OBJ_STATE_FILE   = Path("/tmp/rmg_left_object_state.json")
CONFIG_FILE      = PKG_ROOT / "config/pick_place_poses.yaml"
URDF_FILE        = PKG_ROOT / "urdf/RMGhand_left.urdf"
RECORD_FILE      = PKG_ROOT / "config/rmg_left_recording.json"

GRIP_CURL_JOINTS = [
    "thumb_mcp", "thumb_tmc_fe",
    "index_pip", "index_mcp",
    "middle_pip", "middle_mcp",
    "ring_pip", "ring_mcp",
    "little_pip", "little_mcp",
]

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

HAND_JOINT_MAP: dict = {}
if HAS_GHAND_SDK:
    HAND_JOINT_MAP = {
        "thumb_mcp":    JointId.THUMB_MCP,
        "thumb_tmc_fe": JointId.THUMB_TMC_FE,
        "thumb_tmc_aa": JointId.THUMB_TMC_AA,
        "thumb_tmc_ps": JointId.THUMB_TMC_PS,
        "index_pip":    JointId.FF_PIP,
        "index_mcp":    JointId.FF_MCP,
        "index_mcp_aa": JointId.FF_MCP_AA,
        "ff_mcp_aa":    JointId.FF_MCP_AA,
        "middle_pip":   JointId.MF_PIP,
        "middle_mcp":   JointId.MF_MCP,
        "ring_pip":     JointId.RF_PIP,
        "ring_mcp":     JointId.RF_MCP,
        "little_pip":   JointId.LF_PIP,
        "little_mcp":   JointId.LF_MCP,
    }


def load_joint_limits(urdf_path: Path) -> dict:
    root = ET.parse(urdf_path).getroot()
    limits = {}
    for joint in root.findall("joint"):
        name  = joint.get("name")
        limit = joint.find("limit")
        if limit is None or name is None:
            continue
        limits[name] = (
            float(limit.get("lower", "-3.14159265")),
            float(limit.get("upper",  "3.14159265")),
        )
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
        self.root.title("RM75-B + GHand5 LEFT 控制")
        self.limits     = load_joint_limits(URDF_FILE)
        self.config     = yaml.safe_load(CONFIG_FILE.read_text(encoding="utf-8"))
        self.arm_names  = self.config["arm_joints"]
        self.hand_names = self.config["hand_active_joints"]
        self.dip_names  = ["index_dip", "middle_dip", "ring_dip", "little_dip", "thumb_ip"]

        self.dof_map:     dict = {}
        self.targets:     dict = {}
        self.sliders:     dict = {}
        self.slider_base: dict = {}

        self.phase_var      = tk.StringVar(value="waiting...")
        self.recording_var  = tk.StringVar(value="")
        self.rec_file_var   = tk.StringVar(value="")
        self.obj_status_var = tk.StringVar(value="已固定")
        self.obj_pos_var    = tk.StringVar(value="pos: ---")

        self._grip_updating       = False
        self._programmatic_update = False
        self._dragging: set       = set()
        self._last_grip_value     = 0.0
        self.last_published: dict = {}
        self._start_time          = time.time()
        self._synced_session      = None

        # GHand
        self._ghand: GHand | None = None
        self._hand_connected      = False
        self._hand_sync_running   = False
        self._last_sent_deg: dict = {}   # 去重用，避免重复发相同角度
        self.hw_mode = "bridge"          # "direct"=USB直连 | "bridge"=ROS2桥接(relay)

        self._build_ui()
        self._update_rec_file_status()
        self._auto_connect_hand()
        self._wait_for_dof_map()
        self._poll_state()

    # ── GHand 连接 ────────────────────────────────────────

    def _auto_connect_hand(self):
        if not HAS_GHAND_SDK:
            self._hand_status_var.set("SDK未安装")
            return
        if self.hw_mode == "bridge":
            ports = ["/tmp/ghand_tty"]
        else:
            ports = ["/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyUSB2", "auto"]
        for port in ports:
            try:
                self._ghand = GHand(ProductType.G5, CommType.RS485)
                if self._ghand.open(port):
                    self._hand_connected = True
                    tag = "bridge" if self.hw_mode == "bridge" else port
                    self._hand_status_var.set(f"已连接({tag})")
                    print(f"[HAND] 连接成功: {tag}")
                    if self.hw_mode != "bridge":
                        self._diagnose_hand()
                    return
            except Exception as e:
                print(f"[HAND] {port} 失败: {e}")
        self._hand_status_var.set("所有端口失败")

    def _diagnose_hand(self):
        """查询手的状态和当前角度，诊断通信是否正常。"""
        try:
            info = self._ghand.get_hand_info()
            print(f"[DIAG] 手状态: state={info.state.name}, error={info.error.name}, temp={info.temperature}°C")
            joints = self._ghand.get_joints()
            if joints:
                # 显示几个关键关节的实际角度
                key_ids = {1: "THUMB_MCP", 7: "FF_MCP", 11: "MF_MCP", 14: "RF_MCP", 17: "LF_MCP"}
                samples = []
                for j in joints:
                    if j.id in key_ids:
                        samples.append(f"{key_ids[j.id]}={j.angle:.1f}°")
                print(f"[DIAG] 实体手关节角度: {', '.join(samples)}")
            else:
                print("[DIAG] 未读取到关节数据!")
        except Exception as e:
            print(f"[DIAG] 诊断失败: {e}")
            self._hand_connected = False
            self._hand_status_var.set("诊断失败")

    def _on_hw_mode_change(self):
        new_mode = self.hw_mode_var.get()
        if new_mode == self.hw_mode:
            return
        self.hw_mode = new_mode
        self._disconnect_hand()
        time.sleep(0.3)
        if new_mode == "bridge":
            print("[MODE] 切换到 Bridge (SDK → relay → ROS2 → 工具RS485 → 手)")
        else:
            print("[MODE] 切换到 USB直连 (SDK → USB RS485 → 手)")
        self._auto_connect_hand()

    def _reconnect_hand(self):
        self._disconnect_hand()
        time.sleep(0.3)
        self._auto_connect_hand()

    def _disconnect_hand(self):
        self._stop_hand_sync()
        if self._ghand:
            try:
                self._ghand.close()
            except Exception:
                pass
        self._hand_connected  = False
        self._last_sent_deg   = {}
        self._hand_awake      = False
        self._hand_status_var.set("未连接")

    def _schedule_direct_send(self):
        """50ms 防抖：合并连续滑动为一次 SDK 发送"""
        if getattr(self, '_direct_send_pending', False):
            return
        self._direct_send_pending = True
        self.root.after(50, self._do_direct_send)

    def _do_direct_send(self):
        self._direct_send_pending = False
        if not self._hand_connected or self._ghand is None:
            return
        cmds = []
        changed = False
        for name, jid in HAND_JOINT_MAP.items():
            if name not in self.dof_map:
                continue
            idx = self.dof_map[name]
            rad = self.targets.get(idx, 0.0)
            deg = round(rad * 180.0 / math.pi, 2)
            last = self._last_sent_deg.get(name)
            if last is None or abs(deg - last) > 0.1:
                changed = True
            self._last_sent_deg[name] = deg
            cmds.append(JointCommand(id=jid, angle=deg, speed=100, torque=100))
        if not changed or not cmds:
            return
        try:
            self._ghand.move_joints(cmds)
        except Exception as e:
            print(f"[HAND] 直驱发送失败: {e}")

    # ── 核心：仿真位置 -> 实机 (原有轮询路径，作为 fallback) ──

    def _wake_hand(self):
        """用安全角度发送一次指令，使手从 STOPPED 转换到 RUNNING。
        返回 True 表示唤醒刚执行，调用者应 skip 本次仿真角度发送。"""
        if self._ghand is None or not self._hand_connected:
            return False
        try:
            info = self._ghand.get_hand_info()
            if info.state.name != "STOPPED":
                print(f"[HAND] 手已在 {info.state.name} 状态，跳过唤醒")
                return False
            # 发送"安全唤醒"指令——角度在官方示例的经验值范围内
            wake_joints = [
                JointCommand(id=JointId.THUMB_MCP, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.THUMB_TMC_FE, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.THUMB_TMC_AA, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.THUMB_TMC_PS, angle=0, speed=100, torque=100),
                JointCommand(id=JointId.FF_PIP, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.FF_MCP, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.FF_MCP_AA, angle=0, speed=100, torque=100),
                JointCommand(id=JointId.MF_PIP, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.MF_MCP, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.RF_PIP, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.RF_MCP, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.LF_PIP, angle=30, speed=100, torque=100),
                JointCommand(id=JointId.LF_MCP, angle=30, speed=100, torque=100),
            ]
            self._ghand.move_joints(wake_joints)
            time.sleep(0.15)
            info = self._ghand.get_hand_info()
            if info.state.name == "RUNNING":
                print(f"[HAND] 唤醒成功 -> RUNNING")
            else:
                # 唤醒失败，试 stop -> 再唤醒
                print(f"[HAND] 首次唤醒后仍 {info.state.name}，尝试 stop→重试...")
                try:
                    self._ghand.stop()
                    time.sleep(0.1)
                    self._ghand.move_joints(wake_joints)
                    time.sleep(0.15)
                    info = self._ghand.get_hand_info()
                except Exception:
                    pass
                print(f"[HAND] 重试后状态: {info.state.name} (如仍 STOPPED，请重启手电源)")
            self._last_sent_deg = {}  # 清空，下个周期重新发送仿真角度
            return True  # 本次需要 skip
        except Exception as e:
            print(f"[HAND] 唤醒失败: {e}")
            return False

    def _send_sim_to_hand(self, phys_pos: dict):
        if not self._hand_connected or self._ghand is None:
            return

        # 首次发送前，确保手从 STOPPED 转换到 RUNNING
        if not getattr(self, '_hand_awake', False):
            if self._wake_hand():
                self._hand_awake = True
                return  # ← 唤醒刚执行，跳过本次仿真角度发送，下个 poll 周期再发

        joints_cmd = []
        changed    = False
        prev_deg   = dict(self._last_sent_deg)  # 快照，用于 debug 显示变化量

        for name, jid in HAND_JOINT_MAP.items():
            if name not in self.dof_map:
                continue
            idx = self.dof_map[name]
            rad = float(phys_pos.get(str(idx), 0.0))
            # 安全 clamp 到硬件限位
            if name in HAND_HW_LIMITS_RAD:
                lo, hi = HAND_HW_LIMITS_RAD[name]
                rad = max(lo, min(hi, rad))
            deg = round(rad * 180.0 / math.pi, 2)

            last = self._last_sent_deg.get(name)
            if last is None or abs(deg - last) > 0.3:
                changed = True
            self._last_sent_deg[name] = deg
            joints_cmd.append(JointCommand(id=jid, angle=deg, speed=100, torque=100))

        if not changed or not joints_cmd:
            return

        try:
            self._ghand.move_joints(joints_cmd)
            # 首次发送后诊断手状态
            if not hasattr(self, '_first_send_done'):
                self._first_send_done = True
                info = self._ghand.get_hand_info()
                print(f"[DIAG] 发送后手状态: state={info.state.name}, error={info.error.name}")
            # 每秒最多打印一次，显示真正变化的关节
            now = time.time()
            if not hasattr(self, '_last_hand_log_time'):
                self._last_hand_log_time = 0.0
            if now - self._last_hand_log_time >= 1.0:
                self._last_hand_log_time = now
                deltas = []
                for name in HAND_JOINT_MAP:
                    if name in self._last_sent_deg and name in prev_deg:
                        d = abs(self._last_sent_deg[name] - prev_deg[name])
                        if d > 0.01:
                            deltas.append((d, name, self._last_sent_deg[name]))
                deltas.sort(reverse=True)
                if deltas:
                    sample = ", ".join(f"{n}={deg:.1f}°" for _, n, deg in deltas[:4])
                    print(f"[HAND] -> {len(joints_cmd)}关节, 变化{len(deltas)}个: {sample}")
                else:
                    print(f"[HAND] -> {len(joints_cmd)}关节 (初始同步)")
        except Exception as e:
            print(f"[HAND] 发送失败: {e}")
            self._hand_connected = False
            self._hand_status_var.set("发送失败")

    # ── UI ───────────────────────────────────────────────

    def _build_ui(self):
        pad = {"padx": 6, "pady": 4}

        top = ttk.Frame(self.root)
        top.pack(fill=tk.X, **pad)
        ttk.Label(top, text="Mode:").pack(side=tk.LEFT)
        self.mode_var = tk.StringVar(value="manual")
        ttk.Radiobutton(top, text="Manual", variable=self.mode_var, value="manual").pack(side=tk.LEFT)
        ttk.Radiobutton(top, text="Auto",   variable=self.mode_var, value="auto").pack(side=tk.LEFT)
        ttk.Button(top, text="▶ 自动回放", command=self._start_demo).pack(side=tk.LEFT, **pad)
        ttk.Button(top, text="■ 停止",     command=self._stop_demo).pack(side=tk.LEFT, **pad)
        ttk.Button(top, text="重新同步",   command=self._resync).pack(side=tk.LEFT, **pad)
        ttk.Label(top, text="Phase:").pack(side=tk.LEFT, padx=(20, 0))
        ttk.Label(top, textvariable=self.phase_var).pack(side=tk.LEFT)
        ttk.Label(top, text="【左手】", foreground="blue",
                  font=("", 12, "bold")).pack(side=tk.RIGHT, padx=10)

        rec = ttk.LabelFrame(self.root, text="录制")
        rec.pack(fill=tk.X, **pad)
        ttk.Button(rec, text="● 开始录制", command=self._start_record).pack(side=tk.LEFT, **pad)
        ttk.Button(rec, text="■ 停止录制", command=self._stop_record).pack(side=tk.LEFT, **pad)
        ttk.Button(rec, text="清除录制",   command=self._clear_recording).pack(side=tk.LEFT, **pad)
        ttk.Label(rec, textvariable=self.recording_var, foreground="red",
                  font=("", 10, "bold")).pack(side=tk.LEFT, padx=10)
        ttk.Label(rec, textvariable=self.rec_file_var, foreground="gray").pack(side=tk.LEFT, padx=5)

        ros2f = ttk.LabelFrame(self.root, text="ROS2 / 速度限制")
        ros2f.pack(fill=tk.X, **pad)

        arm_row = ttk.Frame(ros2f)
        arm_row.pack(fill=tk.X, padx=4, pady=2)
        self.ros2_vel_limit_arm_var  = tk.DoubleVar(value=0.05)
        self.ros2_vel_arm_label_var  = tk.StringVar(value="0.050 rad/step")
        ttk.Label(arm_row, text="机械臂速度:", width=14).pack(side=tk.LEFT)
        tk.Scale(arm_row, from_=0.005, to=0.10, resolution=0.001,
                 orient=tk.HORIZONTAL, length=280, showvalue=False,
                 variable=self.ros2_vel_limit_arm_var,
                 command=self._on_vel_limit_arm_change).pack(side=tk.LEFT, padx=4)
        ttk.Label(arm_row, textvariable=self.ros2_vel_arm_label_var, width=24).pack(side=tk.LEFT)

        hand_row = ttk.Frame(ros2f)
        hand_row.pack(fill=tk.X, padx=4, pady=2)
        self.ros2_vel_limit_hand_var = tk.DoubleVar(value=0.02)
        self.ros2_vel_hand_label_var = tk.StringVar(value="0.020 rad/step")
        ttk.Label(hand_row, text="灵巧手速度:", width=14).pack(side=tk.LEFT)
        tk.Scale(hand_row, from_=0.002, to=0.05, resolution=0.001,
                 orient=tk.HORIZONTAL, length=280, showvalue=False,
                 variable=self.ros2_vel_limit_hand_var,
                 command=self._on_vel_limit_hand_change).pack(side=tk.LEFT, padx=4)
        ttk.Label(hand_row, textvariable=self.ros2_vel_hand_label_var, width=24).pack(side=tk.LEFT)

        sync_row = ttk.Frame(ros2f)
        sync_row.pack(fill=tk.X, padx=4, pady=2)
        self.ros2_sync_var = tk.BooleanVar(value=False)
        self.ros2_sync_btn = tk.Checkbutton(
            sync_row, text="允许真机同步(机械臂)",
            variable=self.ros2_sync_var, command=self._on_sync_toggle,
            fg="gray", font=("", 9))
        self.ros2_sync_btn.pack(side=tk.LEFT, padx=4)
        self.ros2_sync_status = ttk.Label(sync_row, text="● 未开启", foreground="gray")
        self.ros2_sync_status.pack(side=tk.LEFT, padx=6)
        ttk.Separator(sync_row, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)
        self._hand_status_var = tk.StringVar(value="连接中...")
        ttk.Label(sync_row, text="灵巧手:").pack(side=tk.LEFT)
        ttk.Label(sync_row, textvariable=self._hand_status_var,
                  font=("", 9, "bold")).pack(side=tk.LEFT, padx=4)
        ttk.Button(sync_row, text="重连", command=self._reconnect_hand).pack(side=tk.LEFT, padx=2)
        ttk.Separator(sync_row, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)
        ttk.Label(sync_row, text="模式:").pack(side=tk.LEFT, padx=2)
        self.hw_mode_var = tk.StringVar(value="bridge")
        ttk.Radiobutton(sync_row, text="Bridge", variable=self.hw_mode_var,
                        value="bridge", command=self._on_hw_mode_change).pack(side=tk.LEFT, padx=2)
        ttk.Radiobutton(sync_row, text="USB直连", variable=self.hw_mode_var,
                        value="direct", command=self._on_hw_mode_change).pack(side=tk.LEFT, padx=2)

        obj_f = ttk.LabelFrame(self.root, text="物体控制")
        obj_f.pack(fill=tk.X, **pad)
        ttk.Button(obj_f, text="固定水瓶", command=self._freeze_obj).pack(side=tk.LEFT, **pad)
        ttk.Button(obj_f, text="释放水瓶", command=self._unfreeze_obj).pack(side=tk.LEFT, **pad)
        ttk.Button(obj_f, text="重置水瓶", command=self._reset_obj).pack(side=tk.LEFT, **pad)
        ttk.Label(obj_f, text="状态:").pack(side=tk.LEFT, padx=(15, 0))
        ttk.Label(obj_f, textvariable=self.obj_status_var,
                  font=("", 10, "bold")).pack(side=tk.LEFT, padx=5)
        ttk.Label(obj_f, textvariable=self.obj_pos_var, foreground="gray").pack(side=tk.LEFT, padx=10)

        pf = ttk.LabelFrame(self.root, text="姿态预设")
        pf.pack(fill=tk.X, **pad)
        ttk.Button(pf, text="Home",
                   command=lambda: self._apply_preset("home", "open")).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="Pregrasp",
                   command=lambda: self._apply_preset("pregrasp", "pregrasp")).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="Grasp",
                   command=lambda: self._apply_preset("pregrasp", "grasp")).pack(side=tk.LEFT, **pad)
        if "bottle_grasp" in self.config.get("hand_poses", {}):
            ttk.Button(pf, text="Bottle Grasp",
                       command=lambda: self._apply_preset("pregrasp", "bottle_grasp")).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="Open Hand",
                   command=lambda: self._apply_preset(None, "open")).pack(side=tk.LEFT, **pad)
        ttk.Separator(pf, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)
        tk.Button(pf, text="松手释放", bg="#FF5722", fg="white",
                  font=("", 10, "bold"), command=self._release_throw).pack(side=tk.LEFT, **pad)

        gf = ttk.LabelFrame(self.root, text="Grip Tightness / 抓握紧度")
        gf.pack(fill=tk.X, **pad)
        self.grip_var       = tk.DoubleVar(value=0.0)
        self.grip_label_var = tk.StringVar(value="0%")
        gs = tk.Scale(gf, from_=0.0, to=1.0, resolution=0.02,
                      orient=tk.HORIZONTAL, length=400, showvalue=False,
                      variable=self.grip_var, command=self._on_grip_change)
        gs.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)
        gs.bind("<ButtonPress-1>",   lambda _e: self._dragging.add("__grip__"))
        gs.bind("<ButtonRelease-1>", lambda _e: self._dragging.discard("__grip__"))
        ttk.Label(gf, textvariable=self.grip_label_var, width=6).pack(side=tk.LEFT, padx=4)
        self.grasp_force_var = tk.BooleanVar(value=True)
        ttk.Separator(gf, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)
        ttk.Checkbutton(gf, text="力控模式",
                        variable=self.grasp_force_var,
                        command=self._publish_targets).pack(side=tk.LEFT, padx=4)
        ttk.Label(gf, text="(ON=夹紧力, OFF=自由传送)", foreground="gray").pack(side=tk.LEFT)

        nb = ttk.Notebook(self.root)
        nb.pack(fill=tk.BOTH, expand=True, **pad)
        self.arm_tab  = ttk.Frame(nb)
        self.hand_tab = ttk.Frame(nb)
        nb.add(self.arm_tab,  text="Arm (7 DOF)")
        nb.add(self.hand_tab, text="Left Hand (13 DOF)")
        self._build_joint_sliders(self.arm_tab,  self.arm_names)
        self._build_joint_sliders(self.hand_tab, self.hand_names)

        dip_f = ttk.LabelFrame(self.root, text="Passive DIP (read-only)")
        dip_f.pack(fill=tk.X, **pad)
        self.dip_labels: dict = {}
        for name in self.dip_names:
            f = ttk.Frame(dip_f)
            f.pack(fill=tk.X)
            ttk.Label(f, text=name, width=18).pack(side=tk.LEFT)
            lbl = ttk.Label(f, text="0.000")
            lbl.pack(side=tk.LEFT)
            self.dip_labels[name] = lbl

        hint = ttk.LabelFrame(self.root, text="控制流程")
        hint.pack(fill=tk.X, **pad)
        ttk.Label(hint, justify=tk.LEFT, foreground="gray", text=(
            "滑块 -> JSON -> 仿真运动 -> GUI读仿真状态(150ms) -> SDK RS485 -> 实机\n"
            "拖动滑块或Grip，仿真和实机同步运动。如灵巧手断连请点「重连」。"
        )).pack(padx=6, pady=4)

    def _build_joint_sliders(self, parent, names: list):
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
            var   = tk.DoubleVar(value=0.0)
            scale = tk.Scale(f, from_=lo, to=hi, resolution=0.001,
                             orient=tk.HORIZONTAL, length=300, variable=var,
                             command=lambda _v, n=name: self._on_slider(n))
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
            scale.bind("<ButtonPress-1>",   lambda _e, n=name: self._dragging.add(n))
            scale.bind("<ButtonRelease-1>", lambda _e, n=name: self._dragging.discard(n))
            self.sliders[name]     = scale
            self.slider_base[name] = 0.0

    # ── 仿真同步 ──────────────────────────────────────────

    def _state_is_fresh(self) -> bool:
        try:
            if not STATE_FILE.is_file():
                return False
            if time.time() - STATE_FILE.stat().st_mtime > 2.5:
                return False
            with STATE_FILE.open("r", encoding="utf-8") as f:
                state = json.load(f)
            # 仿真不写 sim_session，用 joint_positions 是否有数据来判断
            return bool(state.get("joint_positions_by_index"))
        except Exception:
            return False

    def _wait_for_dof_map(self):
        print("[INFO] Waiting for dof_name_map from simulation...")
        fallback_at = self._start_time + 10.0
        while True:
            ctrl    = read_ctrl()
            dof_map = ctrl.get("dof_name_map", {})
            if dof_map and self._state_is_fresh():
                self.dof_map = dof_map
                self._sync_sliders_from_sim()
                break
            if time.time() >= fallback_at:
                if dof_map:
                    self.dof_map = dof_map
                    print("[WARN] Stale sim data — dof_map loaded but sliders not synced")
                else:
                    print("[WARN] No simulation — sliders start at 0, hand follows sim when it starts")
                break
            time.sleep(0.5)
        print(f"[INFO] dof_map: {len(self.dof_map)} joints")

    def _sync_sliders_from_sim(self):
        """读仿真当前位置更新滑块显示，并清空 last_sent_deg 让实机立即跟上。"""
        state = {}
        try:
            if STATE_FILE.is_file():
                with STATE_FILE.open("r", encoding="utf-8") as f:
                    state = json.load(f)
        except Exception:
            pass

        phys_pos             = state.get("joint_positions_by_index", {})
        self._synced_session = state.get("sim_session")

        synced = 0
        self._programmatic_update = True
        try:
            for name, idx in self.dof_map.items():
                if name in self.sliders:
                    val = float(phys_pos.get(str(idx), 0.0))
                    self.sliders[name].set(val)
                    self.slider_base[name] = val
                    self.targets[idx]      = val
                    synced += 1
        finally:
            self._programmatic_update = False

        self._last_sent_deg = {}          # 清空，让实机立即收到当前仿真位置
        self.last_published = dict(self.targets)
        print(f"[INFO] Synced {synced} sliders from sim")

    def _resync(self):
        ctrl    = read_ctrl()
        new_map = ctrl.get("dof_name_map", {})
        if new_map:
            self.dof_map = new_map
        if self._state_is_fresh():
            self._sync_sliders_from_sim()
        self.grip_var.set(0.0)
        self.grip_label_var.set("0%")
        self._last_grip_value = 0.0
        print("[INFO] Re-synced")

    # ── 滑块事件：只写JSON给仿真，不直接发实机 ────────────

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
        try:
            for name in self.hand_names:
                if not self._is_curl_joint(name) or name not in self.dof_map:
                    continue
                val = float(phys.get(str(self.dof_map[name]), self.sliders[name].get()))
                self.slider_base[name] = val
        finally:
            self._programmatic_update = False

    def _on_slider(self, name: str):
        if self._programmatic_update or self._grip_updating:
            return
        if name in self.dof_map:
            val = self.sliders[name].get()
            self.targets[self.dof_map[name]] = val
            self.slider_base[name]           = val
        # 重置 grip，用 _programmatic_update 屏蔽回调避免重复 _publish_targets
        self._programmatic_update = True
        try:
            self.grip_var.set(0.0)
            self.grip_label_var.set("0%")
            self._last_grip_value = 0.0
            self._apply_grip(0.0)          # grip=0 → curl 关节回到各自的 base
        finally:
            self._programmatic_update = False
        self._publish_targets()   # 唯一一次 publish，包含所有关节目标

        # ★ 手关节：同时直发 SDK，不经仿真中转
        if name in HAND_JOINT_MAP and self._hand_connected:
            self._schedule_direct_send()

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
        # grip 也直发 SDK
        if self._hand_connected:
            self._schedule_direct_send()

    def _apply_grip(self, grip: float):
        self._grip_updating = True
        try:
            for name in self.hand_names:
                if not self._is_curl_joint(name) or name not in self.sliders:
                    continue
                lo, hi    = self.limits.get(name, (0.0, 1.5708))
                base      = self.slider_base.get(name, 0.0)
                tightened = max(lo, min(hi, base + (hi - base) * grip))
                self.sliders[name].set(tightened)
                if name in self.dof_map:
                    self.targets[self.dof_map[name]] = tightened
        finally:
            self._grip_updating = False

    def _publish_targets(self, extra: dict | None = None):
        jt: dict = {}
        for idx, val in self.targets.items():
            last = self.last_published.get(idx)
            if last is None or abs(val - last) > 1e-5:
                jt[str(idx)] = float(val)
        ctrl = read_ctrl()
        ctrl["mode"]                   = self.mode_var.get()
        ctrl["joint_targets_by_index"] = jt
        ctrl["grasp_force"]            = self.grasp_force_var.get()
        if extra:
            ctrl.update(extra)
        self._write_ctrl(ctrl)
        self.last_published.update({int(k): v for k, v in jt.items()})

    def _apply_preset(self, arm_preset, hand_preset: str):
        extra = {}
        self._programmatic_update = True
        try:
            if arm_preset:
                extra["arm_preset"] = arm_preset
                for name, val in self.config["arm_poses"][arm_preset].items():
                    if name in self.sliders and name in self.dof_map:
                        self.sliders[name].set(val)
                        self.slider_base[name]           = val
                        self.targets[self.dof_map[name]] = val
            if hand_preset:
                extra["hand_preset"] = hand_preset
                for name, val in self.config.get("hand_poses", {}).get(hand_preset, {}).items():
                    if name in self.sliders:
                        self.sliders[name].set(val)
                        self.slider_base[name] = val
                        if name in self.dof_map:
                            self.targets[self.dof_map[name]] = val
            # 重置 grip，_programmatic_update 屏蔽回调
            self.grip_var.set(0.0)
            self.grip_label_var.set("0%")
            self._last_grip_value = 0.0
            if hand_preset == "open":
                self.grasp_force_var.set(False)
        finally:
            self._programmatic_update = False

        self._publish_targets(extra=extra if extra else None)

        # 手预设也直发 SDK
        if hand_preset and self._hand_connected:
            self._schedule_direct_send()

    # ── Poll：读仿真状态 -> 发给实机 ──────────────────────

    def _poll_state(self):
        try:
            ctrl  = read_ctrl()
            self.phase_var.set(ctrl.get("sim_phase", "unknown"))
            self._update_rec_file_status()

            # 仿真session变化时重新同步滑块
            sess = ctrl.get("sim_session")
            if (sess is not None
                    and self._synced_session is not None
                    and float(sess) != float(self._synced_session)
                    and not self._dragging
                    and self._state_is_fresh()):
                print(f"[INFO] New sim session ({sess}), re-syncing")
                self._resync()

            # ★ 核心：读仿真关节位置 → 刷新滑块 + 发给实机
            if self._state_is_fresh() and self.dof_map:
                try:
                    with STATE_FILE.open("r", encoding="utf-8") as f:
                        state = json.load(f)
                    phys_pos = state.get("joint_positions_by_index", {})
                    if phys_pos:
                        # 1) Auto/replay 模式下刷新滑块显示当前实际位置
                        if ctrl.get("mode") == "auto":
                            self._programmatic_update = True
                            try:
                                for name, idx in self.dof_map.items():
                                    if name in self.sliders:
                                        val = float(phys_pos.get(str(idx), self.sliders[name].get()))
                                        self.sliders[name].set(val)
                                        self.slider_base[name] = val
                                        self.targets[idx] = val
                            finally:
                                self._programmatic_update = False

                        # 2) 手关节转发到实机
                        self._send_sim_to_hand(phys_pos)
                except Exception:
                    pass

            # 物体状态
            obj = read_obj_state()
            if obj:
                self.obj_status_var.set("已固定" if obj.get("frozen") else "自由")
                pos = obj.get("position")
                if pos and len(pos) == 3:
                    self.obj_pos_var.set(f"pos: ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})")

            # DIP显示
            ratio   = self.config.get("dip_coupling_ratio", 0.67)
            pip_map = {
                "index_dip": "index_pip", "middle_dip": "middle_pip",
                "ring_dip":  "ring_pip",  "little_dip": "little_pip",
                "thumb_ip":  "thumb_mcp",
            }
            for dip, pip in pip_map.items():
                if pip in self.sliders:
                    val = max(0.0, min(1.5708, ratio * self.sliders[pip].get()))
                    self.dip_labels[dip].config(text=f"{val:.3f}")

        except Exception:
            pass
        self.root.after(150, self._poll_state)

    # ── 其余 ──────────────────────────────────────────────

    def _on_vel_limit_arm_change(self, value: str):
        v = float(value)
        self.ros2_vel_arm_label_var.set(f"{v:.3f} rad/step (~{v*60:.1f} rad/s)")
        if self.ros2_sync_var.get():
            ctrl = read_ctrl()
            ctrl["ros2_vel_limit_hand"] = self.ros2_vel_limit_hand_var.get()
            self._write_ctrl(ctrl)

    def _on_vel_limit_hand_change(self, value: str):
        v = float(value)
        self.ros2_vel_hand_label_var.set(f"{v:.3f} rad/step (~{v*60:.1f} rad/s)")
        if self.ros2_sync_var.get():
            ctrl = read_ctrl()
            ctrl["ros2_vel_limit_hand"] = v
            self._write_ctrl(ctrl)

    def _start_hand_sync(self):
        if self._hand_sync_running:
            return
        self._hand_sync_running = True
        self._hand_sync_loop()

    def _stop_hand_sync(self):
        self._hand_sync_running = False

    def _hand_sync_loop(self):
        if not self._hand_sync_running:
            return
        self.root.after(33, self._hand_sync_loop)

    def _on_sync_toggle(self):
        enabled = self.ros2_sync_var.get()
        if enabled:
            self.ros2_sync_status.config(text="● 同步已开启", foreground="red")
            self.ros2_sync_btn.config(fg="red", font=("", 9, "bold"))
        else:
            self.ros2_sync_status.config(text="● 未开启", foreground="gray")
            self.ros2_sync_btn.config(fg="gray", font=("", 9))
        ctrl = read_ctrl()
        ctrl["ros2_vel_limit_hand"] = self.ros2_vel_limit_hand_var.get() if enabled else 0.0
        self._write_ctrl(ctrl)
        if enabled:
            self._start_hand_sync()
        else:
            self._stop_hand_sync()

    def _write_ctrl(self, ctrl: dict):
        # 回放和录制命令不能沿用上一次会话的实机同步设置。
        ctrl["ros2_vel_limit_arm"] = self.ros2_vel_limit_arm_var.get() if self.ros2_sync_var.get() else 0.0
        ctrl.pop("arm_real_speed", None)
        write_ctrl(ctrl)

    def _start_demo(self):
        ctrl = read_ctrl(); ctrl["mode"] = "auto"; ctrl["auto_command"] = "run_demo"
        self._write_ctrl(ctrl); self.mode_var.set("auto")

    def _stop_demo(self):
        ctrl = read_ctrl(); ctrl["mode"] = "manual"; ctrl["auto_command"] = "stop"
        self._write_ctrl(ctrl); self.mode_var.set("manual")

    def _start_record(self):
        ctrl = read_ctrl(); ctrl["mode"] = "manual"; ctrl["record_command"] = "start_record"
        self._write_ctrl(ctrl); self.mode_var.set("manual"); self.recording_var.set("● REC")

    def _stop_record(self):
        ctrl = read_ctrl(); ctrl["record_command"] = "stop_record"
        self._write_ctrl(ctrl); self.recording_var.set(""); self._update_rec_file_status()

    def _clear_recording(self):
        ctrl = read_ctrl(); ctrl["record_command"] = "clear_record"
        self._write_ctrl(ctrl); self.recording_var.set(""); self.rec_file_var.set("No recording")

    def _release_throw(self):
        self.grasp_force_var.set(False)
        self._apply_preset(None, "open")
        # grip 已在 _apply_preset 内部重置，无需再设

    def _freeze_obj(self):   write_obj_ctrl({"command": "freeze"})
    def _unfreeze_obj(self): write_obj_ctrl({"command": "unfreeze"})
    def _reset_obj(self):    write_obj_ctrl({"command": "reset"})

    def _update_rec_file_status(self):
        if RECORD_FILE.exists():
            try:
                data = json.loads(RECORD_FILE.read_text())
                n    = data.get("frame_count", 0)
                v    = data.get("format_version", 1)
                self.rec_file_var.set(f"Recording: {n} frames (v{v})")
            except Exception:
                self.rec_file_var.set("Recording: exists")
        else:
            self.rec_file_var.set("No recording")


def main():
    root = tk.Tk()
    app  = ControlGUI(root)

    def on_close():
        if app._ghand and app._hand_connected:
            app._disconnect_hand()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()