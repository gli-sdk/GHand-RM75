#!/usr/bin/env python3
"""Tkinter 工业自动演示面板 —— RM75-B + GHand5 六按钮循环按压。

架构：
  机械臂控制：写 control.json → arm_direct_publisher.py → ROS2 → rm_driver → 机械臂
  灵巧手控制：Bridge 直写 PTY → relay → ROS2 → rm_driver → 工具端 RS485 → GHand5
              (也支持 SDK EtherCAT 模式)

演示流程：
  Home(捕获当前位) → 中间位 → 手预设 → 循环:
    Pre-press[n] → Press[n](保持3s) → Lift(关节2微抬) → n+=1
  n=6 后回到 n=1 继续循环
  暂停: 手张开, 臂不动; 恢复: 手回预设 → 继续
  停止: 中间位 → Home
"""

from __future__ import annotations

import enum
import json
import math
import os
import struct
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

PKG_ROOT = Path(__file__).resolve().parents[1]

# ── GHand SDK (懒加载, 避免 native 库与 tkinter 冲突) ─────
_GHAND_SDK = None


def _get_ghand_sdk():
    """懒加载 GHand SDK, 仅在 EtherCAT 模式连接时才导入。"""
    global _GHAND_SDK
    if _GHAND_SDK is not None:
        return _GHAND_SDK
    try:
        from ghand import JointCommand, JointId, ProductType, CommType, CtrlMode
        from ghand.ghand import GHand
        _GHAND_SDK = (True, JointCommand, JointId, ProductType, CommType, GHand, CtrlMode)
    except ImportError:
        _GHAND_SDK = (False, None, None, None, None, None, None)
    return _GHAND_SDK

# ── 常量 ──────────────────────────────────────────────────
CONTROL_FILE   = Path("/tmp/rmg_control.json")
CONFIG_FILE    = PKG_ROOT / "config/industrial_demo_poses.txt"

BRIDGE_PTY_PATH  = "/tmp/ghand_tty_right"
GHAND_SLAVE_ID   = 0x32       # 50
MODE_REGISTER    = 0x0010
JOINT_REG_START  = 0x0011

SIM_ONLY = False  # True = 仅仿真, 不连实手

ARM_JOINT_NAMES = [
    "joint_1", "joint_2", "joint_3",
    "joint_4", "joint_5", "joint_6", "joint_7",
]

# ── G5 关节 → 控制寄存器地址 ──────────────────────────────
SIM_TO_HAND: dict[str, str] = {
    "index_pip": "index_pip", "index_mcp": "index_mcp",
    "middle_pip": "middle_pip", "middle_mcp": "middle_mcp",
    "ring_pip": "ring_pip", "ring_mcp": "ring_mcp",
    "little_pip": "little_pip", "little_mcp": "little_mcp",
    "thumb_mcp": "thumb_mcp", "thumb_tmc_fe": "thumb_tmc_fe",
    "thumb_tmc_aa": "thumb_tmc_aa", "thumb_tmc_ps": "thumb_tmc_ps",
    "ff_mcp_aa": "ff_mcp_aa",
}

_G5_REG_MAP: dict[str, int] = {
    "thumb_mcp":    0x0011, "thumb_tmc_fe": 0x0013,
    "thumb_tmc_aa": 0x0015, "thumb_tmc_ps": 0x0017,
    "index_pip":    0x0019, "index_mcp":    0x001B,
    "ff_mcp_aa":    0x001D, "middle_pip":   0x001F,
    "middle_mcp":   0x0021, "ring_pip":     0x0023,
    "ring_mcp":     0x0025, "little_pip":   0x0027,
    "little_mcp":   0x0029,
}

# ── HAND_JOINT_MAP 懒初始化 ──────────────────────────────
_HAND_JOINT_MAP: dict = {}
_HAND_JOINT_MAP_BUILT = False


def _get_hand_joint_map() -> dict:
    global _HAND_JOINT_MAP, _HAND_JOINT_MAP_BUILT
    if _HAND_JOINT_MAP_BUILT:
        return _HAND_JOINT_MAP
    _HAND_JOINT_MAP_BUILT = True
    has_sdk, JointCommand, JointId, ProductType, CommType, GHand, CtrlMode = _get_ghand_sdk()
    if has_sdk:
        _HAND_JOINT_MAP = {
            "thumb_mcp": JointId.THUMB_MCP, "thumb_tmc_fe": JointId.THUMB_TMC_FE,
            "thumb_tmc_aa": JointId.THUMB_TMC_AA, "thumb_tmc_ps": JointId.THUMB_TMC_PS,
            "index_pip": JointId.FF_PIP, "index_mcp": JointId.FF_MCP,
            "ff_mcp_aa": JointId.FF_MCP_AA,
            "middle_pip": JointId.MF_PIP, "middle_mcp": JointId.MF_MCP,
            "ring_pip": JointId.RF_PIP, "ring_mcp": JointId.RF_MCP,
            "little_pip": JointId.LF_PIP, "little_mcp": JointId.LF_MCP,
        }
    return _HAND_JOINT_MAP

# ── 手部预设角度 (默认值, 可在 UI 修改) ────────────────────
HAND_PRESET_DEG_DEFAULTS: dict[str, float] = {
    "thumb_mcp": 5.0, "thumb_tmc_fe": 8.0, "thumb_tmc_aa": 55.0, "thumb_tmc_ps": 8.0,
    "index_pip": 15.0, "index_mcp": 10.0, "ff_mcp_aa": 0.0,
    "middle_pip": 15.0, "middle_mcp": 10.0,
    "ring_pip": 15.0, "ring_mcp": 10.0,
    "little_pip": 15.0, "little_mcp": 10.0,
}

HAND_OPEN_DEG: dict[str, float] = {
    "thumb_mcp": 5.0, "thumb_tmc_fe": 8.0, "thumb_tmc_aa": 55.0, "thumb_tmc_ps": 8.0,
    "index_pip": 0.0, "index_mcp": 0.0, "ff_mcp_aa": 0.0,
    "middle_pip": 0.0, "middle_mcp": 0.0,
    "ring_pip": 0.0, "ring_mcp": 0.0,
    "little_pip": 0.0, "little_mcp": 0.0,
}

# 非拇指手指张开 (拇指损坏时使用)
HAND_OPEN_NO_THUMB_DEG: dict[str, float] = {
    "index_pip": 0.0, "index_mcp": 0.0, "ff_mcp_aa": 0.0,
    "middle_pip": 0.0, "middle_mcp": 0.0,
    "ring_pip": 0.0, "ring_mcp": 0.0,
    "little_pip": 0.0, "little_mcp": 0.0,
}

# 3指握紧 (中/环/小指), 安全角度避免堵转
HAND_CLENCH_GRIP_DEG: dict[str, float] = {
    "middle_pip": 65.0, "middle_mcp": 65.0,
    "ring_pip": 65.0, "ring_mcp": 65.0,
    "little_pip": 65.0, "little_mcp": 65.0,
}

# ── CRC16 Modbus ──────────────────────────────────────────
_CRC_TABLE = [0] * 256
for _i in range(256):
    _c = _i
    for _j in range(8):
        _c = (_c >> 1) ^ 0xA001 if _c & 1 else _c >> 1
    _CRC_TABLE[_i] = _c


def _crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc = (crc >> 8) ^ _CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


# ── control.json I/O ──────────────────────────────────────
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


# ── Config 文件解析 ───────────────────────────────────────
def load_demo_poses(filepath: str) -> dict:
    """解析 industrial_demo_poses.txt，返回:
    {
        "intermediate": {"joint_1": rad, ...},
        "pre_press": [{"joint_1": rad, ...}, ...],   # 6 个
        "force_thresholds": [default, btn1, ..., btn6],  # 7 个, 单位 N
    }
    文件中角度为度(°)，返回弧度(rad)。
    """
    import re

    result: dict = {
        "intermediate": {},
        "pre_press": [],
        "force_thresholds": [],
    }
    _default_force = 1.0

    current_section: str | None = None
    current_pose: dict[str, float] = {}
    current_force: float | None = None

    section_pattern = re.compile(r'^#\s*===?\s*(.+?)\s*===?\s*$', re.IGNORECASE)
    pre_press_pattern = re.compile(r'pre[-_\s]*press\s*(\d+)', re.IGNORECASE)

    def _save_section():
        nonlocal current_section, current_pose, current_force
        if current_section is None or not current_pose:
            current_pose = {}
            current_force = None
            return
        m_pp = pre_press_pattern.match(current_section)
        if current_section.lower().startswith("intermediate"):
            result["intermediate"] = current_pose
            result["force_thresholds"].append(current_force or _default_force)
        elif m_pp:
            result["pre_press"].append(current_pose)
            result["force_thresholds"].append(current_force or _default_force)
        current_pose = {}
        current_force = None

    with open(filepath, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or (line.startswith("#") and "===" not in line):
                continue

            # 检查是否 section header
            m = section_pattern.match(line)
            if m:
                _save_section()
                current_section = m.group(1).strip()
                continue

            # key = value
            if "=" not in line:
                continue
            k, v = line.split("=", 1)
            k, v = k.strip(), v.split("#")[0].strip()
            if k == "force_threshold":
                try:
                    current_force = float(v)
                except ValueError:
                    pass
            elif k in ARM_JOINT_NAMES:
                try:
                    current_pose[k] = math.radians(float(v))
                except ValueError:
                    pass

    _save_section()  # 最后一个 section

    # 确保 pre_press 有 6 个, force_thresholds 有 7 个
    while len(result["pre_press"]) < 6:
        result["pre_press"].append({name: 0.0 for name in ARM_JOINT_NAMES})
    while len(result["force_thresholds"]) < 7:
        result["force_thresholds"].append(_default_force)

    return result


# ═══════════════════════════════════════════════════════════
# 演示状态机
# ═══════════════════════════════════════════════════════════
class _DemoState(enum.Enum):
    IDLE           = "空闲"
    HOMING         = "前往Home"
    TO_INTERMEDIATE = "前往中间位"
    HAND_PRESET    = "手部预设"
    TO_PRE_PRESS   = "前往预按压位"
    FINGER_PRESS   = "中指按压"
    HOLDING        = "保持按压"
    FINGER_RELEASE = "中指回位"
    PAUSED         = "已暂停"
    STOPPING_INT   = "返回中间位"
    STOPPING_HOME  = "返回Home"
    FINISHED       = "演示结束"


class IndustrialDemoGUI:
    """RM75-B + GHand5 工业自动演示 GUI。"""

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("RM75-B + GHand5 工业自动演示")
        self.root.geometry("700x600")

        # ── 手部连接状态 ──
        self._bridge_fd: int | None = None
        self._bridge_connected = False
        self._last_bridge_write = 0.0
        self._bridge_drain_running = False
        self._bridge_drain_thread: threading.Thread | None = None

        # GHand SDK (EtherCAT 模式)
        self._ghand: GHand | None = None
        self._hand_connected = False
        self._hand_mode = "ethercat"  # "bridge" | "ethercat"
        self._last_sent: dict[str, float] = {}
        self._tactile_cache: dict | None = None  # 触觉数据缓存 (subscribe 回调写入)
        self._tactile_lock = threading.Lock()
        self._tactile_sub_id: int | None = None

        # ── 演示状态 ──
        self._state = _DemoState.IDLE
        self._state_lock = threading.Lock()
        self._current_button = 0        # 0-5 (对应 button 1-6)
        self._loop_count = 0
        self._hold_remaining = 0.0

        # 控制标志
        self._demo_running = False
        self._demo_paused = False
        self._demo_frozen = False       # 当前位置暂停 (不动臂/不动手)
        self._move_abort = False        # 中断当前移动
        self._demo_stop = False         # 停止演示
        self._pause_event = threading.Event()
        self._pause_event.set()         # 初始不阻塞 (set = 不暂停)
        self._freeze_event = threading.Event()
        self._freeze_event.set()        # 初始不阻塞

        self._demo_thread: threading.Thread | None = None

        # ── 位姿数据 ──
        self._home_pose: dict[str, float] = {}
        # 目标位姿 (rad) — 从当前滑块/真机位置初始化
        self.targets: dict[str, float] = {name: 0.0 for name in ARM_JOINT_NAMES}

        # 加载配置
        self._poses = load_demo_poses(str(CONFIG_FILE))
        self._intermediate = self._poses["intermediate"]
        self._pre_press = self._poses["pre_press"]   # list of 6 dicts
        self._force_thresholds = self._poses["force_thresholds"]  # [default, btn1..6]

        # 手部预设角度 (度)
        self._hand_preset_deg = dict(HAND_PRESET_DEG_DEFAULTS)

        # ── 参数 ──
        self._hold_time = 0.5       # 按压保持秒数
        self._arm_speed = 0.08      # 实机臂速比例，0.08 表示 8%
        self._finger_pip_max = 20.0    # 中指 PIP 最大弯曲角度 (°) — 降低防堵转
        self._finger_mcp_max = 15.0    # 中指 MCP 最大弯曲角度 (°)
        self._finger_pip_preset = 10.0 # 中指 PIP 预弯角度 (°)
        self._finger_mcp_preset = 15.0 # 中指 MCP 预弯角度 (°)
        self._finger_press_torque = 40     # 中指 PIP 按压固定力矩 (%) — 觉得小就调大
        self._finger_mcp_hold_torque = 20  # 中指 MCP 保持力矩 (%, 防止按压时回弹)
        self._force_skip_taxels = 0    # 跳过指尖前 N 个 taxel (坏 sensor 输出 0, 暂不跳)

        # ── 构建 UI ──
        self._build_ui()

        # ── 连接手 ──
        if not SIM_ONLY:
            self._reconnect_hand()
            self._start_keepalive()
        else:
            self._hand_status_var.set("仿真模式(无手)")

        # ── 初始化目标位置 ──
        self._init_targets_from_real()

    # ═══════════════════════════════════════════════════════
    # UI 构建
    # ═══════════════════════════════════════════════════════

    def _build_ui(self):
        pad = {"padx": 6, "pady": 4}

        # ── 标题栏 ──
        title_frame = ttk.Frame(self.root)
        title_frame.pack(fill=tk.X, **pad)
        ttk.Label(title_frame, text="RM75-B + GHand5  工业自动演示",
                  font=("", 14, "bold")).pack(side=tk.LEFT)
        ttk.Label(title_frame, text="【右手】",
                  font=("", 12, "bold"), foreground="blue").pack(side=tk.RIGHT, padx=10)

        # ── 状态栏 ──
        status_frame = ttk.Frame(self.root)
        status_frame.pack(fill=tk.X, **pad)

        ttk.Label(status_frame, text="状态:").pack(side=tk.LEFT)
        self._state_var = tk.StringVar(value="空闲")
        ttk.Label(status_frame, textvariable=self._state_var,
                  font=("", 10, "bold"), foreground="darkgreen").pack(side=tk.LEFT, padx=4)

        ttk.Separator(status_frame, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=10)

        ttk.Label(status_frame, text="手:").pack(side=tk.LEFT)
        self._hand_status_var = tk.StringVar(value="连接中...")
        ttk.Label(status_frame, textvariable=self._hand_status_var,
                  font=("", 9, "bold")).pack(side=tk.LEFT, padx=4)

        ttk.Separator(status_frame, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=10)

        ttk.Label(status_frame, text="循环:").pack(side=tk.LEFT)
        self._loop_var = tk.StringVar(value="0")
        ttk.Label(status_frame, textvariable=self._loop_var,
                  font=("", 9, "bold")).pack(side=tk.LEFT, padx=4)

        # ── 控制按钮 ──
        ctrl_frame = ttk.LabelFrame(self.root, text="演示控制")
        ctrl_frame.pack(fill=tk.X, **pad)

        self._start_btn = ttk.Button(ctrl_frame, text="▶  开始演示",
                                     command=self._start_demo, width=15)
        self._start_btn.pack(side=tk.LEFT, padx=6, pady=6)

        self._pause_btn = ttk.Button(ctrl_frame, text="⏸  暂停",
                                     command=self._toggle_pause, width=12, state=tk.DISABLED)
        self._pause_btn.pack(side=tk.LEFT, padx=4, pady=6)

        self._freeze_btn = ttk.Button(ctrl_frame, text="⏸  当前位置暂停",
                                      command=self._toggle_freeze, width=15, state=tk.DISABLED)
        self._freeze_btn.pack(side=tk.LEFT, padx=4, pady=6)

        self._stop_btn = ttk.Button(ctrl_frame, text="■  结束演示",
                                    command=self._stop_demo, width=12, state=tk.DISABLED)
        self._stop_btn.pack(side=tk.LEFT, padx=4, pady=6)

        ttk.Separator(ctrl_frame, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=10)

        ttk.Button(ctrl_frame, text="🔄 重连手",
                   command=self._reconnect_hand, width=10).pack(side=tk.LEFT, padx=4)

        ttk.Button(ctrl_frame, text="🔧 解除保护",
                   command=self._clear_fault_and_reconnect, width=12).pack(side=tk.LEFT, padx=4)

        # ── 进度指示 ──
        prog_frame = ttk.LabelFrame(self.root, text="按压进度")
        prog_frame.pack(fill=tk.X, **pad)

        ttk.Label(prog_frame, text="当前按钮:").pack(side=tk.LEFT)
        self._button_var = tk.StringVar(value="---")
        ttk.Label(prog_frame, textvariable=self._button_var,
                  font=("", 14, "bold"), foreground="blue", width=10).pack(side=tk.LEFT, padx=6)

        ttk.Label(prog_frame, text="保持:").pack(side=tk.LEFT, padx=(15, 0))
        self._hold_var = tk.StringVar(value="---")
        ttk.Label(prog_frame, textvariable=self._hold_var,
                  font=("", 12, "bold"), foreground="red", width=8).pack(side=tk.LEFT, padx=4)

        ttk.Label(prog_frame, text="力:").pack(side=tk.LEFT, padx=(15, 0))
        self._force_var = tk.StringVar(value="---")
        ttk.Label(prog_frame, textvariable=self._force_var,
                  font=("", 11, "bold"), foreground="darkorange", width=10).pack(side=tk.LEFT, padx=4)

        ttk.Separator(prog_frame, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=15)

        # 6 个指示灯
        self._btn_indicators: list[tk.Label] = []
        self._btn_labels: list[ttk.Label] = []
        indicator_frame = ttk.Frame(prog_frame)
        indicator_frame.pack(side=tk.LEFT, padx=4)
        for i in range(6):
            lbl = ttk.Label(indicator_frame, text=f"B{i+1}")
            lbl.pack(side=tk.LEFT, padx=1)
            self._btn_labels.append(lbl)
            dot = tk.Label(indicator_frame, text="○", font=("", 14),
                           foreground="gray", background=self.root.cget("bg"))
            dot.pack(side=tk.LEFT, padx=1)
            self._btn_indicators.append(dot)

        # ── 手部控制 ──
        hand_frame = ttk.LabelFrame(self.root, text="手部控制")
        hand_frame.pack(fill=tk.X, **pad)

        ttk.Button(hand_frame, text="✋ 张开手",
                   command=self._hand_open).pack(side=tk.LEFT, padx=4)
        ttk.Button(hand_frame, text="🤖 预设位",
                   command=self._hand_preset).pack(side=tk.LEFT, padx=4)

        ttk.Separator(hand_frame, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=8)

        ttk.Label(hand_frame, text="通讯模式:").pack(side=tk.LEFT)
        self._mode_var = tk.StringVar(value="ethercat")
        tk.Radiobutton(hand_frame, text="RS485(Bridge)", variable=self._mode_var,
                       value="bridge", command=self._on_mode_change,
                       indicatoron=True).pack(side=tk.LEFT, padx=2)
        tk.Radiobutton(hand_frame, text="EtherCAT(SDK)", variable=self._mode_var,
                       value="ethercat", command=self._on_mode_change,
                       indicatoron=True).pack(side=tk.LEFT, padx=2)

        ttk.Label(hand_frame, text="手速%:").pack(side=tk.LEFT, padx=(10, 0))
        self._hand_speed_var = tk.IntVar(value=80)
        tk.Scale(hand_frame, from_=10, to=100, resolution=10, orient=tk.HORIZONTAL,
                 length=100, variable=self._hand_speed_var).pack(side=tk.LEFT, padx=2)
        ttk.Label(hand_frame, text="扭矩%:").pack(side=tk.LEFT, padx=(6, 0))
        self._hand_torque_var = tk.IntVar(value=80)
        tk.Scale(hand_frame, from_=10, to=100, resolution=10, orient=tk.HORIZONTAL,
                 length=100, variable=self._hand_torque_var).pack(side=tk.LEFT, padx=2)

        # ── 参数设置 ──
        param_frame = ttk.LabelFrame(self.root, text="参数设置")
        param_frame.pack(fill=tk.X, **pad)

        ttk.Label(param_frame, text="保持时间(s):").pack(side=tk.LEFT)
        self._hold_time_var = tk.StringVar(value="3.0")
        ttk.Entry(param_frame, textvariable=self._hold_time_var, width=5).pack(side=tk.LEFT, padx=2)

        ttk.Label(param_frame, text="力阈值(N):").pack(side=tk.LEFT, padx=(15, 0))
        self._force_threshold_vars: list[tk.StringVar] = []
        self._force_threshold_entries: list[ttk.Entry] = []
        for i in range(6):
            sv = tk.StringVar(value="1.0")
            self._force_threshold_vars.append(sv)
            e = ttk.Entry(param_frame, textvariable=sv, width=4)
            e.pack(side=tk.LEFT, padx=1)
            self._force_threshold_entries.append(e)

        ttk.Label(param_frame, text="臂速:").pack(side=tk.LEFT, padx=(15, 0))
        self._arm_speed_var = tk.DoubleVar(value=8.0)
        tk.Scale(param_frame, from_=1, to=30, resolution=1, orient=tk.HORIZONTAL,
                 length=150, variable=self._arm_speed_var,
                 command=lambda v: setattr(self, '_arm_speed',
                                           round(float(v) / 100.0, 3))
                 ).pack(side=tk.LEFT, padx=2)
        self._arm_speed_label = tk.StringVar(value="0.080")
        ttk.Label(param_frame, textvariable=self._arm_speed_label, width=6).pack(side=tk.LEFT)

        # ── 配置文件状态 ──
        config_frame = ttk.LabelFrame(self.root, text="配置文件")
        config_frame.pack(fill=tk.X, **pad)
        config_status = f"✅ {CONFIG_FILE.name} 已加载"
        pre_press_ok = all(
            any(abs(v) > 0.001 for v in pp.values()) for pp in self._pre_press
        )
        if not pre_press_ok:
            config_status += ("  ⚠ 部分预按压位角度为0，请填入实际值!")
            ttk.Label(config_frame, text=config_status,
                      foreground="orange", font=("", 9, "bold")).pack(padx=6, pady=4)
        else:
            ttk.Label(config_frame, text=config_status,
                      foreground="darkgreen").pack(padx=6, pady=4)

        # ── 日志 ──
        log_frame = ttk.LabelFrame(self.root, text="日志")
        log_frame.pack(fill=tk.BOTH, expand=True, **pad)
        self._log_text = tk.Text(log_frame, height=8, state=tk.DISABLED,
                                 font=("monospace", 9), wrap=tk.WORD)
        self._log_text.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        # 滚动条
        scrollbar = ttk.Scrollbar(self._log_text, orient=tk.VERTICAL,
                                  command=self._log_text.yview)
        self._log_text.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

    def _log(self, msg: str):
        """线程安全地写日志。"""
        def _write():
            self._log_text.configure(state=tk.NORMAL)
            ts = time.strftime("%H:%M:%S")
            self._log_text.insert(tk.END, f"[{ts}] {msg}\n")
            self._log_text.see(tk.END)
            self._log_text.configure(state=tk.DISABLED)
        self.root.after(0, _write)
        print(f"[DEMO] {msg}")

    def _set_buttons_enabled(self, start: bool, pause: bool, stop: bool):
        """设置按钮启用/禁用。"""
        def _set():
            self._start_btn.configure(state=tk.NORMAL if start else tk.DISABLED)
            self._pause_btn.configure(state=tk.NORMAL if pause else tk.DISABLED)
            self._freeze_btn.configure(state=tk.NORMAL if pause else tk.DISABLED)
            self._stop_btn.configure(state=tk.NORMAL if stop else tk.DISABLED)
        self.root.after(0, _set)

    def _update_indicators(self, current: int):
        """更新 6 个指示灯。current: 0-5, -1 = 全部灰色。"""
        def _update():
            for i, dot in enumerate(self._btn_indicators):
                if i == current:
                    dot.configure(text="●", foreground="limegreen")
                elif current >= 0 and i < current:
                    dot.configure(text="●", foreground="gray")
                else:
                    dot.configure(text="○", foreground="lightgray")
        self.root.after(0, _update)

    # ═══════════════════════════════════════════════════════
    # 手部连接 (Bridge 模式)
    # ═══════════════════════════════════════════════════════

    def _auto_connect_bridge(self, retry: int = 0):
        """打开 /tmp/ghand_tty_right PTY 进行 Modbus 直写。"""
        max_retry = 3
        try:
            if not os.path.exists(BRIDGE_PTY_PATH):
                if retry < max_retry:
                    self._hand_status_var.set(f"等待relay...({retry+1}/{max_retry})")
                    self._log(f"PTY 不存在，{2*(retry+1)}s 后重试")
                    self.root.after(2000, lambda: self._auto_connect_bridge(retry + 1))
                    return
                self._hand_status_var.set("bridge不可用")
                self._log("PTY 多次不可用，请检查 relay")
                return

            import termios
            self._bridge_fd = os.open(BRIDGE_PTY_PATH, os.O_RDWR | os.O_NONBLOCK)
            attrs = termios.tcgetattr(self._bridge_fd)
            attrs[0] = attrs[0] & ~(termios.BRKINT | termios.ICRNL | termios.INPCK
                                    | termios.ISTRIP | termios.IXON)
            attrs[1] = attrs[1] & ~(termios.OPOST)
            attrs[2] = attrs[2] & ~(termios.CSIZE | termios.PARENB)
            attrs[2] = attrs[2] | termios.CS8
            attrs[3] = attrs[3] & ~(termios.ECHO | termios.ICANON | termios.ISIG | termios.IEXTEN)
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self._bridge_fd, termios.TCSANOW, attrs)

            self._bridge_connected = True
            self._hand_status_var.set("已连接(bridge)")
            self._log("Bridge PTY 连接成功")

            # 启动排空线程
            self._bridge_drain_running = True
            self._bridge_drain_thread = threading.Thread(target=self._bridge_drain_pty, daemon=True)
            self._bridge_drain_thread.start()

            # 唤醒手
            self.root.after(500, self._bridge_wake)
        except Exception as e:
            self._log(f"Bridge 连接失败: {e}")
            self._bridge_connected = False
            self._hand_status_var.set("连接失败")

    def _bridge_drain_pty(self):
        """后台排空 PTY 读缓冲区。"""
        import select as _sel
        while self._bridge_drain_running and self._bridge_fd is not None:
            try:
                ready, _, _ = _sel.select([self._bridge_fd], [], [], 0.05)
                if ready:
                    while True:
                        try:
                            data = os.read(self._bridge_fd, 4096)
                            if not data:
                                break
                        except BlockingIOError:
                            break
            except OSError:
                time.sleep(0.3)
            except Exception:
                time.sleep(0.5)

    def _bridge_wake(self):
        """唤醒手: STOP → POSITION → 非零角度 → 张开。"""
        if not self._bridge_connected or self._bridge_fd is None:
            return
        try:
            fd = self._bridge_fd

            def _send_06(addr, val):
                pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, addr, val)
                pkt += struct.pack('<H', _crc16(pkt))
                os.write(fd, pkt)

            # STOP
            _send_06(MODE_REGISTER, 0x0004)
            time.sleep(0.2)
            # POSITION
            _send_06(MODE_REGISTER, 0x0000)
            time.sleep(0.1)

            # 非零角度唤醒
            num_regs = 26
            regs = [0] * num_regs
            for sim_name, hand_name in SIM_TO_HAND.items():
                reg = _G5_REG_MAP.get(hand_name)
                if reg is None:
                    continue
                off = reg - JOINT_REG_START
                regs[off] = int(15.0 * 10)  # 15°
                regs[off + 1] = 0x6464
            hdr = struct.pack('>BBHHB', GHAND_SLAVE_ID, 0x10, JOINT_REG_START, num_regs, num_regs * 2)
            body = b''.join(struct.pack('>H', r & 0xFFFF) for r in regs)
            frame = hdr + body + struct.pack('<H', _crc16(hdr + body))
            os.write(fd, frame)
            self._log("Bridge 唤醒完成")
            time.sleep(0.5)

            # 张开手
            self._hand_open()
        except OSError as e:
            self._log(f"Bridge 唤醒失败: {e}")

    def _start_keepalive(self):
        """每 500ms 发 mode=POSITION 保活。"""
        if self._hand_mode == "bridge" and self._bridge_connected:
            elapsed = time.time() - self._last_bridge_write
            if elapsed > 0.5:
                try:
                    pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, 0x0000)
                    pkt += struct.pack('<H', _crc16(pkt))
                    os.write(self._bridge_fd, pkt)
                    self._last_bridge_write = time.time()
                except OSError:
                    pass
        self.root.after(500, self._start_keepalive)

    # ═══════════════════════════════════════════════════════
    # 手部写操作
    # ═══════════════════════════════════════════════════════

    def _hand_write_joints(self, joint_deg: dict[str, float], speed: int | None = None,
                           torque: int | None = None):
        """写手关节 (Bridge 直写或 SDK)。"""
        if speed is None:
            speed = self._hand_speed_var.get()
        if torque is None:
            torque = self._hand_torque_var.get()

        if self._hand_mode == "bridge" and self._bridge_connected and self._bridge_fd is not None:
            self._bridge_write_joints(joint_deg, speed, torque)
        elif self._hand_mode == "ethercat" and self._hand_connected and self._ghand is not None:
            has_sdk, JointCommand, JointId, ProductType, CommType, GHand, CtrlMode = _get_ghand_sdk()
            if not has_sdk:
                return
            hand_map = _get_hand_joint_map()
            cmds = []
            for sim_name, hand_name in SIM_TO_HAND.items():
                jid = hand_map.get(hand_name)
                deg = joint_deg.get(sim_name)
                if jid is None or deg is None:
                    continue
                cmds.append(JointCommand(id=jid, angle=deg, speed=speed, torque=torque))
            if cmds:
                try:
                    self._ghand.move_joints(cmds)
                except Exception as e:
                    self._log(f"SDK 写失败: {e}")

    def _hand_write_torque(self, joint_torque: dict[str, int]):
        """写手关节力矩 (力矩模式)。Bridge: mode=0x0002; SDK: CtrlMode.TORQUE。

        joint_torque: {sim_name: torque_value}，torque 范围 -100~100。
        """
        if self._hand_mode == "bridge" and self._bridge_connected and self._bridge_fd is not None:
            self._bridge_write_torque(joint_torque)
        elif self._hand_mode == "ethercat" and self._hand_connected and self._ghand is not None:
            has_sdk, JointCommand, JointId, _, _, _, CtrlMode = _get_ghand_sdk()
            if not has_sdk:
                return
            hand_map = _get_hand_joint_map()
            cmds = []
            for sim_name, tq in joint_torque.items():
                hand_name = SIM_TO_HAND.get(sim_name)
                jid = hand_map.get(hand_name)
                if jid is None:
                    continue
                cmds.append(JointCommand(id=jid, angle=0.0, speed=0, torque=tq))
            if cmds:
                try:
                    self._ghand.move_joints(cmds, mode=CtrlMode.TORQUE)
                except Exception as e:
                    self._log(f"SDK 力矩写失败: {e}")

    def _bridge_write_torque(self, joint_torque: dict[str, int]):
        """Bridge 模式: 切力矩模式 → 写力矩值。"""
        self._last_bridge_write = time.time()
        try:
            # 切换到 TORQUE 模式 (0x0002)
            pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, 0x0002)
            pkt += struct.pack('<H', _crc16(pkt))
            os.write(self._bridge_fd, pkt)

            num_regs = 26
            reg_data = [0] * num_regs
            for sim_name, tq in joint_torque.items():
                hand_name = SIM_TO_HAND.get(sim_name)
                if hand_name is None:
                    continue
                reg_addr = _G5_REG_MAP.get(hand_name)
                if reg_addr is None:
                    continue
                offset = reg_addr - JOINT_REG_START
                reg_data[offset] = 0                         # 力矩模式角度=0
                reg_data[offset + 1] = int(tq) & 0xFFFF       # 力矩值

            bc = num_regs * 2
            header = struct.pack('>BBHHB', GHAND_SLAVE_ID, 0x10,
                                 JOINT_REG_START, num_regs, bc)
            body = b''.join(struct.pack('>H', r & 0xFFFF) for r in reg_data)
            frame = header + body + struct.pack('<H', _crc16(header + body))
            os.write(self._bridge_fd, frame)
        except OSError as e:
            self._log(f"Bridge 力矩写失败: {e}")

    def _bridge_write_joints(self, joint_deg: dict[str, float], speed: int, torque: int):
        """Bridge 模式: 全量写 26 寄存器 → 发 mode。"""
        self._last_bridge_write = time.time()
        try:
            num_regs = 26
            reg_data = [0] * num_regs
            sp_tq = ((speed & 0xFF) << 8) | (torque & 0xFF)

            for sim_name, deg in joint_deg.items():
                hand_name = SIM_TO_HAND.get(sim_name)
                if hand_name is None:
                    continue
                reg_addr = _G5_REG_MAP.get(hand_name)
                if reg_addr is None:
                    continue
                offset = reg_addr - JOINT_REG_START
                angle_raw = int(deg * 10)
                reg_data[offset] = angle_raw & 0xFFFF
                reg_data[offset + 1] = sp_tq
                self._last_sent[hand_name] = float(deg)

            # 关节数据
            bc = num_regs * 2
            header = struct.pack('>BBHHB', GHAND_SLAVE_ID, 0x10,
                                 JOINT_REG_START, num_regs, bc)
            body = b''.join(struct.pack('>H', r & 0xFFFF) for r in reg_data)
            frame = header + body + struct.pack('<H', _crc16(header + body))
            os.write(self._bridge_fd, frame)

            # 等 relay flush
            time.sleep(0.005)

            # mode
            pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, 0x0000)
            pkt += struct.pack('<H', _crc16(pkt))
            os.write(self._bridge_fd, pkt)
        except OSError as e:
            self._log(f"Bridge 写失败: {e}")

    def _hand_open(self):
        """张开手 (连接时拇指不受控)。"""
        if self._hand_connected:
            self._hand_write_joints(HAND_OPEN_NO_THUMB_DEG)
            self._log("手 → 张开 (拇指保持)")
        else:
            self._hand_write_joints(HAND_OPEN_DEG)
            self._log("手 → 张开")

    def _hand_preset(self):
        """手到预设位 (连接时: 拇指不控, 食指伸直, 中/环/小指握紧)。"""
        if self._hand_connected:
            preset = {
                "index_pip": 0.0, "index_mcp": 0.0, "ff_mcp_aa": 0.0,
                **HAND_CLENCH_GRIP_DEG,
            }
            self._hand_write_joints(preset)
            self._log("手 → 预设位 (食指伸直, 3指握紧, 拇指保持)")
        else:
            self._hand_write_joints(self._hand_preset_deg)
            self._log("手 → 预设位")

    # ═══════════════════════════════════════════════════════
    # 机械臂控制
    # ═══════════════════════════════════════════════════════

    def _init_targets_from_real(self):
        """从真机位置文件初始化 targets。"""
        REAL_FILE = "/tmp/arm_real_targets.json"
        try:
            if os.path.exists(REAL_FILE) and time.time() - os.path.getmtime(REAL_FILE) < 5.0:
                data = json.loads(open(REAL_FILE).read())
                joints = data.get("joints", [])
                names = data.get("names", [])
                if len(joints) >= 7:
                    for i, name in enumerate(names):
                        if i < len(joints) and name in self.targets:
                            self.targets[name] = float(joints[i])
                    self._log(f"已从真机同步 {len(names)} 个臂关节")
                    return
        except Exception:
            pass
        self._log("⚠ 无法读取真机位置，targets 初始化为 0")

    def _get_dof_map(self) -> dict[str, int]:
        """获取 dof_name_map，若 control.json 中为空则自动构建默认映射。

        control.json 由 arm_direct_publisher 与本脚本共享。
        首次启动时两方都可能未初始化此映射，因此这里用 ARM_JOINT_NAMES
        按顺序构建 {joint_1: 0, joint_2: 1, ..., joint_7: 6}。
        """
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})
        if not dof_map:
            dof_map = {name: i for i, name in enumerate(ARM_JOINT_NAMES)}
            ctrl["dof_name_map"] = dof_map
            write_ctrl(ctrl)
            self._log(f"⚙ dof_name_map 自动构建: {dof_map}")
        return dof_map

    def _write_arm_target(self, pose: dict[str, float], speed: float):
        """写机械臂目标到 control.json。"""
        dof_map = self._get_dof_map()
        if not dof_map:
            return False

        ctrl = read_ctrl()
        jt = {}
        for name, rad in pose.items():
            if name in dof_map:
                jt[str(dof_map[name])] = rad

        ctrl["mode"] = "manual"
        ctrl["joint_targets_by_index"] = jt
        ctrl["dof_name_map"] = dof_map
        ctrl["ros2_vel_limit_arm"] = speed
        ctrl["arm_real_speed"] = speed
        write_ctrl(ctrl)
        return True

    def _move_arm_smooth(self, target_pose: dict[str, float],
                         duration: float = 2.0, label: str = "",
                         slow: bool = False) -> bool:
        """平滑移动机械臂到目标位姿。返回 True=完成, False=被中断。"""
        self._log(f"臂 → {label or '目标'} ({duration:.1f}s)")

        dof_map = self._get_dof_map()
        if not dof_map:
            self._log("⚠ dof_name_map 为空，无法移动臂")
            time.sleep(duration)
            return True

        start_pose = {name: self.targets.get(name, 0.0) for name in target_pose}
        steps = max(int(duration / 0.15), 1)
        vel = 0.02 if slow else self._arm_speed

        for i in range(steps):
            if self._move_abort:
                self._log(f"臂移动中断 ({label})")
                return False

            t = (i + 1) / steps
            t_smooth = t * t * (3 - 2 * t)  # ease-in-out

            jt = {}
            interp = {}
            for name, rad in target_pose.items():
                if name in dof_map:
                    cur = start_pose[name] + (rad - start_pose[name]) * t_smooth
                    jt[str(dof_map[name])] = cur
                    interp[name] = cur

            ctrl = read_ctrl()
            ctrl["mode"] = "manual"
            ctrl["joint_targets_by_index"] = jt
            ctrl["dof_name_map"] = dof_map
            ctrl["ros2_vel_limit_arm"] = vel
            ctrl["arm_real_speed"] = vel
            write_ctrl(ctrl)

            for name, rad in interp.items():
                self.targets[name] = rad

            time.sleep(0.15)

            # 保活手
            if i % 10 == 0 and self._bridge_connected:
                if self._demo_frozen:
                    pass  # 冻结时不动手
                elif self._demo_paused:
                    self._hand_open()
                elif self._state in (_DemoState.HOLDING, _DemoState.FINGER_PRESS,
                                     _DemoState.FINGER_RELEASE):
                    pass  # 手指按压/保持/回位时不写手
                else:
                    self._hand_write_joints(self._hand_preset_deg)

        return True

    # ═══════════════════════════════════════════════════════
    # 手指力反馈按压
    # ═══════════════════════════════════════════════════════

    def _extract_force_z(self, tactile_data) -> float:
        """从中指 distributed_force 提取有效 |z|: 跳过指尖坏 taxel + 过滤 >20N 假值。"""
        if not tactile_data:
            return 0.0
        mf = tactile_data.get(2)  # TactileSensorId.MF
        if not mf or not mf.distributed_force:
            return 0.0
        df = mf.distributed_force
        best = 0.0
        skip = self._force_skip_taxels * 3  # 每 taxel 3 个值 (x,y,z)
        for i in range(2 + skip, len(df), 3):
            az = abs(df[i])
            if az > 20.0:       # 假高值 (SDO 污染), 跳过
                continue
            if az > best:
                best = az
        return best

    def _finger_press_with_force(self, btn_idx: int, force_threshold: float) -> dict[str, float]:
        """中指固定力矩按压: MCP 位置预塑形 → PIP 固定力矩 + 触觉力监控。

        力矩大小由 self._finger_press_torque 控制, 觉得小就调大。
        返回 {"press_torque": int, "mcp_deg": float}。
        """
        if not self._hand_connected or self._ghand is None:
            self._log("⚠ 手未连接，跳过按压")
            return {"press_torque": 0, "mcp_deg": self._finger_mcp_preset}

        has_sdk, JointCommand, JointId, _, _, _, CtrlMode = _get_ghand_sdk()
        if not has_sdk:
            return {"press_torque": 0, "mcp_deg": 0.0}

        mcp_preset = self._finger_mcp_preset
        press_torque = self._finger_press_torque
        mcp_hold = self._finger_mcp_hold_torque

        # ── 1. 位置模式预塑形: MCP → 预设, PIP → 0 ──
        self._log(f"中指按压 B{btn_idx+1}: 固定力矩={press_torque}% "
                  f"(MCP={mcp_preset:.0f}°, 触觉阈值={force_threshold:.2f}N)")
        try:
            cmds = [
                JointCommand(id=JointId.MF_MCP, angle=float(mcp_preset), speed=50, torque=100),
                JointCommand(id=JointId.MF_PIP, angle=float(self._finger_pip_preset), speed=50, torque=100),
            ]
            self._ghand.move_joints(cmds)
            self._log(f"MCP 预塑形完成: {mcp_preset:.0f}°")
        except Exception as e:
            self._log(f"MCP 预塑形失败: {e}")
            return {"press_torque": 0, "mcp_deg": 0.0}

        time.sleep(0.3)

        # ── 2. 力矩模式: 一笔写入固定力矩 ──
        if self._demo_stop:
            return {"press_torque": 0, "mcp_deg": mcp_preset}

        self._hand_write_torque({
            "middle_pip": press_torque,
            "middle_mcp": mcp_hold,
        })
        self._log(f"力矩写入: PIP={press_torque}%, MCP={mcp_hold}%")

        # 等 0.5s 稳定后读一下触觉力 (仅供参考)
        time.sleep(0.5)
        try:
            max_fz = self._extract_force_z(self._ghand.get_tactile_data())
            self._log(f"触觉力: z={max_fz:.2f}N (阈值={force_threshold:.2f}N)")
            self._force_var.set(f"B{btn_idx+1}: T={press_torque}% {max_fz:.2f}N")
        except Exception:
            pass

        return {"press_torque": press_torque, "mcp_deg": mcp_preset}

    def _finger_release(self):
        """中指 PIP + MCP 回位到伸直。"""
        if self._hand_connected and self._ghand is not None:
            has_sdk, JointCommand, JointId, _, _, _, _ = _get_ghand_sdk()
            if has_sdk:
                try:
                    cmds = [
                        JointCommand(id=JointId.MF_PIP, angle=0.0, speed=60, torque=100),
                        JointCommand(id=JointId.MF_MCP, angle=0.0, speed=60, torque=100),
                    ]
                    self._ghand.move_joints(cmds)
                    self._log("中指 PIP + MCP 回位 → 0°")
                    max_angle = max(self._finger_pip_max, self._finger_mcp_max)
                    wait_s = max_angle / 60.0 + 0.3
                    time.sleep(wait_s)
                    self._log(f"中指回位完成 (等待 {wait_s:.1f}s)")
                except Exception as e:
                    self._log(f"中指回位失败: {e}")
        else:
            # Bridge/离线模式: 直接写全手预设
            self._hand_write_joints(self._hand_preset_deg)

        self.root.after(0, lambda: self._force_var.set("---"))

    # ═══════════════════════════════════════════════════════
    # 演示流程
    # ═══════════════════════════════════════════════════════

    def _start_demo(self):
        """开始演示。"""
        if self._demo_running:
            self._log("演示已在运行中")
            return

        # 读取参数
        try:
            self._hold_time = float(self._hold_time_var.get())
        except ValueError:
            self._hold_time = 3.0

        # 捕获 Home = 当前机械臂位置
        self._home_pose = dict(self.targets)
        if all(abs(v) < 0.001 for v in self._home_pose.values()):
            self._log("⚠ 当前臂位置全为0，请先启动 arm_direct_publisher")
            return

        self._log(f"Home 已捕获: { {k: f'{math.degrees(v):.1f}°' for k, v in self._home_pose.items()} }")

        # 重新加载配置
        self._poses = load_demo_poses(str(CONFIG_FILE))
        self._intermediate = self._poses["intermediate"]
        self._pre_press = self._poses["pre_press"]
        self._force_thresholds = self._poses["force_thresholds"]

        # 同步力阈值到 GUI
        for i in range(6):
            if i + 1 < len(self._force_thresholds):
                self._force_threshold_vars[i].set(
                    f"{self._force_thresholds[i + 1]:.2f}")

        # 验证配置
        if all(abs(v) < 0.001 for v in self._intermediate.values()):
            self._log("⚠ 中间位全为0，请先配置 industrial_demo_poses.txt")
            return

        # 重置状态
        self._demo_running = True
        self._demo_paused = False
        self._demo_frozen = False
        self._demo_stop = False
        self._move_abort = False
        self._current_button = 0
        self._loop_count = 0
        self._pause_event.set()  # 不暂停
        self._freeze_event.set()
        self._freeze_btn.configure(text="⏸  当前位置暂停")

        self._set_buttons_enabled(False, True, True)
        self._update_indicators(-1)
        self._loop_var.set("0")
        self._button_var.set("---")
        self._hold_var.set("---")
        self._force_var.set("---")

        # 启动演示线程
        self._demo_thread = threading.Thread(target=self._demo_loop, daemon=True)
        self._demo_thread.start()

    def _toggle_pause(self):
        """暂停/恢复。"""
        if not self._demo_running:
            return
        if self._demo_paused:
            self._resume_demo()
        else:
            self._pause_demo()

    def _toggle_freeze(self):
        """当前位置暂停/继续 (不动臂、不动手)。"""
        if not self._demo_running:
            return
        if self._demo_frozen:
            self._demo_frozen = False
            self._move_abort = False
            self._freeze_event.set()
            self._freeze_btn.configure(text="⏸  当前位置暂停")
            self._log("▶ 当前位置继续")
        else:
            self._demo_frozen = True
            self._move_abort = True
            self._freeze_event.clear()
            self._freeze_btn.configure(text="▶  继续(原位)")
            self._log("⏸ 当前位置暂停 (臂/手保持原位)")

    def _pause_demo(self):
        """暂停演示: 回中间位 → 张开手。"""
        self._demo_paused = True
        self._move_abort = True
        self._pause_event.clear()  # 阻塞演示线程
        self._set_state(_DemoState.PAUSED)
        self._pause_btn.configure(text="▶  继续")
        self._log("⏸ 暂停 — 返回中间位")
        # 回到中间位
        self._move_abort = False
        self._move_arm_smooth(self._intermediate, duration=1.5, label="→中间位(暂停)")
        # 张开手
        self._hand_open()
        self._log("⏸ 演示已暂停")

    def _resume_demo(self):
        """恢复演示: 手张开 → 继续。"""
        self._log("▶ 恢复 — 手张开")
        self._hand_open()
        time.sleep(0.5)
        self._demo_paused = False
        self._move_abort = False
        self._pause_event.set()  # 释放阻塞
        self._pause_btn.configure(text="⏸  暂停")
        self._log("▶ 演示继续")

    def _stop_demo(self):
        """停止演示 → 中间位 → Home。"""
        if not self._demo_running:
            return
        self._demo_stop = True
        self._demo_paused = False
        self._demo_frozen = False
        self._move_abort = True
        self._pause_event.set()  # 释放阻塞让线程看到 _demo_stop
        self._freeze_event.set()
        self._set_buttons_enabled(True, False, False)
        self._log("■ 停止请求 — 返回中间位 → Home")
        self._set_state(_DemoState.STOPPING_INT)

    def _set_state(self, state: _DemoState):
        """线程安全地设置状态。"""
        with self._state_lock:
            self._state = state
        self.root.after(0, lambda: self._state_var.set(state.value))

    def _demo_loop(self):
        """演示主循环 (在后台线程运行)。"""
        try:
            # ── 1. Home ──
            self._set_state(_DemoState.HOMING)
            self._move_abort = False
            if not self._move_arm_smooth(self._home_pose, duration=2.0, label="Home"):
                return self._finish_demo()

            # ── 2. 中间位 ──
            self._set_state(_DemoState.TO_INTERMEDIATE)
            self._move_abort = False
            if not self._move_arm_smooth(self._intermediate, duration=2.0, label="中间位"):
                return self._finish_demo()

            # ── 3. 手张开 ──
            self._set_state(_DemoState.HAND_PRESET)
            self._hand_open()
            time.sleep(1.0)

            # ── 3.5 中间位抬升 J3 +5° 避障 ──
            if not self._demo_stop:
                lift_intermediate = dict(self.targets)
                lift_intermediate["joint_3"] = lift_intermediate.get("joint_3", 0.0) + math.radians(5.0)
                self._move_abort = False
                self._move_arm_smooth(lift_intermediate, duration=0.4,
                                      label="中间位 J3 +5°", slow=True)

            # ── 4. 主循环 ──
            while not self._demo_stop:
                for btn_idx in range(6):
                    if self._demo_stop:
                        break

                    self._current_button = btn_idx
                    pre_press = self._pre_press[btn_idx]

                    # 检查是否有有效数据
                    if all(abs(v) < 0.001 for v in pre_press.values()):
                        self._log(f"⚠ Pre-press {btn_idx+1} 全为0，跳过")
                        continue

                    # ── 检查暂停 ──
                    if not self._wait_if_paused():
                        return self._finish_demo()

                    # 预按压位 — 两段接近: 高位避障 → J3 最后沉降
                    self._set_state(_DemoState.TO_PRE_PRESS)
                    self._move_abort = False
                    self._button_var.set(f"预按 {btn_idx+1}")
                    self._update_indicators(btn_idx)

                    # Phase 1: 高位接近 (J3 +5° 避障)
                    approach_pose = dict(pre_press)
                    approach_pose["joint_3"] = pre_press.get("joint_3", 0.0) + math.radians(5.0)
                    if not self._move_arm_smooth(approach_pose, duration=1.3,
                                                  label=f"Pre-press {btn_idx+1} 接近"):
                        if self._demo_stop:
                            break
                        continue

                    if self._demo_stop:
                        break

                    # Phase 2: J3 沉降到预按压位
                    if not self._demo_stop:
                        settle_pose = dict(self.targets)
                        settle_pose["joint_3"] = pre_press["joint_3"]
                        self._move_abort = False
                        self._move_arm_smooth(settle_pose, duration=0.4,
                                              label=f"J3 settle", slow=True)

                    if self._demo_stop:
                        break

                    # ── 臂稳定等待 1.5s ──
                    if not self._demo_stop:
                        self._button_var.set(f"稳定 {btn_idx+1}")
                        time.sleep(1.5)

                    # ── 检查暂停 ──
                    if not self._wait_if_paused():
                        return self._finish_demo()

                    # 手已连接 → 中指力反馈按压；未连接 → 跳过
                    if self._hand_connected:
                        # 中指按压 (力反馈)
                        self._set_state(_DemoState.FINGER_PRESS)
                        self._button_var.set(f"指压 {btn_idx+1}")
                        self._update_indicators(btn_idx)
                        ft = self._force_thresholds[btn_idx + 1] if btn_idx + 1 < len(self._force_thresholds) else 1.0
                        self._finger_press_with_force(btn_idx, ft)

                        if self._demo_stop:
                            break

                        # ── 检查暂停 ──
                        if not self._wait_if_paused():
                            return self._finish_demo()
                    else:
                        self._log(f"⚠ 手未连接，跳过 B{btn_idx+1} 按压")

                    # 保持 3s
                    self._set_state(_DemoState.HOLDING)
                    self._update_indicators(btn_idx)
                    self._hold_remaining = self._hold_time
                    hold_elapsed = 0.0
                    while hold_elapsed < self._hold_time:
                        if self._demo_stop:
                            break
                        if self._demo_frozen:
                            self._freeze_event.wait()
                            if self._demo_stop:
                                break
                            hold_elapsed = 0.0
                            self._hold_remaining = self._hold_time
                        if self._demo_paused:
                            self._pause_event.wait()
                            if self._demo_stop:
                                break
                            hold_elapsed = 0.0
                            self._hold_remaining = self._hold_time
                        self._hold_remaining = self._hold_time - hold_elapsed
                        self.root.after(0, lambda r=self._hold_remaining:
                                        self._hold_var.set(f"{r:.1f}s"))
                        time.sleep(0.1)
                        hold_elapsed += 0.1
                    self._hold_var.set("---")

                    # ── 检查暂停 ──
                    if not self._wait_if_paused():
                        return self._finish_demo()

                    # ── 抬臂前先切回位置模式保持姿态 (关力矩,防空载弯曲) ──
                    if self._hand_connected:
                        self._hand_write_joints({
                            "middle_pip": self._finger_pip_preset,
                            "middle_mcp": self._finger_mcp_preset,
                        })

                    # ── 抬升 J3 +10° 避障 (在当前位置) ──
                    if not self._demo_stop:
                        lift_pose = dict(self.targets)
                        lift_pose["joint_3"] = lift_pose.get("joint_3", 0.0) + math.radians(10.0)
                        self._move_abort = False
                        self._move_arm_smooth(lift_pose, duration=1.0,
                                              label=f"Lift J3 +10°")
                        time.sleep(0.5)  # 等臂确实抬起

                    if self._hand_connected:
                        # 中指回位
                        self._set_state(_DemoState.FINGER_RELEASE)
                        self._button_var.set(f"回位 {btn_idx+1}")
                        self._update_indicators(btn_idx)
                        self._finger_release()

                # 完成一轮循环
                self._loop_count += 1
                self.root.after(0, lambda: self._loop_var.set(str(self._loop_count)))
                self._log(f"=== 第 {self._loop_count} 轮完成 ===")

            # ── 停止序列: 中间位 → Home ──
            return self._finish_demo()

        except Exception as e:
            self._log(f"❌ 演示异常: {type(e).__name__}: {e}")
            import traceback
            self._log(traceback.format_exc())
            return self._finish_demo()

    def _wait_if_paused(self) -> bool:
        """如果暂停/冻结则阻塞等待。返回 True 继续, False 停止。"""
        if self._demo_frozen:
            self._freeze_event.wait()
        if self._demo_paused:
            self._pause_event.wait()
        return not self._demo_stop

    def _finish_demo(self):
        """结束演示: 前往中间位 (张开手) → Home。"""
        # 确保停止序列总是执行（不依赖 _demo_stop 标志）
        # 先到中间位
        self._move_abort = False
        self._set_state(_DemoState.STOPPING_INT)
        self.root.after(0, lambda: self._button_var.set("返回中间位"))
        self.root.after(0, lambda: self._update_indicators(-1))
        self._move_arm_smooth(self._intermediate, duration=2.0, label="→中间位")

        # 中指先回位, 再全手张开 (拇指保持)
        self._finger_release()
        self._hand_open()

        # 再回Home
        self._move_abort = False
        self._set_state(_DemoState.STOPPING_HOME)
        self.root.after(0, lambda: self._button_var.set("返回Home"))
        self._move_arm_smooth(self._home_pose, duration=2.0, label="→Home")

        self._set_state(_DemoState.FINISHED)

        # 切回 manual 模式 (保留 dof_name_map)
        ctrl = read_ctrl()
        ctrl["mode"] = "manual"
        write_ctrl(ctrl)

        self._demo_running = False
        self._demo_paused = False
        self._demo_frozen = False
        self._freeze_event.set()
        self.root.after(0, lambda: self._freeze_btn.configure(text="⏸  当前位置暂停"))
        self.root.after(0, lambda: self._button_var.set("---"))
        self.root.after(0, lambda: self._hold_var.set("---"))
        self.root.after(0, lambda: self._force_var.set("---"))
        self.root.after(0, lambda: self._update_indicators(-1))
        self._set_buttons_enabled(True, False, False)
        self.root.after(0, lambda: self._pause_btn.configure(text="⏸  暂停"))
        self._log("演示结束")

    # ═══════════════════════════════════════════════════════
    # 杂项
    # ═══════════════════════════════════════════════════════

    def _on_mode_change(self):
        """切换通讯模式 (bridge ↔ ethercat)。"""
        new_mode = self._mode_var.get()
        if new_mode == self._hand_mode:
            return
        self._log(f"切换通讯模式: {self._hand_mode} → {new_mode}")
        self._hand_mode = new_mode
        self._reconnect_hand()

    def _on_tactile_sub(self, device_data):
        """Subscribe 回调: 缓存触觉数据 + 实时 GUI + 终端状态监控。"""
        with self._tactile_lock:
            self._tactile_cache = device_data.tactile
        # 实时更新中指力值到 GUI
        if device_data.tactile:
            fz = self._extract_force_z(device_data.tactile)
            self._force_var.set(f"中指: {fz:.2f}N")
        # 监控手部状态 → 终端打印 (仅变化时)
        hand = device_data.hand
        key = (hand.state, hand.error)
        if key != getattr(self, '_last_hand_key', None):
            self._last_hand_key = key
            state_names = {0: "停止", 1: "运行中", 2: "异常运行", 3: "保护停止"}
            sn = state_names.get(hand.state, f"未知({hand.state})")
            if hand.state in (2, 3) or hand.error != 0:
                error_names = {
                    1: "电机硬件过流", 2: "电机软件过流", 3: "电机总线过流",
                    4: "电机缺相", 5: "电机堵转", 6: "驱动过温", 7: "电机通讯错误",
                    11: "关节冲突", 12: "指尖冲突",
                    21: "低温", 22: "高温", 23: "低电压", 24: "高电压",
                    31: "触觉错误", 101: "参数错误", 102: "超时",
                }
                en = error_names.get(hand.error, f"未知({hand.error})")
                print(f"[手部] {sn}, 错误: {en}, 温度={hand.temperature}°C")

    def _clear_fault_and_reconnect(self):
        """解除灵巧手故障保护，重新初始化并重连。"""
        if not self._ghand or not self._hand_connected:
            self._log("⚠ 手未连接，无法解除保护")
            return

        self._log("🔧 正在解除故障保护...")
        try:
            # 1. 清除故障
            if self._ghand.fault_clearance():
                self._log("✅ 故障已清除")
            else:
                self._log("⚠ 故障清除返回失败，继续尝试")

            # 2. 关节重新初始化
            time.sleep(0.3)
            if self._ghand.joint_init():
                self._log("✅ 关节初始化完成")
            else:
                self._log("⚠ 关节初始化返回失败")

            # 3. 重新连接
            self._log("🔄 重新连接手...")
            self._reconnect_hand()

        except Exception as e:
            self._log(f"❌ 解除保护失败: {e}")

    def _reconnect_hand(self):
        """重连手。"""
        # 断开旧连接
        self._bridge_drain_running = False
        self._tactile_sub_id = None
        with self._tactile_lock:
            self._tactile_cache = None
        if self._bridge_fd is not None:
            try:
                os.close(self._bridge_fd)
            except Exception:
                pass
            self._bridge_fd = None
        self._bridge_connected = False
        if self._ghand:
            try:
                self._ghand.close()
            except Exception:
                pass
            self._ghand = None
        self._hand_connected = False

        time.sleep(0.3)

        if self._hand_mode == "bridge":
            self._hand_status_var.set("连接中(bridge)...")
            self._auto_connect_bridge()
        elif self._hand_mode == "ethercat":
            self._connect_ethercat()

    def _connect_ethercat(self):
        """EtherCAT 模式连接 GHand5。"""
        has_sdk, JointCommand, JointId, ProductType, CommType, GHand, CtrlMode = _get_ghand_sdk()
        if not has_sdk:
            self._hand_status_var.set("SDK未安装")
            self._log("GHand SDK 未安装，无法使用 EtherCAT")
            return
        try:
            self._ghand = GHand(ProductType.G5, CommType.ETHERCAT)
            if self._ghand.open("auto"):  # 自动搜索 EtherCAT 适配器
                self._hand_connected = True
                self._hand_status_var.set("已连接(EtherCAT)")
                self._log("EtherCAT 连接成功")

                # 检查手部状态 → 终端打印
                try:
                    info = self._ghand.get_hand_info()
                    state_names = {0: "停止", 1: "运行中", 2: "异常运行", 3: "保护停止"}
                    sn = state_names.get(info.state, f"未知({info.state})")
                    print(f"[手部] 状态={sn}, 错误码={info.error}, 温度={info.temperature}°C")
                    if info.error != 0:
                        error_names = {
                            1: "电机硬件过流", 2: "电机软件过流", 3: "电机总线过流",
                            4: "电机缺相", 5: "电机堵转", 6: "驱动过温", 7: "电机通讯错误",
                            11: "关节冲突", 12: "指尖冲突",
                            21: "低温", 22: "高温", 23: "低电压", 24: "高电压",
                            31: "触觉错误", 101: "参数错误", 102: "超时",
                        }
                        en = error_names.get(info.error, f"未知")
                        print(f"[手部] ⚠ 错误: {en} (code={info.error})")
                except Exception as e:
                    print(f"[手部] 读取状态失败: {e}")

                # 启用触觉传感器
                if self._ghand.tactile_open():
                    self._log("触觉传感器已启用")
                    # 启动后台订阅以持续接收触觉数据
                    try:
                        self._tactile_sub_id = self._ghand.subscribe(self._on_tactile_sub)
                        self._log("触觉数据订阅已启动")
                    except Exception as e:
                        self._log(f"触觉订阅失败: {e}")
                else:
                    self._log("⚠ 触觉传感器启用失败 (可能无触觉硬件)")
            else:
                self._hand_status_var.set("EtherCAT失败")
                self._log("EtherCAT 打开失败")
        except Exception as e:
            self._hand_status_var.set("EtherCAT异常")
            self._log(f"EtherCAT 连接异常: {e}")


def main():
    root = tk.Tk()
    app = IndustrialDemoGUI(root)

    def on_close():
        app._demo_stop = True
        app._demo_running = False
        app._bridge_drain_running = False
        if app._bridge_fd is not None:
            try:
                os.close(app._bridge_fd)
            except Exception:
                pass
        if app._ghand and app._hand_connected:
            try:
                app._ghand.close()
            except Exception:
                pass
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
