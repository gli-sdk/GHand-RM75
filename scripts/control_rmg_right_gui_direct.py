#!/usr/bin/env python3
"""Tkinter 控制面板 —— 滑块直驱 SDK + 仿真（双通道并行）。

架构：滑块拖动 → 同时执行两件事：
  1. 写 JSON → 仿真读取并运动（含速度限制）
  2. 调 SDK move_joints → 实机直接运动

不再依赖 poll 读仿真状态转发给实机。
"""

from __future__ import annotations

import json
import logging
import math
import os
import struct
import sys
import threading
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

# ── 自适应抓取 SDK 路径 ──
_ADAPTIVE_GRASP_SRC = str(Path.home() / "GHand-Python-SDK/src/adaptive-grasp/src")
if os.path.isdir(_ADAPTIVE_GRASP_SRC) and _ADAPTIVE_GRASP_SRC not in sys.path:
    sys.path.insert(0, _ADAPTIVE_GRASP_SRC)

CONTROL_FILE = Path("/tmp/rmg_control.json")
OBJ_CTRL_FILE = Path("/tmp/rmg_object_ctrl.json")
OBJ_STATE_FILE = Path("/tmp/rmg_object_state.json")
RECORD_FILE = PKG_ROOT / "config/rmg_recording.json"
CONFIG_FILE  = PKG_ROOT / "config/pick_place_poses.yaml"
URDF_FILE    = PKG_ROOT / "urdf/RMGhand.urdf"

# ── Bridge 模式直写参数 ─────────────────────────────────
BRIDGE_PTY_PATH = "/tmp/ghand_tty_right"
GHAND_SLAVE_ID = 0x32
MODE_REGISTER  = 0x0010

# ── 调试开关：True=仅仿真(无实手), False=正常模式 ─────
SIM_ONLY = False  # ★ 接上手后改回 False
JOINT_REG_START = 0x0011

# ── CRC16 Modbus ────────────────────────────────────────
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

# ── 手关节映射 ──────────────────────────────────────────
GRIP_CURL_JOINTS = [
    "thumb_mcp", "thumb_tmc_fe",
    "index_pip", "index_mcp",
    "middle_pip", "middle_mcp",
    "ring_pip", "ring_mcp",
    "little_pip", "little_mcp",
]

HAND_JOINT_MAP: dict[str, JointId] = {}
if HAS_GHAND_SDK:
    HAND_JOINT_MAP = {
        "thumb_mcp":    JointId.THUMB_MCP,
        "thumb_tmc_fe": JointId.THUMB_TMC_FE,
        "thumb_tmc_aa": JointId.THUMB_TMC_AA,
        "thumb_tmc_ps": JointId.THUMB_TMC_PS,
        "index_pip":    JointId.FF_PIP,
        "index_mcp":    JointId.FF_MCP,
        "ff_mcp_aa":    JointId.FF_MCP_AA,
        "middle_pip":   JointId.MF_PIP,
        "middle_mcp":   JointId.MF_MCP,
        "ring_pip":     JointId.RF_PIP,
        "ring_mcp":     JointId.RF_MCP,
        "little_pip":   JointId.LF_PIP,
        "little_mcp":   JointId.LF_MCP,
    }

# ── SDK 硬件限位 (度) ──────────────────────────────────
# 这些是灵巧手真实的硬件范围，比 URDF 窄。
# 手关节滑块必须限制在这个范围内，否则 SDK clamp 会导致手卡死。
HAND_HW_LIMITS_DEG: dict[str, tuple[float, float]] = {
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
HAND_HW_LIMITS_RAD: dict[str, tuple[float, float]] = {
    k: (math.radians(v[0]), math.radians(v[1]))
    for k, v in HAND_HW_LIMITS_DEG.items()
}

# ── RM75-B 机械臂硬件限位 (度) ─────────────────────────
ARM_HW_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "joint_1": (-178.0, 178.0),
    "joint_2": (-130.0, 130.0),
    "joint_3": (-178.0, 178.0),
    "joint_4": (-178.0, 178.0),
    "joint_5": (-178.0, 178.0),
    "joint_6": (-178.0, 178.0),
    "joint_7": (-178.0, 178.0),
}
ARM_HW_LIMITS_RAD: dict[str, tuple[float, float]] = {
    k: (math.radians(v[0]), math.radians(v[1]))
    for k, v in ARM_HW_LIMITS_DEG.items()
}

SIM_TO_HAND = {
    "index_pip": "index_pip", "index_mcp": "index_mcp",
    "middle_pip": "middle_pip", "middle_mcp": "middle_mcp",
    "ring_pip": "ring_pip", "ring_mcp": "ring_mcp",
    "little_pip": "little_pip", "little_mcp": "little_mcp",
    "thumb_mcp": "thumb_mcp", "thumb_tmc_fe": "thumb_tmc_fe",
    "thumb_tmc_aa": "thumb_tmc_aa", "thumb_tmc_ps": "thumb_tmc_ps",
    "ff_mcp_aa": "ff_mcp_aa",
}

# G5 关节 → 控制寄存器地址（每关节 2 个寄存器：角度 + 速度扭矩）
_G5_REG_MAP: dict[str, int] = {}
if HAS_GHAND_SDK:
    _G5_REG_MAP = {
        "thumb_mcp":    0x0011,
        "thumb_tmc_fe": 0x0013,
        "thumb_tmc_aa": 0x0015,
        "thumb_tmc_ps": 0x0017,
        "index_pip":    0x0019,
        "index_mcp":    0x001B,
        "ff_mcp_aa":    0x001D,
        "middle_pip":   0x001F,
        "middle_mcp":   0x0021,
        "ring_pip":     0x0023,
        "ring_mcp":     0x0025,
        "little_pip":   0x0027,
        "little_mcp":   0x0029,
    }


def load_joint_limits(urdf_path: Path) -> dict[str, tuple[float, float]]:
    root = ET.parse(urdf_path).getroot()
    limits = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        limit = joint.find("limit")
        if limit is None or name is None:
            continue
        limits[name] = (
            float(limit.get("lower", "-3.14159265")),
            float(limit.get("upper", "3.14159265")),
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


# ═══════════════════════════════════════════════════════════
class DirectControlGUI:
    """滑块直驱：同时发仿真 JSON + 实机 SDK。"""

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("RM75-B + GHand5 RIGHT 直驱控制")
        self.limits     = load_joint_limits(URDF_FILE)
        self.config     = yaml.safe_load(CONFIG_FILE.read_text(encoding="utf-8"))
        self.arm_names  = self.config["arm_joints"]
        self.hand_names = self.config["hand_active_joints"]

        self.sliders:     dict[str, tk.Scale] = {}
        self.slider_vars: dict[str, tk.DoubleVar] = {}
        self.targets:     dict[str, float] = {}       # rad, 所有关节
        self._dragging:   set = set()
        self._grip_updating = False
        self._programmatic  = False
        self._last_grip     = 0.0
        self._slider_base: dict[str, float] = {}

        # 模式
        self.hw_mode = "bridge"       # "direct"=SDK直驱 | "bridge"=ROS2桥接
        self._ctrl_lock = threading.Lock()
        self.arm_sync_enabled = False  # 机械臂真机同步（默认关，需手动勾选）
        self.grasp_force_enabled = True  # 抓握力控模式

        # ── Pick & Place 状态机 ──
        self._ag_armed = False
        self._ag_triggered = False
        self._ag_running = False
        self._ag_stable_count = 0
        self._ag_cooldown_until = 0.0
        # 目标位姿 (rad)：抓取位1/2, 放置位1/2
        self._ag_grasp1: dict[str, float] = {}
        self._ag_place1: dict[str, float] = {}
        self._ag_grasp2: dict[str, float] = {}
        self._ag_place2: dict[str, float] = {}
        self._ag_home: dict[str, float] = {}
        self._ag_active_grasp: dict[str, float] = {}  # 当前抓取位（1或2）
        self._pp_stop = False          # Pick & Place 紧急停止标志
        self._dof_name_map: dict = {}  # 缓存 dof_name_map，防止被意外清空

        # arm poses (from pick_place_poses.yaml)
        self._arm_home = {
            "joint_1": -0.162316, "joint_2": -0.043633, "joint_3": -2.823943,
            "joint_4": 0.951204, "joint_5": -1.986185, "joint_6": -0.129154, "joint_7": 2.921681,
        }

        # 仿真速度限制 (rad/step)
        self.sim_vel_arm  = 0.10
        self.sim_vel_hand = 0.08

        # 实机机械臂速度 (0.0~1.0，Jointpos.speed)
        self.real_arm_speed = 0.5

        # SDK 发送参数
        self.hand_speed_percent  = 100
        self.hand_torque_percent = 100

        # GHand (仅 direct 模式)
        self._ghand: GHand | None = None
        self._hand_connected = False
        self._last_sent: dict[str, float] = {}
        self._send_timer: int | None = None
        self._pending_send  = False
        self._send_interval = 15  # ms — faster response for slider drags

        # ── Bridge 直写状态 ──
        self._bridge_fd: int | None = None
        self._bridge_connected = False
        self._last_bridge_write = 0.0    # 上次写入时间，用于保活
        self._bridge_write_count = 0     # 写入计数
        self._bridge_debug_interval = 5.0  # 每 5 秒打印一次写入统计
        self._bridge_drain_thread: threading.Thread | None = None
        self._bridge_drain_running = False

        self._build_ui()
        if not SIM_ONLY:
            if self.hw_mode == "direct":
                self._auto_connect_hand()
            else:
                self._auto_connect_bridge()
            self._start_keepalive()
        else:
            self._hand_status_var.set("仿真模式(无手)")
            print("[SIM_ONLY] 跳过手部连接，仅仿真模式")
        self._sync_from_sim()
        self._poll_sim_feedback()

    # ── Bridge 直写连接 ──────────────────────────────────

    def _auto_connect_bridge(self, retry: int = 0):
        """Bridge 模式：直接打开 /tmp/ghand_tty_right PTY 进行 Modbus 写。
        若重试 3 次后 PTY 仍不存在，自动回退到 SDK 直驱模式。"""
        max_retry = 3
        try:
            if not os.path.exists(BRIDGE_PTY_PATH):
                if retry < max_retry:
                    self._hand_status_var.set(f"等待relay...({retry+1}/{max_retry})")
                    print(f"[BRIDGE] {BRIDGE_PTY_PATH} 不存在，{2*(retry+1)}s 后重试")
                    self.root.after(2000, lambda: self._auto_connect_bridge(retry + 1))
                    return
                # 超过重试次数，自动切到 SDK 直驱
                print("[BRIDGE] PTY 多次不可用 → 自动切换到 SDK 直驱模式")
                self.hw_mode = "direct"
                self.mode_var.set("direct")
                self._hand_status_var.set("切换到直驱...")
                self._auto_connect_hand()
                return
            self._bridge_fd = os.open(BRIDGE_PTY_PATH, os.O_RDWR | os.O_NONBLOCK)
            # 将 PTY slave 设为 raw 模式，禁用行缓冲/echo/流控，
            # 否则 binary Modbus ACK 帧会被 terminal discipline 阻塞
            import termios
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
            self._hand_status_var.set("已连接(bridge-fast)")
            print("[BRIDGE] 直写 PTY 连接成功")
            # 启动 PTY 排空线程，防止 ACK 堆积导致 relay 死锁
            self._bridge_drain_running = True
            self._bridge_drain_thread = threading.Thread(target=self._bridge_drain_pty, daemon=True)
            self._bridge_drain_thread.start()
            # Bridge 唤醒：发全部关节到 30°，触发 STOPPED → RUNNING
            self.root.after(500, self._bridge_wake)
        except Exception as e:
            print(f"[BRIDGE] PTY 打开失败: {e}")
            self._bridge_connected = False
            self._hand_status_var.set("bridge连接失败")
            self._auto_connect_hand()

    def _bridge_wake(self):
        """Bridge 模式唤醒：模拟 SDK 流程 STOP → 非零激活 → 张开。"""
        if not self._bridge_connected or self._bridge_fd is None:
            return
        try:
            fd = self._bridge_fd

            def _send_06(addr, val):
                pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, addr, val)
                pkt += struct.pack('<H', _crc16(pkt))
                os.write(fd, pkt)

            def _send_10(addr, num, regs):
                body = b''.join(struct.pack('>H', r & 0xFFFF) for r in regs)
                hdr = struct.pack('>BBHHB', GHAND_SLAVE_ID, 0x10, addr, num, num * 2)
                os.write(fd, hdr + body + struct.pack('<H', _crc16(hdr + body)))

            # 1) STOP (mode=4，对应 SDK 的 ghand.stop())
            _send_06(MODE_REGISTER, 0x0004)
            time.sleep(0.2)

            # 2) POSITION (mode=0)
            _send_06(MODE_REGISTER, 0x0000)
            time.sleep(0.1)

            # 3) 非零角度唤醒 (STOPPED→RUNNING)
            num_regs = 26
            regs = [0] * num_regs
            for sim_name, hand_name in SIM_TO_HAND.items():
                reg = _G5_REG_MAP.get(hand_name)
                if reg is None:
                    continue
                deg = self._GRASP_WAKE_DEG.get(sim_name, 15.0)
                off = reg - JOINT_REG_START
                regs[off] = int(deg * 10)
                regs[off + 1] = 0x6464
            _send_10(JOINT_REG_START, num_regs, regs)
            print("[BRIDGE] STOP → POSITION → 唤醒角度 已发送")
            time.sleep(0.5)

            # 4) 张开手姿态
            regs = [0] * num_regs
            for sim_name, hand_name in SIM_TO_HAND.items():
                reg = _G5_REG_MAP.get(hand_name)
                if reg is None:
                    continue
                deg = self._GRASP_OPEN_JOINTS_DEG.get(sim_name, 10.0)
                rad = math.radians(deg)
                off = reg - JOINT_REG_START
                regs[off] = int(deg * 10)
                regs[off + 1] = 0x6464
                self.targets[sim_name] = rad
                self._slider_base[sim_name] = rad
                if sim_name in self.slider_vars:
                    self._programmatic = True
                    self.slider_vars[sim_name].set(rad)
                    self._programmatic = False
                self._last_sent[hand_name] = deg
            _send_10(JOINT_REG_START, num_regs, regs)
            print("[BRIDGE] 手已张开")
        except OSError as e:
            print(f"[BRIDGE] 唤醒失败: {e}")

    def _bridge_drain_pty(self):
        """后台线程：持续排空 PTY 读缓冲区，防止 relay 的 ACK 帧堆积导致死锁。"""
        import select as _sel
        while self._bridge_drain_running and self._bridge_fd is not None:
            try:
                # 短超时确保快速排空（GUI 批量写入时 ACK 会瞬时涌入）
                ready, _, _ = _sel.select([self._bridge_fd], [], [], 0.05)
                if ready:
                    # 循环排空直到缓冲区干净
                    while True:
                        try:
                            data = os.read(self._bridge_fd, 4096)
                            if not data:
                                break
                        except BlockingIOError:
                            break
            except OSError as e:
                if e.errno == 5:  # EIO，PTY 断开
                    time.sleep(0.3)
                else:
                    time.sleep(0.05)
            except Exception:
                time.sleep(0.5)

    def _bridge_write_all_joints(self, force: bool = False):
        """Bridge 模式写手关节。force=True 全量写（保活），force=False 只写变化的关节（滑块）。"""
        if self._ag_running and not force:  # force=True 时无视 _ag_running
            return
        if not self._bridge_connected or self._bridge_fd is None:
            return
        speed_pct = self.hand_speed_percent
        torque_pct = self.hand_torque_percent
        # 收集要写的关节（force 模式写全部，否则只写变化 > 0.1° 的）
        to_write: list[tuple[str, str, float, float]] = []
        for sim_name, hand_name in SIM_TO_HAND.items():
            rad = self.targets.get(sim_name, 0.0)
            if sim_name in HAND_HW_LIMITS_RAD:
                lo, hi = HAND_HW_LIMITS_RAD[sim_name]
                rad = max(lo, min(hi, rad))
            deg = round(rad * 180.0 / math.pi, 2)
            last = self._last_sent.get(hand_name)
            if force or last is None or abs(deg - last) > 0.1:
                to_write.append((sim_name, hand_name, rad, deg))
        if not to_write:
            return
        self._last_bridge_write = time.time()
        self._bridge_write_count += 1
        if self._bridge_write_count % 200 == 1 or self._bridge_write_count <= 3:
            print(f"[BRIDGE] 写 #{self._bridge_write_count} | force={force} | "
                  f"{len(to_write)} 关节: {[j[1] for j in to_write[:4]]}...")
        try:
            # ★ 先写关节数据，最后写 mode=POSITION 触发运动
            #    顺序很重要：mode 先到 → 手锁存旧关节值 → 后续关节写被忽略
            first = True
            for sim_name, hand_name, rad, deg in to_write:
                self._last_sent[hand_name] = deg
                angle_raw = int(deg * 10)
                reg0 = angle_raw & 0xFFFF
                reg1 = ((speed_pct & 0xFF) << 8) | (torque_pct & 0xFF)
                reg_addr = _G5_REG_MAP.get(hand_name)
                if reg_addr is None:
                    continue
                # FC 0x10 写 1 个关节（2 寄存器），relay 直接发，不拆分
                body = struct.pack('>HH', reg0, reg1)
                header = struct.pack('>BBHHB', GHAND_SLAVE_ID, 0x10,
                                     reg_addr, 2, 4)
                frame = header + body
                frame += struct.pack('<H', _crc16(frame))
                os.write(self._bridge_fd, frame)
                first = False
            # ★ 关节全部就位后，最后写 mode 触发运动
            pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, 0x0010, 0x0000)
            pkt += struct.pack('<H', _crc16(pkt))
            os.write(self._bridge_fd, pkt)
        except OSError as e:
            if e.errno == 5:
                print(f"[BRIDGE] PTY 断开: {e}")
                self._bridge_connected = False
                self._hand_status_var.set("bridge断开")
            else:
                print(f"[BRIDGE] 写入错误: {e}")
        except Exception as e:
            print(f"[BRIDGE] 异常: {e}")

    # ── 保活定时器：每 250ms 重发，防止手超时进入 STOPPED ──

    def _start_keepalive(self):
        """保活：每 500ms 仅发 mode register（1 帧），不干扰滑块。"""
        # ★ 不挡 keepalive，否则手超时进 STOPPED 会忽略一切指令
        if self.hw_mode == "bridge" and self._bridge_connected and self._last_sent:
            elapsed = time.time() - self._last_bridge_write
            if elapsed > 0.5:
                try:
                    pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, 0x0010, 0x0000)
                    pkt += struct.pack('<H', _crc16(pkt))
                    os.write(self._bridge_fd, pkt)
                    self._last_bridge_write = time.time()
                except OSError:
                    pass
        self.root.after(500, self._start_keepalive)

    # ── GHand SDK (direct 模式) ──────────────────────────

    def _auto_connect_hand(self):
        if not HAS_GHAND_SDK:
            self._hand_status_var.set("SDK未安装")
            return
        if self.hw_mode == "bridge":
            ports = ["/tmp/ghand_tty_right"]  # 虚拟串口 → ROS2 中继
        else:
            ports = ["auto", "/dev/ttyUSB0", "/dev/ttyUSB1"]
        for port in ports:
            try:
                self._ghand = GHand(ProductType.G5, CommType.RS485)
                if self._ghand.open(port):
                    self._hand_connected = True
                    tag = "bridge" if self.hw_mode == "bridge" else port
                    self._hand_status_var.set(f"已连接({tag})")
                    print(f"[HAND] 连接成功 ({tag})")
                    self._wake_hand()
                    return
            except Exception as e:
                print(f"[HAND] {port} 失败: {e}")
        self._hand_status_var.set("连接失败")

    def _wake_hand(self):
        if self._ghand is None or not self._hand_connected:
            return
        try:
            info = self._ghand.get_hand_info()
            if info.state.name != "STOPPED":
                print(f"[HAND] 手已在 {info.state.name}")
                return
            # 用张开手姿态唤醒
            wake = []
            for sim_name, hand_name in SIM_TO_HAND.items():
                jid = HAND_JOINT_MAP.get(hand_name)
                if jid is None:
                    continue
                deg = self._GRASP_OPEN_JOINTS_DEG.get(sim_name, 10.0)
                wake.append(JointCommand(id=jid, angle=deg, speed=100, torque=100))
            self._ghand.move_joints(wake)
            time.sleep(0.15)
            info = self._ghand.get_hand_info()
            if info.state.name == "RUNNING":
                print("[HAND] 唤醒成功 -> RUNNING")
            else:
                self._ghand.stop()
                time.sleep(0.1)
                self._ghand.move_joints(wake)
                time.sleep(0.15)
                info = self._ghand.get_hand_info()
                print(f"[HAND] 唤醒后: {info.state.name}")
            self._last_sent = {}
        except Exception as e:
            print(f"[HAND] 唤醒异常: {e}")

    # ── 发送到手 ──────────────────────────────────────────

    def _send_to_hand(self, force: bool = False):
        """发手关节到实机。bridge 走直写，direct 走 SDK。"""
        if self._ag_running and not force:  # force=True 时无视 _ag_running
            return
        if self.hw_mode == "bridge" and self._bridge_connected:
            self._bridge_write_all_joints(force=force)
            return
        if not self._hand_connected or self._ghand is None:
            return
        cmds = []
        changed = False
        for sim_name, hand_name in SIM_TO_HAND.items():
            jid = HAND_JOINT_MAP.get(hand_name)
            if jid is None:
                continue
            rad = self.targets.get(sim_name, 0.0)
            # 安全 clamp 到硬件限位
            if sim_name in HAND_HW_LIMITS_RAD:
                lo, hi = HAND_HW_LIMITS_RAD[sim_name]
                rad = max(lo, min(hi, rad))
            deg = round(rad * 180.0 / math.pi, 2)
            last = self._last_sent.get(hand_name)
            if last is None or abs(deg - last) > 0.1:
                changed = True
            self._last_sent[hand_name] = deg
            cmds.append(JointCommand(id=jid, angle=deg,
                        speed=self.hand_speed_percent,
                        torque=self.hand_torque_percent))
        if not changed or not cmds:
            return
        try:
            self._ghand.move_joints(cmds)
        except Exception as e:
            print(f"[HAND] ❌ 发送失败 (手已断连): {e}")
            self._hand_connected = False
            self._hand_status_var.set("发送失败")

    def _schedule_send(self):
        if not self._pending_send:
            self._pending_send = True
            self._send_timer = self.root.after(self._send_interval, self._do_send)

    def _do_send(self):
        self._pending_send = False
        self._send_to_hand()

    # ── 写仿真 JSON（arm + hand + 速度限制）──────────────

    def _write_ctrl(self, ctrl: dict):
        # 自动抓取线程和面板共用同一开关，回写旧数据时也必须遵守当前设置。
        with self._ctrl_lock:
            if not self.arm_sync_enabled:
                ctrl["ros2_vel_limit_arm"] = 0.0
            ctrl["arm_real_speed"] = min(self.real_arm_speed, ctrl.get("arm_real_speed", 1.0))
            write_ctrl(ctrl)

    def _publish_sim_targets(self):
        """把所有目标 + 速度限制 + 同步/力控写入 control.json。"""
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})

        # joint_targets_by_index
        jt = {}
        for name, rad in self.targets.items():
            if name in dof_map:
                jt[str(dof_map[name])] = rad
        ctrl["joint_targets_by_index"] = jt

        # 速度限制
        if self.arm_sync_enabled:
            ctrl["ros2_vel_limit_arm"]  = self.sim_vel_arm
            ctrl["ros2_vel_limit_hand"] = self.sim_vel_hand
        else:
            ctrl["ros2_vel_limit_arm"]  = 0.0
            ctrl["ros2_vel_limit_hand"] = 0.0

        ctrl["grasp_force"] = self.grasp_force_enabled
        ctrl["arm_real_speed"] = self.real_arm_speed
        ctrl["mode"] = "manual"
        self._write_ctrl(ctrl)

    # ── 滑块回调 ─────────────────────────────────────────

    def _on_slider(self, name: str):
        if self._programmatic or self._grip_updating:
            return
        val = self.slider_vars[name].get()
        self.targets[name] = val
        self._slider_base[name] = val
        self._programmatic = True
        self.grip_var.set(0.0)
        self.grip_label_var.set("0%")
        self._last_grip = 0.0
        self._programmatic = False
        self._publish_sim_targets()
        # 只有手关节才发 SDK
        if name in SIM_TO_HAND:
            self._schedule_send()

    def _on_grip_change(self, value: str):
        if self._programmatic:
            return
        grip = float(value)
        self.grip_label_var.set(f"{int(grip * 100)}%")
        if abs(self._last_grip) < 1e-6 and grip > 1e-6:
            self._anchor_grip_base()
        self._last_grip = grip
        self._apply_grip(grip)
        self._publish_sim_targets()
        self._schedule_send()

    def _anchor_grip_base(self):
        for name in self.hand_names:
            if self._is_curl(name) and name in self.slider_vars:
                self._slider_base[name] = self.slider_vars[name].get()

    def _apply_grip(self, grip: float):
        self._grip_updating = True
        try:
            for name in self.hand_names:
                if not self._is_curl(name) or name not in self.slider_vars:
                    continue
                lo, hi = self.limits.get(name, (0.0, 1.5708))
                base = self._slider_base.get(name, 0.0)
                tightened = max(lo, min(hi, base + (hi - base) * grip))
                self._programmatic = True
                self.slider_vars[name].set(tightened)
                self._programmatic = False
                self.targets[name] = tightened
        finally:
            self._grip_updating = False

    @staticmethod
    def _is_curl(name: str) -> bool:
        return name in GRIP_CURL_JOINTS

    # ── 预设 ─────────────────────────────────────────────

    def _apply_preset(self, arm_preset: str | None, hand_preset: str):
        self._programmatic = True
        try:
            if arm_preset:
                ctrl = read_ctrl()
                ctrl["arm_preset"] = arm_preset
                self._write_ctrl(ctrl)
                for name, val in self.config["arm_poses"][arm_preset].items():
                    if name in self.slider_vars:
                        self.slider_vars[name].set(val)
                        self.targets[name] = val
                        self._slider_base[name] = val
            if hand_preset:
                for name, val in self.config["hand_poses"][hand_preset].items():
                    if name in self.slider_vars:
                        self.slider_vars[name].set(val)
                        self.targets[name] = val
                        self._slider_base[name] = val
            self.grip_var.set(0.0)
            self.grip_label_var.set("0%")
            self._last_grip = 0.0
        finally:
            self._programmatic = False
        self._publish_sim_targets()
        self._schedule_send()

    # ── 启动同步：从仿真读当前关节角度初始化滑块 ──────────

    def _sync_from_sim(self):
        """真机优先：先读 arm_direct_publisher 的真机位置，仿真兜底。"""
        # 1) 真机优先
        REAL_FILE = "/tmp/arm_real_targets.json"
        print("[INFO] 等待真机位置...")
        deadline = time.time() + 8.0
        while time.time() < deadline:
            try:
                if os.path.exists(REAL_FILE) and time.time() - os.path.getmtime(REAL_FILE) < 3.0:
                    data = json.loads(open(REAL_FILE).read())
                    joints = data.get("joints", [])
                    names = data.get("names", [])
                    if len(joints) >= 7 and any(abs(v) > 0.001 for v in joints):
                        synced = 0
                        self._programmatic = True
                        for i, name in enumerate(names):
                            if i < len(joints) and name in self.slider_vars:
                                rad = float(joints[i])
                                self.slider_vars[name].set(rad)
                                self.targets[name] = rad
                                self._slider_base[name] = rad
                                synced += 1
                        self._programmatic = False
                        print(f"[INFO] 从真机同步了 {synced} 个臂关节")
                        # 手关节从仿真补（如果有），否则用 targets 中的值
                        self._init_hand_last_sent()
                        return
                time.sleep(0.3)
            except Exception:
                time.sleep(0.3)

        # 2) 仿真兜底
        STATE_FILE = Path("/tmp/rmg_state.json")
        print("[INFO] 真机超时，尝试仿真状态...")
        deadline2 = time.time() + 10.0
        while time.time() < deadline2:
            try:
                if not STATE_FILE.is_file() or time.time() - STATE_FILE.stat().st_mtime > 3.0:
                    time.sleep(0.5); continue
                state = json.loads(STATE_FILE.read_text())
                phys = state.get("joint_positions_by_index", {})
                if not phys: time.sleep(0.5); continue
                ctrl = read_ctrl()
                dof_map = ctrl.get("dof_name_map", {})
                if not dof_map: time.sleep(0.5); continue
                synced = 0
                self._programmatic = True
                try:
                    for name, idx in dof_map.items():
                        if name in self.slider_vars:
                            val = float(phys.get(str(idx), 0.0))
                            self.slider_vars[name].set(val)
                            self.targets[name] = val
                            self._slider_base[name] = val
                            synced += 1
                finally:
                    self._programmatic = False
                print(f"[INFO] 从仿真同步了 {synced} 个关节（臂+手）")
                self._init_hand_last_sent()
                return
            except Exception:
                time.sleep(0.5)
        print("[WARN] 真机和仿真都不可用，滑块从 0 开始")

    def _init_hand_last_sent(self):
        """初始化手部 _last_sent，避免首次发送时跳变。"""
        for sim_name, hand_name in SIM_TO_HAND.items():
            if sim_name in self.targets:
                rad = self.targets[sim_name]
                if sim_name in HAND_HW_LIMITS_RAD:
                    lo, hi = HAND_HW_LIMITS_RAD[sim_name]
                    rad = max(lo, min(hi, rad))
                self._last_sent[hand_name] = round(rad * 180.0 / math.pi, 2)

    # ── 仿真状态回显 ─────────────────────────────────────

    def _poll_sim_feedback(self):
        STATE_FILE = Path("/tmp/rmg_state.json")
        try:
            ctrl = read_ctrl()
            self.phase_var.set(ctrl.get("sim_phase", "unknown"))
            dm = ctrl.get("dof_name_map", {})
            if dm and not getattr(self, '_dof_map_seen', False):
                self._dof_map_seen = True
                self._publish_sim_targets()

            # Auto/replay 模式：读 state.json → 刷新滑块 + SDK 发手
            state_live = False
            state_arm_joints = []
            if (ctrl.get("mode") == "auto"
                    and dm
                    and STATE_FILE.is_file()
                    and time.time() - STATE_FILE.stat().st_mtime < 2.5):
                state_live = True
                state = json.loads(STATE_FILE.read_text())
                phys = state.get("joint_positions_by_index", {})
                if phys:
                    self._programmatic = True
                    try:
                        for name, idx in dm.items():
                            if name in self.slider_vars:
                                val = float(phys.get(str(idx), self.slider_vars[name].get()))
                                self.slider_vars[name].set(val)
                                self.targets[name] = val
                                self._slider_base[name] = val
                                if name in self.arm_names:
                                    state_arm_joints.append(val)
                    finally:
                        self._programmatic = False
                    self._schedule_send()

            # ── ★ pick & place 触发检测（用臂关节稳定判断回放结束）──
            self._check_adaptive_grasp_trigger(state_live, state_arm_joints)
        except Exception:
            pass
        # 物体状态
        try:
            if OBJ_STATE_FILE.is_file():
                obj = json.loads(OBJ_STATE_FILE.read_text())
                self.obj_status_var.set("已固定" if obj.get("frozen") else "自由")
                pos = obj.get("position")
                if pos and len(pos) == 3:
                    self.obj_pos_var.set(f"pos: ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})")
        except Exception:
            pass
        # 录制状态
        self._update_rec_file_status()
        # auto 模式高频刷新 (50ms)，manual 模式低频 (200ms)
        interval = 50 if ctrl.get("mode") == "auto" else 200
        self.root.after(interval, self._poll_sim_feedback)

    # ── UI ───────────────────────────────────────────────

    def _build_ui(self):
        pad = {"padx": 6, "pady": 4}

        # ── 顶部 ──
        top = ttk.Frame(self.root)
        top.pack(fill=tk.X, **pad)
        ttk.Label(top, text="Phase:").pack(side=tk.LEFT)
        self.phase_var = tk.StringVar(value="waiting...")
        ttk.Label(top, textvariable=self.phase_var).pack(side=tk.LEFT, padx=6)

        # 模式选择
        ttk.Label(top, text="|  硬件模式:").pack(side=tk.LEFT, padx=(15,0))
        self.mode_var = tk.StringVar(value="direct")
        ttk.Radiobutton(top, text="SDK直驱(Mode A)", variable=self.mode_var,
                        value="direct", command=self._on_mode_change).pack(side=tk.LEFT, padx=2)
        ttk.Radiobutton(top, text="ROS2桥接(Mode B)", variable=self.mode_var,
                        value="bridge", command=self._on_mode_change).pack(side=tk.LEFT, padx=2)

        # 录制/回放 + 物体选择
        ttk.Label(top, text="物体:").pack(side=tk.LEFT, padx=(4,0))
        self._ag_obj_var = tk.StringVar(value="mineral_water_bottle_500ml")
        _ag_cb = ttk.Combobox(top, textvariable=self._ag_obj_var,
                              values=["mineral_water_bottle_500ml", "paper_cup",
                                      "balloon", "glass_cup", "cyclinder_piece",
                                      "orange", "pen", "smooth_ball"],
                              width=26, state="readonly")
        _ag_cb.pack(side=tk.LEFT, padx=2)
        ttk.Label(top, text="保持(s):").pack(side=tk.LEFT, padx=(4,0))
        self._ag_hold_var = tk.StringVar(value="5.0")
        ttk.Entry(top, textvariable=self._ag_hold_var, width=5).pack(side=tk.LEFT, padx=2)

        # 抓取位选择勾选
        self._use_grasp1_var = tk.BooleanVar(value=True)
        self._use_grasp2_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="抓取位1", variable=self._use_grasp1_var).pack(side=tk.LEFT, padx=2)
        ttk.Checkbutton(top, text="抓取位2", variable=self._use_grasp2_var).pack(side=tk.LEFT, padx=2)
        ttk.Separator(top, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=4)
        # 放置位选择勾选（抓取1→放置1, 抓取2→放置2）
        self._use_place1_var = tk.BooleanVar(value=True)
        self._use_place2_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="放置位1", variable=self._use_place1_var).pack(side=tk.LEFT, padx=2)
        ttk.Checkbutton(top, text="放置位2", variable=self._use_place2_var).pack(side=tk.LEFT, padx=2)
        ttk.Separator(top, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=4)

        ttk.Button(top, text="▶ 自动抓取", command=self._start_demo).pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="■ 停止",     command=self._stop_demo).pack(side=tk.LEFT)

        # ★ 抓取按钮（纯 Bridge 写通道）
        ttk.Separator(top, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=4)
        self._ag_manual_btn = ttk.Button(
            top, text="🤖 自适应抓取", command=self._manual_adaptive_grasp)
        self._ag_manual_btn.pack(side=tk.LEFT, padx=2)

        ttk.Separator(top, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)

        ttk.Label(top, text="【右手】",
                  font=("", 12, "bold"), foreground="blue").pack(side=tk.RIGHT, padx=10)

        # ── 5 个目标位姿输入 (7关节, °) ──
        self._grasp1_vars: dict[str, tk.StringVar] = {}
        self._place1_vars: dict[str, tk.StringVar] = {}
        self._grasp2_vars: dict[str, tk.StringVar] = {}
        self._place2_vars: dict[str, tk.StringVar] = {}
        self._inter_vars: dict[str, tk.StringVar] = {}
        self._build_position_section(self.root, "🎯 抓取位 1", self._grasp1_vars,
                                     str(PKG_ROOT / "config/grasp1_target.txt"), **pad)
        self._build_position_section(self.root, "📦 放置位 1", self._place1_vars,
                                     str(PKG_ROOT / "config/place1_target.txt"), **pad)
        self._build_position_section(self.root, "🎯 抓取位 2", self._grasp2_vars,
                                     str(PKG_ROOT / "config/grasp2_target.txt"), **pad)
        self._build_position_section(self.root, "📦 放置位 2", self._place2_vars,
                                     str(PKG_ROOT / "config/place2_target.txt"), **pad)
        self._build_position_section(self.root, "🔹 中间点", self._inter_vars,
                                     str(PKG_ROOT / "config/intermediate_target.txt"), **pad)

        # ── 同步 + SDK 参数 ──
        vf = ttk.LabelFrame(self.root, text="硬件同步 / SDK 参数")
        vf.pack(fill=tk.X, **pad)

        # 机械臂同步
        self.arm_sync_var = tk.BooleanVar(value=False)
        self.arm_sync_var.trace_add('write', lambda *_: self._on_arm_sync_toggle())
        self.arm_sync_cb = ttk.Checkbutton(vf, text="机械臂真机同步",
                                           variable=self.arm_sync_var)
        self.arm_sync_cb.pack(side=tk.LEFT, padx=4)
        self.arm_sync_label = ttk.Label(vf, text="● 未开启", foreground="gray")
        self.arm_sync_label.pack(side=tk.LEFT, padx=2)

        ttk.Separator(vf, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=8)

        # 抓握力
        self.grasp_force_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(vf, text="力控模式(抓握防穿模)",
                        variable=self.grasp_force_var,
                        command=self._on_grasp_force_toggle).pack(side=tk.LEFT, padx=4)
        self.grasp_force_label = ttk.Label(vf, text="ON", foreground="red")
        self.grasp_force_label.pack(side=tk.LEFT)

        ttk.Separator(vf, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=8)

        # SDK 参数（仅 direct 模式）
        self._sdk_frame = ttk.Frame(vf)
        self._sdk_frame.pack(side=tk.LEFT)
        ttk.Label(self._sdk_frame, text="SDK速度%:").pack(side=tk.LEFT)
        self.speed_var = tk.IntVar(value=100)
        tk.Scale(self._sdk_frame, from_=10, to=100, resolution=10, orient=tk.HORIZONTAL,
                 length=100, variable=self.speed_var,
                 command=lambda v: setattr(self, 'hand_speed_percent', int(float(v)))
                 ).pack(side=tk.LEFT, padx=2)
        ttk.Label(self._sdk_frame, text="扭矩%:").pack(side=tk.LEFT, padx=(4,0))
        self.torque_var = tk.IntVar(value=100)
        tk.Scale(self._sdk_frame, from_=10, to=100, resolution=10, orient=tk.HORIZONTAL,
                 length=100, variable=self.torque_var,
                 command=lambda v: setattr(self, 'hand_torque_percent', int(float(v)))
                 ).pack(side=tk.LEFT, padx=2)

        self._hand_status_var = tk.StringVar(value="连接中...")
        hand_status_lbl = ttk.Label(vf, textvariable=self._hand_status_var,
                                    font=("", 9, "bold"))
        hand_status_lbl.pack(side=tk.RIGHT, padx=10)
        self._reconnect_btn = ttk.Button(vf, text="重连", command=self._reconnect)
        self._reconnect_btn.pack(side=tk.RIGHT, padx=2)

        # ── 仿真速度限制 ──
        sf = ttk.LabelFrame(self.root, text="仿真速度限制 (rad/step，越大越快)")
        sf.pack(fill=tk.X, **pad)

        arm_row = ttk.Frame(sf)
        arm_row.pack(fill=tk.X, padx=4, pady=2)
        self.sim_vel_arm_label = tk.StringVar(value="机械臂: 0.100")
        ttk.Label(arm_row, text="机械臂:", width=8).pack(side=tk.LEFT)
        tk.Scale(arm_row, from_=0.01, to=1.0, resolution=0.01,
                 orient=tk.HORIZONTAL, length=250, showvalue=False,
                 command=self._on_sim_vel_arm_change).pack(side=tk.LEFT, padx=4)
        # 设默认值
        arm_row.winfo_children()[1].set(0.10)
        ttk.Label(arm_row, textvariable=self.sim_vel_arm_label, width=20).pack(side=tk.LEFT)

        hand_row = ttk.Frame(sf)
        hand_row.pack(fill=tk.X, padx=4, pady=2)
        self.sim_vel_hand_label = tk.StringVar(value="灵巧手: 0.080")
        ttk.Label(hand_row, text="灵巧手:", width=8).pack(side=tk.LEFT)
        tk.Scale(hand_row, from_=0.01, to=1.0, resolution=0.01,
                 orient=tk.HORIZONTAL, length=250, showvalue=False,
                 command=self._on_sim_vel_hand_change).pack(side=tk.LEFT, padx=4)
        hand_row.winfo_children()[1].set(0.08)
        ttk.Label(hand_row, textvariable=self.sim_vel_hand_label, width=20).pack(side=tk.LEFT)

        # 实机机械臂速度
        real_row = ttk.Frame(sf)
        real_row.pack(fill=tk.X, padx=4, pady=2)
        self.real_arm_speed_label = tk.StringVar(value="实机臂速: 50%")
        ttk.Label(real_row, text="实机臂:", width=8).pack(side=tk.LEFT)
        tk.Scale(real_row, from_=5, to=100, resolution=5,
                 orient=tk.HORIZONTAL, length=250, showvalue=False,
                 command=self._on_real_arm_speed_change).pack(side=tk.LEFT, padx=4)
        real_row.winfo_children()[1].set(50)
        ttk.Label(real_row, textvariable=self.real_arm_speed_label, width=20).pack(side=tk.LEFT)

        # ── 手部操作 ──
        pf = ttk.LabelFrame(self.root, text="手部操作")
        pf.pack(fill=tk.X, **pad)
        ttk.Button(pf, text="✋ 张开手",
                   command=lambda: self._apply_preset(None, "open")).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="✊ 握紧手",
                   command=lambda: self._apply_preset(None, "grasp")).pack(side=tk.LEFT, **pad)

        # ── 物体控制 ──
        objf = ttk.LabelFrame(self.root, text="物体控制")
        objf.pack(fill=tk.X, **pad)
        ttk.Button(objf, text="固定水瓶", command=self._freeze_obj).pack(side=tk.LEFT, **pad)
        ttk.Button(objf, text="释放水瓶", command=self._unfreeze_obj).pack(side=tk.LEFT, **pad)
        ttk.Button(objf, text="重置水瓶", command=self._reset_obj).pack(side=tk.LEFT, **pad)
        self.obj_status_var = tk.StringVar(value="---")
        self.obj_pos_var = tk.StringVar(value="pos: ---")
        ttk.Label(objf, text="状态:").pack(side=tk.LEFT, padx=(15, 0))
        ttk.Label(objf, textvariable=self.obj_status_var,
                  font=("", 10, "bold")).pack(side=tk.LEFT, padx=5)
        ttk.Label(objf, textvariable=self.obj_pos_var,
                  foreground="gray").pack(side=tk.LEFT, padx=10)

        # ── 录制 ──
        rec = ttk.LabelFrame(self.root, text="录制")
        rec.pack(fill=tk.X, **pad)
        ttk.Button(rec, text="● 开始录制", command=self._start_record).pack(side=tk.LEFT, **pad)
        ttk.Button(rec, text="■ 停止录制", command=self._stop_record).pack(side=tk.LEFT, **pad)
        ttk.Button(rec, text="清除录制",   command=self._clear_recording).pack(side=tk.LEFT, **pad)
        self.recording_var = tk.StringVar(value="")
        ttk.Label(rec, textvariable=self.recording_var, foreground="red",
                  font=("", 10, "bold")).pack(side=tk.LEFT, padx=10)
        self.rec_file_var = tk.StringVar(value="")
        ttk.Label(rec, textvariable=self.rec_file_var, foreground="gray").pack(side=tk.LEFT, padx=5)
        self._update_rec_file_status()

        # ── Grip ──
        gf = ttk.LabelFrame(self.root, text="Grip Tightness / 抓握紧度")
        gf.pack(fill=tk.X, **pad)
        self.grip_var = tk.DoubleVar(value=0.0)
        self.grip_label_var = tk.StringVar(value="0%")
        gs = tk.Scale(gf, from_=0.0, to=1.0, resolution=0.02,
                      orient=tk.HORIZONTAL, length=400, showvalue=False,
                      variable=self.grip_var, command=self._on_grip_change)
        gs.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)
        ttk.Label(gf, textvariable=self.grip_label_var, width=6).pack(side=tk.LEFT, padx=4)

        # ── Tab: Arm / Hand ──
        nb = ttk.Notebook(self.root)
        nb.pack(fill=tk.BOTH, expand=True, **pad)
        self.arm_tab = ttk.Frame(nb)
        self.hand_tab = ttk.Frame(nb)
        nb.add(self.arm_tab, text="Arm (7 DOF)")
        nb.add(self.hand_tab, text="Right Hand (13 DOF)")
        self._build_sliders(self.arm_tab, self.arm_names)
        self._build_sliders(self.hand_tab, self.hand_names)

        # ── 说明 ──
        hint = ttk.LabelFrame(self.root, text="控制流程")
        hint.pack(fill=tk.X, **pad)
        ttk.Label(hint, justify=tk.LEFT, foreground="gray", text=(
            "直驱模式：滑块 → 同时写仿真JSON + 发SDK指令到实机\n"
            "Arm 滑块只控制仿真，Hand 滑块同时控制仿真+实机。"
            "仿真速度限制越大越快（默认 arm=0.10, hand=0.08 rad/step）。"
        )).pack(padx=6, pady=4)

    def _build_sliders(self, parent: ttk.Frame, names: list[str]):
        for name in names:
            # 手关节用 SDK 硬件限位，机械臂用 RM75-B 硬件限位，兜底 URDF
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
            scale = tk.Scale(f, from_=lo, to=hi, resolution=0.001,
                             orient=tk.HORIZONTAL, length=300, variable=var,
                             command=lambda _v, n=name: self._on_slider(n))
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
            scale.bind("<ButtonPress-1>",   lambda _e, n=name: self._dragging.add(n))
            scale.bind("<ButtonRelease-1>", lambda _e, n=name: self._dragging.discard(n))
            self.sliders[name] = scale
            self.slider_vars[name] = var
            self._slider_base[name] = 0.0

    def _build_position_section(self, parent: ttk.Frame, title: str,
                                 var_dict: dict[str, tk.StringVar],
                                 file_path: str, **pad):
        """构建一个目标位姿输入区域：7关节标签+输入框+3个加载按钮。"""
        lf = ttk.LabelFrame(parent, text=title)
        lf.pack(fill=tk.X, **pad)
        # 关节标签 + 输入框
        row = ttk.Frame(lf)
        row.pack(fill=tk.X, padx=4, pady=2)
        for jname in self.arm_names:
            ttk.Label(row, text=jname, width=7).pack(side=tk.LEFT)
            sv = tk.StringVar(value="0.0")
            var_dict[jname] = sv
            ttk.Entry(row, textvariable=sv, width=8).pack(side=tk.LEFT, padx=1)
        # 按钮
        btn_row = ttk.Frame(lf)
        btn_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Button(btn_row, text="📥 滑块",
                   command=lambda: self._load_sliders_to(var_dict)
                   ).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_row, text="📂 录制",
                   command=lambda: self._load_recording_to(var_dict)
                   ).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_row, text="📄 文件",
                   command=lambda: self._load_file_to(var_dict, file_path)
                   ).pack(side=tk.LEFT, padx=2)

    # ── 仿真速度回调 ────────────────────────────────────

    def _on_sim_vel_arm_change(self, value: str):
        self.sim_vel_arm = round(float(value), 3)
        self.sim_vel_arm_label.set(f"机械臂: {self.sim_vel_arm:.3f}")
        self._publish_sim_targets()

    def _on_sim_vel_hand_change(self, value: str):
        self.sim_vel_hand = round(float(value), 3)
        self.sim_vel_hand_label.set(f"灵巧手: {self.sim_vel_hand:.3f}")
        self._publish_sim_targets()

    def _on_real_arm_speed_change(self, value: str):
        self.real_arm_speed = round(int(float(value)) / 100.0, 2)
        self.real_arm_speed_label.set(f"实机臂速: {int(self.real_arm_speed * 100)}%")
        self._publish_sim_targets()

    # ── 模式 / 同步 / 力控 ────────────────────────────────

    def _on_mode_change(self):
        new_mode = self.mode_var.get()
        if new_mode == self.hw_mode:
            return
        self.hw_mode = new_mode
        if self._ghand:
            try:
                self._ghand.close()
            except Exception:
                pass
        self._hand_connected = False
        self._ghand = None
        self._last_sent = {}
        self._bridge_drain_running = False
        if self._bridge_fd is not None:
            try:
                os.close(self._bridge_fd)
            except Exception:
                pass
            self._bridge_fd = None
        self._bridge_connected = False

        if new_mode == "bridge":
            self._hand_status_var.set("连接中(bridge)...")
            print("[MODE] 切换到 Bridge 快速模式")
            self._auto_connect_bridge()
        else:
            self._hand_status_var.set("连接中...")
            print("[MODE] 切换到 SDK 直驱")
            self._auto_connect_hand()

    def _on_arm_sync_toggle(self):
        self.arm_sync_enabled = self.arm_sync_var.get()
        if self.arm_sync_enabled:
            self.arm_sync_label.config(text="● 已开启", foreground="red")
            # ★ 从仿真状态读取当前关节位置，锁定为目标（机械臂保持当前位置）
            self._lock_targets_to_current()
        else:
            self.arm_sync_label.config(text="● 未开启", foreground="gray")
        self._publish_sim_targets()

    def _lock_targets_to_current(self):
        """读取 arm_direct_publisher 真机目标，锁定机械臂当前位置。"""
        REAL_FILE = "/tmp/arm_real_targets.json"
        try:
            if os.path.exists(REAL_FILE) and time.time() - os.path.getmtime(REAL_FILE) < 5.0:
                data = json.loads(open(REAL_FILE).read())
                joints = data.get("joints", [])
                names = data.get("names", [])
                if len(joints) >= 7 and any(abs(v) > 0.001 for v in joints):
                    self._programmatic = True
                    for i, name in enumerate(names):
                        if i < len(joints):
                            rad = float(joints[i])
                            if name in self.slider_vars:
                                self.slider_vars[name].set(rad)
                            self.targets[name] = rad
                            self._slider_base[name] = rad
                    self._programmatic = False
                    print(f"[SYNC] 已锁定真机当前位置（{len(names)} 关节）")
                    return
        except Exception as e:
            print(f"[SYNC] 读取真机位置失败: {e}")
        # 回退到仿真状态
        print("[SYNC] 真机位置不可用，回退读仿真状态...")
        STATE_FILE = Path("/tmp/rmg_state.json")
        try:
            if STATE_FILE.is_file() and time.time() - STATE_FILE.stat().st_mtime < 3.0:
                state = json.loads(STATE_FILE.read_text())
                phys = state.get("joint_positions_by_index", {})
                ctrl = read_ctrl()
                dof_map = ctrl.get("dof_name_map", {})
                if phys and dof_map:
                    self._programmatic = True
                    for name, idx in dof_map.items():
                        val = float(phys.get(str(idx), 0.0))
                        if name in self.slider_vars:
                            self.slider_vars[name].set(val)
                        self.targets[name] = val
                        self._slider_base[name] = val
                    self._programmatic = False
                    print(f"[SYNC] 已从仿真锁定当前位置（{len(dof_map)} 关节）")
                    return
        except Exception as e:
            print(f"[SYNC] 仿真回退也失败: {e}")
        print("[SYNC] ⚠ 无法读取当前位置，同步可能使机械臂跳变")

    def _on_grasp_force_toggle(self):
        self.grasp_force_enabled = self.grasp_force_var.get()
        if self.grasp_force_enabled:
            self.grasp_force_label.config(text="ON", foreground="red")
        else:
            self.grasp_force_label.config(text="OFF", foreground="gray")
        self._publish_sim_targets()

    # ── 重连 ─────────────────────────────────────────────

    def _reconnect(self):
        if self._ghand:
            try:
                self._ghand.close()
            except Exception:
                pass
        self._hand_connected = False
        self._last_sent = {}
        self._bridge_drain_running = False
        if self._bridge_fd is not None:
            try:
                os.close(self._bridge_fd)
            except Exception:
                pass
            self._bridge_fd = None
        self._bridge_connected = False
        self._bridge_mode_sent = False
        time.sleep(0.3)
        if self.hw_mode == "bridge":
            self._auto_connect_bridge()
        else:
            self._auto_connect_hand()

    def _release(self):
        self._apply_preset(None, "open")

    # ── ★ 自适应抓取 ─────────────────────────────────────

    def _check_adaptive_grasp_trigger(self, state_live: bool, arm_joints: list):
        """检测回放是否到位：对比当前臂关节 vs 抓取位1 目标。"""
        ctrl = read_ctrl()

        if self._ag_cooldown_until > 0 and time.time() < self._ag_cooldown_until:
            return

        if ctrl.get("mode") != "auto":
            if self._ag_armed:
                print("[AUTO] 退出 auto 模式，重置")
            self._ag_armed = False
            self._ag_triggered = False
            self._ag_stable_count = 0
            return

        if self._ag_triggered or self._ag_running:
            return

        if not state_live or not self._ag_grasp1:
            return

        if not self._ag_armed:
            self._ag_armed = True
            print(f"[AUTO] 回放中，等待臂到达抓取位1 ({len(self._ag_grasp1)} 关节)...")
            for name, target in sorted(self._ag_grasp1.items()):
                print(f"  目标 {name}: {target:.4f} rad")
            return

        # 对比当前臂关节 vs 抓取位1
        in_position = True
        max_err = 0.0
        for name, target in self._ag_grasp1.items():
            current = self.targets.get(name, 999.0)
            err = abs(current - target)
            max_err = max(max_err, err)
            if err > 0.05:
                in_position = False

        if in_position:
            self._ag_stable_count += 1
        else:
            self._ag_stable_count = 0

        if in_position:
            print(f"[AUTO]   到位! err={max_err:.4f} ({self._ag_stable_count+1}/20)", end='\r')
        elif self._ag_stable_count > 0:
            self._ag_stable_count = 0
        if self._ag_stable_count >= 20:
            print(f"\n[AUTO] ★ 臂关节全部到位 (max_err={max_err:.4f})，触发 pick & place")

            self._ag_triggered = True
            self._arm_grasp_position = {
                name: self.targets.get(name, 0.0)
                for name in self.arm_names
            }
            print("[AUTO] 臂位置已记录，启动 pick & place 线程")

            threading.Thread(target=self._execute_pick_and_place, daemon=True).start()
    # ═══════════════════════════════════════════════════════════
    # Pick & Place 完整流程 (双抓取双放置)
    # ═══════════════════════════════════════════════════════════

    def _do_release(self, label: str = ""):
        """释放：长 STOP 重置手状态 → POSITION → 批量 OPEN。

        不用重连 PTY（可能引入新的时序问题），用 3 秒 STOP
        给手硬件充分的静默时间从抓取阶段恢复。
        """
        print(f"[AUTO] === {label}释放：长 STOP + 强制张开 ===")

        fd = self._bridge_fd
        if fd is None:
            print(f"[AUTO]   ❌ bridge_fd=None，无法释放！")
            time.sleep(5.0)
            return

        # ── 预构建帧 ──
        open_deg = self._GRASP_OPEN_JOINTS_DEG
        sp_tq = 0x6464
        num_regs = 26

        stop_pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, 0x0004)
        stop_pkt += struct.pack('<H', _crc16(stop_pkt))
        pos_pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, 0x0000)
        pos_pkt += struct.pack('<H', _crc16(pos_pkt))

        regs = [0] * num_regs
        for sim_name, deg in open_deg.items():
            hn = SIM_TO_HAND.get(sim_name)
            if hn is None:
                continue
            ra = _G5_REG_MAP.get(hn)
            if ra is None:
                continue
            off = ra - JOINT_REG_START
            regs[off] = int(deg * 10) & 0xFFFF
            regs[off + 1] = sp_tq
        bc = num_regs * 2
        j_hdr = struct.pack('>BBHHB', GHAND_SLAVE_ID, 0x10, JOINT_REG_START, num_regs, bc)
        joint_fb = j_hdr + b''.join(struct.pack('>H', r) for r in regs)
        joint_fb += struct.pack('<H', _crc16(joint_fb))

        # ── 阶段 1: 短 STOP 重置手状态 ──
        print(f"[AUTO]   STOP 0.5s...")
        try:
            os.write(fd, stop_pkt)
        except OSError as e:
            print(f"[AUTO]   ✗ STOP 写失败: {e}")
        time.sleep(0.5)

        # ── 阶段 2: OPEN 关节 → POSITION（★ 先关节后 mode，否则手锁死在闭合位）──
        #   relay 对 FC 0x10 有 1ms batch 延迟，加 5ms 确保关节数据 flush 后再发 mode。
        print(f"[AUTO]   唤醒 + OPEN...")
        for attempt in range(2):
            try:
                os.write(fd, joint_fb)    # ★ 1. OPEN 关节先写
                time.sleep(0.005)         # ★ 等 relay batch flush（gen3: 7包ROS2）
                os.write(fd, pos_pkt)     # ★ 2. POSITION mode → 手用 OPEN 目标启动
                print(f"[AUTO]   OPEN→POS #{attempt+1}/2 OK")
            except OSError as e:
                print(f"[AUTO]   ✗ 写失败: {e}")
            time.sleep(0.4)

        # ── 阶段 3: 持续刷新 OPEN ──
        for i in range(3):
            try:
                os.write(fd, joint_fb)    # ★ 先关节
                time.sleep(0.005)         # ★ 等 batch flush
                os.write(fd, pos_pkt)     # ★ 后 mode
            except OSError as e:
                print(f"[AUTO]   ✗ 写失败: {e}")
            time.sleep(0.5)

        print(f"[AUTO] {label}释放完成")

    TRANSFER_LIFT_OFFSET_DEG = 25.0  # 抓取→放置: 先抬臂再转J1 (°)

    # 抓取前安全中间点 — 先去这里再从上方落下
    _INTERMEDIATE_FILE = str(PKG_ROOT / "config/intermediate_target.txt")
    _INTERMEDIATE_FALLBACK_DEG = {
        "joint_1": 8.0, "joint_2": -48.7, "joint_3": 160.2,
        "joint_4": 82.2, "joint_5": -91.8, "joint_6": 80.7, "joint_7": -37.34,
    }

    def _get_intermediate(self) -> dict[str, float]:
        """优先从 GUI 输入框读取中间点，全为 0 时回退文件。"""
        targets = self._get_targets_from(self._inter_vars)
        if targets and any(abs(v) > 0.001 for v in targets.values()):
            return targets
        # GUI 全为 0 → 试读文件
        try:
            file_targets = {}
            with open(self._INTERMEDIATE_FILE) as f:
                for line in f:
                    line = line.split("#")[0].strip()
                    if "=" not in line:
                        continue
                    k, v = line.split("=", 1)
                    k, v = k.strip(), v.strip()
                    if k in self.arm_names:
                        file_targets[k] = math.radians(float(v))
            if len(file_targets) == 7:
                print(f"[AUTO] 中间点从文件加载")
                return file_targets
        except Exception:
            pass
        print(f"[AUTO] ⚠ 中间点无效，使用默认值")
        return {k: math.radians(v) for k, v in self._INTERMEDIATE_FALLBACK_DEG.items()}

    RELEASE_OPEN_DELAY = 1.0  # 释放后的额外缓冲（手电机物理张开需要时间）

    def _execute_pick_and_place(self):
        """流程: 抓取1→放置1→释放→[抓取2→放置2→释放]→home。抓取1→放置1, 抓取2→放置2。"""
        try:
            use_g1 = self._use_grasp1_var.get()
            use_g2 = self._use_grasp2_var.get()
            use_p1 = self._use_place1_var.get()
            use_p2 = self._use_place2_var.get()

            if not use_g1 and not use_g2:
                print("[AUTO] ⚠ 未勾选任何抓取位，跳过")
                return

            g1 = dict(self._ag_grasp1)
            g2 = dict(self._ag_grasp2)
            p1 = dict(self._ag_place1)
            p2 = dict(self._ag_place2)
            home  = dict(self._ag_home) if self._ag_home else (g1 if use_g1 else g2)

            # 确定实际用的抓取位和对应放置位（单放置位时共用）
            grasp_first  = g1 if use_g1 else g2
            place_first  = p1 if use_p1 else p2
            label_first  = "抓取位1" if use_g1 else "抓取位2"
            label_pfirst = "放置位1" if use_p1 else "放置位2"

            grasp_second = g2 if use_g2 else None
            place_second = p2 if (use_g2 and use_p2) else (p1 if (use_g2 and use_p1) else None)
            label_second = "抓取位2" if use_g2 else None
            label_psecond = "放置位2" if (use_g2 and use_p2) else ("放置位1" if (use_g2 and use_p1) else None)

            total_steps = 5 if grasp_second is None else 9
            print(f"[AUTO] 勾选: 抓取1={use_g1}→放置1={use_p1} 抓取2={use_g2}→放置2={use_p2} → {total_steps} 步")

            # ── 1 → 中间点 ──
            print(f"[AUTO] === 1/{total_steps} → 中间点 ===")
            intermediate = self._get_intermediate()
            self._pp_move_arm_smooth(intermediate, duration=1.5, label="→中间点", slow=False)

            # ── 2 → 抓取位(落下) ──
            print(f"[AUTO] === 2/{total_steps} → {label_first}(落下) ===")
            self._pp_move_arm_smooth(grasp_first, duration=1.5, label=f"→{label_first}", slow=False)

            # ── 3 自适应抓取 ──
            print(f"[AUTO] === 3/{total_steps} 自适应抓取 ===")
            self._ag_active_grasp = grasp_first
            if not SIM_ONLY:
                self._bridge_sync_wait(duration=0.3, label="抓取前同步")
                self._pp_grasp()
            self._ag_running = True

            # ── 4 → 放置位 (抬臂→转J1→放置) ──
            print(f"[AUTO] === 4/{total_steps} 抬臂 → {label_pfirst}")
            lift = dict(grasp_first)
            lift["joint_2"] = grasp_first["joint_2"] + math.radians(self.TRANSFER_LIFT_OFFSET_DEG)
            self._pp_move_arm_passive(lift, duration=1.5, label="→抬臂")
            mid = dict(lift)
            mid["joint_1"] = place_first["joint_1"]
            self._pp_move_arm_passive(mid, duration=1.5, label="→转J1")
            self._pp_move_arm_passive(place_first, duration=1.5, label=f"→{label_pfirst}")

            # ── 5 等待到达 + 释放 ──
            print(f"[AUTO] === 5/{total_steps} 释放 @ {label_pfirst}")
            self._wait_arm_arrival(place_first, timeout_s=2.0, label=label_pfirst)
            self._do_release("")
            print(f"[AUTO] 等待手张开 ({self.RELEASE_OPEN_DELAY}s)...")
            time.sleep(self.RELEASE_OPEN_DELAY)
            self._ag_actual_grasp_deg = {}

            if grasp_second is not None:
                # ── 6 → 中间点 ──
                print(f"[AUTO] === 6/{total_steps} → 中间点 ===")
                intermediate = self._get_intermediate()
                self._pp_move_arm_smooth(intermediate, duration=1.5, label="→中间点")

                # ── 7 → 抓取位2(落下) ──
                print(f"[AUTO] === 7/{total_steps} → {label_second}(落下) ===")
                self._pp_move_arm_smooth(grasp_second, duration=1.5, label=f"→{label_second}", slow=False)

                # ── 8 自适应抓取 ──
                print(f"[AUTO] === 8/{total_steps} 自适应抓取 ===")
                self._ag_active_grasp = grasp_second
                if not SIM_ONLY:
                    self._bridge_sync_wait(duration=0.3, label="抓取2前同步")
                    self._pp_grasp()
                self._ag_running = True

                # ── 9 → 放置位2 ──
                print(f"[AUTO] === 9/{total_steps} 抬臂 → {label_psecond}")
                lift = dict(grasp_second)
                lift["joint_2"] = grasp_second["joint_2"] + math.radians(self.TRANSFER_LIFT_OFFSET_DEG)
                self._pp_move_arm_passive(lift, duration=1.5, label="→抬臂")
                mid = dict(lift)
                mid["joint_1"] = place_second["joint_1"]
                self._pp_move_arm_passive(mid, duration=1.5, label="→转J1")
                self._pp_move_arm_passive(place_second, duration=1.5, label=f"→{label_psecond}")

                # ── 释放 + 等待手张开 ──
                print(f"[AUTO] === 释放 @ {label_psecond}")
                self._wait_arm_arrival(place_second, timeout_s=2.0, label=label_psecond)
                self._do_release("")
                print(f"[AUTO] 等待手张开 ({self.RELEASE_OPEN_DELAY}s)...")
                time.sleep(self.RELEASE_OPEN_DELAY)
                self._ag_actual_grasp_deg = {}

            # ── → Home ──
            print(f"[AUTO] === → home ===")
            self._pp_move_arm_smooth(home, duration=3.0, label="→home", slow=False)
            if not self._wait_arm_arrival(home, timeout_s=4.0, label="home"):
                print("[AUTO] ⚠ home 未完全到达")

            print("=" * 50)
            print("[AUTO] ★ Pick & Place 完成 ★")
            print("=" * 50)

        except Exception as e:
            print(f"[AUTO] ❌ {type(e).__name__}: {e}")
            import traceback
            traceback.print_exc()
        finally:
            self._ag_running = False
            self._ag_triggered = False
            self._ag_cooldown_until = time.time() + 5.0
            ctrl = read_ctrl()
            ctrl["mode"] = "manual"
            ctrl["auto_command"] = ""
            self._write_ctrl(ctrl)
            print("[AUTO] 已切回 manual（5s冷却）")

    def _wait_arm_arrival(self, target: dict, timeout_s: float = 10.0, label: str = "") -> bool:
        """等待机械臂到达目标——从仿真状态文件读实际关节位置。"""
        deadline = time.time() + timeout_s
        stable = 0
        STATE_FILE = Path("/tmp/rmg_state.json")
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})
        while time.time() < deadline:
            actual = {}
            try:
                if STATE_FILE.is_file() and time.time() - STATE_FILE.stat().st_mtime < 3.0:
                    state = json.loads(STATE_FILE.read_text())
                    phys = state.get("joint_positions_by_index", {})
                    for name, idx in dof_map.items():
                        if name in target:
                            actual[name] = float(phys.get(str(idx), 999))
            except Exception:
                pass
            if not actual:
                time.sleep(0.3)
                continue
            errs = [abs(actual.get(n, 999) - tgt) for n, tgt in target.items()]
            max_err = max(errs) if errs else 0
            if max_err < 0.08:
                stable += 1
                if stable >= 3:
                    print(f"[AUTO] ✓ {label} 到达 (max_err={max_err:.4f})")
                    return True
            else:
                stable = 0
            time.sleep(0.3)
        print(f"[AUTO] ⚠ {label} 超时 ({timeout_s}s, 继续)")
        return False

    def _run_adaptive_grasp_subprocess(self):
        """启动独立自适应抓取脚本（subprocess）。"""
        import subprocess
        script = str(Path.home() / "py/adaptive_grasp_ros2.py")
        try:
            print("[AUTO] 启动自适应抓取脚本...")
            result = subprocess.run(
                ["python3", script, "--right"],
                capture_output=False, timeout=30,
                env={**os.environ, "HOME": os.environ["HOME"]}
            )
            print(f"[AUTO] 抓取脚本退出: {result.returncode}")
        except subprocess.TimeoutExpired:
            print("[AUTO] ⚠ 抓取脚本超时")
        except Exception as e:
            print(f"[AUTO] ⚠ 抓取脚本异常: {e}")
            # fallback
            self._pp_grasp()
            print("[AUTO] 已切回 manual 模式（5s 冷却）")

    def _pp_grasp(self) -> bool:
        """自适应抓取：张开→预抓取→四指增量闭合→拇指闭合。返回 True 表示有接触。"""
        import json as _json

        def _read_hand_state():
            try:
                with open("/tmp/hand_state_right.json") as f:
                    return _json.load(f)
            except Exception:
                return {}

        def _read_forces(state: dict) -> dict[int, float]:
            forces = {}
            for fid_str, vals in state.get("tactile", {}).items():
                if len(vals) >= 1 and vals[0] > 0:
                    forces[int(fid_str)] = vals[0] / 1000.0
            return forces

        def _read_angles_deg(state: dict) -> dict[int, float]:
            angles = {}
            for jid_str, vals in state.get("joints", {}).items():
                if len(vals) >= 1:
                    angles[int(jid_str)] = vals[0] / 10.0
            return angles

        FINGER_GROUPS = {
            1: {"names": ["index_pip", "index_mcp"], "label": "食指"},
            2: {"names": ["middle_pip", "middle_mcp"], "label": "中指"},
            3: {"names": ["ring_pip", "ring_mcp"], "label": "无名指"},
            4: {"names": ["little_pip", "little_mcp"], "label": "小指"},
            0: {"names": ["thumb_mcp", "thumb_tmc_fe", "thumb_tmc_aa", "thumb_tmc_ps"], "label": "拇指"},
        }

        MAX_CLOSE_DEG = {
            "thumb_mcp": 5, "thumb_tmc_fe": 5, "thumb_tmc_aa": 75, "thumb_tmc_ps": 10,
            "index_pip": 45, "index_mcp": 40, "middle_pip": 45, "middle_mcp": 40,
            "ring_pip": 45, "ring_mcp": 40, "little_pip": 40, "little_mcp": 35, "ff_mcp_aa": 0,
        }

        # ★ 无触觉时的温和闭合角度（拇指保持预抓取位，四指轻闭）
        NO_TACTILE_CLOSE_DEG = {
            "thumb_mcp": 5, "thumb_tmc_fe": 5, "thumb_tmc_aa": 75, "thumb_tmc_ps": 10,
            "index_pip": 37, "index_mcp": 32, "middle_pip": 37, "middle_mcp": 32,
            "ring_pip": 37, "ring_mcp": 32, "little_pip": 32, "little_mcp": 27, "ff_mcp_aa": 0,
        }

        CONTACT_THRESHOLD = 0.1    # 药品轻，0.1N 即可判定接触
        STEP_DEG = 1.0              # 极小步，丝滑不可见
        STEP_SLEEP = 0.06           # 60ms/步
        GRASP_TORQUE = 12           # 抓取扭矩 %（越小越轻柔）
        PRINT_EVERY_N = 12
        try:
            hold_s = float(self._ag_hold_var.get())
        except ValueError:
            hold_s = 3.0

        # ── 阶段 0：张开 ──
        print("[AUTO] 张开手...")
        self._grasp_write_open()
        time.sleep(1.0)

        # ── 阶段 1：拇指先到位（预抓取姿态）──
        print("[AUTO] 拇指预抓取到位...")
        thumb_pre = {k: self._GRASP_PRE_GRASP_DEG[k] for k in FINGER_GROUPS[0]["names"] if k in self._GRASP_PRE_GRASP_DEG}
        self._grasp_write_joints(thumb_pre, speed=80, torque=50)
        time.sleep(1.0)  # 给拇指物理到位时间
        # 快速确认（不阻塞）
        state = _read_hand_state()
        angles = _read_angles_deg(state)
        all_vals = list(angles.values())
        if all_vals and max(abs(v) for v in all_vals) < 0.5:
            print(f"[AUTO] 拇指: 状态文件无效，跳过确认")
        else:
            id_to_name = {0: "thumb_mcp", 1: "thumb_tmc_fe", 2: "thumb_tmc_aa", 3: "thumb_tmc_ps"}
            thumb_ok = all(
                abs(angles.get(jid, 0) - thumb_pre.get(id_to_name[jid], 0)) < 5
                for jid in [0, 1, 2, 3]
            )
            print(f"[AUTO] 拇指{'已到位' if thumb_ok else '⚠ 角度偏差 (可能未到预抓取位)'}")

        # ★ 拇指到位后等 0.5s，再动四指
        print(f"[AUTO] 拇指到位，0.5s 后四指闭合...")
        time.sleep(0.5)

        # ── 阶段 2：四指闭合（有触觉→增量自适应 / 无触觉→直接到位）──
        t0 = time.time()
        current = dict(self._GRASP_PRE_GRASP_DEG)
        fingers_done = set()
        fingers_stuck = set()
        prev_angles: dict[int, float] = {}
        stuck_count: dict[int, int] = {}

        # 检测触觉是否可用：读 2 次，全零则跳过增量
        tactile_available = False
        for _ in range(2):
            f_test = _read_forces(_read_hand_state())
            if any(v > 0 for v in f_test.values()):
                tactile_available = True
                break
            time.sleep(0.1)

        if not tactile_available:
            # ── 快速模式：无触觉 → 用温和闭合位（避免捏爆）──
            print(f"[AUTO] 四指闭合: 触觉不可用，温和闭合")
            for fid in [1, 2, 3, 4]:
                for name in FINGER_GROUPS[fid]["names"]:
                    current[name] = NO_TACTILE_CLOSE_DEG.get(name, current.get(name, 0))
            self._grasp_write_joints(current, speed=60, torque=GRASP_TORQUE)
            self._hold_arm_at_grasp()
            time.sleep(0.5)
        else:
            # ── 增量模式：有触觉，逐步闭合 ──
            print(f"[AUTO] 四指增量闭合 (step={STEP_DEG}°, contact={CONTACT_THRESHOLD}N)...")
            for step in range(60):
                state = _read_hand_state()
                forces = _read_forces(state)
                angles = _read_angles_deg(state)

                for fid in [1, 2, 3, 4]:
                    if fid not in fingers_done and forces.get(fid, 0) >= CONTACT_THRESHOLD:
                        fingers_done.add(fid)
                        print(f"[AUTO]   ✓ {FINGER_GROUPS[fid]['label']} 接触! force={forces[fid]:.2f}N")

                for fid in [1, 2, 3, 4]:
                    if fid in fingers_done or fid in fingers_stuck:
                        continue
                    cur_sum = sum(angles.get(j, -1) for j in [4,5,7,8,9,10,11,12] if j in angles)
                    prev_sum = prev_angles.get(fid, -999)
                    if abs(cur_sum - prev_sum) < 0.5 and prev_sum > 0:
                        stuck_count[fid] = stuck_count.get(fid, 0) + 1
                        if stuck_count[fid] >= 3:
                            fingers_stuck.add(fid)
                            print(f"[AUTO]   ✓ {FINGER_GROUPS[fid]['label']} 堵转检测")
                    else:
                        stuck_count[fid] = 0
                    prev_angles[fid] = cur_sum

                if len(fingers_done | fingers_stuck) >= 4:
                    break

                any_moved = False
                for fid in [1, 2, 3, 4]:
                    if fid in fingers_done or fid in fingers_stuck:
                        continue
                    for name in FINGER_GROUPS[fid]["names"]:
                        cur = current.get(name, 0)
                        max_d = MAX_CLOSE_DEG.get(name, 85)
                        if cur + STEP_DEG <= max_d:
                            current[name] = cur + STEP_DEG
                            any_moved = True

                if not any_moved:
                    break

                self._grasp_write_joints(current, speed=45, torque=GRASP_TORQUE)
                self._hold_arm_at_grasp()
                if step % PRINT_EVERY_N == 0:
                    info = ", ".join(f"F{f}={forces.get(f,0):.2f}N" for f in [1,2,3,4] if forces.get(f,0) > 0)
                    print(f"[AUTO]   step {step}: {info or '无触觉'} | done={len(fingers_done|fingers_stuck)}/4")
                time.sleep(STEP_SLEEP)

            missed = {1,2,3,4} - fingers_done - fingers_stuck
            if missed:
                for fid in missed:
                    for name in FINGER_GROUPS[fid]["names"]:
                        current[name] = NO_TACTILE_CLOSE_DEG.get(name, current.get(name, 0))
                self._grasp_write_joints(current, speed=45, torque=GRASP_TORQUE)
                time.sleep(0.5)

        print(f"[AUTO] 四指闭合: {len(fingers_done|fingers_stuck) if tactile_available else 4}/4 ({time.time()-t0:.1f}s)")

        # ── 阶段 3：拇指闭合（有触觉→增量 / 无触觉→直接到位）──
        print("[AUTO] 拇指闭合...")
        THUMB_MCP_TARGET_DEG = 22.9
        current["thumb_mcp"] = THUMB_MCP_TARGET_DEG

        if not tactile_available:
            # 快速模式：温和闭合
            for name in FINGER_GROUPS[0]["names"]:
                if name == "thumb_mcp":
                    continue
                current[name] = NO_TACTILE_CLOSE_DEG.get(name, current.get(name, 0))
            self._grasp_write_joints(current, speed=60, torque=45)
            self._hold_arm_at_grasp()
            time.sleep(0.3)
        else:
            for step in range(30):
                state = _read_hand_state()
                forces = _read_forces(state)
                if forces.get(0, 0) >= CONTACT_THRESHOLD:
                    print(f"[AUTO]   ✓ 拇指接触! force={forces[0]:.2f}N")
                    break
                any_moved = False
                for name in FINGER_GROUPS[0]["names"]:
                    if name == "thumb_mcp":
                        continue
                    cur = current.get(name, 0)
                    max_d = MAX_CLOSE_DEG.get(name, 85)
                    if cur + STEP_DEG <= max_d:
                        current[name] = cur + STEP_DEG
                        any_moved = True
                if not any_moved:
                    break
                self._grasp_write_joints(current, speed=45, torque=GRASP_TORQUE)
                self._hold_arm_at_grasp()
                time.sleep(STEP_SLEEP)

            for name in FINGER_GROUPS[0]["names"]:
                if name == "thumb_mcp":
                    continue
                current[name] = NO_TACTILE_CLOSE_DEG.get(name, current.get(name, 0))
        self._grasp_write_joints(current, speed=60, torque=45)
        self._hold_arm_at_grasp()
        time.sleep(0.3)

        print(f"[AUTO] 闭合完成 ({time.time()-t0:.1f}s)")

        # ── 确认到位：快速检测状态文件是否可用 ──
        state = _read_hand_state()
        angles = _read_angles_deg(state)
        all_vals = list(angles.values())
        # 如果大部分关节读数 < 2° 但目标 > 10°，说明状态文件不可靠
        near_zero = sum(1 for v in all_vals if abs(v) < 2.0) if all_vals else 0
        if near_zero >= len(all_vals) * 0.7 and any(
            v > 10 for v in current.values()
        ):
            print(f"[AUTO] 手状态不可靠 ({near_zero}/{len(all_vals)} 关节≈0)，固定等待 1.5s")
            self._grasp_write_joints(current, speed=60, torque=GRASP_TORQUE)
            self._hold_arm_at_grasp()
            time.sleep(1.5)
        elif all_vals:
            # 状态可用 → 正常确认
            print(f"[AUTO] 等待手部电机到达目标位...")
            sim_to_jid = {
                sn: (ra - JOINT_REG_START) // 2
                for sn, ra in _G5_REG_MAP.items()
            }
            for _ in range(6):  # 最多 3s
                self._grasp_write_joints(current, speed=60, torque=GRASP_TORQUE)
                self._hold_arm_at_grasp()
                time.sleep(0.5)
                state = _read_hand_state()
                angles = _read_angles_deg(state)
                if not angles:
                    continue
                errs = []
                for sim_name, target_deg in current.items():
                    jid = sim_to_jid.get(sim_name)
                    if jid is None or jid not in angles:
                        continue
                    actual = angles[jid]
                    err = abs(actual - target_deg)
                    if err > 5.0:
                        errs.append(f"{sim_name}:{actual:.0f}→{target_deg:.0f}")
                if not errs:
                    print(f"[AUTO]   ✓ 所有关节已到达目标")
                    break
                print(f"[AUTO]   偏差>{len(errs)}关节: {', '.join(errs[:4])}")
        else:
            print(f"[AUTO] 手状态为空，固定等待 1.5s")
            self._grasp_write_joints(current, speed=60, torque=GRASP_TORQUE)
            self._hold_arm_at_grasp()
            time.sleep(1.5)

        forces = _read_forces(_read_hand_state())
        total_f = sum(forces.values())
        print(f"[AUTO] 保持完成，力: {forces} total={total_f:.2f}N")

        total_contacted = len(fingers_done | fingers_stuck)
        ok = total_contacted >= 2  # 药品轻，只要有2指以上接触即算成功
        print(f"[AUTO] 抓取结果: {total_contacted}指接触 total_f={total_f:.2f}N → {'✓' if ok else '⚠'}")

        # ★ 保存实际抓取角度 → 搬运阶段用实际角度 hold，避免覆盖自适应闭合结果
        self._ag_actual_grasp_deg = dict(current)
        print(f"[AUTO] 已保存实际抓取角度 ({len(self._ag_actual_grasp_deg)} 关节)")

        return ok

    def _hold_arm_at_grasp(self):
        """持续发机械臂当前抓取位，防止抓取期间落臂。"""
        self._hold_arm_at_pose(self._ag_active_grasp)

    def _hold_arm_at_pose(self, pose: dict):
        """持续发指定关节姿态到 control.json。"""
        if not pose:
            return
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})
        if not dof_map:
            dof_map = self._dof_name_map
        if dof_map:
            self._dof_name_map = dof_map
        if not dof_map:
            return
        jt = {}
        for name, rad in pose.items():
            if name in dof_map:
                jt[str(dof_map[name])] = rad
        ctrl["joint_targets_by_index"] = jt
        ctrl["dof_name_map"] = dof_map  # ★ 防止丢失
        ctrl["ros2_vel_limit_arm"] = 0.08
        ctrl["arm_real_speed"] = 0.08
        ctrl["mode"] = "manual"
        self._write_ctrl(ctrl)

    def _pp_move_arm_smooth(self, target_pose: dict, duration: float, label: str, slow: bool = False):
        """平滑移动机械臂（插值、缓入缓出），不保持手。"""
        print(f"[AUTO] 机械臂{label} ({duration}s, 平滑插值)")
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})
        if not dof_map:
            dof_map = self._dof_name_map   # 回退到缓存
        if dof_map:
            self._dof_name_map = dof_map   # 更新缓存
        else:
            print(f"[AUTO] ⚠ dof_name_map 为空，{label} 无法执行（仅sleep）")
            time.sleep(duration)
            return

        start_pose = {name: self.targets.get(name, 0.0) for name in target_pose}
        steps = max(int(duration / 0.15), 1)
        for i in range(steps):
            t = (i + 1) / steps
            t_smooth = t * t * (3 - 2 * t)  # 缓入缓出

            jt = {}
            interp = {}
            for name, rad in target_pose.items():
                if name in dof_map:
                    cur = start_pose[name] + (rad - start_pose[name]) * t_smooth
                    jt[str(dof_map[name])] = cur
                    interp[name] = cur

            ctrl["mode"] = "manual"
            ctrl["joint_targets_by_index"] = jt
            ctrl["dof_name_map"] = dof_map  # ★ 确保 dof_name_map 不丢失
            vel = 0.02 if slow else 0.06
            ctrl["ros2_vel_limit_arm"] = vel
            ctrl["arm_real_speed"] = vel
            self._write_ctrl(ctrl)

            self._programmatic = True
            try:
                for name, rad in interp.items():
                    if name in self.slider_vars:
                        self.slider_vars[name].set(rad)
                        self.targets[name] = rad
            finally:
                self._programmatic = False

            time.sleep(0.15)
            # ★ 保活策略：每 1.5s 刷新一次 open 位置（2 帧），其余步只发 mode（1 帧）
            if i % 10 == 0:
                self._grasp_write_open()
            else:
                self._bridge_write_mode(0)
            if self._pp_stop:
                print(f"[AUTO] ⚠ {label} 被停止")
                break

    def _pp_move_arm_releasing(self, target_pose: dict, duration: float, label: str):
        """平滑移动机械臂到放置位 + 过程中逐步张开手。

        与 _pp_move_arm_with_hold 的区别：每步发 OPEN 而非 HOLD，
        让手在降落过程中就开始张开，避免到位后才开始解算导致延迟。
        """
        print(f"[AUTO] 机械臂{label} ({duration}s, 平滑+释放手中)")
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})
        if not dof_map:
            dof_map = self._dof_name_map
        if dof_map:
            self._dof_name_map = dof_map
        else:
            print(f"[AUTO] ⚠ dof_name_map 为空，{label} 无法执行（仅sleep）")
            time.sleep(duration)
            return

        start_pose = {name: self.targets.get(name, 0.0) for name in target_pose}
        steps = max(int(duration / 0.15), 1)
        for i in range(steps):
            t = (i + 1) / steps
            t_smooth = t * t * (3 - 2 * t)

            jt = {}
            interp = {}
            for name, rad in target_pose.items():
                if name in dof_map:
                    cur = start_pose[name] + (rad - start_pose[name]) * t_smooth
                    jt[str(dof_map[name])] = cur
                    interp[name] = cur

            ctrl["mode"] = "manual"
            ctrl["joint_targets_by_index"] = jt
            ctrl["dof_name_map"] = dof_map
            ctrl["ros2_vel_limit_arm"] = 0.08
            ctrl["arm_real_speed"] = 0.08
            self._write_ctrl(ctrl)

            self._programmatic = True
            try:
                for name, rad in interp.items():
                    if name in self.slider_vars:
                        self.slider_vars[name].set(rad)
                        self.targets[name] = rad
            finally:
                self._programmatic = False

            time.sleep(0.15)
            # ★ 每步都发 OPEN（非 hold），让手在降落过程中提前张开
            if i % 5 == 0:
                self._grasp_write_open()
            else:
                self._bridge_write_mode(0)
            if self._pp_stop:
                print(f"[AUTO] ⚠ {label} 被停止")
                break

    def _pp_move_arm_passive(self, target_pose: dict, duration: float, label: str):
        """平滑移动机械臂 + 仅发 mode=0 保活（不写手位置）。

        手被动保持上一次抓取闭合的关节角度。
        PTY 缓冲区不积压位置帧 → 到达放置位后 OPEN 命令立即执行。
        """
        print(f"[AUTO] 机械臂{label} ({duration}s, 被动保持)")
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})
        if not dof_map:
            dof_map = self._dof_name_map
        if dof_map:
            self._dof_name_map = dof_map
        else:
            print(f"[AUTO] ⚠ dof_name_map 为空，{label} 无法执行（仅sleep）")
            time.sleep(duration)
            return

        start_pose = {name: self.targets.get(name, 0.0) for name in target_pose}
        steps = max(int(duration / 0.15), 1)
        for i in range(steps):
            t = (i + 1) / steps
            t_smooth = t * t * (3 - 2 * t)

            jt = {}
            interp = {}
            for name, rad in target_pose.items():
                if name in dof_map:
                    cur = start_pose[name] + (rad - start_pose[name]) * t_smooth
                    jt[str(dof_map[name])] = cur
                    interp[name] = cur

            ctrl["mode"] = "manual"
            ctrl["joint_targets_by_index"] = jt
            ctrl["dof_name_map"] = dof_map
            ctrl["ros2_vel_limit_arm"] = 0.08
            ctrl["arm_real_speed"] = 0.08
            self._write_ctrl(ctrl)

            self._programmatic = True
            try:
                for name, rad in interp.items():
                    if name in self.slider_vars:
                        self.slider_vars[name].set(rad)
                        self.targets[name] = rad
            finally:
                self._programmatic = False

            time.sleep(0.15)
            # ★ 只发 mode=0 保活，不写关节位置 → PTY 缓冲区几乎为空
            self._bridge_write_mode(0)
            if self._pp_stop:
                print(f"[AUTO] ⚠ {label} 被停止")
                break

    def _pp_move_arm_with_hold(self, target_pose: dict, duration: float, label: str, slow: bool = False):
        """平滑移动机械臂（插值）+ 持续发手保持指令。"""
        print(f"[AUTO] 机械臂{label} ({duration}s, 平滑+保持抓握)")
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})
        if not dof_map:
            dof_map = self._dof_name_map   # 回退到缓存
        if dof_map:
            self._dof_name_map = dof_map   # 更新缓存
        else:
            print(f"[AUTO] ⚠ dof_name_map 为空，{label} 无法执行（仅sleep）")
            time.sleep(duration)
            return

        # 记录起始位置
        start_pose = {name: self.targets.get(name, 0.0) for name in target_pose}

        # 平滑插值步数
        steps = max(int(duration / 0.15), 1)  # 每 150ms 一小步
        for i in range(steps):
            t = (i + 1) / steps  # 0→1
            # 缓入缓出
            t_smooth = t * t * (3 - 2 * t)

            jt = {}
            interp = {}
            for name, rad in target_pose.items():
                if name in dof_map:
                    cur = start_pose[name] + (rad - start_pose[name]) * t_smooth
                    jt[str(dof_map[name])] = cur
                    interp[name] = cur

            ctrl["mode"] = "manual"
            ctrl["joint_targets_by_index"] = jt
            ctrl["dof_name_map"] = dof_map  # ★ 确保 dof_name_map 不丢失
            ctrl["ros2_vel_limit_arm"] = 0.08  # 很慢
            ctrl["arm_real_speed"] = 0.08
            self._write_ctrl(ctrl)

            self._programmatic = True
            try:
                for name, rad in interp.items():
                    if name in self.slider_vars:
                        self.slider_vars[name].set(rad)
                        self.targets[name] = rad
            finally:
                self._programmatic = False

            time.sleep(0.15)
            # ★ 保活策略：每步发 mode register（1 帧），每 1.5s 刷新一次手位置（2 帧）
            #    避免每步全量写导致 PTY 帧洪水
            if i % 10 == 0:
                self._grasp_write_hold_position()   # 全量位置刷新
            else:
                self._bridge_write_mode(0)           # mode-only 保活
            if self._pp_stop:
                print(f"[AUTO] ⚠ {label} 被停止")
                break

    def _pp_move_arm(self, target_pose: dict, duration: float, label: str, slow: bool = False):
        """移动机械臂到目标位姿，更新滑块 + 发送 ROS2。slow=True 时压低速度。"""
        print(f"[AUTO] 机械臂{label} ({duration}s)" + (" [慢速]" if slow else ""))
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})
        if not dof_map:
            dof_map = self._dof_name_map
        if dof_map:
            self._dof_name_map = dof_map
        if not dof_map:
            print("[AUTO] ⚠ dof_name_map 为空，跳过臂移动")
            time.sleep(duration)
            return

        # 写入 control.json 供 arm_direct_publisher 读取
        jt = {}
        for name, rad in target_pose.items():
            if name in dof_map:
                jt[str(dof_map[name])] = rad
        vel = 0.15 if slow else 0.5
        ctrl["mode"] = "manual"
        ctrl["joint_targets_by_index"] = jt
        ctrl["dof_name_map"] = dof_map
        ctrl["ros2_vel_limit_arm"] = vel
        ctrl["arm_real_speed"] = vel
        self._write_ctrl(ctrl)

        # 更新 GUI 滑块
        self._programmatic = True
        try:
            for name, rad in target_pose.items():
                if name in self.slider_vars:
                    self.slider_vars[name].set(rad)
                    self.targets[name] = rad
                    self._slider_base[name] = rad
        finally:
            self._programmatic = False

        # 等待臂移动完成（简单 sleep + 逐步更新）
        steps = int(duration / 0.1)
        for _ in range(steps):
            time.sleep(0.1)
            if self._pp_stop:
                break

    # ── 抓取子步骤（走 Bridge 写通道，无读数）──

    # ★ 手指关节 0° = 完全张开（硬件下限）。
    #    唤醒已由 _GRASP_WAKE_DEG 完成，0° 不会有 STOPPED 问题。
    _GRASP_OPEN_JOINTS_DEG = {
        "thumb_mcp": 5, "thumb_tmc_fe": 8, "thumb_tmc_aa": 55, "thumb_tmc_ps": 8,
        "index_pip": 0, "index_mcp": 0, "ff_mcp_aa": 0,
        "middle_pip": 0, "middle_mcp": 0,
        "ring_pip": 0, "ring_mcp": 0,
        "little_pip": 0, "little_mcp": 0,
    }

    # 用于唤醒 STOPPED 手的非零角度（参照 _bridge_wake 的 20°）
    _GRASP_WAKE_DEG = {
        "thumb_mcp": 15, "thumb_tmc_fe": 15, "thumb_tmc_aa": 20, "thumb_tmc_ps": 10,
        "index_pip": 15, "index_mcp": 15, "ff_mcp_aa": 0,
        "middle_pip": 15, "middle_mcp": 15,
        "ring_pip": 15, "ring_mcp": 15,
        "little_pip": 15, "little_mcp": 15,
    }

    # ★ 实际抓取结果（自适应抓取完成后的关节角度），避免 hold 覆盖
    _ag_actual_grasp_deg: dict = {}

    # 分步释放：先四指张开，拇指保持抓握 → 再拇指张开
    _GRASP_RELEASE_FINGERS_DEG = {
        "thumb_mcp": 34, "thumb_tmc_fe": 23, "thumb_tmc_aa": 58, "thumb_tmc_ps": 31.5,
        "index_pip": 0, "index_mcp": 0, "ff_mcp_aa": 0,
        "middle_pip": 0, "middle_mcp": 0,
        "ring_pip": 0, "ring_mcp": 0,
        "little_pip": 0, "little_mcp": 0,
    }

    # ── 抓取位姿参数（根据水瓶大小和手位置调整）──

    # 预抓取：拇指到对掌位 + 四指半开
    #   拇指 aa=87°(对掌) mcp=5° fe=5° ps=10°
    _GRASP_PRE_GRASP_DEG = {
        "thumb_mcp": 5.0, "thumb_tmc_fe": 5.0, "thumb_tmc_aa": 75.0, "thumb_tmc_ps": 10.0,
        "index_pip": 35, "index_mcp": 30, "ff_mcp_aa": 0,
        "middle_pip": 35, "middle_mcp": 30,
        "ring_pip": 35, "ring_mcp": 30,
        "little_pip": 30, "little_mcp": 25,
    }

    # 闭合：柔和接触，不过度捏紧
    _GRASP_CLOSE_DEG = {
        "thumb_mcp": 5, "thumb_tmc_fe": 5, "thumb_tmc_aa": 75, "thumb_tmc_ps": 10,
        "index_pip": 37, "index_mcp": 32, "ff_mcp_aa": 0,
        "middle_pip": 37, "middle_mcp": 32,
        "ring_pip": 37, "ring_mcp": 32,
        "little_pip": 32, "little_mcp": 27,
    }
    _GRASP_CLOSE_SPEED = 45    # 闭合速度
    _GRASP_CLOSE_TORQUE = 30   # 闭合扭矩（轻柔不捏爆）

    # 保持：轻柔维持
    _GRASP_HOLD_DEG = {
        "thumb_mcp": 5, "thumb_tmc_fe": 5, "thumb_tmc_aa": 75, "thumb_tmc_ps": 10,
        "index_pip": 37, "index_mcp": 32, "ff_mcp_aa": 0,
        "middle_pip": 37, "middle_mcp": 32,
        "ring_pip": 37, "ring_mcp": 32,
        "little_pip": 32, "little_mcp": 27,
    }
    _GRASP_HOLD_TORQUE = 15    # 保持扭矩

    def _grasp_write_open(self):
        self._grasp_write_joints(self._GRASP_OPEN_JOINTS_DEG, speed=80, torque=80)

    def _grasp_write_pre_grasp(self):
        self._grasp_write_joints(self._GRASP_PRE_GRASP_DEG, speed=80, torque=50)

    def _grasp_write_close_position(self):
        self._grasp_write_joints(self._GRASP_CLOSE_DEG,
                                 speed=self._GRASP_CLOSE_SPEED,
                                 torque=self._GRASP_CLOSE_TORQUE)

    def _grasp_write_hold_position(self):
        """保持抓握：优先用自适应抓取实际角度，避免覆盖闭合结果。"""
        if self._ag_actual_grasp_deg:
            self._grasp_write_joints(self._ag_actual_grasp_deg,
                                     speed=80,
                                     torque=self._GRASP_HOLD_TORQUE)
        else:
            self._grasp_write_joints(self._GRASP_HOLD_DEG,
                                     speed=100,
                                     torque=self._GRASP_HOLD_TORQUE)

    def _grasp_write_joints(self, joint_deg: dict, speed: int, torque: int):
        """走 Bridge 写通道发送位置指令。"""
        if self.hw_mode == "bridge" and self._bridge_connected and self._bridge_fd is not None:
            self._bridge_write_grasp_joints(joint_deg, speed, torque, mode_pos=True)
        elif self._hand_connected and self._ghand is not None:
            cmds = []
            for sim_name, hand_name in SIM_TO_HAND.items():
                jid = HAND_JOINT_MAP.get(hand_name)
                deg = joint_deg.get(sim_name)
                if jid is None or deg is None:
                    continue
                cmds.append(JointCommand(id=jid, angle=deg,
                            speed=speed, torque=torque))
            if cmds:
                self._ghand.move_joints(cmds)

    def _grasp_write_torque_joints(self, joint_torque: dict):
        """走 Bridge 写通道发送力矩指令。"""
        if self.hw_mode == "bridge" and self._bridge_connected and self._bridge_fd is not None:
            self._bridge_write_grasp_joints(joint_torque, speed=0, torque=100, mode_pos=False)
        elif self._hand_connected and self._ghand is not None:
            from ghand import CtrlMode as CM
            cmds = []
            for sim_name, hand_name in SIM_TO_HAND.items():
                jid = HAND_JOINT_MAP.get(hand_name)
                t = joint_torque.get(sim_name)
                if jid is None or t is None:
                    continue
                cmds.append(JointCommand(id=jid, torque=t))
            if cmds:
                self._ghand.move_joints(cmds, mode=CM.TORQUE)

    def _bridge_force_wake(self):
        """强制唤醒手：STOP → POSITION，确保手在 RUNNING 状态。

        大量快速写入可能导致手进入 STOPPED，之后所有位置命令被忽略。
        在释放前调用此方法可重置手状态。
        """
        if SIM_ONLY or self._bridge_fd is None:
            return
        try:
            # STOP
            pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, 0x0004)
            pkt += struct.pack('<H', _crc16(pkt))
            os.write(self._bridge_fd, pkt)
            time.sleep(0.3)
            # POSITION
            pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, 0x0000)
            pkt += struct.pack('<H', _crc16(pkt))
            os.write(self._bridge_fd, pkt)
            time.sleep(0.2)
            print(f"[WAKE] STOP → POSITION 唤醒完成")
        except OSError as e:
            print(f"[WAKE] 唤醒失败: {e}")

    def _bridge_write_mode(self, mode: int):
        """写模式寄存器: 0=POSITION, 2=TORQUE。"""
        if SIM_ONLY or self._bridge_fd is None:
            return
        try:
            pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, mode)
            pkt += struct.pack('<H', _crc16(pkt))
            os.write(self._bridge_fd, pkt)
        except OSError as e:
            print(f"[GRASP] 写模式失败: {e}")

    def _bridge_sync_wait(self, duration: float = 1.5, label: str = ""):
        """PTY 缓冲同步：排空 ACK → 发轻量 mode 帧 → 等待 relay 消化积压命令。

        在阶段切换时调用（抓取完成→搬运、搬运→释放），确保之前的大量写命令
        已被 relay 处理完毕，避免释放（张开）命令被积压队列延迟执行。
        """
        if SIM_ONLY or self._bridge_fd is None or not self._bridge_connected:
            time.sleep(duration)
            return
        import select as _sel
        t0 = time.time()
        drained_bytes = 0
        # ── 1) 排空读缓冲区（ACK 帧）──
        while time.time() - t0 < 0.5:
            try:
                ready, _, _ = _sel.select([self._bridge_fd], [], [], 0.15)
                if ready:
                    while True:
                        try:
                            data = os.read(self._bridge_fd, 4096)
                            if not data:
                                break
                            drained_bytes += len(data)
                        except BlockingIOError:
                            break
                else:
                    break  # 0.15s 内无数据 → 已排空
            except OSError:
                break
        # ── 2) 发轻量 mode=0 保活帧（避免手超时 STOPPED）──
        self._bridge_write_mode(0)
        # ── 3) 等待 relay 消化队列 ──
        time.sleep(duration)
        elapsed = time.time() - t0
        tag = f"[{label}]" if label else ""
        print(f"[SYNC]{tag} PTY同步: 排空 {drained_bytes}B + 等待 {duration}s (总 {elapsed:.1f}s)")

    def _bridge_write_joint_direct(self, sim_name: str, deg: float, speed: int, torque: int):
        """逐关节直写（同时写模式，确保不被 batch 吞掉）。"""
        reg_addr = _G5_REG_MAP.get(sim_name)
        if reg_addr is None:
            return
        try:
            # 先写模式
            pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, 0x0000)
            pkt += struct.pack('<H', _crc16(pkt))
            os.write(self._bridge_fd, pkt)
            # 写关节
            angle_raw = int(deg * 10) & 0xFFFF
            reg1 = ((speed & 0xFF) << 8) | (torque & 0xFF)
            body = struct.pack('>HH', angle_raw, reg1)
            header = struct.pack('>BBHHB', GHAND_SLAVE_ID, 0x10, reg_addr, 2, 4)
            frame = header + body
            frame += struct.pack('<H', _crc16(frame))
            os.write(self._bridge_fd, frame)
        except OSError as e:
            print(f"[GRASP] 直写 {sim_name} 失败: {e}")

    def _bridge_write_grasp_joints(self, joint_deg: dict, speed: int, torque: int, mode_pos: bool):
        """Bridge 模式：先发关节 → 再切 mode，避免 POSITION 模式下锁死闭合位。

        ★ 顺序很重要：先让关节到目标角度，再切 POSITION 模式。
           否则 mode 先到 → 手在闭合位锁死 → 关节指令后到也无法移动。
        """
        self._last_bridge_write = time.time()
        try:
            num_regs = 26
            reg_data = [0] * num_regs
            sp_tq = ((speed & 0xFF) << 8) | (torque & 0xFF)

            for sim_name, deg_or_torque in joint_deg.items():
                hand_name = SIM_TO_HAND.get(sim_name)
                if hand_name is None:
                    continue
                reg_addr = _G5_REG_MAP.get(hand_name)
                if reg_addr is None:
                    continue
                offset = reg_addr - JOINT_REG_START
                if mode_pos:
                    angle_raw = int(deg_or_torque * 10)
                    reg_data[offset] = angle_raw & 0xFFFF
                    reg_data[offset + 1] = sp_tq
                    self._last_sent[hand_name] = float(deg_or_torque)
                else:
                    reg_data[offset] = 0
                    reg_data[offset + 1] = int(deg_or_torque) & 0xFFFF

            # ── 1) 先发关节角度（26 寄存器，0x0011~0x002A）──
            byte_count = num_regs * 2
            header = struct.pack('>BBHHB', GHAND_SLAVE_ID, 0x10,
                                 JOINT_REG_START, num_regs, byte_count)
            data_bytes = b''.join(struct.pack('>H', r & 0xFFFF) for r in reg_data)
            frame = header + data_bytes
            frame += struct.pack('<H', _crc16(frame))
            os.write(self._bridge_fd, frame)

            # ── 2) 等 relay batch flush（gen3: 1ms timer + 7包ROS2）──
            time.sleep(0.005)

            # ── 3) 再发 mode（关节就位后才切 POSITION）──
            if mode_pos:
                mode_val = 0x0000  # POSITION
            else:
                mode_val = 0x0002  # TORQUE
            pkt = struct.pack('>BBHH', GHAND_SLAVE_ID, 0x06, MODE_REGISTER, mode_val)
            pkt += struct.pack('<H', _crc16(pkt))
            os.write(self._bridge_fd, pkt)
        except OSError as e:
            print(f"[GRASP] Bridge 写失败: {e}")

    def _execute_sdk_grasp(self):
        """SDK 自适应抓取（走 socat PTY → 轮询 relay，有触觉反馈）。

        失败自动 fallback 到简单位置抓取。
        """
        pty_path = "/tmp/ghand_tty_right_sdk"
        if not os.path.exists(pty_path) or not HAS_GHAND_SDK:
            print("[GRASP] SDK 不可用，走简单位置抓取")
            self._execute_pick_and_place()
            return

        # 暂停 GUI 写手，避免跟 SDK 冲突
        self._ag_running = True
        hand = None
        try:
            print("[GRASP] SDK 自适应抓取（触觉反馈）...")
            hand = GHand(ProductType.G5, CommType.RS485)
            if not hand.open(pty_path):
                raise RuntimeError("SDK 连接 PTY 失败")

            hand.tactile_open()
            hand.tactile_zero()
            print("[GRASP] SDK 已连接，触觉就绪")

            from ghand import TactileSensorId as TID
            from adaptive_grasp import AdaptiveGrasper, AdaptiveGraspConfig

            config = AdaptiveGraspConfig(
                default_object="mineral_water_bottle_500ml",
                active_fingers={TID.FF, TID.MF, TID.RF, TID.LF},
                release_hold_time_s=5.0,
                hold_command_mode="position",
                max_torque=80,
                thumb_aux_torque=0,
                enable_visualization=False,
            )
            grasper = AdaptiveGrasper(hand=hand, config=config)
            ok = grasper.grasp_core()
            if ok:
                print("[GRASP] ✓ 自适应抓取成功，进入保持...")
                grasper.wait_for_completion()
                print("[GRASP] ✓ 完成")
            else:
                print(f"[GRASP] ❌ grasp_core 失败: {grasper.get_state().value}")

        except Exception as e:
            print(f"[GRASP] SDK 异常: {e}，fallback 简单位置抓取")
            import traceback; traceback.print_exc()
            self._ag_running = False
            self._execute_pick_and_place()
        finally:
            if hand:
                try: hand.close()
                except: pass
            self._ag_running = False
            self._ag_triggered = False

    # ── 手动触发自适应抓取（按钮） ──

    def _manual_adaptive_grasp(self):
        """手动触发：启动独立自适应抓取脚本。"""
        if self._ag_running:
            print("[AUTO] 已在执行中，忽略")
            return
        if SIM_ONLY:
            print("[SIM_ONLY] 仿真模式，自适应抓取不可用")
            return
        self._ag_running = True
        print("[AUTO] 启动自适应抓取 (GUI bridge)...")
        threading.Thread(target=self._pp_grasp, daemon=True).start()

    def _run_adaptive_grasp_script(self, no_release: bool = False):
        import subprocess
        script = str(Path.home() / "py/adaptive_grasp_ros2.py")
        obj = self._ag_obj_var.get()
        hold_s = self._ag_hold_var.get()
        args = ["python3", script, "--right", obj, hold_s]
        if no_release:
            args.append("--no-release")
        try:
            result = subprocess.run(
                args,
                capture_output=False,
                timeout=60,
                env={**os.environ, "HOME": os.environ["HOME"]}
            )
            print(f"[AUTO] 脚本退出: {result.returncode}")
        except subprocess.TimeoutExpired:
            print("[AUTO] 脚本超时")
        except Exception as e:
            print(f"[AUTO] 脚本异常: {e}")
        finally:
            self._ag_running = False
            self._ag_triggered = False

    # ── 录制 / 回放 ─────────────────────────────────────

    # ── 目标位姿加载（泛化，4个位置共用） ──────────────────

    def _load_sliders_to(self, var_dict: dict[str, tk.StringVar]):
        """从当前 GUI 滑块值（rad）填充目标位姿输入框（°）。"""
        for jname in self.arm_names:
            rad = self.targets.get(jname, 0.0)
            var_dict[jname].set(f"{math.degrees(rad):.2f}")
        print("[AUTO] 已从滑块读取（°）")

    def _load_recording_to(self, var_dict: dict[str, tk.StringVar]):
        """从录制文件最后一帧填充目标位姿输入框（rad→°）。"""
        targets = self._load_recording_target()
        if targets:
            for jname, rad in targets.items():
                if jname in var_dict:
                    var_dict[jname].set(f"{math.degrees(rad):.2f}")
            print(f"[AUTO] 已从录制加载 ({len(targets)} 关节)")
        else:
            print("[AUTO] ⚠ 录制文件无有效数据")

    def _load_file_to(self, var_dict: dict[str, tk.StringVar], file_path: str):
        """从 .txt 文件读取关节角度（°）填充目标位姿输入框。"""
        try:
            targets = {}
            with open(file_path) as f:
                for line in f:
                    line = line.split("#")[0].strip()
                    if "=" not in line:
                        continue
                    k, v = line.split("=", 1)
                    k, v = k.strip(), v.strip()
                    if k in var_dict:
                        targets[k] = float(v)
            for jname, deg in targets.items():
                var_dict[jname].set(f"{deg:.2f}")
            print(f"[AUTO] 已从文件加载 ({len(targets)} 关节, °)")
        except FileNotFoundError:
            print(f"[AUTO] ⚠ 文件不存在: {file_path}")
        except Exception as e:
            print(f"[AUTO] ⚠ 文件加载失败: {e}")

    def _get_targets_from(self, var_dict: dict[str, tk.StringVar]) -> dict[str, float]:
        """从 GUI 输入框读取关节角度（°→rad），返回 {joint_name: rad}。"""
        targets = {}
        for jname in self.arm_names:
            try:
                targets[jname] = math.radians(float(var_dict[jname].get()))
            except ValueError:
                targets[jname] = 0.0
        return targets

    def _start_demo(self):
        obj = self._ag_obj_var.get()
        # Save HOME = current arm positions
        self._ag_home = {name: self.targets.get(name, 0.0) for name in self.arm_names}
        print(f"[AUTO] Home 已保存: {len(self._ag_home)} 关节")
        # 读取目标位姿
        self._ag_grasp1 = self._get_targets_from(self._grasp1_vars)
        self._ag_place1 = self._get_targets_from(self._place1_vars)
        self._ag_grasp2 = self._get_targets_from(self._grasp2_vars)
        self._ag_place2 = self._get_targets_from(self._place2_vars)
        # 验证非空
        use_g1 = self._use_grasp1_var.get()
        use_g2 = self._use_grasp2_var.get()
        use_p1 = self._use_place1_var.get()
        use_p2 = self._use_place2_var.get()
        if not use_g1 and not use_g2:
            print("[AUTO] ⚠ 未勾选任何抓取位")
            return
        if not use_p1 and not use_p2:
            print("[AUTO] ⚠ 未勾选任何放置位")
            return
        use_place = self._ag_place1 if use_p1 else self._ag_place2  # 单放置位时共用
        if not use_p1 and use_p2:
            use_place = self._ag_place2
        checks = []
        if use_g1:
            checks.append(("抓取位1", self._ag_grasp1))
        if use_g2:
            checks.append(("抓取位2", self._ag_grasp2))
        if use_p1:
            checks.append(("放置位1", self._ag_place1))
        if use_p2:
            checks.append(("放置位2", self._ag_place2))
        for label, target in checks:
            if not target or all(abs(v) < 0.001 for v in target.values()):
                print(f"[AUTO] ⚠ {label} 全为0! 请先输入或加载位姿")
                return
        # 初始化 dof_name_map 缓存
        ctrl = read_ctrl()
        if ctrl.get("dof_name_map"):
            self._dof_name_map = ctrl["dof_name_map"]
        # 启动
        self._ag_running = True
        self._pp_stop = False
        print(f"[AUTO] 自动抓取 — 物体={obj}")
        if use_g1:
            print(f"  抓取1: { {k: round(math.degrees(v),1) for k,v in self._ag_grasp1.items()} }")
            print(f"  放置1: { {k: round(math.degrees(v),1) for k,v in self._ag_place1.items()} }")
        if use_g2:
            print(f"  抓取2: { {k: round(math.degrees(v),1) for k,v in self._ag_grasp2.items()} }")
            print(f"  放置2: { {k: round(math.degrees(v),1) for k,v in self._ag_place2.items()} }")
        threading.Thread(target=self._execute_pick_and_place, daemon=True).start()

    def _load_recording_target(self) -> dict[str, float]:
        """读取录制文件最后一帧的臂关节角度作为目标。"""
        try:
            data = json.loads(RECORD_FILE.read_text())
            traj = data.get("trajectory", [])
            if not traj:
                return {}
            last_frame = traj[-1]
            joints = last_frame.get("joints", [])
            if not joints:
                return {}
            targets = {}
            ctrl = read_ctrl()
            dof_map = ctrl.get("dof_name_map", {})
            for name in self.arm_names:
                if name in dof_map:
                    idx = int(dof_map[name])
                    if idx < len(joints):
                        targets[name] = float(joints[idx])
            print(f"[AUTO] 录制目标: {len(targets)} 个臂关节 (从 {len(joints)} 个DOF)")
            return targets
        except Exception as e:
            print(f"[AUTO] 读取录制目标失败: {e}")
            return {}

    def _stop_demo(self):
        self._pp_stop = True
        ctrl = read_ctrl()
        ctrl["mode"] = "manual"
        ctrl["auto_command"] = "stop"
        self._write_ctrl(ctrl)

    def _start_record(self):
        ctrl = read_ctrl()
        ctrl["record_command"] = "start_record"
        self._write_ctrl(ctrl)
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

    def _update_rec_file_status(self):
        if RECORD_FILE.exists():
            try:
                data = json.loads(RECORD_FILE.read_text())
                n = data.get("frame_count", 0)
                v = data.get("format_version", 1)
                self.rec_file_var.set(f"Recording: {n} frames (v{v})")
            except Exception:
                self.rec_file_var.set("Recording: exists")
        else:
            self.rec_file_var.set("No recording")

    # ── 物体控制 ─────────────────────────────────────────

    def _freeze_obj(self):
        self._write_obj_ctrl({"command": "freeze"})

    def _unfreeze_obj(self):
        self._write_obj_ctrl({"command": "unfreeze"})

    def _reset_obj(self):
        self._write_obj_ctrl({"command": "reset"})

    @staticmethod
    def _write_obj_ctrl(data: dict):
        tmp = OBJ_CTRL_FILE.with_suffix(".tmp")
        with tmp.open("w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
        os.replace(tmp, OBJ_CTRL_FILE)


def main():
    root = tk.Tk()
    app = DirectControlGUI(root)

    def on_close():
        app._bridge_drain_running = False
        if app._ghand and app._hand_connected:
            try:
                app._ghand.close()
            except Exception:
                pass
        if app._bridge_fd is not None:
            try:
                os.close(app._bridge_fd)
            except Exception:
                pass
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
