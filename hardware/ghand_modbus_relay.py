#!/usr/bin/env python3
"""GHand Modbus RTU → ROS2 中继（Mode B 用）。

创建虚拟串口 /tmp/ghand_tty，SDK 连它。
中继解析 Modbus RTU 帧，通过 ROS2 发给 rm_driver，
rm_driver → TCP → 机械臂控制器 → 工具 RS485 → 灵巧手。

=== 优化说明 ===

针对 GUI 直写模式的优化（GUI 一帧写 26 个寄存器）：
  1. batch 超时从 20ms 降到 5ms —— GUI 直写模式下通常只有 1 帧，
     无需长时间等待更多帧到来。
  2. 块拆分优化：连续寄存器尽量合为最大块，减少 rm_driver 调用次数。
     gen4: 一次最多 100 个寄存器，26 个寄存器 1 次搞定。
     gen3: 每次最多 10 个寄存器，26 个寄存器需要 3 次。
  3. ACK 立即返回，不等 ROS2 结果。
  4. 增加速率统计日志，方便调试延迟。

用法:
  python3 ghand_modbus_relay.py                # 默认 4 代控制器
  python3 ghand_modbus_relay.py --gen 3         # 3 代控制器
"""

import os, struct, sys, time, threading, logging
import rclpy
from rclpy.node import Node
from rm_ros_interfaces.msg import Modbusrtuwriteparams, Modbusrtureadparams, Modbusreaddata, RS485params
from std_msgs.msg import Bool

logging.basicConfig(level=logging.INFO, format="[RELAY] %(message)s")
logger = logging.getLogger("ghand_relay")

GHAND_SLAVE_ID = 49

# G5 关节控制寄存器范围（连续：0x0011 ~ 0x002A，共 26 个）
JOINT_REG_START = 0x0011
JOINT_REG_END   = 0x002A

_CRC_TABLE = [0]*256
for _i in range(256):
    crc = _i
    for _j in range(8): crc = (crc>>1)^0xA001 if crc&1 else crc>>1
    _CRC_TABLE[_i] = crc

def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data: crc = (crc>>8)^_CRC_TABLE[(crc^b)&0xFF]
    return crc

def create_pty_link(path: str, keep_slave: bool = False):
    """创建 PTY 并返回 master fd（和可选的 slave fd）。

    关键：slave 设为完全 raw 模式，防止客户端（如 pymodbus）连上后
    改串口设置破坏通信。keep_slave=True 时保持 slave 打开，防止
    客户端 tcsetattr 覆盖 raw 模式。
    """
    import pty, termios
    master, slave = pty.openpty()
    if os.path.islink(path) or os.path.exists(path): os.unlink(path)
    os.symlink(os.ttyname(slave), path)
    # 完全 raw 模式
    attrs = termios.tcgetattr(slave)
    attrs[0] = attrs[0] & ~(termios.BRKINT | termios.ICRNL | termios.INPCK
                            | termios.ISTRIP | termios.IXON | termios.IXOFF)
    attrs[1] = attrs[1] & ~(termios.OPOST)
    attrs[2] = attrs[2] & ~(termios.CSIZE | termios.PARENB)
    attrs[2] = attrs[2] | termios.CS8
    attrs[3] = attrs[3] & ~(termios.ECHO | termios.ICANON | termios.ISIG | termios.IEXTEN)
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(slave, termios.TCSANOW, attrs)
    if keep_slave:
        return master, slave
    os.close(slave)
    return master


class GHandModbusRelay(Node):
    def __init__(self, controller_gen: int = 4, pty_suffix: str = "", baudrate: int = 115200, slave_id: int = 49):
        super().__init__("ghand_modbus_relay")

        self._pty_suffix = pty_suffix
        self._baudrate = baudrate
        self._controller_gen = controller_gen
        self._slave_id = slave_id
        global GHAND_SLAVE_ID
        GHAND_SLAVE_ID = slave_id
        # gen4 最多 100 寄存器/次，gen3 最多 4 寄存器/次（实测 rm_driver 上限）
        self._max_regs_per_batch = 100 if controller_gen == 4 else 4
        logger.info(f"控制器代数: {controller_gen} 代, "
                    f"单次最大寄存器数: {self._max_regs_per_batch}")

        # ── 双 PTY：GUI 用 ghand_tty（Python PTY），SDK 用 socat（防 pymodbus 破坏通信）──
        self._pty_path = f"/tmp/ghand_tty{pty_suffix}"
        self._pty_sdk_path = f"/tmp/ghand_tty{pty_suffix}_sdk"
        self._pty_relay_path = f"/tmp/ghand_relay{pty_suffix}_sdk"
        self._master_fd = create_pty_link(self._pty_path)
        self._sdk_master_fd = self._create_socat_pty()
        self._fd_to_name = {
            self._master_fd: f"ghand_tty{pty_suffix}",
            self._sdk_master_fd: f"ghand_tty{pty_suffix}_sdk",
        }
        logger.info(f"虚拟串口: {self._pty_path} (Python PTY), {self._pty_sdk_path} (socat) 已创建")

        self._modbus_pub = self.create_publisher(
            Modbusrtuwriteparams, "/rm_driver/write_modbus_rtu_registers_cmd", 10
        )

        # ── Modbus 读命令发布器（用于触觉/关节状态回读）──
        self._read_hr_cmd_pub = self.create_publisher(
            Modbusrtureadparams, "rm_driver/read_modbus_rtu_holding_registers_cmd", 10
        )
        self._read_ir_cmd_pub = self.create_publisher(
            Modbusrtureadparams, "rm_driver/read_modbus_rtu_input_registers_cmd", 10
        )

        # ── RS485 配置：gen3 和 gen4 用不同的 topic ──
        if controller_gen == 4:
            rs485_cmd_topic = "rm_driver/set_tool_rs485_mode_cmd"
            rs485_result_topic = "rm_driver/set_tool_rs485_mode_result"
        else:
            # gen3 用 set_controller_rs485_mode（内部调 rm_set_modbus_mode）
            rs485_cmd_topic = "rm_driver/set_controller_rs485_mode_cmd"
            rs485_result_topic = "rm_driver/set_controller_rs485_mode_result"

        self._rs485_pub = self.create_publisher(
            RS485params, rs485_cmd_topic, 10
        )
        self._rs485_configured = False
        self.create_timer(2.0, self._maybe_config_rs485)

        self._rs485_result_sub = self.create_subscription(
            Bool, rs485_result_topic,
            self._on_rs485_result, 10)
        logger.info(f"RS485 topic: cmd={rs485_cmd_topic}, result={rs485_result_topic}")

        self._write_result_sub = self.create_subscription(
            Bool, "rm_driver/write_modbus_rtu_registers_result",
            self._on_write_result, 10)
        self._write_error_count = 0
        self._write_ok_count = 0
        self._rs485_ready = False  # RS485 配置确认后才开始转发

        # 批量合并缓冲区
        self._batch_buf: dict[int, int] = {}   # {register_addr: value}
        self._batch_lock = threading.Lock()
        self._batch_timer: threading.Timer | None = None
        self._BATCH_IDLE_MS = 0.001             # 1ms 批量等待，最小延迟

        # 速率统计
        self._stat_lock = threading.Lock()
        self._stat_frames_in = 0
        self._stat_batches_out = 0
        self._stat_regs_out = 0
        self._stat_last_time = time.monotonic()
        self.create_timer(5.0, self._print_stats)
        self._diag_read_count = 0  # 读诊断计数器

        # ── Modbus 读转发（触觉 + 关节状态） ──
        # Key: (function_code, address) → threading.Event + data
        self._read_events: dict[tuple, tuple[threading.Event, bytearray]] = {}
        self._read_lock = threading.Lock()

        # 订阅读结果（rm_driver → 本中继）
        self._read_hr_result_sub = self.create_subscription(
            Modbusreaddata, "rm_driver/read_modbus_rtu_holding_registers_result",
            lambda msg: self._on_read_result(0x03, msg), 10)
        self._read_ir_result_sub = self.create_subscription(
            Modbusreaddata, "rm_driver/read_modbus_rtu_input_registers_result",
            self._on_poll_ir_result, 10)

        # ── 关节角度缓存（写命令时记录，FC 0x04 读取时返回）──
        # 输入寄存器地址 = 0x1023 + joint_id * 3，每个关节占 3 个寄存器
        self._joint_angle_cache: dict[int, int] = {}  # joint_id → 角度*10
        self._joint_speed_cache: dict[int, int] = {}  # joint_id → speed
        self._joint_torque_cache: dict[int, int] = {}  # joint_id → torque
        # 控制寄存器地址 → joint_id 的映射
        self._ctrl_addr_to_joint: dict[int, int] = {}
        # 从 G5_HOLDING_REG_MAP 构建: {0x0011: THUMB_MCP, 0x0013: THUMB_TMC_FE, ...}
        for jid_name in ["THUMB_MCP","THUMB_TMC_FE","THUMB_TMC_AA","THUMB_TMC_PS",
                         "FF_PIP","FF_MCP","FF_MCP_AA",
                         "MF_PIP","MF_MCP","RF_PIP","RF_MCP","LF_PIP","LF_MCP"]:
            # 顺序对应 JointId enum 值
            pass  # 下面初始化
        # 简单做法：直接按顺序硬编码 joint_id 0..12
        # 控制寄存器从 0x0011 开始，每个关节 2 个寄存器
        CTRL_REG_START = 0x0011
        for i in range(13):
            self._ctrl_addr_to_joint[CTRL_REG_START + i * 2] = i
        # 输入寄存器从 0x1023 开始，每个关节 3 个寄存器
        self._INPUT_REG_START = 0x1023

        self._running = True
        self._rx_buf = bytearray()
        self._sdk_rx_buf = bytearray()  # SDK PTY 独立缓冲区
        threading.Thread(target=self._pty_loop, daemon=True).start()
        logger.info("中继已启动 — 等待连接...")

    def _create_socat_pty(self):
        """用 socat 创建 SDK 专用 PTY 对，socat 保证 raw 模式不受 pymodbus tcsetattr 影响。"""
        import subprocess
        sdk_link = self._pty_sdk_path
        relay_link = self._pty_relay_path
        for p in (sdk_link, relay_link):
            if os.path.islink(p) or os.path.exists(p):
                os.unlink(p)
        # socat 后台运行，创建 PTY 对
        self._socat_proc = subprocess.Popen(
            ["socat", "-d", "-d",
             f"PTY,raw,echo=0,link={sdk_link}",
             f"PTY,raw,echo=0,link={relay_link}"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        )
        # 等待 socat 创建好 PTY
        time.sleep(0.3)
        if not os.path.exists(relay_link):
            raise RuntimeError(f"socat 未能创建 {relay_link}")
        # relay 用 relay_link 端跟 SDK 通信
        fd = os.open(relay_link, os.O_RDWR | os.O_NONBLOCK)
        import termios
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[0] & ~(termios.BRKINT | termios.ICRNL | termios.INPCK
                                | termios.ISTRIP | termios.IXON | termios.IXOFF)
        attrs[1] = attrs[1] & ~(termios.OPOST)
        attrs[2] = attrs[2] & ~(termios.CSIZE | termios.PARENB)
        attrs[2] = attrs[2] | termios.CS8
        attrs[3] = attrs[3] & ~(termios.ECHO | termios.ICANON | termios.ISIG | termios.IEXTEN)
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        logger.info(f"socat PTY 对已创建: {sdk_link} <-> {relay_link}")
        return fd

    # ── 速率统计 ─────────────────────────────────────────

    def _print_stats(self):
        with self._stat_lock:
            now = time.monotonic()
            dt = now - self._stat_last_time
            if dt < 1.0:
                return
            fps_in = self._stat_frames_in / dt
            bps_out = self._stat_batches_out / dt
            rps_out = self._stat_regs_out / dt
            self._stat_frames_in = 0
            self._stat_batches_out = 0
            self._stat_regs_out = 0
            self._stat_last_time = now
        if fps_in > 0 or bps_out > 0:
            logger.info(f"[统计] 入帧: {fps_in:.1f}/s, "
                        f"出批: {bps_out:.1f}/s, "
                        f"出寄存器: {rps_out:.0f}/s, "
                        f"写成功: {self._write_ok_count}, "
                        f"写失败: {self._write_error_count}")

    # ── RS485 配置 ──────────────────────────────────────

    def _maybe_config_rs485(self):
        if self._rs485_configured:
            return
        self._rs485_configured = True
        cfg = RS485params()
        cfg.mode = 1
        cfg.baudrate = self._baudrate
        self._rs485_pub.publish(cfg)
        logger.info(f"工具端 RS485 已配置: mode=ModbusRTU主站, baudrate={self._baudrate}")

    def _on_rs485_result(self, msg: Bool):
        if msg.data:
            self._rs485_ready = True
            logger.info("RS485 配置结果: ✅ 成功，开始转发")
            if not getattr(self, '_mode_keepalive_started', False):
                self._mode_keepalive_started = True
                self.create_timer(0.5, self._send_mode_keepalive)
            # ★ 启动主动轮询（读关节+触觉输入寄存器）
            if not getattr(self, '_poll_started', False):
                self._poll_started = True
                self.create_timer(0.02, self._poll_hand_state)  # 50Hz
        else:
            logger.error("RS485 配置结果: ❌ 失败，重试...")
            self._rs485_configured = False  # 触发重试

    def _send_mode_keepalive(self):
        """保活：定期发送 mode register = POSITION，防止手超时。"""
        if not self._rs485_ready:
            return
        msg = Modbusrtuwriteparams()
        msg.address = 0x0010
        msg.device = self._slave_id
        msg.type = 1
        msg.num = 1
        msg.data = [0x0000]
        self._modbus_pub.publish(msg)

    # ── 主动轮询：定时读关节 + 触觉输入寄存器 ──────────

    _POLL_ADDRS = [
        ("joints",  0x1021, 41),   # hand_info(2) + 13joints×3
        ("tactile", 0x1080, 20),   # tactile data
    ]
    _POLL_STEP = 0  # 轮询分片（gen3 每次最多 12 寄存器）

    def _poll_hand_state(self):
        """每 20ms 发一次 IR 读命令，缓存结果供 FC 0x04 返回。"""
        if not self._rs485_ready:
            return

        tag, base, total = self._POLL_ADDRS[self._POLL_STEP % len(self._POLL_ADDRS)]
        chunk_size = 12
        offset = ((self._POLL_STEP // len(self._POLL_ADDRS)) * chunk_size) % max(total, 1)
        count = min(chunk_size, total - offset)

        if count > 0:
            self._poll_addr = base + offset
            self._poll_count = count
            msg = Modbusrtureadparams()
            msg.address = base + offset
            msg.device = self._slave_id
            msg.type = 1
            msg.num = count
            self._read_ir_cmd_pub.publish(msg)

        self._POLL_STEP += 1

    # ── 输入寄存器缓存 ──
    _ir_cache: dict[int, int] = {}  # addr → raw value
    _ir_cache_lock = threading.Lock()

    def _on_poll_ir_result(self, msg: Modbusreaddata):
        """接收轮询的 IR 读结果，缓存寄存器值 + 写 JSON 供外部读取。"""
        if not msg.state:
            return
        pa = getattr(self, '_poll_addr', 0)
        pc = getattr(self, '_poll_count', 0)
        with self._ir_cache_lock:
            data = list(msg.read_data)
            for i in range(min(pc, len(data))):
                self._ir_cache[pa + i] = int(data[i]) & 0xFFFF

        # 每 10 次轮询写一次 JSON
        cnt = getattr(self, '_poll_write_cnt', 0) + 1
        self._poll_write_cnt = cnt
        if cnt % 10 == 0:
            self._write_hand_state_json()

    def _write_hand_state_json(self):
        """把轮询缓存的关节角度和触觉数据写成 JSON 供外部脚本读取。"""
        import json as _json
        joints = {}
        tactile = {}
        with self._ir_cache_lock:
            for addr, val in list(self._ir_cache.items()):
                if self._INPUT_REG_START <= addr < 0x1080:
                    offset = addr - self._INPUT_REG_START
                    jid = offset // 3
                    field = offset % 3
                    if jid not in joints:
                        joints[jid] = [0, 0, 0]
                    joints[jid][field] = val
                elif 0x1080 <= addr:
                    offset = addr - 0x1080
                    fid = offset // 3
                    field = offset % 3
                    if fid not in tactile:
                        tactile[fid] = [0, 0, 0]
                    tactile[fid][field] = val
        state_path = f"/tmp/hand_state{self._pty_suffix}.json"
        try:
            tmp = f"{state_path}.tmp"
            with open(tmp, "w") as f:
                _json.dump({"joints": joints, "tactile": tactile,
                            "ts": time.time()}, f)
            os.replace(tmp, state_path)
        except Exception:
            pass

    def _on_write_result(self, msg: Bool):
        if msg.data:
            self._write_ok_count += 1
        else:
            self._write_error_count += 1
            if self._write_error_count <= 3 or self._write_error_count % 30 == 0:
                logger.warning(
                    f"Modbus 写失败 ({self._write_error_count} 次) "
                    f"成功: {self._write_ok_count}")

    # ── PTY 读取（双 PTY） ──────────────────────────────

    def _pty_loop(self):
        import select
        fds = [self._master_fd, self._sdk_master_fd]
        bufs = {self._master_fd: self._rx_buf,
                self._sdk_master_fd: self._sdk_rx_buf}

        while self._running:
            try:
                ready, _, _ = select.select(fds, [], [], 0.005)
                for fd in ready:
                    data = os.read(fd, 4096)
                    if not data:
                        continue
                    buf = bufs[fd]
                    buf.extend(data)
                    while len(buf) >= 4:
                        s, f = buf[0], buf[1]
                        if s != self._slave_id:
                            buf.pop(0); continue
                        fl = 8
                        if f == 0x10:
                            if len(buf) < 7: break
                            fl = 7 + buf[6] + 2
                        elif f not in (0x03, 0x04, 0x06):
                            buf.pop(0); continue
                        if len(buf) < fl: break
                        frame = bytes(buf[:fl])
                        if crc16(frame) != 0:
                            buf.pop(0); break

                        with self._stat_lock:
                            self._stat_frames_in += 1

                        self._handle_frame(frame, fd)
                        buf = buf[fl:]  # 丢弃已处理帧
                    bufs[fd] = buf  # 更新缓冲区引用
            except OSError as e:
                if e.errno == 5:      # EIO — PTY 断开
                    time.sleep(0.2)
                else:
                    logger.debug(f"PTY OSError errno={e.errno}: {e}")
                    time.sleep(0.05)
            except Exception as e:
                logger.error(f"PTY: {e}")

    # ── Modbus 读转发 ───────────────────────────────────

    def _forward_read(self, func: int, addr: int, count: int, timeout: float = 1.0) -> bytes | None:
        """转发 Modbus 读命令到 rm_driver，等待硬件返回真实数据。"""
        key = (func, addr)
        event = threading.Event()
        data_buf = bytearray()

        with self._read_lock:
            self._read_events[key] = (event, data_buf)

        msg = Modbusrtureadparams()
        msg.address = addr
        msg.device = self._slave_id
        msg.type = 1  # 工具端 RS485
        msg.num = count

        if func == 0x03:
            self._read_hr_cmd_pub.publish(msg)
            tag = "HR"
        else:
            self._read_ir_cmd_pub.publish(msg)
            tag = "IR"

        _diag = getattr(self, '_diag_read_count', 0)
        self._diag_read_count = _diag + 1
        if _diag < 10:
            logger.info(f"[读 #{_diag+1}] {tag} addr=0x{addr:04X} count={count}")

        if event.wait(timeout=timeout):
            with self._read_lock:
                data = bytes(data_buf)
                if _diag < 10:
                    hex_preview = data[:16].hex() if len(data) > 0 else "(empty)"
                    logger.info(f"[读 #{_diag+1}] ✓ 返回 {len(data)}B: {hex_preview}")
                return data

        with self._read_lock:
            self._read_events.pop(key, None)
        if _diag < 10:
            logger.warning(f"[读 #{_diag+1}] ✗ 超时 {timeout}s, addr=0x{addr:04X}")
        return None

    def _on_read_result(self, func: int, msg: Modbusreaddata):
        """接收 rm_driver 的 Modbus 读结果，唤醒等待的 forward_read。"""
        if not msg.state:
            logger.debug(f"[读结果] func=0x{func:02X} state=False (读失败)")
            return
        with self._read_lock:
            for key, (event, data_buf) in list(self._read_events.items()):
                if key[0] == func:
                    data_buf[:] = b''.join(
                        struct.pack('>H', v & 0xFFFF) for v in msg.read_data
                    )
                    event.set()
                    self._read_events.pop(key, None)
                    return
            logger.debug(f"[读结果] func=0x{func:02X} 无等待者")

    def _build_input_register_response(self, addr: int, count: int, bc: int) -> bytes:
        """用轮询缓存的真实 IR 数据构建响应。"""
        body = bytearray(bc)
        with self._ir_cache_lock:
            for i in range(count):
                val = self._ir_cache.get(addr + i, 0)
                body[i * 2] = (val >> 8) & 0xFF
                body[i * 2 + 1] = val & 0xFF
        return bytes(body)

    # ── Modbus 帧处理 ───────────────────────────────────

    def _handle_frame(self, frame: bytes, master_fd: int):
        s, f = frame[0], frame[1]
        addr = (frame[2]<<8) | frame[3]

        if f == 0x06:
            val = (frame[4]<<8) | frame[5]
            self._pub(addr, [val])
            ack = self._ack(s, f, addr, val)
            os.write(master_fd, ack)

        elif f == 0x10:
            cnt = (frame[4]<<8) | frame[5]
            data = frame[7:7+frame[6]]
            regs = [(data[i]<<8)|data[i+1] for i in range(0,len(data),2) if i+1<len(data)]

            if JOINT_REG_START <= addr <= JOINT_REG_END:
                # 关节写 → 合并缓冲区 + 缓存角度供 FC 0x04 读取
                with self._batch_lock:
                    for i, reg_val in enumerate(regs):
                        self._batch_buf[addr + i] = reg_val
                self._reset_batch_timer()
                # ★ 缓存角度：每个关节 2 寄存器 [angle_raw, speed|torque]
                for i in range(0, len(regs), 2):
                    joint_addr = addr + i
                    joint_id = self._ctrl_addr_to_joint.get(joint_addr)
                    if joint_id is not None and i + 1 < len(regs):
                        angle_raw = regs[i]       # 角度 × 10
                        speed_torque = regs[i + 1]  # speed<<8 | torque
                        self._joint_angle_cache[joint_id] = angle_raw
                        self._joint_speed_cache[joint_id] = (speed_torque >> 8) & 0xFF
                        self._joint_torque_cache[joint_id] = speed_torque & 0xFF
            else:
                self._flush_batch()
                self._pub(addr, regs)

            ack = self._ack(s, f, addr, cnt)
            os.write(master_fd, ack)

        elif f in (0x03, 0x04):
            cnt = (frame[4]<<8) | frame[5]
            bc = cnt * 2

            # ── 设备信息寄存器（FC 0x03/0x04 都适用）：stub 数据 ──
            if addr == 0x0000:
                body = struct.pack('>H', self._slave_id)
            elif addr == 0x1000 and cnt >= 8:
                body = b'XIAOYAO-Hand' + b'\x00' * 4
            elif f == 0x04:
                # FC 0x04（输入寄存器 = 关节状态 + 触觉）
                # 用轮询缓存的真实硬件数据
                body = self._build_input_register_response(addr, cnt, bc)
            else:
                body = b'\x00' * bc

            pkt = struct.pack('BBB', s, f, bc) + body
            os.write(master_fd, pkt + struct.pack('<H', crc16(pkt)))

    # ── 批量合并 ─────────────────────────────────────────

    def _reset_batch_timer(self):
        if self._batch_timer is not None:
            self._batch_timer.cancel()
        self._batch_timer = threading.Timer(self._BATCH_IDLE_MS, self._flush_batch)
        self._batch_timer.start()

    def _flush_batch(self):
        with self._batch_lock:
            if not self._batch_buf:
                return
            buf = dict(self._batch_buf)
            self._batch_buf.clear()

        if not buf:
            return

        addrs = sorted(buf.keys())

        # 统一批量写入（gen3: max 4 寄存器/次，gen4: max 100 寄存器/次）
        blocks = []
        block_start = addrs[0]
        block_end = addrs[0]

        for a in addrs[1:]:
            if a == block_end + 1 and (a - block_start + 1) <= self._max_regs_per_batch:
                block_end = a
            else:
                blocks.append((block_start, block_end))
                block_start = a
                block_end = a
        blocks.append((block_start, block_end))

        with self._stat_lock:
            self._stat_batches_out += len(blocks)
            self._stat_regs_out += len(addrs)

        for start, end in blocks:
            data = [buf.get(a, 0) for a in range(start, end + 1)]
            self._pub(start, data)

    # ── ROS2 发布 ────────────────────────────────────────

    def _pub(self, addr, data):
        if not self._rs485_ready:
            logger.debug(f"RS485 未就绪，丢弃写 addr=0x{addr:04X} ({len(data)} regs)")
            return

        msg = Modbusrtuwriteparams()
        msg.address = addr
        msg.device = self._slave_id
        msg.type = 1          # 工具端 RS485

        is_single = len(data) == 1

        if self._controller_gen == 4 or is_single:
            msg.num = len(data)
            msg.data = [int(v) & 0xFFFF for v in data]
        else:
            # 3 代多寄存器：拆成字节对
            byte_data = []
            for v in data:
                v = int(v) & 0xFFFF
                byte_data.append((v >> 8) & 0xFF)
                byte_data.append(v & 0xFF)
            msg.num = len(data)
            msg.data = byte_data

        self._modbus_pub.publish(msg)

        # 诊断日志：打印前 10 条关节角度写指令的寄存器值和解码角度
        _diag_count = getattr(self, '_diag_pub_count', 0)
        self._diag_pub_count = _diag_count + 1
        if _diag_count < 10 and JOINT_REG_START <= addr <= JOINT_REG_END:
            angles_deg = []
            for i in range(0, len(data), 2):
                if i < len(data):
                    raw = int(data[i]) & 0xFFFF
                    angles_deg.append(f"{raw / 10:.1f}°")
            logger.info(f"[诊断 #{_diag_count+1}] addr=0x{addr:04X} "
                        f"regs={[f'0x{v:04X}' for v in data[:4]]} "
                        f"角度={angles_deg}")

        if not getattr(self, '_first_write_logged', False):
            self._first_write_logged = True
            regs_str = ", ".join(f"0x{v:04X}" for v in data[:4])
            if len(data) > 4:
                regs_str += f", ... ({len(data)} regs)"
            logger.info(f"首个写指令 → addr=0x{addr:04X} "
                        f"regs=[{regs_str}] gen={self._controller_gen}")

    @staticmethod
    def _ack(s, f, addr, val):
        pkt = struct.pack('>BBHH', s, f, addr, val)
        return pkt + struct.pack('<H', crc16(pkt))


def main():
    gen = 4
    suffix = ""
    baudrate = 460800
    slave_id = 49
    args = sys.argv[1:]
    skip_next = False
    for i, a in enumerate(args):
        if skip_next:
            skip_next = False
            continue
        if a == '--gen' and i + 1 < len(args):
            gen = int(args[i + 1])
            skip_next = True
        elif a == '--suffix' and i + 1 < len(args):
            suffix = args[i + 1]
            skip_next = True
        elif a == '--baudrate' and i + 1 < len(args):
            baudrate = int(args[i + 1])
            skip_next = True
        elif a == '--slave-id' and i + 1 < len(args):
            slave_id = int(args[i + 1])
            skip_next = True
        elif a in ('--help', '-h'):
            print("用法: python3 ghand_modbus_relay.py [--gen 3|4] [--suffix _right] [--baudrate 115200] [--slave-id 49]")
            print("  --gen 3|4           控制器代数 (默认 4)")
            print("  --suffix _right      PTY 后缀，右手用 _right")
            print("  --baudrate 115200    波特率 (默认 115200, 也可试 460800/1000000)")
            print("  --slave-id 49        Modbus 从站 ID (默认 49, 右手用 50)")
            return

    if gen not in (3, 4):
        print(f"错误: 无效的控制器代数 {gen}，只支持 3 或 4")
        return

    rclpy.init()
    node = GHandModbusRelay(controller_gen=gen, pty_suffix=suffix, baudrate=baudrate, slave_id=slave_id)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
