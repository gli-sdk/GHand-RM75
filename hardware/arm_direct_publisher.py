#!/usr/bin/env python3
"""机械臂直驱发布器 —— 手动模式读 control.json，回放模式读 state.json。

用法:
  source ~/rmg_ws/install/setup.bash
  python3 hardware/arm_direct_publisher.py              # 左手
  python3 hardware/arm_direct_publisher.py --right      # 右手

手动模式: GUI 滑块 → control.json → 本脚本 → ROS2 → rm_driver → 机械臂
回放模式: 仿真回放 → state.json → 本脚本 → ROS2 → rm_driver → 机械臂
"""

import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rm_ros_interfaces.msg import Jointpos
from sensor_msgs.msg import JointState

# 默认左手路径；--right 切换为右手
_IS_RIGHT = "--right" in sys.argv
CONTROL_FILE = "/tmp/rmg_control.json" if _IS_RIGHT else "/tmp/rmg_left_control.json"
STATE_FILE   = "/tmp/rmg_state.json" if _IS_RIGHT else "/tmp/rmg_left_state.json"
ARM_JOINT_NAMES = [
    "joint_1", "joint_2", "joint_3",
    "joint_4", "joint_5", "joint_6", "joint_7",
]
PUBLISH_RATE = 100  # Hz
MAX_ARM_SPEED = 3.14  # rad/s，左右手组合 URDF 的七轴速度上限


class ArmDirectPublisher(Node):
    def __init__(self):
        super().__init__("arm_direct_publisher")
        self.declare_parameter("control_file", CONTROL_FILE)
        self.declare_parameter("publish_rate", PUBLISH_RATE)
        self.declare_parameter("arm_topic", "/rm_driver/movej_canfd_cmd")

        self._control_file = self.get_parameter("control_file").value
        self._rate = self.get_parameter("publish_rate").value
        arm_topic = self.get_parameter("arm_topic").value

        self._arm_pub = self.create_publisher(Jointpos, arm_topic, 10)
        self._last_targets = None  # 仅保存真机反馈
        self._feedback_time = None
        self._last_command = None
        self._command_time = None
        self._dof_map = {}
        self._timer = self.create_timer(1.0 / self._rate, self._tick)

        # 订阅真机关节状态，获取当前位置
        self._joint_state_sub = self.create_subscription(
            JointState, "joint_states", self._on_joint_state, 10)

        self.get_logger().info(f"机械臂直驱已启动 → {arm_topic} @ {self._rate}Hz")

    def _on_joint_state(self, msg: JointState):
        """从 rm_driver 接收真机关节位置。"""
        positions = dict(zip(msg.name, msg.position))
        joints = [positions.get(name, math.nan) for name in ARM_JOINT_NAMES]
        if not all(math.isfinite(v) for v in joints):
            return
        self._last_targets = joints
        self._feedback_time = time.monotonic()
        self._write_targets_file()

    def _write_targets_file(self):
        """写入 /tmp/arm_real_targets.json 供 GUI 读取。"""
        try:
            tmp = "/tmp/arm_real_targets.json.tmp"
            with open(tmp, "w") as f:
                json.dump({"joints": [float(t) for t in self._last_targets],
                           "names": ARM_JOINT_NAMES}, f)
            os.replace(tmp, "/tmp/arm_real_targets.json")
        except Exception:
            pass

    def _tick(self):
        active = False
        try:
            now = time.monotonic()
            if self._feedback_time is None or now - self._feedback_time > 0.5:
                return

            if not os.path.exists(self._control_file):
                return

            # 文件超过 2 秒未更新 → 跳过（防止旧残留文件导致误动作）
            if time.time() - os.path.getmtime(self._control_file) > 2.0:
                return

            with open(self._control_file, "r") as f:
                data = json.load(f)

            # 手动和回放共用同一同步开关。缺失、关闭或无效时停止下发。
            limit = float(data.get("ros2_vel_limit_arm", 0.0))
            if not math.isfinite(limit) or limit <= 0:
                return
            # 直驱面板独立设置实机百分比；普通面板的 rad/step 按 60 Hz 换算。
            if "arm_real_speed" in data:
                speed = float(data["arm_real_speed"])
                if not 0 < speed <= 1:
                    return
                velocity = MAX_ARM_SPEED * speed
            else:
                velocity = min(MAX_ARM_SPEED, limit * 60.0)
            self._dof_map = data.get("dof_name_map", {})

            if data.get("mode") == "auto":
                # 回放模式：仿真在播放录制轨迹 → 读 state.json
                targets = self._from_state()
            else:
                # 手动模式：GUI 滑块直驱 → 读 control.json
                jt = data.get("joint_targets_by_index", {})
                if not jt or not self._dof_map:
                    return
                targets = self._from_gui(jt)

            if targets is None or not all(math.isfinite(v) for v in targets):
                return

            # 首次启用从实测位置起步。后续按上一条指令限速，不累积延迟时间。
            start = self._last_command or self._last_targets
            dt = 1.0 / self._rate
            if self._last_command is not None:
                dt = min(dt, now - self._command_time)
            delta = [t - x for t, x in zip(targets, start)]
            distance = max(map(abs, delta))
            if distance < 1e-6:
                active = True  # 保留已到达的指令，避免反馈滞后引起重复下发
                return
            scale = min(1.0, velocity * dt / distance)
            msg = Jointpos()
            msg.joint = [x + d * scale for x, d in zip(start, delta)]
            msg.follow = False
            msg.expand = 0.0
            msg.dof = 7
            self._arm_pub.publish(msg)
            self._last_command = list(msg.joint)
            self._command_time = now
            active = True

        except Exception as e:
            self.get_logger().debug(f"tick: {e}")
        finally:
            if not active:
                self._last_command = None

    def _from_gui(self, jt: dict) -> list[float] | None:
        targets = list(self._last_command or self._last_targets)
        for name in ARM_JOINT_NAMES:
            idx = self._dof_map.get(name)
            if idx is not None:
                rad_str = jt.get(str(idx))
                if rad_str is not None:
                    targets[ARM_JOINT_NAMES.index(name)] = float(rad_str)
        return targets

    def _from_state(self) -> list[float] | None:
        if not os.path.exists(STATE_FILE):
            return None
        if time.time() - os.path.getmtime(STATE_FILE) > 2.5:
            return None
        with open(STATE_FILE, "r") as f:
            state = json.load(f)
        phys = state.get("joint_positions_by_index", {})
        if not phys or not self._dof_map:
            return None
        targets = list(self._last_command or self._last_targets)
        for name in ARM_JOINT_NAMES:
            idx = self._dof_map.get(name)
            if idx is not None:
                if str(idx) not in phys:
                    return None
                targets[ARM_JOINT_NAMES.index(name)] = float(phys[str(idx)])
        return targets


def main():
    # 过滤掉自定义参数，避免 rclpy 报 unknown argument
    rclpy_args = [a for a in sys.argv if a not in ("--right",)]
    rclpy.init(args=rclpy_args)
    node = ArmDirectPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
