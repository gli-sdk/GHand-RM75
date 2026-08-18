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
        self._last_targets = [0.0] * 7
        self._last_targets_valid = False  # 只有收到真机状态后才为 True
        self._dof_map = {}
        self._timer = self.create_timer(1.0 / self._rate, self._tick)

        # 订阅真机关节状态，获取当前位置
        self._joint_state_sub = self.create_subscription(
            JointState, "joint_states", self._on_joint_state, 10)

        self.get_logger().info(f"机械臂直驱已启动 → {arm_topic} @ {self._rate}Hz")

    def _on_joint_state(self, msg: JointState):
        """从 rm_driver 接收真机关节位置。"""
        if len(msg.name) >= 7 and len(msg.position) >= 7:
            self._last_targets = [float(msg.position[i]) for i in range(7)]
            self._last_targets_valid = True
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
        try:
            # 每 tick 都写入真机目标文件（即使不发送指令）
            if self._last_targets_valid:
                self._write_targets_file()

            if not os.path.exists(self._control_file):
                return

            # 文件超过 2 秒未更新 → 跳过（防止旧残留文件导致误动作）
            if time.time() - os.path.getmtime(self._control_file) > 2.0:
                return

            with open(self._control_file, "r") as f:
                data = json.load(f)

            dm = data.get("dof_name_map", {})
            if dm:
                self._dof_map = dm
            real_speed = float(data.get("arm_real_speed", 0.5))

            if data.get("mode") == "auto":
                # 回放模式：仿真在播放录制轨迹 → 读 state.json
                targets = self._from_state()
            else:
                # 手动模式：GUI 滑块直驱 → 读 control.json
                if data.get("ros2_vel_limit_arm", 0.0) <= 0.0:
                    return
                jt = data.get("joint_targets_by_index", {})
                if not jt or not self._dof_map:
                    return
                targets = self._from_gui(jt)

            if targets is None:
                return
            if all(abs(t - l) < 1e-6 for t, l in zip(targets, self._last_targets)):
                return
            self._last_targets = targets

            msg = Jointpos()
            msg.joint = [float(t) for t in targets]
            msg.follow = False
            msg.expand = 0.0
            msg.dof = 7
            self._arm_pub.publish(msg)
            self._write_targets_file()

        except Exception as e:
            self.get_logger().debug(f"tick: {e}")

    def _from_gui(self, jt: dict) -> list[float] | None:
        targets = list(self._last_targets)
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
        targets = list(self._last_targets)
        for name in ARM_JOINT_NAMES:
            idx = self._dof_map.get(name)
            if idx is not None:
                targets[ARM_JOINT_NAMES.index(name)] = float(phys.get(str(idx), 0.0))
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
