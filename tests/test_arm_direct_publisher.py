"""Offline regression tests for the arm command stream, without ROS or hardware."""
import json
import runpy
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch


class ArmPublisherTest(unittest.TestCase):
    def setUp(self):
        modules = {name: MagicMock() for name in (
            "rclpy", "rclpy.node", "rm_ros_interfaces.msg", "sensor_msgs.msg")}
        modules["rclpy.node"].Node = object
        modules["rm_ros_interfaces.msg"].Jointpos = SimpleNamespace
        script = Path(__file__).resolve().parents[1] / "hardware/arm_direct_publisher.py"
        with patch.dict(sys.modules, modules):
            module = runpy.run_path(str(script))
        cls = module["ArmDirectPublisher"]
        self.node = cls.__new__(cls)
        self.node._arm_pub = MagicMock()
        self.node._write_targets_file = MagicMock()
        self.node._rate = 100
        self.node._last_command = None
        self.node._feedback_time = None
        self.names = module["ARM_JOINT_NAMES"]
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.node._control_file = Path(tmp.name) / "control.json"
        self.state = Path(tmp.name) / "state.json"
        cls._from_state.__globals__["STATE_FILE"] = self.state
        self.targets = {str(i): 1.0 for i in range(7)}
        self.state.write_text(json.dumps({"joint_positions_by_index": self.targets}))

    def feedback(self, position):
        self.node._on_joint_state(SimpleNamespace(name=self.names, position=[position] * 7))

    def tick(self, mode, limit=0.1, speed=0.5):
        data = dict(mode=mode, dof_name_map=dict(zip(self.names, range(7))),
                    joint_targets_by_index=self.targets, arm_real_speed=speed)
        if limit is not None:
            data["ros2_vel_limit_arm"] = limit
        self.node._control_file.write_text(json.dumps(data))
        publish = self.node._arm_pub.publish
        publish.reset_mock()
        self.node._tick()
        return publish.call_args.args[0].joint if publish.called else None

    def test_disabled_or_invalid(self):
        for mode in ("manual", "auto"):
            self.node._feedback_time = None
            self.assertIsNone(self.tick(mode))
            self.feedback(0.0)
            for limit in (None, 0, -1, float("nan")):
                self.assertIsNone(self.tick(mode, limit))
            for speed in (0, -1, 1.1, float("nan")):
                self.assertIsNone(self.tick(mode, speed=speed))
            self.node._feedback_time -= 1
            self.assertIsNone(self.tick(mode))

    def test_speed_and_resume(self):
        for mode in ("manual", "auto"):
            for rate in (50, 100, 200):
                self.node._rate = rate
                for speed in (0.05, 0.5, 1.0):
                    self.feedback(0.4)
                    self.assertIsNone(self.tick(mode, 0))
                    step = 3.14 * speed / rate
                    self.assertAlmostEqual(self.tick(mode, speed=speed)[0], 0.4 + step)
                    self.feedback(0.0)
                    self.node._command_time -= 1
                    self.assertAlmostEqual(self.tick(mode, speed=speed)[0], 0.4 + 2 * step)

    def test_partial_replay_does_not_command_zero(self):
        self.feedback(0.5)
        self.state.write_text(json.dumps({"joint_positions_by_index": {"0": 1.0}}))
        self.assertIsNone(self.tick("auto"))
